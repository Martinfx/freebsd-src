/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * snd_aes67 - EXPERIMENTAL skeleton of an AES67 virtual sound device.
 *
 * Stage 1: a pcm(4) device whose position is derived from a media clock.
 * There is no network code yet.  Playback data is converted to L24 packets
 * and stored in a packet ring tagged by media frame; with loopback enabled
 * the recording channel reads them back.  RTP TX and RX are meant to plug
 * into aes67_play_packet() and the packet ring, see the XXX-NET comments.
 *
 * Lock order: pcm channel lock, then sc->lock.  chn_intr() takes the channel
 * lock, so it must never be called with sc->lock held.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/sysctl.h>
#include <sys/time.h>

#ifdef HAVE_KERNEL_OPTION_HEADERS
#include "opt_snd.h"
#endif

#include <dev/sound/pcm/sound.h>

#include "mixer_if.h"

#include "aes67_clock.h"

#define	AES67_CHANNELS_MAX	64
#define	AES67_PTIME_MIN		6	/* 125 us at 48 kHz */
#define	AES67_PTIME_MAX		192	/* 4 ms at 48 kHz */
#define	AES67_RING_PKTS_MIN	64
#define	AES67_RING_HZ		10	/* buffers hold at least 1/10 s */
#define	AES67_NCHAN		2	/* one playback, one recording */

CTASSERT(AES67_SBT_1S == SBT_1S);

static MALLOC_DEFINE(M_AES67, "aes67", "AES67 virtual sound device");

static SYSCTL_NODE(_hw, OID_AUTO, aes67, CTLFLAG_RD | CTLFLAG_MPSAFE, 0,
    "AES67 virtual sound device");

static u_int aes67_rate = 48000;
SYSCTL_UINT(_hw_aes67, OID_AUTO, rate, CTLFLAG_RDTUN, &aes67_rate, 0,
    "Media clock rate in Hz");
static u_int aes67_channels = 2;
SYSCTL_UINT(_hw_aes67, OID_AUTO, channels, CTLFLAG_RDTUN, &aes67_channels, 0,
    "Number of audio channels");
static u_int aes67_ptime = 48;
SYSCTL_UINT(_hw_aes67, OID_AUTO, ptime, CTLFLAG_RDTUN, &aes67_ptime, 0,
    "Packet time in frames");

struct aes67_softc;

struct aes67_chan {
	struct aes67_softc	*sc;
	struct pcm_channel	*chan;
	struct snd_dbuf		*buf;
	uint8_t			*data;
	int			dir;
	bool			run;
	int64_t			start;	/* media frame of position 0 */
	int64_t			done;	/* frames processed since start */
};

struct aes67_softc {
	device_t		dev;
	struct mtx		lock;
	struct callout		tick;
	bool			stopped;

	struct aes67_clock	clk;
	u_int			channels;
	u_int			ptime;		/* frames per packet */
	u_int			frame_bytes;	/* S32_LE, pcm side */
	u_int			pkt_bytes;	/* S32_LE, pcm side */
	u_int			payload_bytes;	/* L24, network side */
	u_int			ring_pkts;	/* packets in pcm buffer and ring */

	uint32_t		fmts[2];
	struct pcmchan_caps	caps;
	struct aes67_chan	chans[AES67_NCHAN];
	int			nchans;

	/* Packet ring, a slot is valid only for the media frame in its tag. */
	uint8_t			*ring;
	int64_t			*ring_tag;
	int			loopback;

	struct sysctl_ctx_list	sysctl_ctx;
	uint64_t		stat_packets;
	uint64_t		stat_missing;
	uint64_t		stat_stalls;
	u_int			stat_max_batch;
};

/* Packet ring. */

static uint8_t *
aes67_ring_slot(struct aes67_softc *sc, int64_t frame, int64_t **tag)
{
	u_int slot;

	slot = (frame / sc->ptime) % sc->ring_pkts;
	*tag = &sc->ring_tag[slot];
	return (sc->ring + (size_t)slot * sc->payload_bytes);
}

/*
 * One packet worth of playback data has become due.
 *
 * XXX-NET: TX hands the payload to a kthread here, which prepends the RTP
 * header with timestamp (uint32_t)frame + offset.  Do not send from this
 * context, it runs in a callout with sc->lock held.
 */
static void
aes67_play_packet(struct aes67_softc *sc, const uint8_t *src, int64_t frame)
{
	uint8_t *payload;
	int64_t *tag;

	if (sc->loopback == 0)
		return;
	payload = aes67_ring_slot(sc, frame, &tag);
	aes67_s32le_to_l24(payload, src, sc->ptime * sc->channels);
	*tag = frame;
}

/*
 * XXX-NET: RX writes into the same ring, with the frame derived from the RTP
 * timestamp, and this read moves back by the configured link offset.
 */
static void
aes67_rec_packet(struct aes67_softc *sc, uint8_t *dst, int64_t frame)
{
	uint8_t *payload;
	int64_t *tag;

	payload = aes67_ring_slot(sc, frame, &tag);
	if (*tag != frame) {
		/* Missing packet: silence, never stale audio. */
		memset(dst, 0, sc->pkt_bytes);
		if (sc->loopback != 0)
			sc->stat_missing++;
		return;
	}
	aes67_l24_to_s32le(dst, payload, sc->ptime * sc->channels);
}

/* Media time. */

static bool
aes67_active(struct aes67_softc *sc)
{
	int i;

	mtx_assert(&sc->lock, MA_OWNED);

	for (i = 0; i < sc->nchans; i++)
		if (sc->chans[i].run)
			return (true);
	return (false);
}

/*
 * Process every packet that is complete at media time now.  The amount of
 * work comes from the clock, not from the number of ticks, so a late callout
 * delays processing but never makes the stream drift.
 *
 * Returns true if at least one pcm block was finished.
 */
static bool
aes67_chan_advance(struct aes67_chan *ch, int64_t now)
{
	struct aes67_softc *sc = ch->sc;
	int64_t due, first, pkts;
	uint8_t *p;
	u_int blk, size;

	mtx_assert(&sc->lock, MA_OWNED);

	due = now - ch->start;
	if (due < (int64_t)sc->ptime)
		return (false);
	due -= due % sc->ptime;
	if (due <= ch->done)
		return (false);

	size = ch->buf->bufsize / sc->frame_bytes;
	blk = ch->buf->blksz / sc->frame_bytes;
	first = ch->done;
	pkts = (due - first) / sc->ptime;
	if (pkts > sc->stat_max_batch)
		sc->stat_max_batch = pkts;

	if (due - first >= size) {
		/*
		 * The whole buffer went by.  Keep media time and drop the
		 * data, sound(4) tracks the position modulo the buffer size
		 * and can not see this.
		 */
		sc->stat_stalls++;
		memset(ch->data, 0, ch->buf->bufsize);
		ch->done = due;
		return (true);
	}

	for (; ch->done < due; ch->done += sc->ptime) {
		p = ch->data + (size_t)(ch->done % size) * sc->frame_bytes;
		if (ch->dir == PCMDIR_PLAY) {
			aes67_play_packet(sc, p, ch->start + ch->done);
			/* If refill comes late, play silence, not old audio. */
			memset(p, 0, sc->pkt_bytes);
		} else
			aes67_rec_packet(sc, p, ch->start + ch->done);
		sc->stat_packets++;
	}
	return (first / blk != due / blk);
}

/* Arm the callout just after the next packet boundary. */
static void
aes67_schedule(struct aes67_softc *sc, void (*func)(void *))
{
	int64_t frame;
	u_int left;

	mtx_assert(&sc->lock, MA_OWNED);

	frame = aes67_clock_frame(&sc->clk, sbinuptime());
	/* One frame extra covers the fraction dropped by the clock. */
	left = sc->ptime - frame % sc->ptime + 1;
	callout_reset_sbt(&sc->tick, left * SBT_1S / sc->clk.rate,
	    20 * SBT_1US, func, sc, 0);
}

static void
aes67_tick(void *arg)
{
	struct aes67_softc *sc = arg;
	struct pcm_channel *intr[AES67_NCHAN];
	int64_t now;
	int dir, i, n;

	mtx_assert(&sc->lock, MA_OWNED);

	if (sc->stopped)
		return;

	now = aes67_clock_frame(&sc->clk, sbinuptime());
	n = 0;
	/* Playback first, so that loopback sees the packets of this tick. */
	for (dir = 0; dir < 2; dir++) {
		for (i = 0; i < sc->nchans; i++) {
			struct aes67_chan *ch = &sc->chans[i];

			if (!ch->run ||
			    ch->dir != (dir == 0 ? PCMDIR_PLAY : PCMDIR_REC))
				continue;
			if (aes67_chan_advance(ch, now))
				intr[n++] = ch->chan;
		}
	}

	if (n > 0) {
		mtx_unlock(&sc->lock);
		for (i = 0; i < n; i++)
			chn_intr(intr[i]);
		mtx_lock(&sc->lock);
	}

	if (!sc->stopped && aes67_active(sc))
		aes67_schedule(sc, aes67_tick);
}

/* Channel interface. */

static void *
aes67_chan_init(kobj_t obj, void *devinfo, struct snd_dbuf *b,
    struct pcm_channel *c, int dir)
{
	struct aes67_softc *sc = devinfo;
	struct aes67_chan *ch;
	size_t size;

	KASSERT(sc->nchans < AES67_NCHAN, ("%s: too many channels", __func__));

	size = (size_t)sc->pkt_bytes * sc->ring_pkts;
	ch = &sc->chans[sc->nchans];
	ch->sc = sc;
	ch->chan = c;
	ch->buf = b;
	ch->dir = dir;
	ch->run = false;
	ch->data = malloc(size, M_AES67, M_WAITOK | M_ZERO);
	if (sndbuf_setup(b, ch->data, size) != 0) {
		free(ch->data, M_AES67);
		ch->data = NULL;
		return (NULL);
	}

	mtx_lock(&sc->lock);
	sc->nchans++;
	mtx_unlock(&sc->lock);

	return (ch);
}

static int
aes67_chan_free(kobj_t obj, void *data)
{
	struct aes67_chan *ch = data;

	free(ch->data, M_AES67);
	ch->data = NULL;
	return (0);
}

static int
aes67_chan_setformat(kobj_t obj, void *data, uint32_t format)
{
	struct aes67_chan *ch = data;

	return (format == ch->sc->fmts[0] ? 0 : EINVAL);
}

static uint32_t
aes67_chan_setspeed(kobj_t obj, void *data, uint32_t speed)
{
	struct aes67_chan *ch = data;

	/* The media clock dictates the rate. */
	return (ch->sc->clk.rate);
}

static int
aes67_chan_setfragments(kobj_t obj, void *data, uint32_t blksz,
    uint32_t blkcnt)
{
	struct aes67_chan *ch = data;
	struct aes67_softc *sc = ch->sc;
	u_int pkts;

	/* Blocks are whole packets, and at least two blocks have to fit. */
	pkts = howmany(blksz, sc->pkt_bytes);
	pkts = MIN(MAX(pkts, 1), sc->ring_pkts / 2);
	blkcnt = MIN(MAX(blkcnt, 2), sc->ring_pkts / pkts);

	return (sndbuf_resize(ch->buf, blkcnt, pkts * sc->pkt_bytes));
}

static uint32_t
aes67_chan_setblocksize(kobj_t obj, void *data, uint32_t blksz)
{
	struct aes67_chan *ch = data;

	aes67_chan_setfragments(obj, data, blksz, ch->sc->ring_pkts);
	return (ch->buf->blksz);
}

static int
aes67_chan_trigger(kobj_t obj, void *data, int go)
{
	struct aes67_chan *ch = data;
	struct aes67_softc *sc = ch->sc;
	int64_t now;

	if (!PCMTRIG_COMMON(go))
		return (0);

	mtx_lock(&sc->lock);
	if (sc->stopped) {
		mtx_unlock(&sc->lock);
		return (0);
	}
	switch (go) {
	case PCMTRIG_START:
		/* All channels share one packet grid in media time. */
		now = aes67_clock_frame(&sc->clk, sbinuptime());
		ch->start = roundup(now, (int64_t)sc->ptime);
		ch->done = 0;
		ch->run = true;
		aes67_schedule(sc, aes67_tick);
		break;
	case PCMTRIG_STOP:
	case PCMTRIG_ABORT:
		ch->run = false;
		if (!aes67_active(sc))
			callout_stop(&sc->tick);
		break;
	}
	mtx_unlock(&sc->lock);

	return (0);
}

static uint32_t
aes67_chan_getptr(kobj_t obj, void *data)
{
	struct aes67_chan *ch = data;
	struct aes67_softc *sc = ch->sc;
	uint32_t ptr;

	/* Only report data that has really been processed. */
	mtx_lock(&sc->lock);
	ptr = ch->run ?
	    (ch->done % (ch->buf->bufsize / sc->frame_bytes)) *
	    sc->frame_bytes : 0;
	mtx_unlock(&sc->lock);

	return (ptr);
}

static struct pcmchan_caps *
aes67_chan_getcaps(kobj_t obj, void *data)
{
	struct aes67_chan *ch = data;

	return (&ch->sc->caps);
}

static kobj_method_t aes67_chan_methods[] = {
	KOBJMETHOD(channel_init,		aes67_chan_init),
	KOBJMETHOD(channel_free,		aes67_chan_free),
	KOBJMETHOD(channel_setformat,		aes67_chan_setformat),
	KOBJMETHOD(channel_setspeed,		aes67_chan_setspeed),
	KOBJMETHOD(channel_setblocksize,	aes67_chan_setblocksize),
	KOBJMETHOD(channel_setfragments,	aes67_chan_setfragments),
	KOBJMETHOD(channel_trigger,		aes67_chan_trigger),
	KOBJMETHOD(channel_getptr,		aes67_chan_getptr),
	KOBJMETHOD(channel_getcaps,		aes67_chan_getcaps),
	KOBJMETHOD_END
};
CHANNEL_DECLARE(aes67_chan);

/* Mixer without any controls: there is no volume that could alter data. */

static int
aes67_mixer_init(struct snd_mixer *m)
{

	mix_setdevs(m, 0);
	mix_setrecdevs(m, 0);
	return (0);
}

static int
aes67_mixer_set(struct snd_mixer *m, unsigned dev, unsigned left,
    unsigned right)
{

	return (0);
}

static uint32_t
aes67_mixer_setrecsrc(struct snd_mixer *m, uint32_t src)
{

	return (0);
}

static kobj_method_t aes67_mixer_methods[] = {
	KOBJMETHOD(mixer_init,		aes67_mixer_init),
	KOBJMETHOD(mixer_set,		aes67_mixer_set),
	KOBJMETHOD(mixer_setrecsrc,	aes67_mixer_setrecsrc),
	KOBJMETHOD_END
};
MIXER_DECLARE(aes67_mixer);

/* The pcm child. */

static int
aes67_pcm_probe(device_t dev)
{

	device_set_desc(dev, "AES67 virtual device (experimental)");
	return (BUS_PROBE_SPECIFIC);
}

static int
aes67_pcm_attach(device_t dev)
{
	struct aes67_softc *sc = device_get_softc(device_get_parent(dev));
	char status[SND_STATUSLEN];

	/* The child may be detached and attached again on its own. */
	sc->stopped = false;
	sc->nchans = 0;

	pcm_setflags(dev, pcm_getflags(dev) | SD_F_MPSAFE | SD_F_BITPERFECT);
	pcm_init(dev, sc);
	if (mixer_init(dev, &aes67_mixer_class, sc) != 0)
		device_printf(dev, "cannot initialize mixer\n");
	pcm_addchan(dev, PCMDIR_PLAY, &aes67_chan_class, sc);
	pcm_addchan(dev, PCMDIR_REC, &aes67_chan_class, sc);

	snprintf(status, sizeof(status), "on %s",
	    device_get_nameunit(device_get_parent(dev)));
	if (pcm_register(dev, status) != 0)
		return (ENXIO);
	return (0);
}

static int
aes67_pcm_detach(device_t dev)
{
	struct aes67_softc *sc = device_get_softc(device_get_parent(dev));

	mtx_lock(&sc->lock);
	sc->stopped = true;
	mtx_unlock(&sc->lock);
	callout_drain(&sc->tick);

	return (pcm_unregister(dev));
}

static device_method_t aes67_pcm_methods[] = {
	DEVMETHOD(device_probe,		aes67_pcm_probe),
	DEVMETHOD(device_attach,	aes67_pcm_attach),
	DEVMETHOD(device_detach,	aes67_pcm_detach),
	DEVMETHOD_END
};

static driver_t aes67_pcm_driver = {
	"pcm",
	aes67_pcm_methods,
	PCM_SOFTC_SIZE,
};

/* The parent device, owns the media clock. */

static int
aes67_sysctl_ppb(SYSCTL_HANDLER_ARGS)
{
	struct aes67_softc *sc = arg1;
	int error, ppb;

	mtx_lock(&sc->lock);
	ppb = sc->clk.ppb;
	mtx_unlock(&sc->lock);

	error = sysctl_handle_int(oidp, &ppb, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (ppb < -AES67_PPB_MAX || ppb > AES67_PPB_MAX)
		return (EINVAL);

	mtx_lock(&sc->lock);
	aes67_clock_set_ppb(&sc->clk, sbinuptime(), ppb);
	mtx_unlock(&sc->lock);
	return (0);
}

static int
aes67_sysctl_frame(SYSCTL_HANDLER_ARGS)
{
	struct aes67_softc *sc = arg1;
	int64_t frame;

	mtx_lock(&sc->lock);
	frame = aes67_clock_frame(&sc->clk, sbinuptime());
	mtx_unlock(&sc->lock);
	return (sysctl_handle_64(oidp, &frame, 0, req));
}

static void
aes67_sysctl_attach(struct aes67_softc *sc)
{
	struct sysctl_oid_list *kids;
	struct sysctl_ctx_list *ctx = &sc->sysctl_ctx;

	kids = SYSCTL_CHILDREN(device_get_sysctl_tree(sc->dev));

	SYSCTL_ADD_PROC(ctx, kids, OID_AUTO, "ppb",
	    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, sc, 0,
	    aes67_sysctl_ppb, "I", "Media clock frequency correction");
	SYSCTL_ADD_PROC(ctx, kids, OID_AUTO, "media_frame",
	    CTLTYPE_S64 | CTLFLAG_RD | CTLFLAG_MPSAFE, sc, 0,
	    aes67_sysctl_frame, "Q", "Current media clock frame");
	SYSCTL_ADD_INT(ctx, kids, OID_AUTO, "loopback", CTLFLAG_RW,
	    &sc->loopback, 0, "Feed playback packets to recording");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "packets", CTLFLAG_RD,
	    &sc->stat_packets, 0, "Packets processed");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "missing", CTLFLAG_RD,
	    &sc->stat_missing, 0, "Recorded packets replaced by silence");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "stalls", CTLFLAG_RD,
	    &sc->stat_stalls, 0, "Times a whole pcm buffer was missed");
	SYSCTL_ADD_UINT(ctx, kids, OID_AUTO, "max_batch", CTLFLAG_RW,
	    &sc->stat_max_batch, 0, "Most packets handled by one tick");
}

static bool
aes67_params_valid(device_t dev)
{

	switch (aes67_rate) {
	case 44100:
	case 48000:
	case 88200:
	case 96000:
	case 176400:
	case 192000:
		break;
	default:
		device_printf(dev, "unsupported rate %u\n", aes67_rate);
		return (false);
	}
	if (aes67_channels < 1 || aes67_channels > AES67_CHANNELS_MAX) {
		device_printf(dev, "channels must be 1 to %d\n",
		    AES67_CHANNELS_MAX);
		return (false);
	}
	if (aes67_ptime < AES67_PTIME_MIN || aes67_ptime > AES67_PTIME_MAX) {
		device_printf(dev, "ptime must be %d to %d frames\n",
		    AES67_PTIME_MIN, AES67_PTIME_MAX);
		return (false);
	}
	return (true);
}

static void
aes67_identify(driver_t *driver, device_t parent)
{

	if (device_find_child(parent, driver->name, DEVICE_UNIT_ANY) != NULL)
		return;
	if (BUS_ADD_CHILD(parent, 0, driver->name, DEVICE_UNIT_ANY) == NULL)
		device_printf(parent, "cannot add %s\n", driver->name);
}

static int
aes67_probe(device_t dev)
{

	device_set_desc(dev, "AES67 media clock (experimental)");
	return (BUS_PROBE_NOWILDCARD);
}

static int
aes67_detach(device_t dev)
{
	struct aes67_softc *sc = device_get_softc(dev);
	int error;

	/* Detaches the pcm child, which also drains the callout. */
	error = device_delete_children(dev);
	if (error != 0)
		return (error);

	/* Handlers use the lock, so they go away first. */
	sysctl_ctx_free(&sc->sysctl_ctx);
	free(sc->ring_tag, M_AES67);
	free(sc->ring, M_AES67);
	mtx_destroy(&sc->lock);
	return (0);
}

static int
aes67_attach(device_t dev)
{
	struct aes67_softc *sc = device_get_softc(dev);
	struct pcmchan_matrix *m;
	device_t child;
	u_int i;

	if (!aes67_params_valid(dev))
		return (EINVAL);

	sc->dev = dev;
	sc->channels = aes67_channels;
	sc->ptime = aes67_ptime;
	sc->frame_bytes = sc->channels * 4;
	sc->pkt_bytes = sc->ptime * sc->frame_bytes;
	sc->payload_bytes = sc->ptime * sc->channels * 3;
	sc->ring_pkts = MAX(AES67_RING_PKTS_MIN,
	    howmany(aes67_rate / AES67_RING_HZ, sc->ptime));
	/* Up to 8 channels sound(4) insists on a known channel matrix. */
	m = feeder_matrix_default_channel_map(sc->channels);
	sc->fmts[0] = SND_FORMAT(AFMT_S32_LE, sc->channels,
	    m != NULL ? m->ext : 0);
	sc->fmts[1] = 0;
	sc->caps = (struct pcmchan_caps){ aes67_rate, aes67_rate, sc->fmts, 0 };

	mtx_init(&sc->lock, device_get_nameunit(dev), "aes67 softc", MTX_DEF);
	callout_init_mtx(&sc->tick, &sc->lock, 0);
	sysctl_ctx_init(&sc->sysctl_ctx);
	sc->ring = malloc((size_t)sc->payload_bytes * sc->ring_pkts, M_AES67,
	    M_WAITOK | M_ZERO);
	sc->ring_tag = malloc(sc->ring_pkts * sizeof(*sc->ring_tag), M_AES67,
	    M_WAITOK);
	for (i = 0; i < sc->ring_pkts; i++)
		sc->ring_tag[i] = -1;

	/* XXX-PTP: starts at zero now, later at PTP time times rate. */
	aes67_clock_init(&sc->clk, sbinuptime(), aes67_rate);
	aes67_sysctl_attach(sc);

	child = device_add_child(dev, "pcm", DEVICE_UNIT_ANY);
	if (child == NULL) {
		aes67_detach(dev);
		return (ENXIO);
	}
	bus_attach_children(dev);

	return (0);
}

static device_method_t aes67_methods[] = {
	DEVMETHOD(device_identify,	aes67_identify),
	DEVMETHOD(device_probe,		aes67_probe),
	DEVMETHOD(device_attach,	aes67_attach),
	DEVMETHOD(device_detach,	aes67_detach),
	DEVMETHOD_END
};

static driver_t aes67_driver = {
	"aes67",
	aes67_methods,
	sizeof(struct aes67_softc),
};

DRIVER_MODULE(snd_aes67, nexus, aes67_driver, NULL, NULL);
DRIVER_MODULE(snd_aes67_pcm, aes67, aes67_pcm_driver, NULL, NULL);
MODULE_DEPEND(snd_aes67, sound, 1, 1, 1);
MODULE_VERSION(snd_aes67, 1);
