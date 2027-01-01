/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * snd_aes67 - EXPERIMENTAL AES67 virtual sound device.
 *
 * A pcm(4) device whose position is derived from a media clock.  Playback is
 * sent as RTP (L24 or L16), received RTP is recorded.  Sockets, clock servo and
 * session announcements are the business of the daemon behind
 * /dev/aes67ctlN, see aes67_io.h.
 *
 * All packets lie on one grid: packet boundaries are multiples of ptime in
 * media time.  aes67_tick() processes whatever part of the grid has passed.
 *
 * Lock order: pcm channel lock, then sc->lock.  chn_intr() takes the channel
 * lock, so it must never be called with sc->lock held.  sc->ctl_sx serializes
 * stream setup and comes before both.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/capsicum.h>
#include <sys/conf.h>
#include <sys/domain.h>
#include <sys/endian.h>
#include <sys/epoch.h>
#include <sys/file.h>
#include <sys/kernel.h>
#include <sys/kthread.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/mbuf.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/priority.h>
#include <sys/proc.h>
#include <sys/protosw.h>
#include <sys/sched.h>
#include <sys/socket.h>
#include <sys/socketvar.h>
#include <sys/sx.h>
#include <sys/sysctl.h>
#include <sys/time.h>

#include <net/if.h>
#include <net/vnet.h>
#include <netinet/in.h>
#include <netinet/in_pcb.h>
#include <netinet/ip.h>
#include <netinet/udp.h>
#include <netinet/udp_var.h>

#ifdef HAVE_KERNEL_OPTION_HEADERS
#include "opt_snd.h"
#endif

#include <dev/sound/pcm/sound.h>

#include "mixer_if.h"

#include "aes67_io.h"

#define	AES67_CHANNELS_MAX	64
#define	AES67_PTIME_MIN		6	/* 125 us at 48 kHz */
#define	AES67_PTIME_MAX		192	/* 4 ms at 48 kHz */
#define	AES67_RING_PKTS_MIN	64
#define	AES67_RING_HZ		10	/* buffers hold at least 1/10 s */
#define	AES67_NCHAN		2	/* one playback, one recording */
#define	AES67_RTP_HDR		12
#define	AES67_TX_QLEN		256	/* packets per stream */
#define	AES67_LATE_RELATCH	16	/* late packets in a row */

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

struct aes67_tx {
	bool			active;
	bool			busy;		/* the thread is sending */
	struct file		*fp;
	struct socket		*so;
	struct aes67_io_stream	conf;
	uint16_t		seq;
	struct mbufq		q;
};

struct aes67_rx {
	struct aes67_softc	*sc;
	bool			active;
	struct file		*fp;
	struct socket		*so;
	struct aes67_io_stream	conf;
	struct aes67_io_rxstat	stat;

	/* One slot per frame, valid only for the media frame in its tag. */
	uint8_t			*data;		/* S32_LE */
	int64_t			*tag;
	uint8_t			pkt[AES67_PAYLOAD_MAX];

	bool			latched;
	bool			seen;
	uint32_t		map;		/* media frame minus timestamp */
	uint32_t		ssrc;
	uint16_t		next_seq;
	u_int			late_run;
};

struct aes67_softc {
	device_t		dev;
	struct mtx		lock;
	struct callout		tick;
	bool			pcm_gone;
	int64_t			next;		/* next packet on the grid */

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

	struct sx		ctl_sx;
	struct cdev		*ctl;
	bool			ctl_open;
	struct aes67_tx		tx[AES67_STREAMS];
	struct aes67_rx		rx[AES67_STREAMS];
	int			ntx;
	struct thread		*tx_td;
	bool			tx_run;

	struct sysctl_ctx_list	sysctl_ctx;
	uint64_t		stat_packets;
	uint64_t		stat_missing;
	uint64_t		stat_stalls;
	u_int			stat_max_batch;
	uint64_t		stat_tx_packets;
	uint64_t		stat_tx_errors;
	uint64_t		stat_rx_packets;
	uint64_t		stat_rx_lost;
	uint64_t		stat_rx_late;
	uint64_t		stat_rx_missing;
};

/* Packet ring. */

static bool aes67_active(struct aes67_softc *);

static uint8_t *
aes67_ring_slot(struct aes67_softc *sc, int64_t frame, int64_t **tag)
{
	u_int slot;

	slot = (frame / sc->ptime) % sc->ring_pkts;
	*tag = &sc->ring_tag[slot];
	return (sc->ring + (size_t)slot * sc->payload_bytes);
}

static void
aes67_encode(uint8_t *dst, const uint8_t *src, u_int samples, u_int width)
{

	if (width == 2)
		aes67_s32le_to_l16(dst, src, samples);
	else
		aes67_s32le_to_l24(dst, src, samples);
}

static void
aes67_decode(uint8_t *dst, const uint8_t *src, u_int samples, u_int width)
{

	if (width == 2)
		aes67_l16_to_s32le(dst, src, samples);
	else
		aes67_l24_to_s32le(dst, src, samples);
}

/* RTP transmit. */

/*
 * Queue one packet for every stream.  src is NULL if nothing is playing:
 * an AES67 sender keeps sending so that receivers stay locked.
 */
static void
aes67_tx_packet(struct aes67_softc *sc, const uint8_t *src, int64_t frame)
{
	struct aes67_tx *tx;
	struct mbuf *m;
	uint8_t *p;
	u_int f, i, len, space;

	mtx_assert(&sc->lock, MA_OWNED);

	/* Room for the headers, so that the stack need not add an mbuf. */
	space = roundup2(max_linkhdr + sizeof(struct udpiphdr), 8);
	for (i = 0; i < AES67_STREAMS; i++) {
		tx = &sc->tx[i];
		if (!tx->active)
			continue;
		len = AES67_RTP_HDR +
		    sc->ptime * tx->conf.channels * tx->conf.width;
		tx->seq++;	/* a local drop is a loss, too */
		if (mbufq_full(&tx->q) || (m = m_get2(space + len, M_NOWAIT,
		    MT_DATA, M_PKTHDR)) == NULL) {
			sc->stat_tx_errors++;
			continue;
		}
		m->m_data += space;
		m->m_len = m->m_pkthdr.len = len;
		p = mtod(m, uint8_t *);
		p[0] = 0x80;
		p[1] = tx->conf.pt;
		be16enc(p + 2, tx->seq);
		be32enc(p + 4, (uint32_t)frame + tx->conf.ts_offset);
		be32enc(p + 8, tx->conf.ssrc);
		p += AES67_RTP_HDR;
		if (src == NULL)
			memset(p, 0, len - AES67_RTP_HDR);
		else
			for (f = 0; f < sc->ptime; f++) {
				aes67_encode(p, src + f * sc->frame_bytes +
				    tx->conf.first * 4, tx->conf.channels,
				    tx->conf.width);
				p += tx->conf.channels * tx->conf.width;
			}
		(void)mbufq_enqueue(&tx->q, m);
	}
}

/* Sending may sleep, so it has its own thread. */
static void
aes67_tx_thread(void *arg)
{
	struct aes67_softc *sc = arg;
	struct aes67_tx *tx;
	struct mbuf *m;
	bool idle;
	int error, i;

	thread_lock(curthread);
	sched_class(curthread, PRI_ITHD);
	sched_prio(curthread, PI_SOFT);
	thread_unlock(curthread);

	mtx_lock(&sc->lock);
	while (sc->tx_run) {
		idle = true;
		/* One packet per stream and round keeps the streams even. */
		for (i = 0; i < AES67_STREAMS; i++) {
			tx = &sc->tx[i];
			if (!tx->active || (m = mbufq_dequeue(&tx->q)) == NULL)
				continue;
			idle = false;
			tx->busy = true;
			mtx_unlock(&sc->lock);
			CURVNET_SET(tx->so->so_vnet);
			error = sosend(tx->so, NULL, m, NULL, MSG_DONTWAIT,
			    curthread);
			CURVNET_RESTORE();
			mtx_lock(&sc->lock);
			tx->busy = false;
			if (!tx->active)
				wakeup(tx);
			if (error != 0)
				sc->stat_tx_errors++;
			else
				sc->stat_tx_packets++;
		}
		if (idle)
			mtx_sleep(&sc->tx_run, &sc->lock, 0, "aes67tx", 0);
	}
	mtx_unlock(&sc->lock);
	/* Wakes up aes67_detach(), which sleeps on the thread. */
	kthread_exit();
}

/* RTP receive. */

static void
aes67_rx_reset(struct aes67_rx *rx)
{
	int i;

	rx->latched = false;
	rx->seen = false;
	rx->late_run = 0;
	rx->stat.samples = 0;
	for (i = 0; i < AES67_RX_FRAMES; i++)
		rx->tag[i] = -1;
}

/* Length of the RTP header including CSRC list and extension, or 0. */
static u_int
aes67_rtp_header(struct mbuf *m, u_int off, u_int *lenp, const uint8_t *h)
{
	uint8_t ext[4], padding;
	u_int hlen, len = *lenp;

	if ((h[0] & 0xc0) != 0x80)
		return (0);
	hlen = AES67_RTP_HDR + (h[0] & 0x0f) * 4;
	if ((h[0] & 0x10) != 0) {
		if (len < hlen + sizeof(ext))
			return (0);
		m_copydata(m, off + hlen, sizeof(ext), ext);
		hlen += sizeof(ext) + be16dec(ext + 2) * 4;
	}
	if (len <= hlen)
		return (0);
	if ((h[0] & 0x20) != 0) {
		m_copydata(m, off + len - 1, 1, &padding);
		if (padding == 0 || padding >= len - hlen)
			return (0);
		*lenp = len - padding;
	}
	return (hlen);
}

static void
aes67_rx_packet(struct aes67_rx *rx, struct mbuf *m, u_int off, u_int len,
    sbintime_t when)
{
	struct aes67_softc *sc = rx->sc;
	uint8_t h[AES67_RTP_HDR];
	uint64_t fp;
	int64_t delay, frame, now;
	uint32_t ssrc, ts;
	int32_t diff;
	int16_t gap;
	u_int bytes, ch, hlen, i, n, pos, width;
	bool far, latch;

	mtx_assert(&sc->lock, MA_OWNED);

	ch = rx->conf.channels;
	width = rx->conf.width;
	if (len < sizeof(h))
		goto drop;
	m_copydata(m, off, sizeof(h), h);
	hlen = aes67_rtp_header(m, off, &len, h);
	if (hlen == 0 || (rx->conf.pt != 0 && (h[1] & 0x7f) != rx->conf.pt))
		goto drop;
	bytes = len - hlen;
	if (bytes > sizeof(rx->pkt) || bytes % (ch * width) != 0)
		goto drop;
	n = bytes / (ch * width);
	ts = be32dec(h + 4);
	ssrc = be32dec(h + 8);

	/* A new SSRC is a new sender, nothing known about the old one holds. */
	if (rx->seen && ssrc != rx->ssrc)
		aes67_rx_reset(rx);
	if (rx->seen) {
		gap = be16dec(h + 2) - rx->next_seq;
		if (gap > 0) {
			rx->stat.lost += gap;
			sc->stat_rx_lost += gap;
		} else if (gap < 0 && rx->stat.lost > 0) {
			/* Reordered, it was counted as lost before. */
			rx->stat.lost--;
			sc->stat_rx_lost--;
		}
		if (gap >= 0)
			rx->next_seq += gap + 1;
	} else
		rx->next_seq = be16dec(h + 2) + 1;
	rx->seen = true;
	rx->ssrc = ssrc;
	rx->stat.packets++;
	sc->stat_rx_packets++;

	/* Media time of arrival, and the packet's own media time. */
	now = aes67_clock_frame_fp(&sc->clk, when, &fp);
	latch = (rx->conf.flags & AES67_RX_LATCH) != 0;
	if (!latch)
		rx->map = -rx->conf.ts_offset;
	diff = (int32_t)(ts + rx->map - (uint32_t)now);
	far = diff > AES67_RX_FRAMES / 4 || diff < -AES67_RX_FRAMES / 4;
	if (far && !latch)
		goto drop;
	if (latch && (far || !rx->latched)) {
		/* This packet is played delay frames after its arrival. */
		rx->map = (uint32_t)now - ts;
		rx->latched = false;
		rx->late_run = 0;
		rx->stat.samples = 0;
		diff = 0;
	}
	if (!rx->latched) {
		rx->latched = true;
		rx->stat.latches++;
	}
	frame = now + diff;
	if (frame < 0)
		goto drop;

	delay = (int64_t)fp - ((int64_t)diff << 32);
	if (rx->stat.samples == 0 || delay < rx->stat.min_delay)
		rx->stat.min_delay = delay;
	rx->stat.samples++;

	if (frame + n + rx->conf.delay <= sc->next && aes67_active(sc)) {
		rx->stat.late++;
		sc->stat_rx_late++;
		if (++rx->late_run >= AES67_LATE_RELATCH &&
		    (rx->conf.flags & AES67_RX_LATCH) != 0)
			rx->latched = false;
		return;
	}
	rx->late_run = 0;

	m_copydata(m, off + hlen, bytes, rx->pkt);
	for (i = 0; i < n; i++) {
		pos = (frame + i) & (AES67_RX_FRAMES - 1);
		aes67_decode(rx->data + (size_t)pos * ch * 4,
		    rx->pkt + i * ch * width, ch, width);
		rx->tag[pos] = frame + i;
	}
	return;
drop:
	rx->stat.dropped++;
}

/* Runs in the network epoch without the inpcb lock. */
static bool
aes67_rx_input(struct mbuf *m, int off, struct inpcb *inp,
    const struct sockaddr *sa, void *arg)
{
	struct aes67_rx *rx = arg;
	sbintime_t when;

	/* rcv_tstmp is uptime in ns, the same base as sbinuptime(). */
	when = (m->m_flags & M_TSTMP) != 0 ?
	    nstosbt(m->m_pkthdr.rcv_tstmp) : sbinuptime();
	off += sizeof(struct udphdr);

	mtx_lock(&rx->sc->lock);
	if (rx->active)
		aes67_rx_packet(rx, m, off, m->m_pkthdr.len - off, when);
	mtx_unlock(&rx->sc->lock);
	m_freem(m);
	return (true);
}

/* One packet of the grid: recording side. */
static void
aes67_rec_packet(struct aes67_softc *sc, uint8_t *dst, int64_t frame)
{
	struct aes67_rx *rx;
	uint8_t *payload;
	int64_t *tag, want;
	u_int f, i, pos;

	if (sc->loopback != 0) {
		payload = aes67_ring_slot(sc, frame, &tag);
		if (*tag == frame) {
			aes67_l24_to_s32le(dst, payload,
			    sc->ptime * sc->channels);
			return;
		}
		sc->stat_missing++;
	}
	/* Silence unless there is data, never stale audio. */
	memset(dst, 0, sc->pkt_bytes);
	if (sc->loopback != 0)
		return;
	for (i = 0; i < AES67_STREAMS; i++) {
		rx = &sc->rx[i];
		if (!rx->active || !rx->latched)
			continue;
		for (f = 0; f < sc->ptime; f++) {
			want = frame + f - rx->conf.delay;
			pos = want & (AES67_RX_FRAMES - 1);
			if (want < 0 || rx->tag[pos] != want) {
				rx->stat.missing++;
				sc->stat_rx_missing++;
				continue;
			}
			memcpy(dst + f * sc->frame_bytes + rx->conf.first * 4,
			    rx->data + (size_t)pos * rx->conf.channels * 4,
			    rx->conf.channels * 4);
		}
	}
}

/* One packet of the grid: playback side. */
static void
aes67_play_packet(struct aes67_softc *sc, const uint8_t *src, int64_t frame)
{
	uint8_t *payload;
	int64_t *tag;

	aes67_tx_packet(sc, src, frame);
	if (sc->loopback == 0 || src == NULL)
		return;
	payload = aes67_ring_slot(sc, frame, &tag);
	aes67_s32le_to_l24(payload, src, sc->ptime * sc->channels);
	*tag = frame;
}

/* Media time. */

static bool
aes67_active(struct aes67_softc *sc)
{
	int i;

	mtx_assert(&sc->lock, MA_OWNED);

	if (sc->ntx > 0)
		return (true);
	for (i = 0; !sc->pcm_gone && i < sc->nchans; i++)
		if (sc->chans[i].run)
			return (true);
	return (false);
}

static u_int
aes67_chan_size(struct aes67_chan *ch)
{

	return (ch->buf->bufsize / ch->sc->frame_bytes);
}

static uint8_t *
aes67_chan_ptr(struct aes67_chan *ch)
{

	return (ch->data +
	    (size_t)(ch->done % aes67_chan_size(ch)) * ch->sc->frame_bytes);
}

/*
 * More than the whole pcm buffer went by.  sound(4) tracks the position
 * modulo the buffer size and can not see that, so report less than one turn
 * and move the start of the stream instead: data is lost, but what follows
 * stays in order.
 */
static void
aes67_chan_stall(struct aes67_chan *ch, int64_t end)
{
	struct aes67_softc *sc = ch->sc;
	u_int left;

	sc->stat_stalls++;
	left = ch->buf->bufsize - ch->buf->blksz;
	for (; left > 0; left -= sc->pkt_bytes) {
		memset(aes67_chan_ptr(ch), 0, sc->pkt_bytes);
		ch->done += sc->ptime;
	}
	ch->start = end - ch->done;
}

/*
 * Process every packet that is complete at media time now.  The amount of
 * work comes from the clock, not from the number of ticks, so a late callout
 * delays processing but never makes the stream drift.
 *
 * Fills intr with the channels that finished at least one pcm block.
 */
static int
aes67_process(struct aes67_softc *sc, int64_t now, struct pcm_channel **intr)
{
	struct aes67_chan *ch;
	int64_t end, first[AES67_NCHAN], frame, pkts;
	uint8_t *p, *src;
	int i, n, nchans;

	mtx_assert(&sc->lock, MA_OWNED);

	end = now - now % sc->ptime;
	if (end <= sc->next)
		return (0);
	pkts = (end - sc->next) / sc->ptime;
	if (pkts > sc->stat_max_batch)
		sc->stat_max_batch = pkts;

	nchans = sc->pcm_gone ? 0 : sc->nchans;
	for (i = 0; i < nchans; i++) {
		ch = &sc->chans[i];
		first[i] = ch->done;
		if (ch->run && end - (ch->start + ch->done) >=
		    aes67_chan_size(ch))
			aes67_chan_stall(ch, end);
	}
	/* Do not flood the network with audio nobody can use any more. */
	frame = pkts > sc->ring_pkts ? end : sc->next;

	for (; frame < end; frame += sc->ptime) {
		src = NULL;
		for (i = 0; i < nchans; i++) {
			ch = &sc->chans[i];
			if (ch->run && ch->dir == PCMDIR_PLAY &&
			    ch->start + ch->done == frame)
				src = aes67_chan_ptr(ch);
		}
		/* Playback first, so that loopback sees this packet. */
		aes67_play_packet(sc, src, frame);
		for (i = 0; i < nchans; i++) {
			ch = &sc->chans[i];
			if (!ch->run || ch->start + ch->done != frame)
				continue;
			p = aes67_chan_ptr(ch);
			if (ch->dir == PCMDIR_REC)
				aes67_rec_packet(sc, p, frame);
			else
				/* If refill is late: silence, not old audio. */
				memset(p, 0, sc->pkt_bytes);
			ch->done += sc->ptime;
		}
		sc->stat_packets++;
	}
	sc->next = end;

	for (i = n = 0; i < nchans; i++) {
		ch = &sc->chans[i];
		/* Started in a part of the grid that was skipped above. */
		if (ch->run && ch->start + ch->done < end)
			ch->start = end - ch->done;
	}
	for (i = 0; i < nchans; i++) {
		ch = &sc->chans[i];
		if (ch->run && first[i] * sc->frame_bytes / ch->buf->blksz !=
		    ch->done * sc->frame_bytes / ch->buf->blksz)
			intr[n++] = ch->chan;
	}
	return (n);
}

static void	aes67_tick(void *);

/* Arm the callout just after the next packet boundary. */
static void
aes67_schedule(struct aes67_softc *sc)
{
	int64_t frame;
	u_int left;

	mtx_assert(&sc->lock, MA_OWNED);

	frame = aes67_clock_frame(&sc->clk, sbinuptime());
	/* One frame extra covers the fraction dropped by the clock. */
	left = sc->ptime - frame % sc->ptime + 1;
	callout_reset_sbt(&sc->tick, left * SBT_1S / sc->clk.rate,
	    20 * SBT_1US, aes67_tick, sc, 0);
}

static void
aes67_tick(void *arg)
{
	struct aes67_softc *sc = arg;
	struct pcm_channel *intr[AES67_NCHAN];
	int i, n;

	mtx_assert(&sc->lock, MA_OWNED);

	if (!aes67_active(sc))
		return;
	n = aes67_process(sc, aes67_clock_frame(&sc->clk, sbinuptime()), intr);
	if (sc->ntx > 0)
		wakeup(&sc->tx_run);
	if (n > 0) {
		mtx_unlock(&sc->lock);
		for (i = 0; i < n; i++)
			chn_intr(intr[i]);
		mtx_lock(&sc->lock);
	}
	if (aes67_active(sc))
		aes67_schedule(sc);
}

/* First packet boundary not yet passed.  Starts the grid if it is idle. */
static int64_t
aes67_grid_start(struct aes67_softc *sc)
{
	int64_t start;

	start = roundup(aes67_clock_frame(&sc->clk, sbinuptime()),
	    (int64_t)sc->ptime);
	if (!aes67_active(sc))
		sc->next = start;
	return (start);
}

static void
aes67_step(struct aes67_softc *sc, const struct aes67_io_step *st)
{
	struct aes67_chan *ch;
	u_int i;

	mtx_assert(&sc->lock, MA_OWNED);

	sc->clk.base_sbt = st->sbt;
	sc->clk.base_frame = st->frame;
	sc->clk.base_frac = 0;
	sc->next = roundup(aes67_clock_frame(&sc->clk, sbinuptime()),
	    (int64_t)sc->ptime);
	/* Running pcm streams go on, they just move in media time. */
	for (i = 0; i < sc->nchans; i++) {
		ch = &sc->chans[i];
		if (ch->run)
			ch->start = sc->next - ch->done;
	}
	for (i = 0; i < sc->ring_pkts; i++)
		sc->ring_tag[i] = -1;
	for (i = 0; i < AES67_STREAMS; i++)
		if (sc->rx[i].active)
			aes67_rx_reset(&sc->rx[i]);
	if (aes67_active(sc))
		aes67_schedule(sc);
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

	if (!PCMTRIG_COMMON(go))
		return (0);

	mtx_lock(&sc->lock);
	if (sc->pcm_gone) {
		ch->run = false;
		mtx_unlock(&sc->lock);
		return (0);
	}
	switch (go) {
	case PCMTRIG_START:
		/* All channels share one packet grid in media time. */
		ch->start = aes67_grid_start(sc);
		ch->done = 0;
		ch->run = true;
		aes67_schedule(sc);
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
	sc->nchans = 0;
	sc->pcm_gone = false;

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
	sc->pcm_gone = true;
	mtx_unlock(&sc->lock);
	/* Waits for a tick that is still using the channels. */
	callout_drain(&sc->tick);
	mtx_lock(&sc->lock);
	if (aes67_active(sc))
		aes67_schedule(sc);
	mtx_unlock(&sc->lock);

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
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "tx_packets", CTLFLAG_RD,
	    &sc->stat_tx_packets, 0, "RTP packets sent");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "tx_errors", CTLFLAG_RD,
	    &sc->stat_tx_errors, 0, "RTP packets not sent");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "rx_packets", CTLFLAG_RD,
	    &sc->stat_rx_packets, 0, "RTP packets received");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "rx_lost", CTLFLAG_RD,
	    &sc->stat_rx_lost, 0, "RTP sequence numbers never seen");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "rx_late", CTLFLAG_RD,
	    &sc->stat_rx_late, 0, "RTP packets after their playout time");
	SYSCTL_ADD_U64(ctx, kids, OID_AUTO, "rx_missing", CTLFLAG_RD,
	    &sc->stat_rx_missing, 0, "Frames recorded as silence");
}

/* The control device. */

static int
aes67_stream_socket(struct aes67_softc *sc, struct aes67_io_stream *conf,
    bool tx, struct thread *td, struct file **fpp)
{
	struct file *fp;
	struct socket *so;
	int error;

	if (conf->index >= AES67_STREAMS || conf->pt > 127 ||
	    conf->channels < 1 || conf->channels > AES67_STREAM_CHANNELS ||
	    conf->first >= sc->channels ||
	    conf->channels > sc->channels - conf->first)
		return (EINVAL);
	if (conf->width != 2 && conf->width != 3)
		return (EINVAL);
	if (tx ? sc->ptime * conf->channels * conf->width > AES67_PAYLOAD_MAX :
	    conf->delay < sc->ptime || conf->delay > AES67_RX_DELAY_MAX)
		return (EINVAL);

	error = getsock(td, conf->fd, tx ? &cap_send_rights : &cap_recv_rights,
	    &fp);
	if (error != 0)
		return (error);
	so = fp->f_data;
	if (so->so_type != SOCK_DGRAM ||
	    so->so_proto->pr_protocol != IPPROTO_UDP ||
	    so->so_proto->pr_domain->dom_family != AF_INET)
		error = EPROTOTYPE;
	else if (tx && (so->so_state & SS_ISCONNECTED) == 0)
		error = ENOTCONN;
	if (error != 0) {
		fdrop(fp, td);
		return (error);
	}
	/* The reference keeps the socket alive until the stream stops. */
	*fpp = fp;
	return (0);
}

static int
aes67_tx_start(struct aes67_softc *sc, struct aes67_io_stream *conf,
    struct thread *td)
{
	struct aes67_tx *tx;
	struct file *fp;
	int error;

	sx_assert(&sc->ctl_sx, SA_XLOCKED);

	error = aes67_stream_socket(sc, conf, true, td, &fp);
	if (error != 0)
		return (error);
	tx = &sc->tx[conf->index];
	if (tx->active) {
		fdrop(fp, td);
		return (EBUSY);
	}
	mtx_lock(&sc->lock);
	tx->fp = fp;
	tx->so = fp->f_data;
	tx->conf = *conf;
	tx->seq = arc4random();
	mbufq_init(&tx->q, AES67_TX_QLEN);
	(void)aes67_grid_start(sc);
	tx->active = true;
	sc->ntx++;
	aes67_schedule(sc);
	mtx_unlock(&sc->lock);
	return (0);
}

static void
aes67_tx_stop(struct aes67_softc *sc, struct aes67_tx *tx, struct thread *td)
{

	sx_assert(&sc->ctl_sx, SA_XLOCKED);

	if (!tx->active)
		return;
	mtx_lock(&sc->lock);
	tx->active = false;
	sc->ntx--;
	while (tx->busy)
		mtx_sleep(tx, &sc->lock, 0, "aes67st", 0);
	mbufq_drain(&tx->q);
	mtx_unlock(&sc->lock);
	fdrop(tx->fp, td);
	tx->fp = NULL;
	tx->so = NULL;
}

static int
aes67_rx_start(struct aes67_softc *sc, struct aes67_io_stream *conf,
    struct thread *td)
{
	struct aes67_rx *rx;
	struct file *fp;
	int error;

	sx_assert(&sc->ctl_sx, SA_XLOCKED);

	error = aes67_stream_socket(sc, conf, false, td, &fp);
	if (error != 0)
		return (error);
	rx = &sc->rx[conf->index];
	if (rx->active) {
		fdrop(fp, td);
		return (EBUSY);
	}
	rx->sc = sc;
	rx->fp = fp;
	rx->so = fp->f_data;
	rx->conf = *conf;
	memset(&rx->stat, 0, sizeof(rx->stat));
	rx->stat.index = conf->index;
	rx->data = malloc((size_t)AES67_RX_FRAMES * conf->channels * 4,
	    M_AES67, M_WAITOK | M_ZERO);
	rx->tag = malloc(AES67_RX_FRAMES * sizeof(*rx->tag), M_AES67,
	    M_WAITOK);
	mtx_lock(&sc->lock);
	aes67_rx_reset(rx);
	rx->active = true;
	mtx_unlock(&sc->lock);

	error = udp_set_kernel_tunneling(rx->so, aes67_rx_input, NULL, rx);
	if (error != 0) {
		mtx_lock(&sc->lock);
		rx->active = false;
		mtx_unlock(&sc->lock);
		free(rx->data, M_AES67);
		free(rx->tag, M_AES67);
		fdrop(fp, td);
	}
	return (error);
}

static void
aes67_rx_stop(struct aes67_softc *sc, struct aes67_rx *rx, struct thread *td)
{

	sx_assert(&sc->ctl_sx, SA_XLOCKED);

	if (!rx->active)
		return;
	mtx_lock(&sc->lock);
	rx->active = false;
	mtx_unlock(&sc->lock);
	udp_set_kernel_tunneling(rx->so, NULL, NULL, NULL);
	/* A callback that saw the old pointer may still be running. */
	NET_EPOCH_WAIT();
	free(rx->data, M_AES67);
	free(rx->tag, M_AES67);
	rx->data = NULL;
	rx->tag = NULL;
	fdrop(rx->fp, td);
	rx->fp = NULL;
	rx->so = NULL;
}

static void
aes67_ctl_dtor(void *data)
{
	struct aes67_softc *sc = data;
	int i;

	sx_xlock(&sc->ctl_sx);
	for (i = 0; i < AES67_STREAMS; i++) {
		aes67_tx_stop(sc, &sc->tx[i], curthread);
		aes67_rx_stop(sc, &sc->rx[i], curthread);
	}
	sc->ctl_open = false;
	sx_xunlock(&sc->ctl_sx);
}

static int
aes67_ctl_open(struct cdev *dev, int flags, int fmt, struct thread *td)
{
	struct aes67_softc *sc = dev->si_drv1;
	int error;

	sx_xlock(&sc->ctl_sx);
	if (sc->ctl_open)
		error = EBUSY;
	else if ((error = devfs_set_cdevpriv(sc, aes67_ctl_dtor)) == 0)
		sc->ctl_open = true;
	sx_xunlock(&sc->ctl_sx);
	return (error);
}

static int
aes67_ctl_ioctl(struct cdev *dev, u_long cmd, caddr_t data, int flags,
    struct thread *td)
{
	struct aes67_softc *sc = dev->si_drv1;
	struct aes67_io_info *info;
	struct aes67_io_rxstat *stat;
	struct aes67_io_step *step;
	struct aes67_rx *rx;
	int error = 0, ppb;

	sx_xlock(&sc->ctl_sx);
	switch (cmd) {
	case AES67IOC_INFO:
		info = (struct aes67_io_info *)data;
		memset(info, 0, sizeof(*info));
		info->channels = sc->channels;
		info->rate = sc->clk.rate;
		info->ptime = sc->ptime;
		break;
	case AES67IOC_TX:
		error = aes67_tx_start(sc, (struct aes67_io_stream *)data, td);
		break;
	case AES67IOC_RX:
		error = aes67_rx_start(sc, (struct aes67_io_stream *)data, td);
		break;
	case AES67IOC_GETCLOCK:
		mtx_lock(&sc->lock);
		aes67_clock_rebase(&sc->clk, sbinuptime());
		memcpy(data, &sc->clk, sizeof(sc->clk));
		mtx_unlock(&sc->lock);
		break;
	case AES67IOC_SETPPB:
		ppb = *(int *)data;
		if (ppb < -AES67_PPB_MAX || ppb > AES67_PPB_MAX) {
			error = EINVAL;
			break;
		}
		mtx_lock(&sc->lock);
		aes67_clock_set_ppb(&sc->clk, sbinuptime(), ppb);
		mtx_unlock(&sc->lock);
		break;
	case AES67IOC_STEP:
		step = (struct aes67_io_step *)data;
		/* The reference point has to be recent and not ahead. */
		if (step->frame < 0 || step->frame > INT64_MAX / 2 ||
		    step->sbt > sbinuptime() ||
		    step->sbt < sbinuptime() - 60 * SBT_1S) {
			error = EINVAL;
			break;
		}
		mtx_lock(&sc->lock);
		aes67_step(sc, step);
		mtx_unlock(&sc->lock);
		break;
	case AES67IOC_RXSTAT:
		stat = (struct aes67_io_rxstat *)data;
		if (stat->index >= AES67_STREAMS) {
			error = EINVAL;
			break;
		}
		rx = &sc->rx[stat->index];
		mtx_lock(&sc->lock);
		if (rx->active) {
			*stat = rx->stat;
			rx->stat.samples = 0;
		} else
			error = ENOENT;
		mtx_unlock(&sc->lock);
		break;
	default:
		error = ENOTTY;
		break;
	}
	sx_xunlock(&sc->ctl_sx);
	return (error);
}

static struct cdevsw aes67_cdevsw = {
	.d_version =	D_VERSION,
	.d_open =	aes67_ctl_open,
	.d_ioctl =	aes67_ctl_ioctl,
	.d_name =	"aes67ctl",
};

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

	/* Runs aes67_ctl_dtor() if the device is open, which stops streams. */
	if (sc->ctl != NULL)
		destroy_dev(sc->ctl);
	callout_drain(&sc->tick);
	if (sc->tx_td != NULL) {
		mtx_lock(&sc->lock);
		sc->tx_run = false;
		wakeup(&sc->tx_run);
		mtx_sleep(sc->tx_td, &sc->lock, 0, "aes67ex", 0);
		mtx_unlock(&sc->lock);
	}

	/* Handlers use the lock, so they go away first. */
	sysctl_ctx_free(&sc->sysctl_ctx);
	free(sc->ring_tag, M_AES67);
	free(sc->ring, M_AES67);
	sx_destroy(&sc->ctl_sx);
	mtx_destroy(&sc->lock);
	return (0);
}

static int
aes67_attach(device_t dev)
{
	struct aes67_softc *sc = device_get_softc(dev);
	struct make_dev_args args;
	struct pcmchan_matrix *m;
	device_t child;
	u_int i;
	int error;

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
	sx_init(&sc->ctl_sx, "aes67 control");
	callout_init_mtx(&sc->tick, &sc->lock, 0);
	sc->pcm_gone = true;
	sysctl_ctx_init(&sc->sysctl_ctx);
	sc->ring = malloc((size_t)sc->payload_bytes * sc->ring_pkts, M_AES67,
	    M_WAITOK | M_ZERO);
	sc->ring_tag = malloc(sc->ring_pkts * sizeof(*sc->ring_tag), M_AES67,
	    M_WAITOK);
	for (i = 0; i < sc->ring_pkts; i++)
		sc->ring_tag[i] = -1;

	/* Starts at zero, a PTP daemon steps it to PTP time times rate. */
	aes67_clock_init(&sc->clk, sbinuptime(), aes67_rate);
	aes67_sysctl_attach(sc);

	sc->tx_run = true;
	error = kthread_add(aes67_tx_thread, sc, NULL, &sc->tx_td, 0, 0,
	    "%s tx", device_get_nameunit(dev));
	if (error != 0) {
		sc->tx_td = NULL;
		aes67_detach(dev);
		return (error);
	}
	make_dev_args_init(&args);
	args.mda_devsw = &aes67_cdevsw;
	args.mda_uid = UID_ROOT;
	args.mda_gid = GID_WHEEL;
	args.mda_mode = 0600;
	args.mda_si_drv1 = sc;
	error = make_dev_s(&args, &sc->ctl, "aes67ctl%d",
	    device_get_unit(dev));
	if (error != 0) {
		sc->ctl = NULL;
		aes67_detach(dev);
		return (error);
	}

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
