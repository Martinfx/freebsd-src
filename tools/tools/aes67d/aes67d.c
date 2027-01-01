/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * aes67d - EXPERIMENTAL companion daemon of snd_aes67(4).
 *
 * Creates the RTP sockets and hands them to the driver, steers the media
 * clock, and announces the transmitted streams with SAP.
 *
 * Clock modes:
 *   free    the local oscillator is the clock
 *   stream  follow the sender of the first received stream
 *   ptp     PTPv2 (IEEE 1588-2008) slave, UDP/IPv4 multicast, end to end
 *           delay, software timestamps
 *
 * All PTP times are kept in media time: an error is how far the media clock
 * is ahead of the master, in ns.
 */

#include <sys/types.h>
#include <sys/endian.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <net/if.h>
#include <net/if_dl.h>
#include <netinet/in.h>
#include <netinet/ip.h>
#include <arpa/inet.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "aes67_io.h"

#define	NS		1000000000LL
#define	PTP_EVENT	319
#define	PTP_GENERAL	320
#define	SAP_PORT	9875
#define	DSCP_EF		(46 << 2)	/* clock */
#define	DSCP_AF41	(34 << 2)	/* media */
#define	STEP_NS		1000000		/* step instead of slewing */
#define	NDELAY		16		/* path delay samples kept */

enum mode { MODE_FREE, MODE_STREAM, MODE_PTP };

struct stream {
	struct sockaddr_in	addr;
	bool			tx;
	struct aes67_io_stream	conf;
	char			sdp[1024];
	uint64_t		sdp_id;
};

/* PI controller, input in ns, output in ppb. */
struct servo {
	double	sum;
	int	count;
	int	ppb;
};

struct ptp {
	int		event, general;
	uint8_t		port_id[10];	/* ours */
	bool		have_master;
	uint8_t		master[10];	/* port identity */
	uint8_t		rank[18];	/* data set comparison, see below */
	uint8_t		gm[8];
	int64_t		announce_seen;
	int64_t		announce_timeout;

	uint16_t	sync_seq;	/* waiting for its Follow_Up */
	bool		sync_wait;
	int64_t		sync_rx, sync_corr;

	bool		have_sync;
	int64_t		sync_err;	/* smallest since last update */
	int64_t		last_sync_err;
	bool		last_valid;

	uint16_t	dreq_seq;
	bool		dreq_wait;
	int64_t		dreq_tx;
	int64_t		dreq_next, dreq_interval;
	int64_t		delay[NDELAY];
	int		ndelay;

	bool		locked;
	int		bad;
};

static int		ctl;
static struct aes67_io_info info;
static enum mode	mode = MODE_FREE;
static int		verbose;
static const char	*ifname;
static struct in_addr	ifaddr;
static uint8_t		mac[6];
static int		ttl = 32, mcast_loop, domain, payload_type = 97;
static const char	*session = "FreeBSD AES67";
static struct stream	streams[2 * AES67_STREAMS];
static int		nstreams;
static bool		started;
static struct servo	servo;
static volatile sig_atomic_t quit;

static void
on_signal(int sig __unused)
{

	quit = 1;
}

static void __printflike(1, 2)
logmsg(const char *fmt, ...)
{
	va_list ap;
	char buf[32];
	time_t t = time(NULL);

	strftime(buf, sizeof(buf), "%H:%M:%S", localtime(&t));
	printf("%s ", buf);
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	printf("\n");
	fflush(stdout);
}

static int64_t
uptime_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (ts.tv_sec * NS + ts.tv_nsec);
}

static int64_t
ns_to_sbt(int64_t ns)
{

	return (((ns / NS) << 32) + (((ns % NS) << 32) / NS));
}

/* Media time in ns at the given uptime. */
static int64_t
media_ns(int64_t uptime)
{
	struct aes67_clock c;
	uint64_t frac;
	int64_t behind, frame, sbt;

	if (ioctl(ctl, AES67IOC_GETCLOCK, &c) != 0)
		err(1, "AES67IOC_GETCLOCK");
	/* The reference point is now, but we want a moment shortly before. */
	sbt = ns_to_sbt(uptime);
	behind = 0;
	if (sbt < c.base_sbt) {
		behind = c.base_sbt - sbt;
		behind = (behind >> 32) * NS +
		    ((behind & 0xffffffff) * NS >> 32);
		behind += behind * c.ppb / NS;
		sbt = c.base_sbt;
	}
	frame = aes67_clock_frame_fp(&c, sbt, &frac);
	return (frame / c.rate * NS +
	    (frame % c.rate * NS + (int64_t)(frac * NS >> 32)) / c.rate -
	    behind);
}

static void
set_ppb(int ppb)
{

	if (ioctl(ctl, AES67IOC_SETPPB, &ppb) != 0)
		err(1, "AES67IOC_SETPPB");
}

/* Media time ahead of the reference by err ns: slow down, and vice versa. */
static void
servo_update(struct servo *s, int64_t error)
{
	double kp, ki, out;

	/* Settle quickly, then average out the timestamping noise. */
	if (s->count < 30) {
		kp = 0.5;
		ki = 0.06;
	} else {
		kp = 0.1;
		ki = 0.005;
	}
	s->count++;
	s->sum += ki * error;
	if (s->sum > AES67_PPB_MAX)
		s->sum = AES67_PPB_MAX;
	if (s->sum < -AES67_PPB_MAX)
		s->sum = -AES67_PPB_MAX;
	out = -(kp * error + s->sum);
	if (out > AES67_PPB_MAX)
		out = AES67_PPB_MAX;
	if (out < -AES67_PPB_MAX)
		out = -AES67_PPB_MAX;
	s->ppb = out;
	set_ppb(s->ppb);
}

/* Sockets and streams. */

static bool
is_multicast(struct in_addr a)
{

	return (IN_MULTICAST(ntohl(a.s_addr)));
}

static void
join_group(int fd, struct in_addr group)
{
	struct ip_mreq mreq = { .imr_multiaddr = group,
	    .imr_interface = ifaddr };

	if (setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq,
	    sizeof(mreq)) != 0)
		err(1, "join %s", inet_ntoa(group));
}

static int
udp_socket(struct in_addr local, int port, int tos)
{
	struct sockaddr_in sin = { .sin_len = sizeof(sin),
	    .sin_family = AF_INET, .sin_port = htons(port),
	    .sin_addr = local };
	u_char loop = mcast_loop, hops = ttl;
	int fd, on = 1;

	if ((fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)) < 0)
		err(1, "socket");
	if (setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &on, sizeof(on)) != 0 ||
	    setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos)) != 0 ||
	    setsockopt(fd, IPPROTO_IP, IP_TTL, &ttl, sizeof(ttl)) != 0 ||
	    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &hops,
	    sizeof(hops)) != 0 ||
	    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop,
	    sizeof(loop)) != 0 ||
	    setsockopt(fd, IPPROTO_IP, IP_MULTICAST_IF, &ifaddr,
	    sizeof(ifaddr)) != 0)
		err(1, "setsockopt");
	if (bind(fd, (struct sockaddr *)&sin, sizeof(sin)) != 0)
		err(1, "bind %s:%d", inet_ntoa(local), port);
	return (fd);
}

static void
start_streams(void)
{
	struct stream *s;
	struct in_addr local;
	int fd, i;

	for (i = 0; i < nstreams; i++) {
		s = &streams[i];
		if (s->tx) {
			fd = udp_socket(ifaddr, 0, DSCP_AF41);
			if (connect(fd, (struct sockaddr *)&s->addr,
			    sizeof(s->addr)) != 0)
				err(1, "connect %s",
				    inet_ntoa(s->addr.sin_addr));
		} else {
			/* Binding to the group keeps other groups out. */
			local = is_multicast(s->addr.sin_addr) ?
			    s->addr.sin_addr : ifaddr;
			fd = udp_socket(local, ntohs(s->addr.sin_port),
			    DSCP_AF41);
			if (is_multicast(s->addr.sin_addr))
				join_group(fd, s->addr.sin_addr);
		}
		s->conf.fd = fd;
		if (ioctl(ctl, s->tx ? AES67IOC_TX : AES67IOC_RX,
		    &s->conf) != 0)
			err(1, "cannot start %s stream %s:%d",
			    s->tx ? "TX" : "RX", inet_ntoa(s->addr.sin_addr),
			    ntohs(s->addr.sin_port));
		/* fd stays open, closing it would leave the group. */
		logmsg("%s %s:%d channels %u-%u", s->tx ? "TX" : "RX",
		    inet_ntoa(s->addr.sin_addr), ntohs(s->addr.sin_port),
		    s->conf.first + 1, s->conf.first + s->conf.channels);
	}
	started = true;
}

/* Session description and announcement. */

static void
make_sdp(struct stream *s, const uint8_t *gm)
{
	char addr[INET_ADDRSTRLEN], local[INET_ADDRSTRLEN], ref[64], scope[8];

	inet_ntop(AF_INET, &s->addr.sin_addr, addr, sizeof(addr));
	inet_ntop(AF_INET, &ifaddr, local, sizeof(local));
	scope[0] = '\0';
	if (is_multicast(s->addr.sin_addr))
		snprintf(scope, sizeof(scope), "/%d", ttl);
	if (gm != NULL)
		snprintf(ref, sizeof(ref), "ptp=IEEE1588-2008:%02X-%02X-%02X-"
		    "%02X-%02X-%02X-%02X-%02X:%d", gm[0], gm[1], gm[2], gm[3],
		    gm[4], gm[5], gm[6], gm[7], domain);
	else
		snprintf(ref, sizeof(ref), "localmac=%02X-%02X-%02X-%02X-"
		    "%02X-%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
		    mac[5]);
	if (s->sdp_id == 0)
		s->sdp_id = ((uint64_t)time(NULL) << 8) + s->conf.index;
	snprintf(s->sdp, sizeof(s->sdp),
	    "v=0\r\n"
	    "o=- %ju %ju IN IP4 %s\r\n"
	    "s=%s %u\r\n"
	    "c=IN IP4 %s%s\r\n"
	    "t=0 0\r\n"
	    "m=audio %d RTP/AVP %u\r\n"
	    "a=rtpmap:%u L%u/%u/%u\r\n"
	    "a=ptime:%.6g\r\n"
	    "a=recvonly\r\n"
	    "a=ts-refclk:%s\r\n"
	    "a=mediaclk:direct=%u\r\n",
	    (uintmax_t)s->sdp_id, (uintmax_t)s->sdp_id, local, session,
	    s->conf.index + 1, addr, scope, ntohs(s->addr.sin_port),
	    s->conf.pt, s->conf.pt, s->conf.width * 8, info.rate,
	    s->conf.channels,
	    info.ptime * 1000.0 / info.rate, ref, s->conf.ts_offset);
}

static void
sap_send(int fd, bool delete)
{
	struct sockaddr_in to = { .sin_len = sizeof(to),
	    .sin_family = AF_INET, .sin_port = htons(SAP_PORT) };
	uint8_t pkt[1200];
	size_t len;
	uint16_t hash;
	int i;

	to.sin_addr.s_addr = inet_addr("239.255.255.255");
	for (i = 0; i < nstreams; i++) {
		if (!streams[i].tx)
			continue;
		pkt[0] = delete ? 0x24 : 0x20;
		pkt[1] = 0;
		hash = (streams[i].sdp_id ^ streams[i].sdp_id >> 16) | 1;
		be16enc(pkt + 2, hash);
		memcpy(pkt + 4, &ifaddr, 4);
		len = 8;
		memcpy(pkt + len, "application/sdp", 16);
		len += 16;
		memcpy(pkt + len, streams[i].sdp, strlen(streams[i].sdp));
		len += strlen(streams[i].sdp);
		if (sendto(fd, pkt, len, 0, (struct sockaddr *)&to,
		    sizeof(to)) < 0)
			warn("SAP");
	}
}

/* PTP slave. */

static int64_t
ptp_time(const uint8_t *p)
{

	return ((((int64_t)be16dec(p) << 32) | be32dec(p + 2)) * NS +
	    be32dec(p + 6));
}

static void
ptp_reset_filter(struct ptp *p)
{

	p->have_sync = p->last_valid = p->sync_wait = p->dreq_wait = false;
	p->ndelay = 0;
	p->bad = 0;
}

static void
ptp_open(struct ptp *p)
{
	struct in_addr group, any = { .s_addr = INADDR_ANY };
	int on = 1, clk = SO_TS_MONOTONIC;

	memset(p, 0, sizeof(*p));
	group.s_addr = inet_addr("224.0.1.129");
	p->event = udp_socket(any, PTP_EVENT, DSCP_EF);
	p->general = udp_socket(any, PTP_GENERAL, DSCP_EF);
	join_group(p->event, group);
	join_group(p->general, group);
	if (setsockopt(p->event, SOL_SOCKET, SO_TIMESTAMP, &on,
	    sizeof(on)) != 0 || setsockopt(p->event, SOL_SOCKET, SO_TS_CLOCK,
	    &clk, sizeof(clk)) != 0)
		err(1, "SO_TIMESTAMP");
	/* EUI-64 from the MAC address, then port number 1. */
	memcpy(p->port_id, mac, 3);
	p->port_id[3] = 0xff;
	p->port_id[4] = 0xfe;
	memcpy(p->port_id + 5, mac + 3, 3);
	be16enc(p->port_id + 8, 1);
	p->dreq_interval = NS;
}

/*
 * Best master: compare priority1, clockQuality, priority2, identity and
 * stepsRemoved in this order, the smaller one wins.
 */
static void
ptp_announce(struct ptp *p, const uint8_t *m, int64_t now)
{
	uint8_t rank[18];
	bool same;

	memset(rank, 0, sizeof(rank));
	memcpy(rank, m + 47, 14);	/* priority1 to grandmasterIdentity */
	memcpy(rank + 14, m + 61, 2);	/* stepsRemoved */

	same = p->have_master && memcmp(p->master, m + 20, 10) == 0;
	if (p->have_master && !same &&
	    memcmp(rank, p->rank, sizeof(rank)) >= 0)
		return;
	memcpy(p->rank, rank, sizeof(rank));
	p->announce_seen = now;
	p->announce_timeout = 3 * (NS << 2);
	if ((int8_t)m[33] >= -4 && (int8_t)m[33] <= 4)
		p->announce_timeout = (int8_t)m[33] >= 0 ?
		    3 * (NS << (int8_t)m[33]) : 3 * NS;
	if (same && memcmp(p->gm, m + 53, 8) == 0)
		return;
	memcpy(p->master, m + 20, 10);
	memcpy(p->gm, m + 53, 8);
	p->have_master = true;
	ptp_reset_filter(p);
	logmsg("PTP master %02x%02x%02x.%02x%02x.%02x%02x%02x priority1 %u "
	    "class %u", p->gm[0], p->gm[1], p->gm[2], p->gm[3], p->gm[4],
	    p->gm[5], p->gm[6], p->gm[7], m[47], m[48]);
}

static void
ptp_sync(struct ptp *p, int64_t rx, int64_t origin)
{
	int64_t e;

	e = media_ns(rx) - origin;
	if (!p->have_sync || e < p->sync_err)
		p->sync_err = e;
	p->have_sync = true;
	p->last_sync_err = e;
	p->last_valid = true;
}

static void
ptp_message(struct ptp *p, const uint8_t *m, ssize_t len, int64_t rx,
    int64_t now)
{
	int64_t corr, d;
	int type;

	if (len < 44 || (m[1] & 0x0f) != 2 || m[4] != domain)
		return;
	type = m[0] & 0x0f;
	if (type == 0xb) {
		if (len >= 64)
			ptp_announce(p, m, now);
		return;
	}
	if (!p->have_master || memcmp(p->master, m + 20, 10) != 0)
		return;
	corr = (int64_t)be64dec(m + 8) / 65536;
	switch (type) {
	case 0x0:	/* Sync */
		if (rx == 0)
			break;
		if ((m[6] & 0x02) == 0) {
			ptp_sync(p, rx, ptp_time(m + 34) + corr);
			break;
		}
		p->sync_seq = be16dec(m + 30);
		p->sync_rx = rx;
		p->sync_corr = corr;
		p->sync_wait = true;
		break;
	case 0x8:	/* Follow_Up */
		if (!p->sync_wait || be16dec(m + 30) != p->sync_seq)
			break;
		p->sync_wait = false;
		ptp_sync(p, p->sync_rx, ptp_time(m + 34) + p->sync_corr + corr);
		break;
	case 0x9:	/* Delay_Resp */
		if (len < 54 || !p->dreq_wait || !p->last_valid ||
		    be16dec(m + 30) != p->dreq_seq ||
		    memcmp(m + 44, p->port_id, 10) != 0)
			break;
		p->dreq_wait = false;
		if ((int8_t)m[33] >= -4 && (int8_t)m[33] <= 4)
			p->dreq_interval = (int8_t)m[33] >= 0 ?
			    NS << (int8_t)m[33] : NS >> -(int8_t)m[33];
		/* The error cancels out, what remains is twice the path. */
		d = (p->last_sync_err -
		    (media_ns(p->dreq_tx) - (ptp_time(m + 34) - corr))) / 2;
		if (verbose > 1)
			logmsg("path delay %jd ns", (intmax_t)d);
		p->delay[p->ndelay++ % NDELAY] = d;
		break;
	}
}

static void
ptp_receive(struct ptp *p, int fd)
{
	union {
		struct cmsghdr	hdr;
		char		buf[CMSG_SPACE(sizeof(struct timespec)) + 64];
	} ctrl;
	uint8_t buf[256];
	struct iovec iov = { .iov_base = buf, .iov_len = sizeof(buf) };
	struct msghdr msg = { .msg_iov = &iov, .msg_iovlen = 1,
	    .msg_control = &ctrl, .msg_controllen = sizeof(ctrl) };
	struct cmsghdr *c;
	struct timespec ts;
	int64_t rx = 0;
	ssize_t len;

	if ((len = recvmsg(fd, &msg, MSG_DONTWAIT)) < 0)
		return;
	for (c = CMSG_FIRSTHDR(&msg); c != NULL; c = CMSG_NXTHDR(&msg, c))
		if (c->cmsg_level == SOL_SOCKET &&
		    c->cmsg_type == SCM_MONOTONIC) {
			memcpy(&ts, CMSG_DATA(c), sizeof(ts));
			rx = ts.tv_sec * NS + ts.tv_nsec;
		}
	ptp_message(p, buf, len, rx, uptime_ns());
}

static void
ptp_delay_req(struct ptp *p, int64_t now)
{
	struct sockaddr_in to = { .sin_len = sizeof(to),
	    .sin_family = AF_INET, .sin_port = htons(PTP_EVENT) };
	uint8_t m[44];

	if (!p->have_master || !p->last_valid || now < p->dreq_next)
		return;
	/* A little random, so that slaves do not ask in step. */
	p->dreq_next = now + p->dreq_interval / 2 +
	    arc4random_uniform(p->dreq_interval);
	to.sin_addr.s_addr = inet_addr("224.0.1.129");
	memset(m, 0, sizeof(m));
	m[0] = 0x01;
	m[1] = 0x02;
	be16enc(m + 2, sizeof(m));
	m[4] = domain;
	memcpy(m + 20, p->port_id, 10);
	be16enc(m + 30, ++p->dreq_seq);
	m[32] = 1;
	m[33] = 0x7f;
	p->dreq_wait = true;
	p->dreq_tx = uptime_ns();
	if (sendto(p->event, m, sizeof(m), 0, (struct sockaddr *)&to,
	    sizeof(to)) < 0)
		p->dreq_wait = false;
}

static int
cmp64(const void *a, const void *b)
{
	int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;

	return (x < y ? -1 : x > y);
}

static void
ptp_step(int64_t error)
{
	struct aes67_io_step st;
	int64_t now, target;

	now = uptime_ns();
	target = media_ns(now) - error;
	st.sbt = ns_to_sbt(now);
	st.frame = target / NS * info.rate + target % NS * info.rate / NS;
	if (ioctl(ctl, AES67IOC_STEP, &st) != 0)
		err(1, "AES67IOC_STEP");
}

/* Called once per second. */
static void
ptp_update(struct ptp *p, int64_t now)
{
	int64_t sorted[NDELAY], delay, e;
	int n;

	if (p->have_master && now - p->announce_seen > p->announce_timeout) {
		logmsg("PTP master lost, holding %d ppb", (int)-servo.sum);
		p->have_master = false;
		set_ppb(-servo.sum);
		ptp_reset_filter(p);
	}
	if (!p->have_sync)
		return;
	p->have_sync = false;

	/* Coarse first: the path delay needs a clock that is about right. */
	if (!p->locked && (p->sync_err > STEP_NS || p->sync_err < -STEP_NS)) {
		logmsg("stepping media clock by %jd us",
		    (intmax_t)(-p->sync_err / 1000));
		ptp_step(p->sync_err);
		ptp_reset_filter(p);
		return;
	}
	if (p->ndelay == 0)
		return;
	n = p->ndelay < NDELAY ? p->ndelay : NDELAY;
	memcpy(sorted, p->delay, n * sizeof(sorted[0]));
	qsort(sorted, n, sizeof(sorted[0]), cmp64);
	delay = sorted[n / 2];
	e = p->sync_err - delay;

	if (p->locked && (e > STEP_NS || e < -STEP_NS)) {
		/* One outlier is noise, several in a row are a new time. */
		if (++p->bad < 5)
			return;
		logmsg("PTP error %jd us, stepping", (intmax_t)(e / 1000));
		ptp_step(e);
		memset(&servo, 0, sizeof(servo));
		ptp_reset_filter(p);
		return;
	}
	p->bad = 0;
	servo_update(&servo, e);
	if (verbose)
		logmsg("ptp offset %8.1f us  path %6.1f us  %7d ppb",
		    e / 1000.0, delay / 1000.0, servo.ppb);
	if (!p->locked && servo.count >= 5 && e < 100000 && e > -100000) {
		p->locked = true;
		logmsg("PTP locked, offset %.1f us, path %.1f us",
		    e / 1000.0, delay / 1000.0);
	}
}

/* Follow the sender of the first received stream, once per second. */
static void
stream_update(void)
{
	static uint32_t latches;
	static double setpoint;
	struct aes67_io_rxstat st = { .index = 0 };
	double delay;

	if (ioctl(ctl, AES67IOC_RXSTAT, &st) != 0)
		err(1, "AES67IOC_RXSTAT");
	if (st.samples == 0)
		return;
	delay = st.min_delay / 4294967296.0 * NS / info.rate;
	if (st.latches != latches) {
		latches = st.latches;
		setpoint = delay;
		logmsg("following stream 1, latch %u", latches);
		return;
	}
	servo_update(&servo, delay - setpoint);
	if (verbose)
		logmsg("stream offset %8.1f us  %7d ppb  lost %ju late %ju",
		    (delay - setpoint) / 1000, servo.ppb, (uintmax_t)st.lost,
		    (uintmax_t)st.late);
}

static void
add_stream(const char *arg, bool tx)
{
	struct stream *s;
	char buf[64], *p;
	int i, n = 0;

	for (i = 0; i < nstreams; i++)
		if (streams[i].tx == tx)
			n++;
	if (n == AES67_STREAMS)
		errx(1, "at most %d streams per direction", AES67_STREAMS);
	s = &streams[nstreams++];
	s->tx = tx;
	s->conf.index = n;
	s->addr.sin_len = sizeof(s->addr);
	s->addr.sin_family = AF_INET;
	strlcpy(buf, arg, sizeof(buf));
	if ((p = strchr(buf, ':')) != NULL)
		*p++ = '\0';
	s->addr.sin_port = htons(p != NULL ? atoi(p) : 5004);
	if (inet_pton(AF_INET, buf, &s->addr.sin_addr) != 1)
		errx(1, "%s: not an IPv4 address", arg);
}

static void
find_interface(void)
{
	struct ifaddrs *ifa, *list;
	struct sockaddr_dl *sdl;
	bool found = false;

	if (getifaddrs(&list) != 0)
		err(1, "getifaddrs");
	for (ifa = list; ifa != NULL; ifa = ifa->ifa_next) {
		if (strcmp(ifa->ifa_name, ifname) != 0 ||
		    ifa->ifa_addr == NULL)
			continue;
		if (ifa->ifa_addr->sa_family == AF_INET && !found) {
			ifaddr = ((struct sockaddr_in *)
			    (void *)ifa->ifa_addr)->sin_addr;
			found = true;
		} else if (ifa->ifa_addr->sa_family == AF_LINK) {
			sdl = (struct sockaddr_dl *)(void *)ifa->ifa_addr;
			if (sdl->sdl_alen == sizeof(mac))
				memcpy(mac, LLADDR(sdl), sizeof(mac));
		}
	}
	freeifaddrs(list);
	if (!found)
		errx(1, "%s has no IPv4 address", ifname);
}

static void
usage(void)
{

	fprintf(stderr,
"usage: aes67d -i interface [-m free|stream|ptp] [-t addr[:port]] ...\n"
"              [-r addr[:port]] ... [options]\n"
"  -t, -r   transmit to, receive from; repeat for more streams, each takes\n"
"           the next block of channels\n"
"  -c n     channels per stream (default: as many as fit, at most 8)\n"
"  -d ms    playout delay of received streams (default 5)\n"
"  -D n     PTP domain (0)\n"
"  -f fmt   L24 (default) or L16, for all streams\n"
"  -L       loop multicast back to this host\n"
"  -n name  session name\n"
"  -p n     payload type sent (97); any is received\n"
"  -q       no SAP announcements\n"
"  -T n     TTL (32)\n"
"  -u n     device unit (0)\n"
"  -v       log clock updates, twice for more\n");
	exit(1);
}

int
main(int argc, char **argv)
{
	struct ptp ptp;
	struct pollfd pfd[2];
	char dev[32];
	double delay_ms = 5;
	int64_t next_sap = 0, next_update, now;
	uint32_t max;
	int c, channels = 0, i, rxch = 0, sap = -1, txch = 0, unit = 0;
	int width = 3;
	bool announce = true;

	while ((c = getopt(argc, argv, "c:D:d:f:i:Lm:n:p:qr:T:t:u:v")) != -1)
		switch (c) {
		case 'c': channels = atoi(optarg); break;
		case 'D': domain = atoi(optarg); break;
		case 'd': delay_ms = atof(optarg); break;
		case 'f':
			if (strcmp(optarg, "L24") == 0)
				width = 3;
			else if (strcmp(optarg, "L16") == 0)
				width = 2;
			else
				usage();
			break;
		case 'i': ifname = optarg; break;
		case 'L': mcast_loop = 1; break;
		case 'm':
			if (strcmp(optarg, "free") == 0)
				mode = MODE_FREE;
			else if (strcmp(optarg, "stream") == 0)
				mode = MODE_STREAM;
			else if (strcmp(optarg, "ptp") == 0)
				mode = MODE_PTP;
			else
				usage();
			break;
		case 'n': session = optarg; break;
		case 'p': payload_type = atoi(optarg); break;
		case 'q': announce = false; break;
		case 'r': add_stream(optarg, false); break;
		case 'T': ttl = atoi(optarg); break;
		case 't': add_stream(optarg, true); break;
		case 'u': unit = atoi(optarg); break;
		case 'v': verbose++; break;
		default: usage();
		}
	if (ifname == NULL || optind != argc || ttl < 1 || ttl > 255 ||
	    domain < 0 || domain > 127 || payload_type < 96 ||
	    payload_type > 127)
		usage();
	find_interface();

	snprintf(dev, sizeof(dev), "/dev/aes67ctl%d", unit);
	if ((ctl = open(dev, O_RDWR | O_CLOEXEC)) < 0)
		err(1, "%s", dev);
	if (ioctl(ctl, AES67IOC_INFO, &info) != 0)
		err(1, "AES67IOC_INFO");
	logmsg("%s: %u channels, %u Hz, %u frames per packet", dev,
	    info.channels, info.rate, info.ptime);

	if (channels == 0) {
		max = AES67_PAYLOAD_MAX / (info.ptime * width);
		if (max > AES67_STREAM_CHANNELS)
			max = AES67_STREAM_CHANNELS;
		channels = max < info.channels ? max : info.channels;
	}
	for (i = 0; i < nstreams; i++) {
		struct stream *s = &streams[i];

		s->conf.channels = channels;
		s->conf.width = width;
		s->conf.first = s->tx ? txch : rxch;
		if (s->tx) {
			txch += channels;
			s->conf.pt = payload_type;
			s->conf.ssrc = arc4random();
		} else {
			rxch += channels;
			s->conf.delay = delay_ms * info.rate / 1000;
			/* Without common time only the arrival is known. */
			if (mode != MODE_PTP)
				s->conf.flags = AES67_RX_LATCH;
		}
	}
	if (txch > (int)info.channels || rxch > (int)info.channels)
		errx(1, "the streams need more channels than the device has");
	if (mode == MODE_STREAM && rxch == 0)
		errx(1, "-m stream needs -r");

	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	pfd[0].fd = pfd[1].fd = -1;
	if (mode == MODE_PTP) {
		ptp_open(&ptp);
		pfd[0].fd = ptp.event;
		pfd[1].fd = ptp.general;
	}
	pfd[0].events = pfd[1].events = POLLIN;
	set_ppb(0);
	if (mode != MODE_PTP)
		start_streams();

	next_update = uptime_ns() + NS;
	while (!quit) {
		(void)poll(pfd, 2, 50);
		if (mode == MODE_PTP) {
			if (pfd[0].revents != 0)
				ptp_receive(&ptp, ptp.event);
			if (pfd[1].revents != 0)
				ptp_receive(&ptp, ptp.general);
			ptp_delay_req(&ptp, uptime_ns());
		}
		now = uptime_ns();
		if (now < next_update)
			continue;
		next_update = now + NS;
		if (mode == MODE_PTP) {
			ptp_update(&ptp, now);
			/* No audio before the timestamps mean something. */
			if (ptp.locked && !started)
				start_streams();
		} else if (mode == MODE_STREAM)
			stream_update();
		if (announce && started && txch > 0 && now >= next_sap) {
			if (sap < 0)
				sap = udp_socket(ifaddr, 0, 0);
			for (i = 0; i < nstreams; i++)
				if (streams[i].tx) {
					make_sdp(&streams[i],
					    mode == MODE_PTP ? ptp.gm : NULL);
					if (next_sap == 0 && verbose)
						printf("%s", streams[i].sdp);
				}
			fflush(stdout);
			sap_send(sap, false);
			next_sap = now + 30 * NS;
		}
	}
	if (sap >= 0)
		sap_send(sap, true);
	/* Closing the control device stops the streams. */
	close(ctl);
	return (0);
}
