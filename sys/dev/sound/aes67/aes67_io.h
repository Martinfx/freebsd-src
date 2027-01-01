/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Control interface of snd_aes67, used through /dev/aes67ctlN.
 *
 * Userland creates, binds and configures the UDP sockets (group membership,
 * interface, TTL, DSCP) and hands them over.  Streams live until the control
 * device is closed, so they never outlive the daemon that set them up.
 */
#ifndef _AES67_IO_H_
#define	_AES67_IO_H_

#include <sys/types.h>
#include <sys/ioccom.h>

#include "aes67_clock.h"

#define	AES67_STREAMS		8	/* per direction */
#define	AES67_STREAM_CHANNELS	8	/* per stream */
#define	AES67_PAYLOAD_MAX	1440	/* bytes of audio per packet */
#define	AES67_RX_FRAMES		32768	/* receive buffer, power of two */
#define	AES67_RX_DELAY_MAX	(AES67_RX_FRAMES / 4)

struct aes67_io_info {
	uint32_t	channels;
	uint32_t	rate;
	uint32_t	ptime;		/* frames per packet */
	uint32_t	pad;
};

struct aes67_io_stream {
	int32_t		fd;		/* UDP socket, connected for TX */
	uint32_t	index;
	uint32_t	first;		/* first pcm channel */
	uint32_t	channels;
	uint32_t	ts_offset;	/* RTP timestamp minus media frame */
	uint32_t	ssrc;		/* TX only */
	uint32_t	delay;		/* RX only, playout delay in frames */
	uint32_t	flags;
#define	AES67_RX_LATCH	0x01		/* map timestamps by arrival time */
	uint32_t	pt;		/* payload type, RX: 0 accepts any */
	uint32_t	width;		/* bytes per sample: 3 is L24, 2 is L16 */
};

/* Media time is frame at uptime sbt.  The frequency is kept. */
struct aes67_io_step {
	int64_t		sbt;
	int64_t		frame;
};

struct aes67_io_rxstat {
	uint32_t	index;		/* in */
	uint32_t	latches;	/* times the timestamp map was set */
	uint64_t	packets;
	uint64_t	lost;		/* missing sequence numbers */
	uint64_t	late;		/* arrived after their playout time */
	uint64_t	dropped;	/* malformed or timestamp out of range */
	uint64_t	missing;	/* frames recorded as silence */
	/*
	 * Smallest arrival delay (media time minus packet time) since the
	 * previous call, 32.32 frames.  Valid if samples is not zero.
	 */
	int64_t		min_delay;
	uint32_t	samples;
	uint32_t	pad;
};

#define	AES67IOC_INFO		_IOR('A', 1, struct aes67_io_info)
#define	AES67IOC_TX		_IOW('A', 2, struct aes67_io_stream)
#define	AES67IOC_RX		_IOW('A', 3, struct aes67_io_stream)
#define	AES67IOC_GETCLOCK	_IOR('A', 4, struct aes67_clock)
#define	AES67IOC_SETPPB		_IOW('A', 5, int)
#define	AES67IOC_STEP		_IOW('A', 6, struct aes67_io_step)
#define	AES67IOC_RXSTAT		_IOWR('A', 7, struct aes67_io_rxstat)

#endif /* !_AES67_IO_H_ */
