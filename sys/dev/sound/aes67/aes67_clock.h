/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Media clock and L16/L24 payload helpers for snd_aes67.
 *
 * No kernel dependencies besides fixed-width types, so the same code is
 * exercised by tools/test/snd_aes67/test_clock.c in userland.
 */
#ifndef _AES67_CLOCK_H_
#define	_AES67_CLOCK_H_

/* sbintime_t is signed 32.32 fixed point seconds. */
#define	AES67_SBT_1S		((int64_t)1 << 32)

/*
 * Longest interval converted in one go.  With rate <= 192000 and
 * |ppb| <= 100000 every intermediate product stays below 2^62.
 */
#define	AES67_CLK_STEP		(AES67_SBT_1S << 11)	/* 2048 s */
#define	AES67_PPB_MAX		100000			/* 100 ppm */

struct aes67_clock {
	int64_t		base_sbt;	/* uptime of the reference point */
	int64_t		base_frame;	/* media frame at base_sbt */
	uint32_t	base_frac;	/* fraction of a frame, 0.32 */
	uint32_t	rate;		/* nominal frames per second */
	int32_t		ppb;		/* frequency correction */
};

/* Elapsed media time for 0 <= d <= AES67_CLK_STEP, in 32.32 frames. */
static inline uint64_t
aes67_clock_span(const struct aes67_clock *c, int64_t d)
{

	/* Multiply first: dividing first would discard most of the value. */
	d += d * c->ppb / 1000000000;
	return ((uint64_t)d * c->rate + c->base_frac);
}

/* Move the reference point to now, keeping the sub-frame phase. */
static inline void
aes67_clock_rebase(struct aes67_clock *c, int64_t now)
{
	uint64_t fp;
	int64_t d;

	while ((d = now - c->base_sbt) > 0) {
		if (d > AES67_CLK_STEP)
			d = AES67_CLK_STEP;
		fp = aes67_clock_span(c, d);
		c->base_frame += (int64_t)(fp >> 32);
		c->base_frac = (uint32_t)fp;
		c->base_sbt += d;
	}
}

static inline void
aes67_clock_init(struct aes67_clock *c, int64_t now, uint32_t rate)
{

	c->base_sbt = now;
	c->base_frame = 0;
	c->base_frac = 0;
	c->rate = rate;
	c->ppb = 0;
}

/*
 * Media frame at time now, *frac is its fraction as 0.32.  The caller
 * serializes access to the clock.
 */
static inline int64_t
aes67_clock_frame_fp(struct aes67_clock *c, int64_t now, uint64_t *frac)
{
	uint64_t fp;

	if (now <= c->base_sbt) {
		*frac = c->base_frac;
		return (c->base_frame);
	}
	if (now - c->base_sbt > AES67_CLK_STEP)
		aes67_clock_rebase(c, now);
	fp = aes67_clock_span(c, now - c->base_sbt);
	*frac = (uint32_t)fp;
	return (c->base_frame + (int64_t)(fp >> 32));
}

static inline int64_t
aes67_clock_frame(struct aes67_clock *c, int64_t now)
{
	uint64_t frac;

	return (aes67_clock_frame_fp(c, now, &frac));
}

/* Change the frequency without a phase step. */
static inline void
aes67_clock_set_ppb(struct aes67_clock *c, int64_t now, int32_t ppb)
{

	aes67_clock_rebase(c, now);
	c->ppb = ppb;
}

/* AFMT_S32_LE to network L24.  The low 8 bits are dropped, not dithered. */
static inline void
aes67_s32le_to_l24(uint8_t *dst, const uint8_t *src, uint32_t samples)
{

	for (; samples > 0; samples--, src += 4, dst += 3) {
		dst[0] = src[3];
		dst[1] = src[2];
		dst[2] = src[1];
	}
}

static inline void
aes67_l24_to_s32le(uint8_t *dst, const uint8_t *src, uint32_t samples)
{

	for (; samples > 0; samples--, src += 3, dst += 4) {
		dst[0] = 0;
		dst[1] = src[2];
		dst[2] = src[1];
		dst[3] = src[0];
	}
}

/* The same for L16, which drops the low 16 bits. */
static inline void
aes67_s32le_to_l16(uint8_t *dst, const uint8_t *src, uint32_t samples)
{

	for (; samples > 0; samples--, src += 4, dst += 2) {
		dst[0] = src[3];
		dst[1] = src[2];
	}
}

static inline void
aes67_l16_to_s32le(uint8_t *dst, const uint8_t *src, uint32_t samples)
{

	for (; samples > 0; samples--, src += 2, dst += 4) {
		dst[0] = 0;
		dst[1] = 0;
		dst[2] = src[1];
		dst[3] = src[0];
	}
}

#endif /* !_AES67_CLOCK_H_ */
