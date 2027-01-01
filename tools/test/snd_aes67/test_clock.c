/* cc -O2 -Wall -I../../../sys/dev/sound/aes67 -o test_clock test_clock.c */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "aes67_clock.h"

static int failed;
#define	CHECK(c, ...) do { if (!(c)) { failed++; printf("FAIL: " __VA_ARGS__); } } while (0)

static int64_t
exact(int64_t d, uint32_t rate, int32_t ppb)
{
	return ((int64_t)(((__int128)d * rate * (1000000000 + ppb) / 1000000000) >> 32));
}

int
main(void)
{
	static const uint32_t rates[] = { 44100, 48000, 96000, 192000 };
	static const int32_t ppbs[] = { 0, 1, -1, 50000, -50000, 100000, -100000 };
	struct aes67_clock c;
	int64_t now, prev, f, worst = 0;
	const int64_t boot = 12345 * AES67_SBT_1S + 987654321;

	srandom(1);
	for (unsigned r = 0; r < 4; r++)
		for (unsigned p = 0; p < 7; p++) {
			/* 24 h of jittery ticks of 0 to 2 ms. */
			aes67_clock_init(&c, boot, rates[r]);
			aes67_clock_set_ppb(&c, boot, ppbs[p]);
			prev = -1;
			for (now = boot; now < boot + 86400 * AES67_SBT_1S;
			    now += random() % (AES67_SBT_1S / 500)) {
				f = aes67_clock_frame(&c, now);
				CHECK(f >= prev, "not monotonic\n");
				prev = f;
			}
			f = aes67_clock_frame(&c, now) - exact(now - boot, rates[r], ppbs[p]);
			if (llabs(f) > worst)
				worst = llabs(f);
			CHECK(llabs(f) <= 1, "24h rate %u ppb %d: off by %jd\n", rates[r], ppbs[p], (intmax_t)f);
			/* One year idle, then a single read. */
			aes67_clock_init(&c, boot, rates[r]);
			aes67_clock_set_ppb(&c, boot, ppbs[p]);
			now = boot + 365LL * 86400 * AES67_SBT_1S;
			f = aes67_clock_frame(&c, now) - exact(now - boot, rates[r], ppbs[p]);
			CHECK(llabs(f) <= 1, "year rate %u ppb %d: off by %jd\n", rates[r], ppbs[p], (intmax_t)f);
		}

	/* Frequency changes must not step the phase. */
	aes67_clock_init(&c, 0, 48000);
	prev = 0;
	for (now = 0; now < 3600 * AES67_SBT_1S; now += AES67_SBT_1S / 1000) {
		f = aes67_clock_frame(&c, now);
		CHECK(f - prev >= 0 && f - prev <= 49, "step of %jd\n", (intmax_t)(f - prev));
		prev = f;
		if (random() % 100 == 0) {
			aes67_clock_set_ppb(&c, now, random() % 200001 - 100000);
			CHECK(aes67_clock_frame(&c, now) == f, "phase step\n");
		}
	}

	uint8_t a[4096], b[3072], d[4096];
	for (unsigned i = 0; i < sizeof(a); i++)
		a[i] = i % 4 ? random() : 0;
	aes67_s32le_to_l24(b, a, 1024);
	aes67_l24_to_s32le(d, b, 1024);
	CHECK(memcmp(a, d, sizeof(a)) == 0, "L24 round trip\n");
	const uint8_t s[4] = { 0x11, 0x22, 0x33, 0x44 };
	aes67_s32le_to_l24(b, s, 1);
	CHECK(b[0] == 0x44 && b[1] == 0x33 && b[2] == 0x22, "L24 byte order\n");
	aes67_s32le_to_l16(b, s, 1);
	CHECK(b[0] == 0x44 && b[1] == 0x33, "L16 byte order\n");
	for (unsigned i = 0; i < sizeof(a); i++)
		a[i] = i % 4 > 1 ? random() : 0;
	aes67_s32le_to_l16(b, a, 1024);
	aes67_l16_to_s32le(d, b, 1024);
	CHECK(memcmp(a, d, sizeof(a)) == 0, "L16 round trip\n");

	printf("%s, worst 24h error %jd frame(s)\n", failed ? "FAILED" : "OK", (intmax_t)worst);
	return (failed != 0);
}
