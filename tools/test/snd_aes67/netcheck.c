/*
 * Bit-exactness test between two machines.  One plays an endless 24-bit
 * counter, the other one checks that every frame follows the previous one.
 * cc -O2 -Wall -o netcheck netcheck.c
 * usage: netcheck play|check /dev/dspN channels rate seconds [bits]
 * bits is 24 (default) or 16, for streams sent as L16.
 */
#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/soundcard.h>
#include <err.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define	BLOCK	480

int
main(int argc, char **argv)
{
	uint64_t total, n = 0, good = 0, silent = 0, gaps = 0, skipped = 0;
	uint64_t bad = 0, lead = 0;
	uint32_t ch, f = 0, got, period, rate;
	int32_t *b;
	int bits = 24, fd, play, shift, synced = 0, v;
	size_t size;

	if (argc != 6 && argc != 7)
		errx(2, "usage: netcheck play|check dev channels rate seconds "
		    "[bits]");
	if (argc == 7)
		bits = atoi(argv[6]);
	if (bits != 16 && bits != 24)
		errx(2, "bits must be 16 or 24");
	shift = 32 - bits;
	play = strcmp(argv[1], "play") == 0;
	ch = atoi(argv[3]);
	rate = atoi(argv[4]);
	total = (uint64_t)rate * atoi(argv[5]);
	/* Frames until the counter wraps, zero is reserved for silence. */
	period = ((1u << bits) - 2) / ch;
	size = BLOCK * ch * 4;
	b = malloc(size);

	if ((fd = open(argv[2], play ? O_WRONLY : O_RDONLY)) < 0)
		err(2, "%s", argv[2]);
	v = AFMT_S32_LE;
	if (ioctl(fd, SNDCTL_DSP_SETFMT, &v) < 0 || v != AFMT_S32_LE)
		errx(2, "format");
	v = ch;
	if (ioctl(fd, SNDCTL_DSP_CHANNELS, &v) < 0 || v != (int)ch)
		errx(2, "channels");
	v = rate;
	if (ioctl(fd, SNDCTL_DSP_SPEED, &v) < 0 || v != (int)rate)
		errx(2, "rate");

	while (n < total) {
		if (play) {
			for (int i = 0; i < BLOCK; i++, f = (f + 1) % period)
				for (uint32_t c = 0; c < ch; c++)
					b[i * ch + c] =
					    (int32_t)((f * ch + c + 1) << shift);
			if (write(fd, b, size) != (ssize_t)size)
				err(2, "write");
			n += BLOCK;
			continue;
		}
		for (size_t l = 0; l < size;) {
			ssize_t r = read(fd, (char *)b + l, size - l);
			if (r <= 0)
				err(2, "read");
			l += r;
		}
		n += BLOCK;
		for (int i = 0; i < BLOCK; i++) {
			const int32_t *s = &b[i * ch];
			int z = 1, ok = 1;

			for (uint32_t c = 0; c < ch; c++)
				if (s[c] != 0)
					z = 0;
			if (z) {
				if (synced) silent++; else lead++;
				continue;
			}
			got = (((uint32_t)s[0] >> shift) - 1) / ch;
			if (synced && got != f) {
				gaps++;
				skipped += (got + period - f) % period;
				if (gaps <= 5)
					printf("gap: frame %u after %u\n",
					    got, f);
			}
			synced = 1;
			for (uint32_t c = 0; c < ch; c++)
				if (s[c] != (int32_t)((got * ch + c + 1) << shift))
					ok = 0;
			if (ok) good++; else bad++;
			f = (got + 1) % period;
		}
	}
	if (play)
		return (0);
	printf("lead-in %ju, good %ju, silent %ju, gaps %ju (%ju frames), "
	    "bad %ju\n", (uintmax_t)lead, (uintmax_t)good, (uintmax_t)silent,
	    (uintmax_t)gaps, (uintmax_t)skipped, (uintmax_t)bad);
	if (bad != 0 || good == 0)
		return (1);
	return (silent != 0 || gaps != 0 ? 3 : 0);
}
