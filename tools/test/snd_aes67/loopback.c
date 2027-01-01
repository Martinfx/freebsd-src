/*
 * Bit-exactness test: plays a counter pattern and records it through the
 * loopback of snd_aes67.  cc -O2 -Wall -o loopback loopback.c -lpthread
 * usage: loopback /dev/dspN channels rate seconds
 * The pattern is 24 bits wide, so keep channels * rate * seconds < 16 million.
 */
#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/soundcard.h>
#include <err.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static int ch, rate, secs;
static const char *dev;

static int
open_dsp(int flags)
{
	int fd, v;

	if ((fd = open(dev, flags)) < 0)
		err(1, "%s", dev);
	v = AFMT_S32_LE;
	if (ioctl(fd, SNDCTL_DSP_SETFMT, &v) < 0 || v != AFMT_S32_LE)
		errx(1, "format %#x", v);
	v = ch;
	if (ioctl(fd, SNDCTL_DSP_CHANNELS, &v) < 0 || v != ch)
		errx(1, "channels %d", v);
	v = rate;
	if (ioctl(fd, SNDCTL_DSP_SPEED, &v) < 0 || v != rate)
		errx(1, "rate %d", v);
	return (fd);
}

/* 24-bit value, never zero, unique per frame and channel for 8M/ch frames. */
static int32_t
pattern(uint32_t frame, int c)
{
	return ((int32_t)((((frame * ch + c) % 0xfffffe) + 1) << 8));
}

static void *
player(void *arg)
{
	int fd = *(int *)arg;
	uint32_t f = 0, total = rate * (secs + 1);
	int32_t *b = malloc(480 * ch * 4);

	while (f < total) {
		for (int i = 0; i < 480; i++, f++)
			for (int c = 0; c < ch; c++)
				b[i * ch + c] = pattern(f, c);
		if (write(fd, b, 480 * ch * 4) != 480 * ch * 4)
			err(1, "write");
	}
	return (NULL);
}

int
main(int argc, char **argv)
{
	uint64_t good = 0, silent = 0, bad = 0, lead = 0, lost = 0;
	uint32_t f = 0;
	int pfd, rfd, synced = 0;
	pthread_t t;

	if (argc != 5)
		errx(1, "usage: loopback dev channels rate seconds");
	dev = argv[1]; ch = atoi(argv[2]); rate = atoi(argv[3]); secs = atoi(argv[4]);
	rfd = open_dsp(O_RDONLY);
	pfd = open_dsp(O_WRONLY);
	int32_t *b = malloc(480 * ch * 4);
	read(rfd, b, 480 * ch * 4);	/* start recording first */
	pthread_create(&t, NULL, player, &pfd);

	while (good < (uint64_t)rate * secs && lead < (uint64_t)rate * 20 && bad < 1000) {
		ssize_t n = 0, r;
		while (n < 480 * ch * 4) {
			if ((r = read(rfd, (char *)b + n, 480 * ch * 4 - n)) <= 0)
				err(1, "read");
			n += r;
		}
		for (int i = 0; i < 480 && good < (uint64_t)rate * secs; i++) {
			const int32_t *v = &b[i * ch];
			int z = 1, ok = 1;
			uint32_t got;

			for (int c = 0; c < ch; c++)
				if (v[c] != 0)
					z = 0;
			if (z) {
				if (synced) silent++; else lead++;
				continue;
			}
			synced = 1;
			/* The sample carries its frame number: a jump forward
			 * is an underrun, going back is stale data. */
			got = ((((uint32_t)v[0] >> 8) & 0xffffff) - 1) / ch;
			if (got > f && got - f < (uint32_t)rate) {
				lost += got - f;
				f = got;
			}
			for (int c = 0; c < ch; c++)
				if (v[c] != pattern(f, c))
					ok = 0;
			if (ok) good++;
			else if (bad++ < 5)
				printf("frame %u: %#x want %#x\n", f, v[0], pattern(f, 0));
			f++;
		}
	}
	printf("lead-in %ju, good %ju, silent %ju, lost %ju, bad %ju\n", (uintmax_t)lead,
	    (uintmax_t)good, (uintmax_t)silent, (uintmax_t)lost,
	    (uintmax_t)bad);
	/* 2: the data is right, but the host was too slow. */
	if (bad != 0 || good < (uint64_t)rate * secs)
		return (1);
	return (silent != 0 || lost != 0 ? 2 : 0);
}
