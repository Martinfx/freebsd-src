/*
 * Measures the media clock against CLOCK_MONOTONIC.  Reads are bracketed and
 * the tightest of many is used.  cc -O2 -Wall -o rate rate.c
 * usage: rate nominal_rate expected_ppb seconds
 */
#include <sys/types.h>
#include <sys/sysctl.h>
#include <err.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

static double
ns(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return (t.tv_sec * 1e9 + t.tv_nsec);
}

static void
sample(double *when, double *frame)
{
	double best = 1e18, a, b;
	int64_t f;
	size_t l;

	for (int i = 0; i < 2000; i++) {
		l = sizeof(f);
		a = ns();
		if (sysctlbyname("dev.aes67.0.media_frame", &f, &l, NULL, 0) != 0)
			err(1, "sysctl");
		b = ns();
		if (b - a < best) {
			best = b - a;
			*when = (a + b) / 2;
			*frame = f;
		}
	}
}

int
main(int argc, char **argv)
{
	double t0, t1, f0, f1, want;

	if (argc != 4)
		errx(1, "usage: rate nominal ppb seconds");
	sample(&t0, &f0);
	sleep(atoi(argv[3]));
	sample(&t1, &f1);
	want = (t1 - t0) / 1e9 * atof(argv[1]) * (1 + atof(argv[2]) / 1e9);
	printf("ppb %s: %.0f frames in %.3f s, expected %.1f, error %.1f\n",
	    argv[2], f1 - f0, (t1 - t0) / 1e9, want, f1 - f0 - want);
	return (f1 - f0 - want > 5 || f1 - f0 - want < -5);
}
