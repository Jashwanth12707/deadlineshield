#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include "ds_sched.h"
#include "ds_metrics.h"

/* Reproducible, non-critical floating-point workload. Parameters are ms. */
static volatile sig_atomic_t running = 1;
static volatile double sink;
static void stop(int sig) { (void)sig; running = 0; }
static long number(const char *s, long lo, long hi, long fallback)
{ char *e; long n; if (!s) return fallback; errno = 0; n = strtol(s, &e, 10); return errno || e == s || *e || n < lo || n > hi ? -1 : n; }
static int64_t ns(struct timespec t) { return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec; }
int main(int argc, char **argv)
{
    long period = number(argc > 1 ? argv[1] : NULL, 2, 10000, 20);
    long work = number(argc > 2 ? argv[2] : NULL, 0, 10000, 8);
    if (argc > 3 || period < 1 || work < 0 || work > period) { fprintf(stderr, "usage: %s [period_ms 2..10000] [work_ms <= period]\n", argv[0]); return EXIT_FAILURE; }
    signal(SIGINT, stop); signal(SIGTERM, stop);
    (void)ds_sched_configure_current("ds_infotainment", SCHED_RR, 10);
    struct timespec release; clock_gettime(CLOCK_MONOTONIC, &release);
    (void)ds_metrics_start("ds_infotainment");
    while (running) {
        struct timespec begin, now, finish, cpu_start, cpu_finish;
        uint64_t release_ns = ds_metrics_timespec_ns(release);
        clock_gettime(CLOCK_MONOTONIC, &begin);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_start);
        double x = sink + 0.123;
        do { x = sin(x) + cos(x * 0.5) + 1.000001; clock_gettime(CLOCK_MONOTONIC, &now); }
        while (running && ns(now) - ns(begin) < work * 1000000LL);
        sink = x;
        clock_gettime(CLOCK_MONOTONIC, &finish);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_finish);
        ds_metrics_record_task("infotainment_cycle", release_ns,
                               ds_metrics_timespec_ns(begin),
                               ds_metrics_timespec_ns(finish),
                               release_ns + (uint64_t)period * 1000000ULL,
                               ds_metrics_timespec_ns(cpu_start),
                               ds_metrics_timespec_ns(cpu_finish));
        release.tv_nsec += period * 1000000L;
        while (release.tv_nsec >= 1000000000L) { release.tv_nsec -= 1000000000L; ++release.tv_sec; }
        int rc; do { rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &release, NULL); } while (rc == EINTR && running);
        if (rc && rc != EINTR) { errno = rc; perror("infotainment sleep"); break; }
    }
    ds_metrics_stop();
    return EXIT_SUCCESS;
}
