#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <stdint.h>
#include "ds_sched.h"
#include "ds_metrics.h"

/* Configurable deterministic CPU interference source; no plant state access. */
static volatile sig_atomic_t running = 1;
static volatile unsigned long accumulator;
static void stop(int sig) { (void)sig; running = 0; }
static long parse(const char *s, long lo, long hi, long d)
{ char *e; long n; if (!s) return d; errno = 0; n = strtol(s, &e, 10); return errno || e == s || *e || n < lo || n > hi ? -1 : n; }
static int64_t ns(struct timespec t) { return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec; }
int main(int argc, char **argv)
{
    long period = parse(argc > 1 ? argv[1] : NULL, 1, 60000, 10);
    long work = parse(argc > 2 ? argv[2] : NULL, 0, 60000, 5);
    if (argc > 3 || period < 1 || work < 0 || work > period) { fprintf(stderr, "usage: %s [period_ms 1..60000] [work_ms <= period]\n", argv[0]); return EXIT_FAILURE; }
    signal(SIGINT, stop); signal(SIGTERM, stop);
    (void)ds_sched_configure_current("ds_inject", SCHED_RR, 8);
    struct timespec next; clock_gettime(CLOCK_MONOTONIC, &next);
    (void)ds_metrics_start("ds_inject");
    while (running) {
        struct timespec begin, now, finish, cpu_start, cpu_finish;
        uint64_t release_ns = ds_metrics_timespec_ns(next);
        clock_gettime(CLOCK_MONOTONIC, &begin);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_start);
        do { accumulator = accumulator * 1664525UL + 1013904223UL; clock_gettime(CLOCK_MONOTONIC, &now); }
        while (running && ns(now) - ns(begin) < work * 1000000LL);
        clock_gettime(CLOCK_MONOTONIC, &finish);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_finish);
        ds_metrics_record_task("inject_cycle", release_ns,
                               ds_metrics_timespec_ns(begin),
                               ds_metrics_timespec_ns(finish),
                               release_ns + (uint64_t)period * 1000000ULL,
                               ds_metrics_timespec_ns(cpu_start),
                               ds_metrics_timespec_ns(cpu_finish));
        next.tv_nsec += period * 1000000L;
        while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; ++next.tv_sec; }
        int rc; do { rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL); } while (rc == EINTR && running);
        if (rc && rc != EINTR) { errno = rc; perror("inject sleep"); break; }
    }
    ds_metrics_stop();
    return EXIT_SUCCESS;
}
