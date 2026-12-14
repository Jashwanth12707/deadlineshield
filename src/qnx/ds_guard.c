#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <stdint.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include "ds_common.h"
#include "ds_sched.h"
#include "ds_metrics.h"

/* Observes plant IPC and this process's periodic timing. It does not measure
 * CPU utilization or enforce system resources. */
#define PERIOD_MS 100
#define OUTPUT "/tmp/deadlineshield_guard.csv"
static volatile sig_atomic_t running = 1;
static void stop(int sig) { (void)sig; running = 0; }
static int64_t ns(struct timespec t) { return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec; }
static struct timespec from_ns(int64_t v)
{
    struct timespec t;
    t.tv_sec = (time_t)(v / 1000000000LL);
    t.tv_nsec = (long)(v % 1000000000LL);
    return t;
}
static double ms_between(struct timespec a, struct timespec b)
{ return (double)(ns(b) - ns(a)) / 1.0e6; }

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : OUTPUT;
    if (argc > 2) { fprintf(stderr, "usage: %s [csv-path]\n", argv[0]); return EXIT_FAILURE; }
    signal(SIGINT, stop); signal(SIGTERM, stop);
    (void)ds_sched_configure_current("ds_guard", SCHED_FIFO, 35);
    int coid = name_open(DS_CHANNEL_NAME, 0);
    if (coid == -1) { perror("guard name_open"); return EXIT_FAILURE; }
    FILE *fp = fopen(path, "w");
    if (!fp) { perror("guard fopen"); name_close(coid); return EXIT_FAILURE; }
    fputs("scheduled_release_elapsed_s,actual_start_elapsed_s,ipc_start_elapsed_s,ipc_complete_elapsed_s,cycle_complete_elapsed_s,next_release_elapsed_s,release_lateness_ms,deadline_lateness_ms,plant_available,plant_latency_ms,state_sequence,sequence_advance,missed_deadline_periods\n", fp);
    fflush(fp);

    struct timespec start, release;
    clock_gettime(CLOCK_MONOTONIC, &start);
    release = start;
    (void)ds_metrics_start("ds_guard");
    uint64_t previous_sequence = 0;
    unsigned long missed_deadlines = 0;
    while (running) {
        struct timespec actual_start, ipc_start, ipc_complete, cycle_complete;
        struct timespec cycle_cpu_start, cycle_cpu_end;
        struct timespec deadline = from_ns(ns(release) + PERIOD_MS * 1000000LL);
        clock_gettime(CLOCK_MONOTONIC, &actual_start);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_start);
        ipc_start = actual_start;

        ds_vehicle_request_t req;
        ds_vehicle_response_t res;
        memset(&req, 0, sizeof(req)); memset(&res, 0, sizeof(res));
        req.type = DS_MSG_GET_VEHICLE_STATE;
        clock_gettime(CLOCK_MONOTONIC, &ipc_start);
        int send_result = MsgSend(coid, &req, sizeof(req), &res, sizeof(res));
        int ok = send_result != -1 && res.status == DS_STATUS_OK;
        clock_gettime(CLOCK_MONOTONIC, &ipc_complete);
        ds_metrics_record_ipc("plant_get_state",
                              ds_metrics_timespec_ns(ipc_start),
                              ds_metrics_timespec_ns(ipc_complete), ok);

        double release_late = ms_between(release, actual_start);
        if (release_late < 0.0) release_late = 0.0;
        uint64_t seq = ok ? res.state.sequence_number : 0;
        uint64_t advance = ok && seq >= previous_sequence ? seq - previous_sequence : 0;
        if (ok) previous_sequence = seq;
        clock_gettime(CLOCK_MONOTONIC, &cycle_complete);
        double deadline_late = ms_between(deadline, cycle_complete);
        if (deadline_late < 0.0) deadline_late = 0.0;
        uint64_t missed_periods = ns(cycle_complete) > ns(deadline)
            ? (uint64_t)((ns(cycle_complete) - ns(release)) /
                         (PERIOD_MS * 1000000LL)) : 0;
        missed_deadlines += (unsigned long)missed_periods;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_end);
        ds_metrics_record_task("guard_cycle", ns(release), ns(actual_start),
                               ns(cycle_complete), ns(deadline),
                               ds_metrics_timespec_ns(cycle_cpu_start),
                               ds_metrics_timespec_ns(cycle_cpu_end));

        struct timespec next_release = from_ns(ns(release) + PERIOD_MS * 1000000LL);
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        while (ns(next_release) <= ns(now))
            next_release = from_ns(ns(next_release) + PERIOD_MS * 1000000LL);
        fprintf(fp, "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.3f,%.3f,%d,%.3f,%llu,%llu,%llu\n",
                ms_between(start, release) / 1000.0,
                ms_between(start, actual_start) / 1000.0,
                ms_between(start, ipc_start) / 1000.0,
                ms_between(start, ipc_complete) / 1000.0,
                ms_between(start, cycle_complete) / 1000.0,
                ms_between(start, next_release) / 1000.0,
                release_late, deadline_late, ok,
                ms_between(ipc_start, ipc_complete),
                (unsigned long long)seq, (unsigned long long)advance,
                (unsigned long long)missed_periods);
        fflush(fp);
        if (!ok && running) fprintf(stderr, "[GUARD] plant state IPC unavailable\n");

        release = next_release;
        int rc;
        do { rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &release, NULL); }
        while (rc == EINTR && running);
        if (rc && rc != EINTR) { errno = rc; perror("guard sleep"); break; }
    }
    fprintf(stderr, "[GUARD] stopped; periodic deadline misses=%lu\n",
            missed_deadlines);
    fclose(fp); name_close(coid); ds_metrics_stop(); return EXIT_SUCCESS;
}
