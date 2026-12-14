#include <stdio.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>
#include <signal.h>
#include "ds_sched.h"
#include "ds_metrics.h"

static volatile sig_atomic_t running = 1;
static void stop_task(int sig) { (void)sig; running = 0; }

#define PERIOD_MS 10
#define DEADLINE_MS 5
#define TOTAL_CYCLES 20
#define WORK_MS 2

#define CSV_FILE "/tmp/deadlineshield_baseline.csv"

static int64_t to_ns(struct timespec t)
{
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static struct timespec from_ns(int64_t ns)
{
    struct timespec t;
    t.tv_sec = ns / 1000000000LL;
    t.tv_nsec = ns % 1000000000LL;
    return t;
}

static void simulate_work(void)
{
    struct timespec start, now;

    clock_gettime(CLOCK_MONOTONIC, &start);

    do
    {
        clock_gettime(CLOCK_MONOTONIC, &now);
    } while (to_ns(now) - to_ns(start) < WORK_MS * 1000000LL);
}

int main(void)
{
    signal(SIGINT, stop_task);
    signal(SIGTERM, stop_task);
    (void)ds_sched_configure_current("ds_task", SCHED_RR, 8);

    /* Open CSV file */
    FILE *fp = fopen(CSV_FILE, "w");

    if (fp == NULL)
    {
        perror("Failed to create CSV file");
        return 1;
    }

    /* Write CSV header */
    fprintf(fp,
            "cycle,release_time_ms,actual_start_ms,finish_time_ms,"
            "start_latency_ms,response_time_ms,deadline_status\n");

    struct timespec initial;
    clock_gettime(CLOCK_MONOTONIC, &initial);

    int64_t start_time = to_ns(initial);
    int64_t period_ns = PERIOD_MS * 1000000LL;
    int64_t deadline_ns = DEADLINE_MS * 1000000LL;
    (void)ds_metrics_start("ds_task");

    printf("DeadlineShield: Periodic Task Started\n");
    printf("Period: %d ms | Deadline: %d ms\n\n",
           PERIOD_MS, DEADLINE_MS);

    for (int i = 0; i < TOTAL_CYCLES && running; i++)
    {

        int64_t release_ns = start_time + (i * period_ns);

        struct timespec release_time = from_ns(release_ns);

        /* Wait until the scheduled release time */
        int rc;

        do
        {
            rc = clock_nanosleep(
                CLOCK_MONOTONIC,
                TIMER_ABSTIME,
                &release_time,
                NULL);
        } while (rc == EINTR && running);

        if (!running)
            break;
        if (rc != 0)
        {
            fprintf(stderr, "clock_nanosleep failed: %d\n", rc);
            fclose(fp);
            return 1;
        }

        /* Capture actual start time */
        struct timespec actual_start;
        clock_gettime(CLOCK_MONOTONIC, &actual_start);
        struct timespec cpu_start, cpu_finish;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_start);

        /* Simulate workload */
        simulate_work();

        /* Capture finish time */
        struct timespec finish;
        clock_gettime(CLOCK_MONOTONIC, &finish);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_finish);

        int64_t actual_start_ns = to_ns(actual_start);
        int64_t finish_ns = to_ns(finish);

        int64_t start_latency = actual_start_ns - release_ns;
        int64_t response_time = finish_ns - release_ns;

        int missed = response_time > deadline_ns;
        ds_metrics_record_task("ds_task_cycle", (uint64_t)release_ns,
                               (uint64_t)actual_start_ns, (uint64_t)finish_ns,
                               (uint64_t)(release_ns + deadline_ns),
                               ds_metrics_timespec_ns(cpu_start),
                               ds_metrics_timespec_ns(cpu_finish));

        /* Convert timestamps to milliseconds relative to experiment start */
        double release_ms = (release_ns - start_time) / 1000000.0;
        double actual_start_ms = (actual_start_ns - start_time) / 1000000.0;
        double finish_ms = (finish_ns - start_time) / 1000000.0;

        double start_latency_ms = start_latency / 1000000.0;
        double response_time_ms = response_time / 1000000.0;

        const char *status = missed ? "MISSED" : "MET";

        /* Write measurement to CSV */
        fprintf(fp,
                "%d,%.3f,%.3f,%.3f,%.3f,%.3f,%s\n",
                i + 1,
                release_ms,
                actual_start_ms,
                finish_ms,
                start_latency_ms,
                response_time_ms,
                status);

        /* Print measurement to console */
        printf(
            "Cycle %02d | Start latency: %6.3f ms | "
            "Response: %6.3f ms | Finish: %6.3f ms | Deadline: %s\n",
            i + 1,
            start_latency_ms,
            response_time_ms,
            finish_ms,
            status);

        fflush(stdout);
    }

    /* Close CSV file */
    if (fclose(fp) != 0)
    {
        perror("Failed to close CSV file");
        ds_metrics_stop();
        return 1;
    }
    ds_metrics_stop();

    printf("\nPeriodic Task Completed.\n");
    printf("CSV saved at: %s\n", CSV_FILE);

    return 0;
}