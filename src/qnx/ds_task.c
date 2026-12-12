#include <stdio.h>
#include <stdint.h>
#include <time.h>
#include <errno.h>

#define PERIOD_MS 10
#define DEADLINE_MS 5
#define TOTAL_CYCLES 20
#define WORK_MS 2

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

    do {
        clock_gettime(CLOCK_MONOTONIC, &now);
    } while (to_ns(now) - to_ns(start) < WORK_MS * 1000000LL);
}

int main(void)
{
    struct timespec initial;
    clock_gettime(CLOCK_MONOTONIC, &initial);

    int64_t start_time = to_ns(initial);
    int64_t period_ns = PERIOD_MS * 1000000LL;
    int64_t deadline_ns = DEADLINE_MS * 1000000LL;

    printf("DeadlineShield: Periodic Task Started\n");
    printf("Period: %d ms | Deadline: %d ms\n\n",
           PERIOD_MS, DEADLINE_MS);

    for (int i = 0; i < TOTAL_CYCLES; i++) {

        int64_t release_ns = start_time + (i * period_ns);

        struct timespec release_time = from_ns(release_ns);

        /* Wait until the scheduled release time */
        int rc;
        do {
            rc = clock_nanosleep(
                CLOCK_MONOTONIC,
                TIMER_ABSTIME,
                &release_time,
                NULL
            );
        } while (rc == EINTR);

        struct timespec actual_start;
        clock_gettime(CLOCK_MONOTONIC, &actual_start);

        /* Simulate workload */
        simulate_work();

        struct timespec finish;
        clock_gettime(CLOCK_MONOTONIC, &finish);

        int64_t start_latency = to_ns(actual_start) - release_ns;
        int64_t response_time = to_ns(finish) - release_ns;

        int missed = response_time > deadline_ns;

        printf(
            "Cycle %02d | Start latency: %6.3f ms | "
            "Response: %6.3f ms |Finish time: %6.3f ms | Deadline: %s\n",
            i + 1,
            start_latency / 1000000.0,
            response_time / 1000000.0,
			finish,
            missed ? "MISSED" : "MET"
        );

        fflush(stdout);
    }

    printf("\nPeriodic Task Completed.\n");

    return 0;
}
