#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <time.h>

#include <sys/neutrino.h>
#include <sys/dispatch.h>

#include "ds_common.h"
#include "ds_sched.h"
#include "ds_metrics.h"

/* ---------------------------------------------------------
   CONFIGURATION
   --------------------------------------------------------- */

#define STABILITY_PERIOD_MS       100

/*
 * Initial demonstration thresholds.
 * These are configurable experimental values,
 * NOT certified vehicle safety limits.
 */

#define MAX_LATERAL_ACCEL_MPS2    3.0
#define MAX_YAW_RATE_RADPS        0.5
#define MAX_LATERAL_VEL_MPS       1.5
#define MAX_STEERING_ANGLE_RAD    0.35

#define WARNING_SCORE             60.0
#define CRITICAL_SCORE            85.0

/* ---------------------------------------------------------
   DATA STRUCTURES
   --------------------------------------------------------- */

typedef enum {
    STABILITY_NORMAL = 0,
    STABILITY_WARNING,
    STABILITY_CRITICAL
} stability_status_t;

typedef struct {
    double severity_score;
    stability_status_t status;
} stability_result_t;

typedef struct {
    uint64_t cycles;
    uint64_t failed_cycles;
    uint64_t missed_cycles;

    double total_execution_ms;
    double max_execution_ms;
} stability_statistics_t;

/* ---------------------------------------------------------
   GLOBAL STATE
   --------------------------------------------------------- */

static volatile sig_atomic_t running = 1;

static stability_statistics_t statistics = {0};

/* ---------------------------------------------------------
   SIGNAL HANDLING
   --------------------------------------------------------- */

static void handle_signal(int signal_number)
{
    (void)signal_number;
    running = 0;
}

/* ---------------------------------------------------------
   TIME UTILITIES
   --------------------------------------------------------- */

static double elapsed_ms(
    const struct timespec *start,
    const struct timespec *end)
{
    double seconds =
        (double)(end->tv_sec - start->tv_sec);

    double nanoseconds =
        (double)(end->tv_nsec - start->tv_nsec);

    return seconds * 1000.0 +
           nanoseconds / 1000000.0;
}

static int64_t monotonic_ns(const struct timespec *t)
{
    return (int64_t)t->tv_sec * 1000000000LL + t->tv_nsec;
}

static void sleep_until(const struct timespec *deadline)
{
    while (running) {
        int result = clock_nanosleep(
            CLOCK_MONOTONIC,
            TIMER_ABSTIME,
            deadline,
            NULL
        );

        if (result == 0)
            break;

        if (result != EINTR)
            break;
    }
}

/* ---------------------------------------------------------
   STABILITY ANALYSIS
   --------------------------------------------------------- */

static stability_result_t evaluate_stability(
    const ds_vehicle_state_t *state)
{
    stability_result_t result;

    /* Report interpreted metrics, rather than allowing steering input alone
       to imply instability. Friction capability is estimated from the
       published friction-limited braking deceleration; beta threshold is an
       illustrative 0.12 rad and needs vehicle-specific validation. */
    double mu_g = fmax(0.5, state->braking_deceleration_mps2);
    double lateral_utilization = fabs(state->lateral_acceleration_mps2) / mu_g;
    double sideslip = atan2(state->lateral_velocity_mps,
                            fmax(0.1, state->speed_mps));
    double sideslip_ratio = fabs(sideslip) / 0.12;
    double maximum_ratio = fmax(lateral_utilization, sideslip_ratio);

    result.severity_score = maximum_ratio * 100.0;

    if (maximum_ratio >= 0.90) {
        result.status = STABILITY_CRITICAL;
    }
    else if (maximum_ratio >= 0.70) {
        result.status = STABILITY_WARNING;
    }
    else {
        result.status = STABILITY_NORMAL;
    }

    return result;
}

/* ---------------------------------------------------------
   STATUS CONVERSION
   --------------------------------------------------------- */

static const char *status_to_string(stability_status_t status)
{
    switch (status) {
        case STABILITY_NORMAL:
            return "NORMAL";

        case STABILITY_WARNING:
            return "WARNING";

        case STABILITY_CRITICAL:
            return "CRITICAL";

        default:
            return "UNKNOWN";
    }
}

/* ---------------------------------------------------------
   STATISTICS
   --------------------------------------------------------- */

static void update_statistics(
    double execution_ms,
    int failed,
    int missed)
{
    statistics.cycles++;

    if (failed)
        statistics.failed_cycles++;

    if (missed)
        statistics.missed_cycles++;

    statistics.total_execution_ms += execution_ms;

    if (execution_ms > statistics.max_execution_ms)
        statistics.max_execution_ms = execution_ms;
}

static void print_statistics(void)
{
    double average = 0.0;

    if (statistics.cycles > 0) {
        average =
            statistics.total_execution_ms /
            (double)statistics.cycles;
    }

    printf("\n========== STABILITY STATISTICS ==========\n");

    printf("Cycles completed       : %llu\n",
           (unsigned long long)statistics.cycles);

    printf("Failed cycles          : %llu\n",
           (unsigned long long)statistics.failed_cycles);

    printf("Execution overruns     : %llu\n",
           (unsigned long long)statistics.missed_cycles);

    printf("Average execution time : %.3f ms\n", average);

    printf("Maximum execution time : %.3f ms\n",
           statistics.max_execution_ms);

    printf("===========================================\n");
}

/* ---------------------------------------------------------
   MAIN
   --------------------------------------------------------- */

int main(void)
{
    printf("\n========================================\n");
    printf("       DEADLINESHIELD STABILITY         \n");
    printf("========================================\n");

    printf("[STABILITY] Connecting to vehicle plant...\n");

    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);
    (void)ds_sched_configure_current("ds_stability", SCHED_FIFO, 38);

    /*
     * Connect to the plant's named QNX channel.
     */

    int connection_id = name_open(DS_CHANNEL_NAME, 0);

    if (connection_id == -1) {
        perror("[STABILITY] name_open failed");
        return EXIT_FAILURE;
    }

    printf("[STABILITY] Connected successfully.\n");

    struct timespec next_release;

    if (clock_gettime(CLOCK_MONOTONIC, &next_release) == -1) {
        perror("[STABILITY] clock_gettime failed");
        name_close(connection_id);
        return EXIT_FAILURE;
    }

    (void)ds_metrics_start("ds_stability");

    const long period_ns =
        STABILITY_PERIOD_MS * 1000000L;

    printf("[STABILITY] Monitoring period: %d ms\n",
           STABILITY_PERIOD_MS);

    printf("[STABILITY] Monitoring started.\n\n");

    /*
     * Periodic monitoring loop.
     */

    while (running) {

        struct timespec cycle_start;
        struct timespec cycle_end;
        struct timespec cycle_cpu_start;
        struct timespec cycle_cpu_end;
        uint64_t release_ns = ds_metrics_timespec_ns(next_release);

        clock_gettime(CLOCK_MONOTONIC, &cycle_start);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_start);

        ds_vehicle_request_t request;
        ds_vehicle_response_t response;

        memset(&request, 0, sizeof(request));
        memset(&response, 0, sizeof(response));

        request.type = DS_MSG_GET_VEHICLE_STATE;

        int failed = 0;

        /*
         * Request vehicle state from ds_plant.
         */

        struct timespec ipc_start, ipc_end;
        clock_gettime(CLOCK_MONOTONIC, &ipc_start);
        int send_result = MsgSend(
            connection_id,
            &request,
            sizeof(request),
            &response,
            sizeof(response)
        );
        clock_gettime(CLOCK_MONOTONIC, &ipc_end);
        ds_metrics_record_ipc("plant_get_state",
                              ds_metrics_timespec_ns(ipc_start),
                              ds_metrics_timespec_ns(ipc_end),
                              send_result != -1 && response.status == DS_STATUS_OK);

        if (send_result == -1) {

            perror("[STABILITY] MsgSend failed");
            failed = 1;

        }
        else if (response.status != DS_STATUS_OK) {

            printf("[STABILITY] Plant returned an error.\n");
            failed = 1;

        }
        else {

            /*
             * Validate received measurements.
             */

            ds_vehicle_state_t *state = &response.state;

            if (!isfinite(state->lateral_acceleration_mps2) ||
                !isfinite(state->yaw_rate_radps) ||
                !isfinite(state->lateral_velocity_mps) ||
                !isfinite(state->steering_angle_rad)) {

                printf("[STABILITY] Invalid vehicle measurements.\n");
                failed = 1;

            }
            else {

                stability_result_t result =
                    evaluate_stability(state);

                printf(
                    "[STABILITY] Seq: %llu | "
                    "LatAccel: %7.3f | "
                    "YawRate: %7.3f | "
                    "LatVel: %7.3f | "
                    "Steering: %7.3f | "
                    "Score: %6.2f | %s\n",

                    (unsigned long long)state->sequence_number,

                    state->lateral_acceleration_mps2,
                    state->yaw_rate_radps,
                    state->lateral_velocity_mps,
                    state->steering_angle_rad,

                    result.severity_score,
                    status_to_string(result.status)
                );
            }
        }

        clock_gettime(CLOCK_MONOTONIC, &cycle_end);

        double execution_ms =
            elapsed_ms(&cycle_start, &cycle_end);

        /*
         * This currently measures execution duration,
         * not full release-to-completion deadline latency.
         */

        int64_t deadline_ns = (int64_t)next_release.tv_sec * 1000000000LL +
                              next_release.tv_nsec + period_ns;
        int missed = monotonic_ns(&cycle_end) > deadline_ns;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_end);
        ds_metrics_record_task("stability_cycle", release_ns,
                               ds_metrics_timespec_ns(cycle_start),
                               ds_metrics_timespec_ns(cycle_end),
                               (uint64_t)deadline_ns,
                               ds_metrics_timespec_ns(cycle_cpu_start),
                               ds_metrics_timespec_ns(cycle_cpu_end));

        update_statistics(
            execution_ms,
            failed,
            missed
        );

        /*
         * Print a summary every 100 successful or failed cycles.
         */

        if (statistics.cycles % 100 == 0)
            print_statistics();

        /*
         * Advance the next periodic release.
         */

        next_release.tv_nsec += period_ns;

        while (next_release.tv_nsec >= 1000000000L) {
            next_release.tv_nsec -= 1000000000L;
            next_release.tv_sec++;
        }

        while (monotonic_ns(&next_release) <= monotonic_ns(&cycle_end)) {
            next_release.tv_nsec += period_ns;
            while (next_release.tv_nsec >= 1000000000L) {
                next_release.tv_nsec -= 1000000000L;
                next_release.tv_sec++;
            }
        }

        sleep_until(&next_release);
    }

    printf("\n[STABILITY] Shutdown requested.\n");

    print_statistics();

    name_close(connection_id);
    ds_metrics_stop();

    printf("[STABILITY] IPC connection closed.\n");

    return EXIT_SUCCESS;
}
