#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <errno.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <time.h>
#include <signal.h>
#include <string.h>

#include "ds_common.h"

/*
 * DeadlineShield - Braking Workload
 *
 * Responsibilities:
 * 1. Calculate theoretical stopping distance.
 * 2. Calculate required braking deceleration.
 * 3. Determine whether emergency braking is necessary.
 * 4. Determine whether the vehicle can stop
 *    within the available obstacle distance.
 *
 * This is a simulation workload.
 * It does not directly control physical brakes.
 */

/* =========================================
   CONFIGURATION
   ========================================= */

#define BRAKE_SAFETY_MARGIN_M    5.0

/* =========================================
   BRAKING INPUT
   ========================================= */

typedef struct {
    double speed_mps;
    double obstacle_distance_m;
    double available_deceleration_mps2;

    uint64_t sequence_number;

} brake_input_t;

/* =========================================
   BRAKING OUTPUT
   ========================================= */

typedef struct {
    double stopping_distance_m;
    double required_deceleration_mps2;

    int emergency_braking_required;
    int safe_to_stop;

    uint64_t sequence_number;

} brake_output_t;

/* =========================================
   INPUT VALIDATION
   ========================================= */

static int validate_input(const brake_input_t *input)
{
    if (input == NULL)
        return -1;

    if (!isfinite(input->speed_mps) ||
        !isfinite(input->obstacle_distance_m) ||
        !isfinite(input->available_deceleration_mps2))
        return -1;

    if (input->speed_mps < 0.0)
        return -1;

    if (input->obstacle_distance_m <= 0.0)
        return -1;

    if (input->available_deceleration_mps2 <= 0.0)
        return -1;

    return 0;
}

/* =========================================
   BRAKING CALCULATION
   ========================================= */

static int calculate_braking(
    const brake_input_t *input,
    brake_output_t *output)
{
    if (output == NULL || validate_input(input) != 0)
        return -1;

    double speed = input->speed_mps;

    double distance = input->obstacle_distance_m;

    double deceleration =
        input->available_deceleration_mps2;

    /*
     * Theoretical stopping distance:
     *
     * d = v² / 2a
     */

    output->stopping_distance_m =
        (speed * speed) / (2.0 * deceleration);

    /*
     * Required deceleration to stop
     * within the available distance:
     *
     * a = v² / 2d
     */

    output->required_deceleration_mps2 =
        (speed * speed) / (2.0 * distance);

    /*
     * Can the vehicle theoretically stop
     * before reaching the obstacle?
     */

    output->safe_to_stop =
        (output->stopping_distance_m <= distance);

    /*
     * Emergency braking threshold.
     *
     * We include a 5-metre safety margin.
     */

    output->emergency_braking_required =
        (output->stopping_distance_m +
         BRAKE_SAFETY_MARGIN_M >= distance);

    output->sequence_number =
        input->sequence_number;

    return 0;
}

/* =========================================
   RESULT DISPLAY
   ========================================= */

static void display_result(
    const brake_input_t *input,
    const brake_output_t *output)
{
    printf("\n");
    printf("========================================\n");
    printf(" DeadlineShield - Braking Workload\n");
    printf("========================================\n");

    printf("\nINPUT STATE\n");

    printf("Vehicle speed          : %.2f m/s\n",
           input->speed_mps);

    printf("Obstacle distance      : %.2f m\n",
           input->obstacle_distance_m);

    printf("Available deceleration : %.2f m/s2\n",
           input->available_deceleration_mps2);

    printf("Sequence number        : %llu\n",
           (unsigned long long)input->sequence_number);

    printf("\nBRAKING ANALYSIS\n");

    printf("Stopping distance      : %.2f m\n",
           output->stopping_distance_m);

    printf("Required deceleration  : %.2f m/s2\n",
           output->required_deceleration_mps2);

    printf("Safety margin          : %.2f m\n",
           BRAKE_SAFETY_MARGIN_M);

    printf("\nDECISION\n");

    printf("Emergency braking      : %s\n",
           output->emergency_braking_required
           ? "REQUIRED" : "NOT REQUIRED");

    printf("Can stop before obstacle: %s\n",
           output->safe_to_stop
           ? "YES" : "NO");

    printf("\n========================================\n");
}

/* =========================================
   PERIODIC WORKLOAD CONFIGURATION
   ========================================= */

#define BRAKE_PERIOD_MS 100
#define NS_PER_MS       1000000LL

static volatile sig_atomic_t running = 1;

static void handle_signal(int signal_number)
{
    (void)signal_number;
    running = 0;
}

/* Get elapsed time in milliseconds. */

static double elapsed_ms(
    struct timespec start,
    struct timespec end)
{
    double seconds = (double)(end.tv_sec - start.tv_sec);

    double nanoseconds =
        (double)(end.tv_nsec - start.tv_nsec);

    return seconds * 1000.0 + nanoseconds / 1000000.0;
}

/* Add milliseconds to a timespec. */

static struct timespec add_ms(
    struct timespec time,
    long milliseconds)
{
    time.tv_nsec += milliseconds * NS_PER_MS;

    while (time.tv_nsec >= 1000000000L) {
        time.tv_nsec -= 1000000000L;
        time.tv_sec++;
    }

    return time;
}

/* Sleep until an absolute monotonic deadline. */

static void sleep_until(struct timespec deadline)
{
    struct timespec now;
    struct timespec remaining;

    while (running) {

        clock_gettime(CLOCK_MONOTONIC, &now);

        if (now.tv_sec > deadline.tv_sec ||
            (now.tv_sec == deadline.tv_sec &&
             now.tv_nsec >= deadline.tv_nsec)) {
            break;
        }

        remaining.tv_sec = deadline.tv_sec - now.tv_sec;
        remaining.tv_nsec = deadline.tv_nsec - now.tv_nsec;

        if (remaining.tv_nsec < 0) {
            remaining.tv_nsec += 1000000000L;
            remaining.tv_sec--;
        }

        if (nanosleep(&remaining, NULL) == -1) {
            if (errno != EINTR) {
                perror("[ BRAKE ] nanosleep failed");
                running = 0;
            }
        }
    }
}
/* =========================================
   MAIN - PERIODIC IPC CLIENT
   ========================================= */

int main(void)
{
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    printf("\n========================================\n");
    printf(" DeadlineShield - Periodic Braking\n");
    printf("========================================\n");

    printf("[ BRAKE ] Period: %d ms\n", BRAKE_PERIOD_MS);


    /* Connect to vehicle plant. */

    int coid = name_open(DS_CHANNEL_NAME, 0);

    if (coid == -1) {
        perror("[ BRAKE ] name_open failed");
        return EXIT_FAILURE;
    }

    printf("[ BRAKE ] Connected to vehicle plant.\n");
    printf("[ BRAKE ] Periodic execution started.\n\n");


    ds_vehicle_request_t request = {
        .type = DS_MSG_GET_VEHICLE_STATE
    };

    ds_vehicle_response_t response;

    unsigned long cycle_count = 0;
    unsigned long deadline_misses = 0;
    unsigned long failed_cycles = 0;

    double total_execution_ms = 0.0;
    double max_execution_ms = 0.0;


    while (running) {

        struct timespec cycle_start;
        struct timespec cycle_end;

        clock_gettime(CLOCK_MONOTONIC, &cycle_start);

        memset(&response, 0, sizeof(response));


        /* Request current vehicle state. */

        int send_status = MsgSend(
            coid,
            &request,
            sizeof(request),
            &response,
            sizeof(response)
        );

        if (send_status == -1) {

            perror("[ BRAKE ] MsgSend failed");

            failed_cycles++;
            break;
        }


        /* Validate plant response. */

        if (response.status != DS_STATUS_OK) {

            fprintf(stderr,
                    "[ BRAKE ] Invalid plant response.\n");

            failed_cycles++;
            break;
        }


        /* Convert received state into braking input. */

        brake_input_t input = {
            .speed_mps = response.state.speed_mps,

            .obstacle_distance_m =
                response.state.distance_to_obstacle_m,

            .available_deceleration_mps2 =
                response.state.braking_deceleration_mps2,

            .sequence_number =
                response.state.sequence_number
        };


        /* Execute braking calculation. */

        brake_output_t output = {0};

        if (calculate_braking(&input, &output) != 0) {

            fprintf(stderr,
                    "[ BRAKE ] Braking calculation failed.\n");

            failed_cycles++;
            break;
        }


        /* Measure execution time. */

        clock_gettime(CLOCK_MONOTONIC, &cycle_end);

        double execution_ms =
            elapsed_ms(cycle_start, cycle_end);

        cycle_count++;

        total_execution_ms += execution_ms;

        if (execution_ms > max_execution_ms) {
            max_execution_ms = execution_ms;
        }


        /* Check deadline. */

        int deadline_missed =
            (execution_ms > BRAKE_PERIOD_MS);

        if (deadline_missed) {
            deadline_misses++;
        }


        /* Display cycle results. */

        printf(
            "[BRAKE] Cycle: %lu | Seq: %llu | "
            "Speed: %.2f m/s | Stop: %.2f m | "
            "Emergency: %s | Exec: %.3f ms | %s\n",

            cycle_count,

            (unsigned long long)input.sequence_number,

            input.speed_mps,

            output.stopping_distance_m,

            output.emergency_braking_required
                ? "YES" : "NO",

            execution_ms,

            deadline_missed
                ? "DEADLINE MISS" : "ON TIME"
        );


        /* Print statistics every 10 cycles. */

        if (cycle_count % 10 == 0) {

            printf("\n--- BRAKING WORKLOAD STATISTICS ---\n");

            printf("Cycles completed : %lu\n", cycle_count);

            printf("Deadline misses  : %lu\n", deadline_misses);

            printf("Failed cycles    : %lu\n", failed_cycles);

            printf("Average execution: %.3f ms\n",
                   total_execution_ms / cycle_count);

            printf("Maximum execution: %.3f ms\n",
                   max_execution_ms);

            printf("-----------------------------------\n\n");
        }


        /*
         * Maintain a 100 ms release period.
         *
         * If execution takes longer than the period,
         * the next cycle starts immediately.
         */

        struct timespec next_release =
            add_ms(cycle_start, BRAKE_PERIOD_MS);

        sleep_until(next_release);
    }


    /* Final statistics. */

    printf("\n========================================\n");
    printf(" BRAKING WORKLOAD TERMINATED\n");
    printf("========================================\n");

    printf("Total cycles      : %lu\n", cycle_count);

    printf("Deadline misses   : %lu\n", deadline_misses);

    printf("Failed cycles     : %lu\n", failed_cycles);

    if (cycle_count > 0) {

        printf("Average execution : %.3f ms\n",
               total_execution_ms / cycle_count);

        printf("Maximum execution : %.3f ms\n",
               max_execution_ms);
    }

    printf("========================================\n");


    name_close(coid);

    return EXIT_SUCCESS;
}
