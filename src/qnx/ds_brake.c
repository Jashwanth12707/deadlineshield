#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <errno.h>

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
   MAIN
   ========================================= */

int main(int argc, char *argv[])
{
    /*
     * Default demonstration scenario.
     *
     * Speed: 20 m/s
     * Obstacle distance: 40 m
     * Available deceleration: 8 m/s2
     *
     * These are demonstration inputs,
     * not measured vehicle specifications.
     */

    brake_input_t input = {
        .speed_mps = 20.0,
        .obstacle_distance_m = 40.0,
        .available_deceleration_mps2 = 8.0,
        .sequence_number = 1
    };

    /*
     * Optional command-line inputs:
     *
     * ds_brake <speed> <distance> <deceleration>
     */

    if (argc == 4) {

        char *endptr;

        errno = 0;
        input.speed_mps = strtod(argv[1], &endptr);

        if (errno != 0 || *endptr != '\0') {
            fprintf(stderr, "Invalid speed input\n");
            return EXIT_FAILURE;
        }

        errno = 0;
        input.obstacle_distance_m = strtod(argv[2], &endptr);

        if (errno != 0 || *endptr != '\0') {
            fprintf(stderr, "Invalid obstacle distance\n");
            return EXIT_FAILURE;
        }

        errno = 0;
        input.available_deceleration_mps2 =
            strtod(argv[3], &endptr);

        if (errno != 0 || *endptr != '\0') {
            fprintf(stderr, "Invalid deceleration input\n");
            return EXIT_FAILURE;
        }
    }
    else if (argc != 1) {

        fprintf(stderr,
                "Usage: ds_brake [speed_mps distance_m deceleration_mps2]\n");

        return EXIT_FAILURE;
    }

    brake_output_t output = {0};

    if (calculate_braking(&input, &output) != 0) {

        fprintf(stderr,
                "Braking calculation failed: invalid input\n");

        return EXIT_FAILURE;
    }

    display_result(&input, &output);

    return EXIT_SUCCESS;
}
