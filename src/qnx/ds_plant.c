#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <pthread.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <string.h>
#include <unistd.h>

#include "ds_common.h"

/*
 * DeadlineShield
 * BMW 3-Series reference parameterisation
 * CommonRoad Dynamic Bicycle Model
 *
 * Model: Linear tyre model with longitudinal load transfer
 * Numerical integration: Fourth-order Runge-Kutta
 *
 * This is a research simulation, not a certified vehicle controller.
 */

/* -------------------------------------------------
   Vehicle parameters
   ------------------------------------------------- */

#define VEHICLE_MASS        1093.0
#define YAW_INERTIA         1791.0

#define LF                  1.156
#define LR                  1.422
#define WHEELBASE           (LF + LR)

#define C_F                 (20.89 * 1.048)
#define C_R                 (20.89 * 1.048)

#define COG_HEIGHT          0.574
#define GRAVITY             9.81

#define MAX_LONG_ACCEL      11.5
#define MAX_LAT_ACCEL       11.5

#define MAX_STEERING_ANGLE  1.066
#define MAX_STEERING_RATE   0.4

#define SIMULATION_DT       0.01
#define SIMULATION_STEPS    1000

/* -------------------------------------------------
   Vehicle state
   ------------------------------------------------- */

typedef struct {
    double x;
    double y;

    double vx;
    double vy;

    double psi;
    double yaw_rate;

    double steering_angle;

} vehicle_state_t;

/* -------------------------------------------------
   Driver/control inputs
   ------------------------------------------------- */

typedef struct {
    double acceleration;
    double steering_rate;

} vehicle_input_t;

/* -------------------------------------------------
   Vehicle parameters
   ------------------------------------------------- */

typedef struct {
    double mass;
    double yaw_inertia;

    double lf;
    double lr;
    double wheelbase;

    double cog_height;

    double front_cornering;
    double rear_cornering;

} vehicle_parameters_t;

/* -------------------------------------------------
   Model derivatives
   ------------------------------------------------- */

typedef struct {
    vehicle_state_t state;
    double lateral_acceleration;

} vehicle_derivative_t;

/* =========================================
   IPC SERVER - SHARED VEHICLE STATE
   ========================================= */

/* Latest vehicle state available to other processes */
static ds_vehicle_state_t shared_vehicle_state;

/* Protects shared_vehicle_state from concurrent access */
static pthread_mutex_t state_mutex = PTHREAD_MUTEX_INITIALIZER;

/* QNX named-channel attachment */
static name_attach_t *plant_attachment = NULL;

/* -------------------------------------------------
   Vehicle parameter initialisation
   ------------------------------------------------- */

static const vehicle_parameters_t vehicle_parameters = {
    .mass = VEHICLE_MASS,
    .yaw_inertia = YAW_INERTIA,

    .lf = LF,
    .lr = LR,
    .wheelbase = WHEELBASE,

    .cog_height = COG_HEIGHT,

    .front_cornering = C_F,
    .rear_cornering = C_R
};

/* -------------------------------------------------
   Input validation
   ------------------------------------------------- */

static double clamp(double value, double minimum, double maximum)
{
    if (value < minimum)
        return minimum;

    if (value > maximum)
        return maximum;

    return value;
}

/* -------------------------------------------------
   Vehicle dynamics equations
   ------------------------------------------------- */

static int calculate_derivatives(
    const vehicle_state_t *state,
    const vehicle_input_t *input,
    vehicle_derivative_t *derivative)
{
    const vehicle_parameters_t *p = &vehicle_parameters;

    double vx = state->vx;
    double vy = state->vy;
    double yaw_rate = state->yaw_rate;
    double steering = state->steering_angle;

    double acceleration = input->acceleration;

    /*
     * The dynamic bicycle tyre equations become
     * singular as longitudinal velocity approaches zero.
     * This implementation is validated only above 1 m/s.
     */

    if (vx <= 1.0)
        return -1;

    /* Front and rear tyre slip angles */

    double alpha_front =
        atan2(vy + p->lf * yaw_rate, vx) - steering;

    double alpha_rear =
        atan2(vy - p->lr * yaw_rate, vx);

    /* Longitudinal load transfer */

    double normal_front =
        (p->mass * GRAVITY * p->lr
        - p->mass * acceleration * p->cog_height)
        / p->wheelbase;

    double normal_rear =
        (p->mass * GRAVITY * p->lf
        + p->mass * acceleration * p->cog_height)
        / p->wheelbase;

    /*
     * Negative normal loads are physically invalid
     * for this simplified tyre model.
     */

    if (normal_front <= 0.0 || normal_rear <= 0.0)
        return -1;

    /* Lateral tyre forces */

    double force_front =
        -p->front_cornering * alpha_front * normal_front;

    double force_rear =
        -p->rear_cornering * alpha_rear * normal_rear;

    /* Global position derivatives */

    derivative->state.x =
        vx * cos(state->psi) - vy * sin(state->psi);

    derivative->state.y =
        vx * sin(state->psi) + vy * cos(state->psi);

    /* Longitudinal dynamics */

    derivative->state.vx =
        yaw_rate * vy
        + acceleration
        - (force_front * sin(steering)) / p->mass;

    /* Lateral dynamics */

    derivative->state.vy =
        -yaw_rate * vx
        + (force_front * cos(steering) + force_rear)
        / p->mass;

    /* Body-frame lateral acceleration */

    derivative->lateral_acceleration =
        derivative->state.vy + yaw_rate * vx;

    /* Heading dynamics */

    derivative->state.psi = yaw_rate;

    /* Yaw dynamics */

    derivative->state.yaw_rate =
        (p->lf * force_front * cos(steering)
        - p->lr * force_rear)
        / p->yaw_inertia;

    /* Steering dynamics */

    derivative->state.steering_angle =
        input->steering_rate;

    return 0;
}

/* -------------------------------------------------
   State arithmetic for RK4
   ------------------------------------------------- */

static vehicle_state_t add_scaled(
    vehicle_state_t state,
    vehicle_derivative_t derivative,
    double scale)
{
    state.x += derivative.state.x * scale;
    state.y += derivative.state.y * scale;

    state.vx += derivative.state.vx * scale;
    state.vy += derivative.state.vy * scale;

    state.psi += derivative.state.psi * scale;
    state.yaw_rate += derivative.state.yaw_rate * scale;

    state.steering_angle +=
        derivative.state.steering_angle * scale;

    return state;
}

/* -------------------------------------------------
   Fourth-order Runge-Kutta integration
   ------------------------------------------------- */

static int integrate_vehicle(
    vehicle_state_t *state,
    const vehicle_input_t *input,
    double dt)
{
    vehicle_derivative_t k1, k2, k3, k4;

    vehicle_state_t temporary;

    if (calculate_derivatives(state, input, &k1) != 0)
        return -1;

    temporary = add_scaled(*state, k1, dt * 0.5);

    if (calculate_derivatives(&temporary, input, &k2) != 0)
        return -1;

    temporary = add_scaled(*state, k2, dt * 0.5);

    if (calculate_derivatives(&temporary, input, &k3) != 0)
        return -1;

    temporary = add_scaled(*state, k3, dt);

    if (calculate_derivatives(&temporary, input, &k4) != 0)
        return -1;

    /* RK4 weighted integration */

    state->x += dt / 6.0 *
        (k1.state.x + 2 * k2.state.x
        + 2 * k3.state.x + k4.state.x);

    state->y += dt / 6.0 *
        (k1.state.y + 2 * k2.state.y
        + 2 * k3.state.y + k4.state.y);

    state->vx += dt / 6.0 *
        (k1.state.vx + 2 * k2.state.vx
        + 2 * k3.state.vx + k4.state.vx);

    state->vy += dt / 6.0 *
        (k1.state.vy + 2 * k2.state.vy
        + 2 * k3.state.vy + k4.state.vy);

    state->psi += dt / 6.0 *
        (k1.state.psi + 2 * k2.state.psi
        + 2 * k3.state.psi + k4.state.psi);

    state->yaw_rate += dt / 6.0 *
        (k1.state.yaw_rate + 2 * k2.state.yaw_rate
        + 2 * k3.state.yaw_rate + k4.state.yaw_rate);

    state->steering_angle += dt / 6.0 *
        (k1.state.steering_angle
        + 2 * k2.state.steering_angle
        + 2 * k3.state.steering_angle
        + k4.state.steering_angle);

    /* Enforce physical state constraints */

    state->vx = clamp(state->vx, 1.0, 50.8);

    state->steering_angle =
        clamp(state->steering_angle,
              -MAX_STEERING_ANGLE,
              MAX_STEERING_ANGLE);

    if (!isfinite(state->x) ||
        !isfinite(state->y) ||
        !isfinite(state->vx) ||
        !isfinite(state->vy) ||
        !isfinite(state->psi) ||
        !isfinite(state->yaw_rate) ||
        !isfinite(state->steering_angle))
        return -1;

    return 0;
}

/* -------------------------------------------------
   Demonstration driver scenario
   ------------------------------------------------- */

static vehicle_input_t generate_input(double time_seconds)
{
    vehicle_input_t input = {0};

    /*
     * Controlled S-shaped steering manoeuvre.
     *
     * 0-2 s: Straight driving
     * 2-3 s: Steer left
     * 3-4 s: Hold left steering
     * 4-5 s: Countersteer right
     * 5-6 s: Hold right steering
     * 6-7 s: Return steering to zero
     * 7-10 s: Stabilisation
     */

    if (time_seconds >= 2.0 && time_seconds < 3.0) {
        input.steering_rate = -0.05;
    }
    else if (time_seconds >= 3.0 && time_seconds < 4.0) {
        input.steering_rate = 0.0;
    }
    else if (time_seconds >= 4.0 && time_seconds < 5.0) {
        input.steering_rate = 0.10;
    }
    else if (time_seconds >= 5.0 && time_seconds < 6.0) {
        input.steering_rate = 0.0;
    }
    else if (time_seconds >= 6.0 && time_seconds < 7.0) {
        input.steering_rate = -0.05;
    }

    input.acceleration = 0.0;

    input.acceleration =
        clamp(input.acceleration,
              -MAX_LONG_ACCEL,
              MAX_LONG_ACCEL);

    input.steering_rate =
        clamp(input.steering_rate,
              -MAX_STEERING_RATE,
              MAX_STEERING_RATE);

    return input;
}

/* =========================================
   QNX IPC SERVER
   ========================================= */

static void *ipc_server(void *arg)
{
    (void)arg;

    ds_vehicle_request_t request;
    ds_vehicle_response_t response;

    printf("[PLANT] IPC server started.\n");

    while (1)
    {
        int rcvid;

        /*
         * Wait for a message from another process.
         */
        rcvid = MsgReceive(
            plant_attachment->chid,
            &request,
            sizeof(request),
            NULL
        );

        if (rcvid == -1)
        {
            if (errno == EINTR)
                continue;

            perror("[PLANT] MsgReceive failed");
            break;
        }

        /*
         * Ignore pulses for this initial implementation.
         */
        if (rcvid == 0)
            continue;

        memset(&response, 0, sizeof(response));

        /*
         * Process the incoming request.
         */
        if (request.type == DS_MSG_GET_VEHICLE_STATE)
        {
            pthread_mutex_lock(&state_mutex);

            response.state = shared_vehicle_state;

            pthread_mutex_unlock(&state_mutex);

            response.status = DS_STATUS_OK;

            printf(
                "[PLANT] Vehicle state requested. Sequence: %llu\n",
                (unsigned long long)response.state.sequence_number
            );
        }
        else
        {
            response.status = DS_STATUS_ERROR;
        }

        /*
         * Reply to the requesting process.
         */
        if (MsgReply(
                rcvid,
                0,
                &response,
                sizeof(response)
            ) == -1)
        {
            perror("[PLANT] MsgReply failed");
        }
    }

    return NULL;
}

static void sleep_until(const struct timespec *deadline)
{
    struct timespec now;
    struct timespec remaining;

    while (1)
    {
        clock_gettime(CLOCK_MONOTONIC, &now);

        remaining.tv_sec = deadline->tv_sec - now.tv_sec;
        remaining.tv_nsec = deadline->tv_nsec - now.tv_nsec;

        if (remaining.tv_nsec < 0)
        {
            remaining.tv_sec--;
            remaining.tv_nsec += 1000000000L;
        }

        if (remaining.tv_sec < 0 ||
            (remaining.tv_sec == 0 && remaining.tv_nsec <= 0))
        {
            return;
        }

        if (nanosleep(&remaining, NULL) == -1 && errno != EINTR)
        {
            return;
        }
    }
}

/* =========================================
   MAIN SIMULATION + QNX IPC SERVER
   ========================================= */

int main(void)
{
    /* -------------------------------------
       1. INITIALISE VEHICLE STATE
       ------------------------------------- */

    vehicle_state_t vehicle = {
        .x = 0.0,
        .y = 0.0,

        .vx = 20.0,
        .vy = 0.0,

        .psi = 0.0,
        .yaw_rate = 0.0,

        .steering_angle = 0.0
    };


    /* -------------------------------------
       2. INITIALISE SHARED VEHICLE STATE
       ------------------------------------- */

    pthread_mutex_lock(&state_mutex);

    /* Vehicle position */
    shared_vehicle_state.x_m = vehicle.x;
    shared_vehicle_state.y_m = vehicle.y;

    /* Vehicle velocity */
    shared_vehicle_state.speed_mps = vehicle.vx;
    shared_vehicle_state.lateral_velocity_mps = vehicle.vy;

    /* Vehicle orientation */
    shared_vehicle_state.heading_rad = vehicle.psi;
    shared_vehicle_state.yaw_rate_radps = vehicle.yaw_rate;
    shared_vehicle_state.steering_angle_rad =
        vehicle.steering_angle;

    /* Vehicle dynamics */
    shared_vehicle_state.lateral_acceleration_mps2 = 0.0;

    /* Braking environment */
    shared_vehicle_state.distance_to_obstacle_m = 40.0;
    shared_vehicle_state.braking_deceleration_mps2 = 8.0;

    /* Measurement sequence */
    shared_vehicle_state.sequence_number = 0;

    pthread_mutex_unlock(&state_mutex);


    /* -------------------------------------
       3. REGISTER QNX IPC CHANNEL
       ------------------------------------- */

    plant_attachment = name_attach(
        NULL,
        DS_CHANNEL_NAME,
        0
    );

    if (plant_attachment == NULL)
    {
        perror("[PLANT] name_attach failed");
        return EXIT_FAILURE;
    }

    printf("[PLANT] IPC service registered: %s\n",
           DS_CHANNEL_NAME);


    /* -------------------------------------
       4. CREATE IPC SERVER THREAD
       ------------------------------------- */

    pthread_t ipc_thread;

    int thread_status = pthread_create(
        &ipc_thread,
        NULL,
        ipc_server,
        NULL
    );

    if (thread_status != 0)
    {
        fprintf(stderr,
                "[PLANT] pthread_create failed: %s\n",
                strerror(thread_status));

        name_detach(plant_attachment, 0);

        return EXIT_FAILURE;
    }

    printf("[PLANT] IPC server thread created.\n");


    /* -------------------------------------
       5. DISPLAY SIMULATION INFORMATION
       ------------------------------------- */

    printf("\n");
    printf("========================================\n");
    printf(" DeadlineShield - Vehicle Plant\n");
    printf(" Dynamic Bicycle Model\n");
    printf("========================================\n");

    printf("Mass: %.2f kg\n", VEHICLE_MASS);
    printf("Wheelbase: %.3f m\n", WHEELBASE);
    printf("Yaw inertia: %.2f kg m2\n", YAW_INERTIA);

    printf("Simulation step: %.3f seconds\n",
           SIMULATION_DT);

    printf("IPC publication period: 0.100 seconds\n");

    printf("\n");

    printf("Time | X | Y | Speed | Lat.V | Heading | "
           "Yaw Rate | Lat.Accel | Steering\n");

    printf("------------------------------------------------"
           "---------------------------------------------\n");


    /* -------------------------------------
       6. CONTINUOUS SIMULATION LOOP
       ------------------------------------- */

    uint64_t step = 0;

    struct timespec next_release;

    clock_gettime(CLOCK_MONOTONIC, &next_release);

    printf("\n========================================\n");
    printf(" CONTINUOUS VEHICLE SIMULATION STARTED\n");
    printf("========================================\n");

    printf("Integration period     : %.3f seconds\n",
           SIMULATION_DT);

    printf("IPC publication period : 0.100 seconds\n");

    printf("Initial vehicle speed  : %.3f m/s\n",
           vehicle.vx);

    printf("\n");

    while (1)
    {
        /* -------------------------------------
           6.1 SCHEDULE NEXT SIMULATION RELEASE
           ------------------------------------- */

        next_release.tv_nsec +=
            (long)(SIMULATION_DT * 1000000000.0);

        if (next_release.tv_nsec >= 1000000000L)
        {
            next_release.tv_sec++;
            next_release.tv_nsec -= 1000000000L;
        }

        double simulation_time =
            (step + 1) * SIMULATION_DT;


        /* -------------------------------------
           6.2 GENERATE DRIVER INPUT
           ------------------------------------- */

        vehicle_input_t input =
            generate_input((double)step * SIMULATION_DT);


        /* -------------------------------------
           6.3 INTEGRATE VEHICLE DYNAMICS
           ------------------------------------- */

        if (integrate_vehicle(
                &vehicle,
                &input,
                SIMULATION_DT) != 0)
        {
            fprintf(stderr,
                    "[PLANT] Vehicle model became invalid "
                    "at step %llu\n",
                    (unsigned long long)step);

            break;
        }


        /* -------------------------------------
           6.4 PUBLISH COMPLETE VEHICLE STATE
               EVERY 100 ms
           ------------------------------------- */

        if ((step + 1) % 10 == 0)
        {
            vehicle_derivative_t measurement;

            if (calculate_derivatives(
                    &vehicle,
                    &input,
                    &measurement) != 0)
            {
                fprintf(stderr,
                        "[PLANT] Measurement calculation failed.\n");

                break;
            }

            pthread_mutex_lock(&state_mutex);

            /* Vehicle position */
            shared_vehicle_state.x_m = vehicle.x;
            shared_vehicle_state.y_m = vehicle.y;

            /* Vehicle velocity */
            shared_vehicle_state.speed_mps = vehicle.vx;
            shared_vehicle_state.lateral_velocity_mps = vehicle.vy;

            /* Vehicle orientation */
            shared_vehicle_state.heading_rad = vehicle.psi;
            shared_vehicle_state.yaw_rate_radps = vehicle.yaw_rate;
            shared_vehicle_state.steering_angle_rad =
                vehicle.steering_angle;

            /* Vehicle dynamics */
            shared_vehicle_state.lateral_acceleration_mps2 =
                measurement.lateral_acceleration;

            /* Braking environment */
            shared_vehicle_state.distance_to_obstacle_m = 40.0;
            shared_vehicle_state.braking_deceleration_mps2 = 8.0;

            /* Measurement sequence */
            shared_vehicle_state.sequence_number = step + 1;

            pthread_mutex_unlock(&state_mutex);


            /* Display complete telemetry */

            printf(
                "%.2f | %.3f | %.3f | %.3f | %.3f | "
                "%.4f | %.4f | %.3f | %.4f\n",

                simulation_time,
                vehicle.x,
                vehicle.y,
                vehicle.vx,
                vehicle.vy,
                vehicle.psi,
                vehicle.yaw_rate,
                measurement.lateral_acceleration,
                vehicle.steering_angle
            );

            fflush(stdout);
        }


        /* -------------------------------------
           6.5 ADVANCE SIMULATION STEP
           ------------------------------------- */

        step++;


        /* -------------------------------------
           6.6 MAINTAIN 10 ms SIMULATION PERIOD
           ------------------------------------- */

        sleep_until(&next_release);
    }


    /* -------------------------------------
       7. SIMULATION SHUTDOWN
       ------------------------------------- */

    printf("\n========================================\n");
    printf(" VEHICLE SIMULATION STOPPED\n");
    printf("========================================\n");

    printf("Total integration steps : %llu\n",
           (unsigned long long)step);

    printf("Final simulation time   : %.2f seconds\n",
           step * SIMULATION_DT);

    printf("Final vehicle position  : X = %.3f m, Y = %.3f m\n",
           vehicle.x,
           vehicle.y);

    printf("Final vehicle speed     : %.3f m/s\n",
           vehicle.vx);

    printf("Final heading           : %.4f rad\n",
           vehicle.psi);

    printf("Final yaw rate          : %.4f rad/s\n",
           vehicle.yaw_rate);

    printf("Final steering angle    : %.4f rad\n",
           vehicle.steering_angle);

    printf("[PLANT] Detaching IPC service...\n");

    name_detach(plant_attachment, 0);

    printf("[PLANT] Shutdown complete.\n");

    return EXIT_SUCCESS;
}
