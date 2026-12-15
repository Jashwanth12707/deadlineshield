#include <stdio.h>

#include <stdlib.h>

#include <stdint.h>

#include <math.h>

#include <time.h>

#include <errno.h>
#include <signal.h>

#ifndef DS_HOST_MODEL_TEST
#include <pthread.h>

#include <sys/dispatch.h>

#include <sys/neutrino.h>
#endif

#include <string.h>

#ifndef DS_HOST_MODEL_TEST
#include <unistd.h>
#endif

#include "ds_common.h"
#ifndef DS_HOST_MODEL_TEST
#include "ds_sched.h"
#include "ds_metrics.h"
#endif

/*

 * DeadlineShield

 * Project parameterisation (values have no traceable vehicle provenance)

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

/* Normalized cornering stiffness [1/rad]; multiplying by axle normal load
 * produces an axle stiffness in N/rad. Values are project assumptions. */
#define C_F                 (20.89 * 1.048)

#define C_R                 (20.89 * 1.048)

#define COG_HEIGHT          0.574

#define GRAVITY             9.81

#define MAX_LONG_ACCEL      11.5

#define MAX_LAT_ACCEL       11.5

#define MAX_STEERING_ANGLE  1.066

#define MAX_STEERING_RATE   0.4

#define SIMULATION_DT       0.01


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
   Scenario selection
   ------------------------------------------------- */

typedef enum {
    SCENARIO_NORMAL = 0,
    SCENARIO_LANE_CHANGE,
    SCENARIO_SLALOM,
    SCENARIO_EMERGENCY_BRAKE,
    SCENARIO_BRAKE_AND_TURN,
    SCENARIO_MOVING_OBSTACLE,
    SCENARIO_STEERING_DISTURBANCE,
    SCENARIO_TIRE_BLOWOUT,
    SCENARIO_POTHOLE,
    SCENARIO_SENSOR_NOISE,
    SCENARIO_SENSOR_FAILURE,
    SCENARIO_FRICTION_DROP,
    SCENARIO_OBSTACLE_AVOIDANCE
} scenario_t;

static const char *scenario_name(scenario_t scenario)
{
    switch (scenario) {
        case SCENARIO_NORMAL:          return "NORMAL";
        case SCENARIO_LANE_CHANGE:     return "LANE_CHANGE";
        case SCENARIO_SLALOM:          return "SLALOM";
        case SCENARIO_EMERGENCY_BRAKE: return "EMERGENCY_BRAKE";
        case SCENARIO_BRAKE_AND_TURN:  return "BRAKE_AND_TURN";
        case SCENARIO_MOVING_OBSTACLE: return "MOVING_OBSTACLE";
        case SCENARIO_STEERING_DISTURBANCE: return "STEERING_DISTURBANCE";
        case SCENARIO_TIRE_BLOWOUT: return "TIRE_BLOWOUT";
        case SCENARIO_POTHOLE: return "POTHOLE";
        case SCENARIO_SENSOR_NOISE: return "SENSOR_NOISE";
        case SCENARIO_SENSOR_FAILURE: return "SENSOR_FAILURE";
        case SCENARIO_FRICTION_DROP: return "FRICTION_DROP";
        case SCENARIO_OBSTACLE_AVOIDANCE: return "OBSTACLE_AVOIDANCE";
        default:                       return "UNKNOWN";
    }
}

static int parse_scenario(const char *name, scenario_t *scenario)
{
    if (strcmp(name, "NORMAL") == 0)
        *scenario = SCENARIO_NORMAL;
    else if (strcmp(name, "LANE_CHANGE") == 0)
        *scenario = SCENARIO_LANE_CHANGE;
    else if (strcmp(name, "SLALOM") == 0)
        *scenario = SCENARIO_SLALOM;
    else if (strcmp(name, "EMERGENCY_BRAKE") == 0)
        *scenario = SCENARIO_EMERGENCY_BRAKE;
    else if (strcmp(name, "BRAKE_AND_TURN") == 0)
        *scenario = SCENARIO_BRAKE_AND_TURN;
    else if (strcmp(name, "MOVING_OBSTACLE") == 0)
        *scenario = SCENARIO_MOVING_OBSTACLE;
    else if (strcmp(name, "STEERING_DISTURBANCE") == 0)
        *scenario = SCENARIO_STEERING_DISTURBANCE;
    else if (strcmp(name, "TIRE_BLOWOUT") == 0)
        *scenario = SCENARIO_TIRE_BLOWOUT;
    else if (strcmp(name, "POTHOLE") == 0)
        *scenario = SCENARIO_POTHOLE;
    else if (strcmp(name, "SENSOR_NOISE") == 0)
        *scenario = SCENARIO_SENSOR_NOISE;
    else if (strcmp(name, "SENSOR_FAILURE") == 0)
        *scenario = SCENARIO_SENSOR_FAILURE;
    else if (strcmp(name, "FRICTION_DROP") == 0)
        *scenario = SCENARIO_FRICTION_DROP;
    else if (strcmp(name, "OBSTACLE_AVOIDANCE") == 0)
        *scenario = SCENARIO_OBSTACLE_AVOIDANCE;
    else
        return -1;

    return 0;
}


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

#ifndef DS_HOST_MODEL_TEST
/* =========================================

   IPC SERVER - SHARED VEHICLE STATE

   \========================================= */

/* Latest vehicle state available to other processes */

static ds_vehicle_state_t shared_vehicle_state;

/* Protects shared_vehicle_state from concurrent access */

static pthread_mutex_t state_mutex = PTHREAD_MUTEX_INITIALIZER;

/* QNX named-channel attachment */

static name_attach_t *plant_attachment = NULL;
static volatile sig_atomic_t plant_running = 1;

static void plant_stop_signal(int signal_number)
{
    (void)signal_number;
    plant_running = 0;
}

/* Latest accepted brake command. Protected independently from vehicle state. */
static pthread_mutex_t brake_command_mutex = PTHREAD_MUTEX_INITIALIZER;
static int brake_command_active = 0;
static double brake_command_deceleration_mps2 = 0.0;
static struct timespec brake_command_expiry = {0, 0};
static uint64_t last_brake_command_sequence = 0;
static uint64_t accepted_brake_command_sequence = 0;
static uint64_t reported_brake_command_sequence = 0;
static int accepted_brake_command_status = DS_STATUS_ERROR;
static double accepted_brake_request = 0.0;
static double last_requested_brake_deceleration = 0.0;
static double current_applied_deceleration = 0.0;

static int timespec_is_after(const struct timespec *a,
                             const struct timespec *b)
{
    return (a->tv_sec > b->tv_sec) ||
           (a->tv_sec == b->tv_sec && a->tv_nsec > b->tv_nsec);
}

static struct timespec add_milliseconds(struct timespec value, uint32_t ms)
{
    value.tv_nsec += (long)ms * 1000000L;
    while (value.tv_nsec >= 1000000000L) {
        value.tv_nsec -= 1000000000L;
        value.tv_sec++;
    }
    return value;
}
#endif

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

/* Runtime road friction setting; default represents dry asphalt. */
static double road_friction = 0.95;
static double nominal_road_friction = 0.95;
static double front_tire_health = 1.0;
static double rear_tire_health = 1.0;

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

    if (!isfinite(vx) || !isfinite(vy) || !isfinite(yaw_rate) ||
        !isfinite(steering) || !isfinite(acceleration) ||
        !isfinite(road_friction) || road_friction <= 0.0)
        return -1;

    /* The dynamic tyre equations are ill-conditioned near standstill. Keep a
     * finite kinematic derivative there and blend it smoothly into the
     * dynamic model over 0.5..1.5 m/s. */
    vehicle_derivative_t low_speed;
    const double low_speed_value = fmax(0.0, vx);
    const double target_yaw_rate =
        low_speed_value * tan(steering) / p->wheelbase;
    low_speed.state.x = vx * cos(state->psi) - vy * sin(state->psi);
    low_speed.state.y = vx * sin(state->psi) + vy * cos(state->psi);
    low_speed.state.vx = clamp(acceleration,
                               -road_friction * GRAVITY,
                               road_friction * GRAVITY);
    low_speed.state.vy = (target_yaw_rate * low_speed_value - vy) / 0.20;
    low_speed.state.psi = yaw_rate;
    low_speed.state.yaw_rate = (target_yaw_rate - yaw_rate) / 0.20;
    low_speed.state.steering_angle = input->steering_rate;
    low_speed.lateral_acceleration = low_speed.state.vy + yaw_rate * vx;
    if (vx <= 0.5) {
        *derivative = low_speed;
        return 0;
    }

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

    /*
     * Linear-region lateral tyre forces. The existing cornering
     * coefficients generate the requested forces; the friction-circle
     * constraint below prevents either axle from exceeding its available
     * tyre-road force.
     *
     * Longitudinal acceleration is treated as a net vehicle demand and
     * distributed 60/40 front/rear for the combined-force approximation.
     */
    double force_front =
        -p->front_cornering * front_tire_health * alpha_front * normal_front;

    double force_rear =
        -p->rear_cornering * rear_tire_health * alpha_rear * normal_rear;

    double longitudinal_force_demand = p->mass * fabs(acceleration);
    double longitudinal_front = 0.60 * longitudinal_force_demand;
    double longitudinal_rear = 0.40 * longitudinal_force_demand;

    double front_friction_limit = road_friction * normal_front;
    double rear_friction_limit = road_friction * normal_rear;
    longitudinal_front = fmin(longitudinal_front, front_friction_limit);
    longitudinal_rear = fmin(longitudinal_rear, rear_friction_limit);
    double force_x_front = acceleration < 0.0 ? -longitudinal_front :
                           (acceleration > 0.0 ? longitudinal_front : 0.0);
    double force_x_rear = acceleration < 0.0 ? -longitudinal_rear :
                          (acceleration > 0.0 ? longitudinal_rear : 0.0);

    /* Friction circles use axle force limits shared by longitudinal and
     * lateral demand. */

    double front_lateral_limit_sq =
        front_friction_limit * front_friction_limit
        - longitudinal_front * longitudinal_front;

    double rear_lateral_limit_sq =
        rear_friction_limit * rear_friction_limit
        - longitudinal_rear * longitudinal_rear;

    double front_lateral_limit =
        sqrt(fmax(0.0, front_lateral_limit_sq));

    double rear_lateral_limit =
        sqrt(fmax(0.0, rear_lateral_limit_sq));

    force_front = clamp(force_front,
                        -front_lateral_limit,
                        front_lateral_limit);

    force_rear = clamp(force_rear,
                       -rear_lateral_limit,
                       rear_lateral_limit);

    /* Global position derivatives */

    derivative->state.x =

        vx * cos(state->psi) - vy * sin(state->psi);

    derivative->state.y =

        vx * sin(state->psi) + vy * cos(state->psi);

    /* Longitudinal dynamics */

    /* With no requested axle force and straight travel this model has no
     * propulsion, aerodynamic drag, or rolling resistance: RELEASE therefore
     * means ideal coasting at constant speed, not an implicit engine input. */

    derivative->state.vx =

        yaw_rate * vy

        + (force_x_front * cos(steering) + force_x_rear) / p->mass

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

    if (vx < 1.5) {
        const double dynamic_weight = clamp(vx - 0.5, 0.0, 1.0);
        const double kinematic_weight = 1.0 - dynamic_weight;
        derivative->state.x = kinematic_weight * low_speed.state.x +
                              dynamic_weight * derivative->state.x;
        derivative->state.y = kinematic_weight * low_speed.state.y +
                              dynamic_weight * derivative->state.y;
        derivative->state.vx = kinematic_weight * low_speed.state.vx +
                               dynamic_weight * derivative->state.vx;
        derivative->state.vy = kinematic_weight * low_speed.state.vy +
                               dynamic_weight * derivative->state.vy;
        derivative->state.psi = kinematic_weight * low_speed.state.psi +
                                dynamic_weight * derivative->state.psi;
        derivative->state.yaw_rate = kinematic_weight * low_speed.state.yaw_rate +
                                     dynamic_weight * derivative->state.yaw_rate;
        derivative->state.steering_angle =
            kinematic_weight * low_speed.state.steering_angle +
            dynamic_weight * derivative->state.steering_angle;
        derivative->lateral_acceleration =
            kinematic_weight * low_speed.lateral_acceleration +
            dynamic_weight * derivative->lateral_acceleration;
    }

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

    state->vx = clamp(state->vx, 0.0, 50.8);
    if (state->vx == 0.0 && input->acceleration < 0.0) {
        state->vy = 0.0;
        state->yaw_rate = 0.0;
    }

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

static vehicle_input_t generate_input(scenario_t scenario,
                                      double time_seconds)
{
    vehicle_input_t input = {0};

    switch (scenario) {
        case SCENARIO_NORMAL:
            /* Maintain the initial speed and travel straight. */
            break;

        case SCENARIO_LANE_CHANGE:
            /* State feedback below settles the driver into the next lane. */
            break;

        case SCENARIO_SLALOM:
            /* Alternate steering direction in a repeating pattern. */
            if (time_seconds >= 2.0) {
                int phase = (int)((time_seconds - 2.0) / 1.5);
                input.steering_rate = (phase % 2 == 0) ? 0.08 : -0.08;
            }
            break;

        case SCENARIO_EMERGENCY_BRAKE:
            /* Apply sustained deceleration from t = 2 seconds. */
            if (time_seconds >= 2.0)
                input.acceleration = -6.0;
            break;

        case SCENARIO_BRAKE_AND_TURN:
            if (time_seconds >= 2.0) {
                input.acceleration = -4.0;
                if (time_seconds < 3.0) input.steering_rate = 0.05;
                else if (time_seconds >= 4.0 && time_seconds < 5.0)
                    input.steering_rate = -0.05;
            }
            break;

        case SCENARIO_MOVING_OBSTACLE:
            /* Environment changes the lead vehicle; ds_brake decides whether to brake. */
            break;

        case SCENARIO_STEERING_DISTURBANCE: {
            /* Apply a short steering offset and then remove that offset. */
            const long tick = lround(time_seconds / SIMULATION_DT);
            const long onset = lround(4.0 / SIMULATION_DT);
            const long pulse = lround(0.15 / SIMULATION_DT);
            if (tick >= onset && tick < onset + pulse)
                input.steering_rate = 0.30;
            else if (tick >= onset + pulse && tick < onset + 2 * pulse)
                input.steering_rate = -0.30;
            break;
        }

        case SCENARIO_TIRE_BLOWOUT:
            /* Tire-health change is applied in the simulation loop at t=3 s. */
            if (time_seconds >= 3.0) input.steering_rate = -0.015;
            break;

        case SCENARIO_POTHOLE:
            /* Vertical road event is represented as a brief lateral/yaw impulse. */
            break;

        case SCENARIO_SENSOR_NOISE:
            /* The perturbations are applied to the published sensors. */
            break;

        case SCENARIO_SENSOR_FAILURE:
            /* A separate driver input makes the frozen reading observable. */
            if (time_seconds >= 6.0 && time_seconds < 8.0)
                input.acceleration = -2.0;
            break;

        case SCENARIO_FRICTION_DROP:
            /* Friction is reduced by the simulation loop at t=4 s. */
            if (time_seconds >= 4.0) input.steering_rate = 0.04;
            break;

        case SCENARIO_OBSTACLE_AVOIDANCE:
            /* Steer away from a stationary obstacle, then return to lane. */
            if (time_seconds >= 3.0 && time_seconds < 4.0)
                input.steering_rate = 0.07;
            else if (time_seconds >= 5.0 && time_seconds < 6.0)
                input.steering_rate = -0.07;
            if (time_seconds >= 2.5 && time_seconds < 3.0)
                input.acceleration = -2.0;
            break;
    }

    input.acceleration = clamp(input.acceleration,
                               -MAX_LONG_ACCEL,
                               MAX_LONG_ACCEL);
    input.steering_rate = clamp(input.steering_rate,
                                -MAX_STEERING_RATE,
                                MAX_STEERING_RATE);

    return input;
}

/* Scenario driver follows a 3.5 m adjacent lane. This changes only the driver
 * steering input. The tyre forces and integration remain in the plant model. */
static void lane_change_driver(vehicle_input_t *input,
                               const vehicle_state_t *state, double time_seconds,
                               double target_y)
{
    if (time_seconds < 2.0) return;
    const double target_heading = clamp((target_y - state->y) * 0.08, -0.16, 0.16);
    const double target_steering = clamp(
        1.2 * (target_heading - state->psi) - 0.25 * state->yaw_rate,
        -0.10, 0.10);
    input->steering_rate = clamp(
        3.0 * (target_steering - state->steering_angle),
        -MAX_STEERING_RATE, MAX_STEERING_RATE);
}
/* Local demonstration driver, separate from ds_stability and ds_guard.
 * Steering targets bound each maneuver without altering measured pose. */
static void scenario_driver(scenario_t scenario, vehicle_input_t *input,
                            const vehicle_state_t *state, double time_seconds)
{
    double target_y;
    switch (scenario) {
    case SCENARIO_LANE_CHANGE:
        if (time_seconds < 2.0) return;
        target_y = 3.5;
        break;
    case SCENARIO_BRAKE_AND_TURN:
        if (time_seconds < 2.0) return;
        target_y = 1.0;
        break;
    case SCENARIO_SLALOM:
        if (time_seconds < 2.0) return;
        target_y = 1.25 * sin((time_seconds - 2.0) * 0.65);
        break;
    case SCENARIO_STEERING_DISTURBANCE:
        if (time_seconds < 4.30) return;
        target_y = 0.0;
        break;
    case SCENARIO_POTHOLE:
        if (time_seconds < 4.03) return;
        target_y = 0.0;
        break;
    case SCENARIO_TIRE_BLOWOUT:
        if (time_seconds < 3.0) return;
        target_y = 0.0;
        break;
    case SCENARIO_FRICTION_DROP:
        if (time_seconds < 4.0) return;
        target_y = 1.5;
        break;
    case SCENARIO_OBSTACLE_AVOIDANCE:
        if (time_seconds < 2.0) return;
        /* The stationary obstacle is at x=65 m. Clear it before returning. */
        target_y = state->x < 75.0 ? 3.5 : 0.0;
        break;
    default:
        return;
    }
    lane_change_driver(input, state, time_seconds, target_y);
}

#ifndef DS_HOST_MODEL_TEST
static void *ipc_server(void *arg)
{
    (void)arg;

    union {
        struct _pulse pulse;
        ds_vehicle_request_t state_request;
        ds_brake_command_t brake_command;
    } incoming;

    (void)ds_sched_configure_current("ds_plant_ipc", SCHED_FIFO, 20);
    printf("[PLANT] IPC server started.\n");

    while (plant_running) {
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(plant_attachment->chid,
                               &incoming,
                               sizeof(incoming),
                               &info);

        if (rcvid == -1) {
            if (errno == EINTR && plant_running)
                continue;
            if (!plant_running)
                break;
            perror("[PLANT] MsgReceive failed");
            break;
        }
        if (rcvid == 0) {
            if (incoming.pulse.code == _PULSE_CODE_DISCONNECT)
                ConnectDetach(incoming.pulse.scoid);
            continue;
        }

        int message_type = 0;
        if (info.msglen >= (int)sizeof(int))
            memcpy(&message_type, &incoming, sizeof(message_type));

        if (message_type == DS_MSG_GET_VEHICLE_STATE &&
            info.msglen == (int)sizeof(ds_vehicle_request_t)) {
            ds_vehicle_response_t response;
            memset(&response, 0, sizeof(response));

            pthread_mutex_lock(&state_mutex);
            response.state = shared_vehicle_state;
            pthread_mutex_unlock(&state_mutex);

            response.status = DS_STATUS_OK;
            if (MsgReply(rcvid, 0, &response, sizeof(response)) == -1)
                perror("[PLANT] State MsgReply failed");
        }
        else if (message_type == DS_MSG_APPLY_BRAKE_COMMAND &&
                 info.msglen == (int)sizeof(ds_brake_command_t)) {
            ds_command_response_t response;
            ds_brake_command_t command = incoming.brake_command;
            memset(&response, 0, sizeof(response));

            pthread_mutex_lock(&brake_command_mutex);
            last_requested_brake_deceleration =
                command.requested_deceleration_mps2;
            reported_brake_command_sequence =
                command.command_sequence_number;
            accepted_brake_command_status = DS_STATUS_ERROR;
            pthread_mutex_unlock(&brake_command_mutex);

            int valid = 1;
            if (command.valid_for_ms == 0 || command.valid_for_ms > 1000)
                valid = 0;
            if (command.brake_active != 0 && command.brake_active != 1)
                valid = 0;
            if (!isfinite(command.requested_deceleration_mps2) ||
                command.requested_deceleration_mps2 < 0.0 ||
                command.requested_deceleration_mps2 > MAX_LONG_ACCEL)
                valid = 0;
            if (command.brake_active && command.requested_deceleration_mps2 <= 0.0)
                valid = 0;
            if (!command.brake_active && command.requested_deceleration_mps2 != 0.0)
                valid = 0;
            if (command.command_sequence_number == 0)
                valid = 0;

            pthread_mutex_lock(&state_mutex);
            uint64_t current_state_sequence = shared_vehicle_state.sequence_number;
            pthread_mutex_unlock(&state_mutex);

            if (command.state_sequence_number > current_state_sequence ||
                current_state_sequence - command.state_sequence_number > 50)
                valid = 0;

            pthread_mutex_lock(&brake_command_mutex);
            if (command.command_sequence_number <= last_brake_command_sequence)
                valid = 0;

            if (valid) {
                last_brake_command_sequence = command.command_sequence_number;
                brake_command_active = command.brake_active;
                brake_command_deceleration_mps2 =
                    command.brake_active ? command.requested_deceleration_mps2 : 0.0;

                struct timespec now;
                clock_gettime(CLOCK_MONOTONIC, &now);
                brake_command_expiry = add_milliseconds(now, command.valid_for_ms);

                response.status = DS_STATUS_OK;
                response.accepted_command_sequence = command.command_sequence_number;
                response.accepted_brake_active = command.brake_active;
                response.accepted_deceleration_mps2 = command.brake_active
                    ? command.requested_deceleration_mps2 : 0.0;
                accepted_brake_command_sequence = command.command_sequence_number;
                accepted_brake_command_status = DS_STATUS_OK;
                accepted_brake_request = response.accepted_deceleration_mps2;
            } else {
                response.status = DS_STATUS_ERROR;
                accepted_brake_command_status = DS_STATUS_ERROR;
            }
            pthread_mutex_unlock(&brake_command_mutex);

            if (MsgReply(rcvid, 0, &response, sizeof(response)) == -1)
                perror("[PLANT] Brake-command MsgReply failed");
        }
        else if (message_type == DS_MSG_GET_VEHICLE_STATE) {
            ds_vehicle_response_t response;
            memset(&response, 0, sizeof(response));
            response.status = DS_STATUS_ERROR;
            if (MsgReply(rcvid, 0, &response, sizeof(response)) == -1)
                perror("[PLANT] Invalid state-request MsgReply failed");
        }
        else if (message_type == DS_MSG_APPLY_BRAKE_COMMAND) {
            ds_command_response_t response;
            memset(&response, 0, sizeof(response));
            response.status = DS_STATUS_ERROR;
            if (MsgReply(rcvid, 0, &response, sizeof(response)) == -1)
                perror("[PLANT] Invalid brake-command MsgReply failed");
        }
        else {
            ds_command_response_t response;
            memset(&response, 0, sizeof(response));
            response.status = DS_STATUS_ERROR;
            if (MsgReply(rcvid, 0, &response, sizeof(response)) == -1)
                perror("[PLANT] Invalid-message MsgReply failed");
        }
    }

    return NULL;
}
#endif

#ifndef DS_HOST_MODEL_TEST
static void sleep_until(const struct timespec *deadline)

{

    struct timespec now;

    struct timespec remaining;

    while (plant_running)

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

   \========================================= */

int main(int argc, char *argv[])
{
    scenario_t selected_scenario = SCENARIO_NORMAL;

    signal(SIGINT, plant_stop_signal);
    signal(SIGTERM, plant_stop_signal);

    if (argc > 3) {
        fprintf(stderr,
                "Usage: %s [SCENARIO] [friction_mu]\n",
                argv[0]);
        return EXIT_FAILURE;
    }

    if (argc >= 2 && parse_scenario(argv[1], &selected_scenario) != 0) {
        fprintf(stderr, "[PLANT] Unknown scenario: %s\n", argv[1]);
        return EXIT_FAILURE;
    }

    if (argc == 3) {
        char *end = NULL;
        double requested_mu;
        errno = 0;
        requested_mu = strtod(argv[2], &end);
        if (errno != 0 || end == argv[2] || *end != '\0' ||
            !isfinite(requested_mu) || requested_mu < 0.10 || requested_mu > 1.20) {
            fprintf(stderr,
                    "[PLANT] Friction mu must be a number from 0.10 to 1.20.\n");
            return EXIT_FAILURE;
        }
        road_friction = requested_mu;
    }

    nominal_road_friction = road_friction;
    (void)ds_sched_configure_current("ds_plant_sim", SCHED_FIFO, 30);
    printf("[PLANT] Selected scenario: %s\n", scenario_name(selected_scenario));
    printf("[PLANT] Road friction coefficient (mu): %.2f\n", road_friction);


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

    shared_vehicle_state.lead_speed_mps = 20.0;

    shared_vehicle_state.braking_deceleration_mps2 = 8.0;

    shared_vehicle_state.simulation_time_s = 0.0;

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

    printf("Road friction coefficient: %.2f\n", road_friction);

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
    double previous_published_speed = vehicle.vx;
    double last_valid_sensor_speed = vehicle.vx;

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

    (void)ds_metrics_start("ds_plant");

    while (plant_running)

    {
        struct timespec step_start, step_cpu_start;
        uint64_t step_release_ns = ds_metrics_timespec_ns(next_release);
        clock_gettime(CLOCK_MONOTONIC, &step_start);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &step_cpu_start);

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

            generate_input(selected_scenario,
                           (double)step * SIMULATION_DT);

        /* -------------------------------------

           6.3 INTEGRATE VEHICLE DYNAMICS

           ------------------------------------- */

        /* Scenario-specific environment and component faults. */
        scenario_driver(selected_scenario, &input, &vehicle, simulation_time);
        if (selected_scenario == SCENARIO_FRICTION_DROP && simulation_time >= 4.0)
            road_friction = fmin(nominal_road_friction, 0.30);
        else if (selected_scenario != SCENARIO_FRICTION_DROP)
            road_friction = nominal_road_friction;

        if (selected_scenario == SCENARIO_TIRE_BLOWOUT && simulation_time >= 3.0) {
            front_tire_health = 0.45;
            rear_tire_health = 1.0;
        } else {
            front_tire_health = 1.0;
            rear_tire_health = 1.0;
        }

        /* Apply the most recent non-expired command from ds_brake. */
        {
            struct timespec now;
            int apply_brake = 0;
            double requested_deceleration = 0.0;
            double applied_deceleration = 0.0;

            clock_gettime(CLOCK_MONOTONIC, &now);
            pthread_mutex_lock(&brake_command_mutex);
            if (brake_command_active &&
                timespec_is_after(&brake_command_expiry, &now)) {
                apply_brake = 1;
                requested_deceleration = brake_command_deceleration_mps2;
            } else {
                brake_command_active = 0;
                brake_command_deceleration_mps2 = 0.0;
            }
            pthread_mutex_unlock(&brake_command_mutex);

            if (apply_brake) {
                double friction_limit = fmax(0.0, road_friction * GRAVITY);
                applied_deceleration = fmin(requested_deceleration,
                                            fmin(friction_limit, MAX_LONG_ACCEL));
                input.acceleration = -applied_deceleration;
            }
            pthread_mutex_lock(&brake_command_mutex);
            current_applied_deceleration = applied_deceleration;
            pthread_mutex_unlock(&brake_command_mutex);
        }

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

        if (selected_scenario == SCENARIO_POTHOLE &&
            simulation_time >= 4.0 && simulation_time < 4.03) {
            vehicle.vy += 0.35;
            vehicle.yaw_rate += 0.08;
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

            double sensor_noise_x = 0.0;
            double sensor_noise_y = 0.0;
            double sensor_noise_speed = 0.0;
            double sensor_noise_heading = 0.0;
            double obstacle_distance = 1.0e9;
            double closing_speed = 0.0;
            double lead_speed = 0.0;
            double lead_deceleration = 0.0;

            if (selected_scenario == SCENARIO_MOVING_OBSTACLE) {
                /* Lead vehicle follows a continuous, deterministic trajectory:
                   20 m/s, decelerates at 1 m/s2 for 8 s, then holds 12 m/s. */
                double elapsed = fmax(0.0, simulation_time - 5.0);
                double decel_time = fmin(elapsed, 8.0);
                double lead_x = simulation_time <= 5.0
                    ? 40.0 + 20.0 * simulation_time
                    : 140.0 + 20.0 * decel_time - 0.5 * decel_time * decel_time
                      + 12.0 * fmax(0.0, elapsed - 8.0);
                lead_deceleration = simulation_time > 5.0 && elapsed < 8.0
                    ? 1.0 : 0.0;
                lead_speed = simulation_time <= 5.0
                    ? 20.0 : fmax(12.0, 20.0 - elapsed);
                obstacle_distance = lead_x - vehicle.x - 4.5;
                closing_speed = vehicle.vx - lead_speed;
            } else if (selected_scenario == SCENARIO_OBSTACLE_AVOIDANCE) {
                obstacle_distance = 65.0 - vehicle.x - 2.25;
            }

            if (selected_scenario == SCENARIO_SENSOR_NOISE) {
                sensor_noise_x = 0.08 * sin(simulation_time * 17.0);
                sensor_noise_y = 0.08 * cos(simulation_time * 13.0);
                sensor_noise_speed = 0.15 * sin(simulation_time * 11.0);
                sensor_noise_heading = 0.005 * cos(simulation_time * 7.0);
            }

            shared_vehicle_state.x_m = vehicle.x + sensor_noise_x;

            shared_vehicle_state.y_m = vehicle.y + sensor_noise_y;

            /* Vehicle velocity */

            shared_vehicle_state.speed_mps = vehicle.vx + sensor_noise_speed;

            shared_vehicle_state.lateral_velocity_mps = vehicle.vy;

            /* Vehicle orientation */

            shared_vehicle_state.heading_rad = vehicle.psi + sensor_noise_heading;

            shared_vehicle_state.yaw_rate_radps = vehicle.yaw_rate;

            shared_vehicle_state.steering_angle_rad =

                vehicle.steering_angle;

            /* Vehicle dynamics */

            shared_vehicle_state.lateral_acceleration_mps2 =

                measurement.lateral_acceleration;

            /* Braking environment */

            shared_vehicle_state.distance_to_obstacle_m = obstacle_distance;
            shared_vehicle_state.closing_speed_mps = closing_speed;
            shared_vehicle_state.lead_speed_mps = lead_speed;
            shared_vehicle_state.lead_deceleration_mps2 = lead_deceleration;
            shared_vehicle_state.simulation_time_s = simulation_time;
            shared_vehicle_state.measured_deceleration_mps2 =
                (previous_published_speed - vehicle.vx) / 0.1;
            previous_published_speed = vehicle.vx;

            double friction_acceleration = road_friction * GRAVITY;
            double lateral_utilization = clamp(
                fabs(measurement.lateral_acceleration) /
                    friction_acceleration, 0.0, 1.0);
            shared_vehicle_state.braking_deceleration_mps2 = fmax(
                0.1, friction_acceleration *
                    sqrt(fmax(0.0, 1.0 - lateral_utilization *
                                      lateral_utilization)));

            /* SENSOR_FAILURE: freeze the published speed sensor after 5 s. */
            if (selected_scenario == SCENARIO_SENSOR_FAILURE && simulation_time >= 5.0)
                shared_vehicle_state.speed_mps = last_valid_sensor_speed;
            else
                last_valid_sensor_speed = shared_vehicle_state.speed_mps;

            /* Measurement sequence */

            shared_vehicle_state.sequence_number = step + 1;

            pthread_mutex_lock(&brake_command_mutex);
            shared_vehicle_state.requested_deceleration_mps2 =
                last_requested_brake_deceleration;
            shared_vehicle_state.accepted_deceleration_mps2 =
                accepted_brake_request;
            shared_vehicle_state.applied_deceleration_mps2 =
                current_applied_deceleration;
            shared_vehicle_state.brake_active = brake_command_active;
            shared_vehicle_state.brake_command_status =
                accepted_brake_command_status;
            shared_vehicle_state.brake_command_sequence =
                reported_brake_command_sequence;
            shared_vehicle_state.accepted_command_sequence =
                accepted_brake_command_sequence;
            pthread_mutex_unlock(&brake_command_mutex);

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

        struct timespec step_finish, step_cpu_finish;
        clock_gettime(CLOCK_MONOTONIC, &step_finish);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &step_cpu_finish);
        ds_metrics_record_task("plant_step", step_release_ns,
                               ds_metrics_timespec_ns(step_start),
                               ds_metrics_timespec_ns(step_finish),
                               step_release_ns +
                                   (uint64_t)(SIMULATION_DT * 1000000000.0),
                               ds_metrics_timespec_ns(step_cpu_start),
                               ds_metrics_timespec_ns(step_cpu_finish));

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

    ds_metrics_stop();
    printf("[PLANT] Detaching IPC service...\n");

    name_detach(plant_attachment, 0);
    pthread_join(ipc_thread, NULL);

    printf("[PLANT] Shutdown complete.\n");

    return EXIT_SUCCESS;

}
#endif
