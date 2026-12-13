#ifndef DS_COMMON_H
#define DS_COMMON_H

#include <stdint.h>

/* =========================================
   DEADLINESHIELD IPC DEFINITIONS
   ========================================= */

#define DS_CHANNEL_NAME "deadlineshield_plant"

/* Message types */

#define DS_MSG_GET_VEHICLE_STATE 1
#define DS_MSG_BRAKE_RESULT      2

/* Response status */

#define DS_STATUS_OK     0
#define DS_STATUS_ERROR -1


/* =========================================
   VEHICLE STATE
   ========================================= */

/*
 * Snapshot of the simulated vehicle.
 *
 * Published by ds_plant.
 * Consumed by critical workloads.
 */

typedef struct
{
    /* Global vehicle position */

    double x_m;
    double y_m;

    /* Vehicle velocity */

    double speed_mps;
    double lateral_velocity_mps;

    /* Vehicle orientation */

    double heading_rad;
    double yaw_rate_radps;
    double steering_angle_rad;

    /* Vehicle dynamics */

    double lateral_acceleration_mps2;

    /* Braking environment */

    double distance_to_obstacle_m;
    double braking_deceleration_mps2;

    /* Measurement identification */

    uint64_t sequence_number;

} ds_vehicle_state_t;


/* =========================================
   VEHICLE STATE REQUEST
   ========================================= */

typedef struct
{
    int type;

} ds_vehicle_request_t;


/* =========================================
   VEHICLE STATE RESPONSE
   ========================================= */

typedef struct
{
    int status;

    ds_vehicle_state_t state;

} ds_vehicle_response_t;


/* =========================================
   BRAKING RESULT
   ========================================= */

typedef struct
{
    double stopping_distance_m;

    double required_deceleration_mps2;

    int emergency_braking_required;

    int safe_to_stop;

    uint64_t sequence_number;

} ds_brake_result_t;


#endif
