#ifndef DS_COMMON_H
#define DS_COMMON_H

#include <stdint.h>

/* =========================================
   DEADLINESHIELD IPC DEFINITIONS
   ========================================= */

#define DS_CHANNEL_NAME "deadlineshield_plant"

/* Message types */
#define DS_MSG_GET_VEHICLE_STATE    1
#define DS_MSG_BRAKE_RESULT         2
#define DS_MSG_APPLY_BRAKE_COMMAND  3

/* Response status */
#define DS_STATUS_OK     0
#define DS_STATUS_ERROR -1

/* Brake command configuration */
#define DS_BRAKE_COMMAND_VALIDITY_MS 250

/* =========================================
   VEHICLE STATE
   ========================================= */

typedef struct
{
    double x_m;
    double y_m;

    double speed_mps;
    double lateral_velocity_mps;

    double heading_rad;
    double yaw_rate_radps;
    double steering_angle_rad;

    double lateral_acceleration_mps2;

    double distance_to_obstacle_m;
    /* Positive means the ego vehicle is closing on the obstacle. */
    double closing_speed_mps;
    double lead_speed_mps;
    double lead_deceleration_mps2;
    double braking_deceleration_mps2;
    double simulation_time_s;
    double requested_deceleration_mps2;
    double accepted_deceleration_mps2;
    double applied_deceleration_mps2;
    double measured_deceleration_mps2;
    int brake_active;
    int brake_command_status;
    uint64_t brake_command_sequence;
    uint64_t accepted_command_sequence;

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

/* =========================================
   BRAKE COMMAND
   ========================================= */

/*
 * Sent by ds_brake to ds_plant.
 *
 * requested_deceleration_mps2 is a positive
 * magnitude. The plant converts it into
 * negative longitudinal acceleration.
 */

typedef struct
{
    int type;

    double requested_deceleration_mps2;

    int brake_active;

    uint64_t state_sequence_number;
    uint64_t command_sequence_number;

    uint32_t valid_for_ms;

} ds_brake_command_t;

/* =========================================
   BRAKE COMMAND RESPONSE
   ========================================= */

typedef struct
{
    int status;

    uint64_t accepted_command_sequence;
    double accepted_deceleration_mps2;
    int accepted_brake_active;

} ds_command_response_t;

#endif
