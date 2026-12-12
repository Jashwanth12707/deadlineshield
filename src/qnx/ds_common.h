#ifndef DS_COMMON_H
#define DS_COMMON_H

#include <stdint.h>

/* =========================================
   MESSAGE TYPE IDENTIFIERS
   ========================================= */

#define DS_MSG_GET_VEHICLE_STATE    1
#define DS_MSG_BRAKE_RESULT         2

/* =========================================
   STATUS CODES
   ========================================= */

#define DS_STATUS_OK                0
#define DS_STATUS_ERROR            -1

/* =========================================
   VEHICLE STATE
   Shared by plant and critical processes
   ========================================= */

typedef struct {
    double speed_mps;
    double distance_to_obstacle_m;

    double braking_deceleration_mps2;
    double lateral_acceleration_mps2;

    uint64_t sequence_number;

} ds_vehicle_state_t;

/* =========================================
   REQUEST: BRAKE -> PLANT
   ========================================= */

typedef struct {
    int type;

} ds_vehicle_request_t;

/* =========================================
   RESPONSE: PLANT -> BRAKE
   ========================================= */

typedef struct {
    int status;
    ds_vehicle_state_t state;

} ds_vehicle_response_t;

/* =========================================
   BRAKING RESULT
   ========================================= */

typedef struct {
    double stopping_distance_m;
    double required_deceleration_mps2;

    int emergency_braking_required;
    int safe_to_stop;

    uint64_t sequence_number;

} ds_brake_result_t;

#endif
