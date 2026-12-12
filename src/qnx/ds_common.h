
#ifndef DS_COMMON_H
#define DS_COMMON_H

#include <stdint.h>

/* Message type identifiers */
#define DS_MSG_GET_VEHICLE_STATE 1

/* Vehicle state shared between plant and brake */
typedef struct
{
    double speed_mps;
    double distance_to_obstacle_m;
    double braking_deceleration_mps2;
    double lateral_acceleration_mps2;
    uint64_t sequence_number;
} ds_vehicle_state_t;

/* Request sent by the brake process */
typedef struct
{
    int type;
} ds_vehicle_request_t;

/* Response sent by the plant process */
typedef struct
{
    int status;
    ds_vehicle_state_t state;
} ds_vehicle_response_t;

#endif
