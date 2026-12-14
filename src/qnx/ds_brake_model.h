#ifndef DS_BRAKE_MODEL_H
#define DS_BRAKE_MODEL_H

#include <math.h>
#include "ds_common.h"

/* Prototype assumptions: a constant lead-vehicle deceleration reported by the
 * plant, ego response delay, and constant available ego deceleration. This is
 * a longitudinal stopping-envelope calculation, not a certified AEB model. */
#define DS_BRAKE_RESPONSE_DELAY_S 0.20
#define DS_BRAKE_SAFETY_MARGIN_M 5.0
#define DS_BRAKE_WARNING_BUFFER_M 8.0
#define DS_BRAKE_RELEASE_HYSTERESIS_M 2.0

typedef enum {
    DS_BRAKE_RELEASE = 0,
    DS_BRAKE_WARNING = 1,
    DS_BRAKE_CONTROLLED = 2,
    DS_BRAKE_EMERGENCY = 3
} ds_brake_state_t;

typedef struct {
    double ego_stopping_distance_m;
    double lead_stopping_distance_m;
    double required_gap_m;
    double required_deceleration_mps2;
    ds_brake_state_t state;
} ds_brake_assessment_t;

static double ds_max(double a, double b) { return a > b ? a : b; }
static double ds_min(double a, double b) { return a < b ? a : b; }

static int ds_assess_braking(const ds_vehicle_state_t *s,
                             ds_brake_state_t previous,
                             ds_brake_assessment_t *out)
{
    if (!s || !out || !isfinite(s->speed_mps) ||
        !isfinite(s->distance_to_obstacle_m) ||
        !isfinite(s->closing_speed_mps) ||
        !isfinite(s->lead_speed_mps) ||
        !isfinite(s->lead_deceleration_mps2) ||
        !isfinite(s->braking_deceleration_mps2) ||
        s->speed_mps < 0.0 || s->lead_speed_mps < 0.0 ||
        s->distance_to_obstacle_m < 0.0 ||
        s->lead_deceleration_mps2 < 0.0 ||
        s->braking_deceleration_mps2 <= 0.0)
        return -1;

    const double ego = s->speed_mps;
    const double lead = s->lead_speed_mps;
    const double lead_a = s->lead_deceleration_mps2;
    const double delay = DS_BRAKE_RESPONSE_DELAY_S;
    const double ego_a = s->braking_deceleration_mps2;
    const double lead_during_delay = lead_a > 0.0
        ? ds_min(lead * delay, lead * lead / (2.0 * lead_a))
        : lead * delay;
    const double lead_after_delay = ds_max(0.0, lead - lead_a * delay);

    out->ego_stopping_distance_m = ego * delay + ego * ego / (2.0 * ego_a);
    out->lead_stopping_distance_m = lead_during_delay +
        (lead_a > 0.0 ? lead_after_delay * lead_after_delay / (2.0 * lead_a) : 0.0);
    /* Relative-motion envelope: during response delay the ego coasts while
     * the lead may continue braking; afterward compare the relative speed
     * using the net closing deceleration (ego capability minus lead decel). */
    const double closing = ego - lead;
    const double lead_speed_at_brake = ds_max(0.0, lead - lead_a * delay);
    const double relative_speed_at_brake =
        ds_max(0.0, ego - lead_speed_at_brake);
    const double closing_during_delay =
        ds_max(0.0, closing) * delay +
        (lead_a > 0.0 ? 0.5 * lead_a * delay * delay : 0.0);
    const double net_closing_deceleration = ego_a - lead_a;
    const double relative_braking_distance = net_closing_deceleration > 0.1
        ? relative_speed_at_brake * relative_speed_at_brake /
          (2.0 * net_closing_deceleration) : INFINITY;
    out->required_gap_m = closing_during_delay + relative_braking_distance +
                          DS_BRAKE_SAFETY_MARGIN_M;
    out->required_deceleration_mps2 = relative_speed_at_brake * relative_speed_at_brake /
        (2.0 * ds_max(0.01, s->distance_to_obstacle_m -
                      DS_BRAKE_SAFETY_MARGIN_M));

    ds_brake_state_t next = DS_BRAKE_RELEASE;
    if (closing <= 0.0 && lead_a <= 0.0) {
        next = DS_BRAKE_RELEASE;
    } else if (s->distance_to_obstacle_m <= out->required_gap_m)
        next = out->required_deceleration_mps2 <= 0.0
            ? DS_BRAKE_WARNING
            : (out->required_deceleration_mps2 >= 0.50 * ego_a
               ? DS_BRAKE_EMERGENCY : DS_BRAKE_CONTROLLED);
    else if (s->distance_to_obstacle_m <= out->required_gap_m +
             DS_BRAKE_WARNING_BUFFER_M)
        next = DS_BRAKE_WARNING;

    /* Do not step down a state until the relevant boundary clears by the
     * documented hysteresis distance. */
    if (previous > next) {
        double clear_at = out->required_gap_m + DS_BRAKE_RELEASE_HYSTERESIS_M;
        if (previous == DS_BRAKE_WARNING)
            clear_at += DS_BRAKE_WARNING_BUFFER_M;
        if (s->distance_to_obstacle_m <= clear_at)
            next = previous;
    }
    if (ego <= 0.1 && s->closing_speed_mps <= 0.0)
        next = DS_BRAKE_RELEASE;
    out->state = next;
    return 0;
}

#endif
