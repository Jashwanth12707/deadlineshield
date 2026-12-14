#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../ds_brake_model.h"

static ds_vehicle_state_t state(double ego, double lead, double lead_a,
                                double gap, double mu_a)
{
    ds_vehicle_state_t s = {0};
    s.speed_mps = ego;
    s.lead_speed_mps = lead;
    s.lead_deceleration_mps2 = lead_a;
    s.closing_speed_mps = ego - lead;
    s.distance_to_obstacle_m = gap;
    s.braking_deceleration_mps2 = mu_a;
    return s;
}

int main(void)
{
    ds_brake_assessment_t a;
    ds_vehicle_state_t s;

    /* 1: matched speeds, no lead deceleration, and a clear gap: release. */
    s = state(20, 20, 0, 40, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.state == DS_BRAKE_RELEASE);

    /* 2: closing at 8 m/s uses relative speed rather than ego speed. */
    s = state(20, 12, 0, 40, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.required_gap_m < 15.0 && a.required_gap_m > 5.0);

    /* Controlled braking is selected below the emergency deceleration threshold. */
    s = state(20, 18, 0, 5.6, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.state == DS_BRAKE_CONTROLLED);

    /* 3: opening gap with a non-braking lead must remain released. */
    s = state(10, 20, 0, 8, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.state == DS_BRAKE_RELEASE);

    /* 4: lead braking during response produces a positive hazard envelope. */
    s = state(20, 20, 1, 10, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.required_gap_m > 5.0);
    assert(a.state == DS_BRAKE_WARNING);

    /* 5: close range with positive closure escalates to emergency. */
    s = state(20, 12, 0, 7, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.state == DS_BRAKE_EMERGENCY);

    /* 6: hysteresis holds emergency while just inside the clear boundary. */
    s.distance_to_obstacle_m = a.required_gap_m + 1.0;
    assert(ds_assess_braking(&s, DS_BRAKE_EMERGENCY, &a) == 0);
    assert(a.state == DS_BRAKE_EMERGENCY);

    /* 7: standstill with no closure releases. */
    s = state(0, 0, 0, 1, 8);
    assert(ds_assess_braking(&s, DS_BRAKE_CONTROLLED, &a) == 0);
    assert(a.state == DS_BRAKE_RELEASE);

    /* 8: reduced friction increases required relative stopping gap. */
    ds_vehicle_state_t high = state(20, 12, 0, 40, 8);
    ds_vehicle_state_t low = state(20, 12, 0, 40, 2);
    assert(ds_assess_braking(&high, DS_BRAKE_RELEASE, &a) == 0);
    double high_gap = a.required_gap_m;
    assert(ds_assess_braking(&low, DS_BRAKE_RELEASE, &a) == 0);
    assert(a.required_gap_m > high_gap);

    s.speed_mps = NAN;
    assert(ds_assess_braking(&s, DS_BRAKE_RELEASE, &a) == -1);
    puts("host brake model checks passed (8 scenarios plus invalid input)");
    return 0;
}
