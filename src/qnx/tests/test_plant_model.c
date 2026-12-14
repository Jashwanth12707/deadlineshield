#include "../ds_plant.c"
#include <assert.h>

static vehicle_state_t make_state(double speed)
{
    vehicle_state_t s = {0};
    s.vx = speed;
    return s;
}

static void run_steps(vehicle_state_t *s, vehicle_input_t input, int count)
{
    int i;
    for (i = 0; i < count; ++i)
        assert(integrate_vehicle(s, &input, SIMULATION_DT) == 0);
}

int main(void)
{
    vehicle_input_t input = {0};
    vehicle_state_t s;
    vehicle_derivative_t d;
    scenario_t scenario;
    road_friction = 0.95;
    nominal_road_friction = road_friction;

    /* 1: straight constant speed. */
    s = make_state(20.0);
    run_steps(&s, input, 100);
    assert(fabs(s.vx - 20.0) < 1e-6 && fabs(s.x - 20.0) < 0.02);

    /* 2: straight acceleration follows requested acceleration. */
    s = make_state(20.0); input.acceleration = 2.0;
    run_steps(&s, input, 100);
    assert(fabs(s.vx - 22.0) < 0.03 && fabs(s.x - 21.0) < 0.05);

    /* 3: constant deceleration in the unsaturated linear case. */
    s = make_state(20.0); input.acceleration = -4.0;
    run_steps(&s, input, 100);
    assert(fabs(s.vx - 16.0) < 0.05 && fabs(s.x - 18.0) < 0.08);

    /* 4: emergency braking reaches and holds standstill without reversing. */
    s = make_state(2.0); input.acceleration = -4.0;
    run_steps(&s, input, 150);
    assert(s.vx == 0.0 && s.x > 0.35 && s.x < 0.8);

    /* Brake release removes commanded force. With no engine or drag model,
     * the idealized vehicle coasts at its release speed while still moving. */
    s = make_state(12.0); input.acceleration = -4.0;
    run_steps(&s, input, 100);
    assert(s.vx < 12.0);
    double release_speed = s.vx;
    double release_position = s.x;
    input.acceleration = 0.0;
    run_steps(&s, input, 100);
    assert(fabs(s.vx - release_speed) < 1e-8);
    assert(s.x > release_position);

    /* 5: steering produces a finite yaw and lateral response. */
    s = make_state(20.0); input.acceleration = 0.0; input.steering_rate = 0.1;
    run_steps(&s, input, 100);
    assert(isfinite(s.y) && isfinite(s.yaw_rate) && s.y > 0.0);

    /* 6: longitudinal and lateral forces can be requested together. */
    s = make_state(20.0); input.acceleration = -3.0;
    run_steps(&s, input, 100);
    assert(s.vx < 20.0 && isfinite(s.y) && isfinite(s.yaw_rate));

    /* 7: low friction bounds the braking force by the friction circles. */
    road_friction = 0.20; s = make_state(20.0);
    input.acceleration = -8.0; input.steering_rate = 0.0;
    run_steps(&s, input, 100);
    assert(s.vx < 18.5 && s.vx > 17.5);

    /* 8: low speed and the exact branch neighborhood remain finite. */
    road_friction = 0.95; s = make_state(0.5);
    input.acceleration = -1.0; input.steering_rate = 0.1;
    run_steps(&s, input, 100);
    assert(s.vx == 0.0 && isfinite(s.vy) && isfinite(s.yaw_rate));
    s = make_state(0.999);
    assert(calculate_derivatives(&s, &input, &d) == 0);
    vehicle_derivative_t below = d;
    s = make_state(1.001);
    assert(calculate_derivatives(&s, &input, &d) == 0);
    assert(fabs(below.state.vy - d.state.vy) < 0.1);
    s = make_state(0.49999);
    assert(calculate_derivatives(&s, &input, &below) == 0);
    s = make_state(0.50001);
    assert(calculate_derivatives(&s, &input, &d) == 0);
    assert(fabs(below.state.vy - d.state.vy) < 0.01);
    s = make_state(1.49999);
    assert(calculate_derivatives(&s, &input, &below) == 0);
    s = make_state(1.50001);
    assert(calculate_derivatives(&s, &input, &d) == 0);
    assert(fabs(below.state.vy - d.state.vy) < 0.01);

    assert(parse_scenario("MOVING_OBSTACLE", &scenario) == 0);
    assert(strcmp(scenario_name(scenario), "MOVING_OBSTACLE") == 0);
    input = generate_input(SCENARIO_EMERGENCY_BRAKE, 2.0);
    assert(input.acceleration == -6.0);
    puts("host plant model checks passed (8 physical sanity groups)");
    return 0;
}
