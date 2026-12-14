#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include <errno.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <time.h>
#include <signal.h>
#include <string.h>
#include "ds_common.h"
#include "ds_brake_model.h"
#include "ds_sched.h"
#include "ds_metrics.h"

#define BRAKE_PERIOD_MS 100
#define NS_PER_MS 1000000LL

static volatile sig_atomic_t running = 1;
static ds_brake_state_t brake_state = DS_BRAKE_RELEASE;

static void handle_signal(int signal_number)
{
    (void)signal_number;
    running = 0;
}

static double elapsed_ms(struct timespec start, struct timespec end)
{
    return (double)(end.tv_sec - start.tv_sec) * 1000.0 +
           (double)(end.tv_nsec - start.tv_nsec) / 1000000.0;
}

static struct timespec add_ms(struct timespec value, long milliseconds)
{
    value.tv_nsec += milliseconds * NS_PER_MS;
    while (value.tv_nsec >= 1000000000L) {
        value.tv_nsec -= 1000000000L;
        value.tv_sec++;
    }
    return value;
}

static void sleep_until(struct timespec deadline)
{
    while (running) {
        struct timespec now, remaining;
        if (clock_gettime(CLOCK_MONOTONIC, &now) == -1)
            return;
        if (now.tv_sec > deadline.tv_sec ||
            (now.tv_sec == deadline.tv_sec && now.tv_nsec >= deadline.tv_nsec))
            return;
        remaining.tv_sec = deadline.tv_sec - now.tv_sec;
        remaining.tv_nsec = deadline.tv_nsec - now.tv_nsec;
        if (remaining.tv_nsec < 0) {
            remaining.tv_nsec += 1000000000L;
            remaining.tv_sec--;
        }
        if (nanosleep(&remaining, NULL) == -1 && errno != EINTR) {
            perror("[BRAKE] nanosleep failed");
            running = 0;
        }
    }
}

static const char *brake_state_name(ds_brake_state_t state)
{
    switch (state) {
    case DS_BRAKE_WARNING: return "WARNING";
    case DS_BRAKE_CONTROLLED: return "CONTROLLED_BRAKING";
    case DS_BRAKE_EMERGENCY: return "EMERGENCY_BRAKING";
    default: return "RELEASE";
    }
}

int main(void)
{
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);
    (void)ds_sched_configure_current("ds_brake", SCHED_FIFO, 40);

    printf("\n========================================\n");
    printf(" DeadlineShield - Integrated Braking\n");
    printf("========================================\n");
    printf("[BRAKE] Period: %d ms\n", BRAKE_PERIOD_MS);

    int coid = name_open(DS_CHANNEL_NAME, 0);
    if (coid == -1) {
        perror("[BRAKE] name_open failed");
        return EXIT_FAILURE;
    }
    printf("[BRAKE] Connected to vehicle plant.\n");
    (void)ds_metrics_start("ds_brake");

    ds_vehicle_request_t request = { .type = DS_MSG_GET_VEHICLE_STATE };
    unsigned long cycles = 0, deadline_misses = 0, failed_cycles = 0;
    uint64_t command_sequence = 0;
    double total_execution_ms = 0.0, max_execution_ms = 0.0;

    struct timespec next_release;
    if (clock_gettime(CLOCK_MONOTONIC, &next_release) == -1) {
        perror("[BRAKE] clock_gettime failed");
        name_close(coid);
        ds_metrics_stop();
        return EXIT_FAILURE;
    }

    ds_vehicle_response_t state_response;
    memset(&state_response, 0, sizeof(state_response));

    while (running) {
        struct timespec cycle_start, cycle_end, cycle_cpu_start, cycle_cpu_end;
        uint64_t release_ns = ds_metrics_timespec_ns(next_release);
        clock_gettime(CLOCK_MONOTONIC, &cycle_start);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_start);
        double release_lateness_ms = elapsed_ms(next_release, cycle_start);
        if (release_lateness_ms < 0.0) release_lateness_ms = 0.0;

        memset(&state_response, 0, sizeof(state_response));
        struct timespec state_ipc_start, state_ipc_end;
        clock_gettime(CLOCK_MONOTONIC, &state_ipc_start);
        int state_send_result = MsgSend(coid, &request, sizeof(request),
                                        &state_response, sizeof(state_response));
        clock_gettime(CLOCK_MONOTONIC, &state_ipc_end);
        ds_metrics_record_ipc("plant_get_state",
                              ds_metrics_timespec_ns(state_ipc_start),
                              ds_metrics_timespec_ns(state_ipc_end),
                              state_send_result != -1 &&
                              state_response.status == DS_STATUS_OK);
        if (state_send_result == -1 || state_response.status != DS_STATUS_OK) {
            perror("[BRAKE] Vehicle-state request failed");
            failed_cycles++;
            break;
        }

        ds_brake_assessment_t assessment;
        if (ds_assess_braking(&state_response.state, brake_state,
                              &assessment) != 0) {
            fprintf(stderr, "[BRAKE] Invalid vehicle state; no command sent.\n");
            failed_cycles++;
            break;
        }
        brake_state = assessment.state;
        int emergency_required = brake_state >= DS_BRAKE_CONTROLLED;

        /* WARNING reports without applying brakes; controlled braking requests
         * up to half the available deceleration; emergency requests full. */
        ds_brake_command_t command;
        memset(&command, 0, sizeof(command));
        command.type = DS_MSG_APPLY_BRAKE_COMMAND;
        command.brake_active = emergency_required;
        command.requested_deceleration_mps2 = emergency_required
            ? (brake_state == DS_BRAKE_EMERGENCY
               ? state_response.state.braking_deceleration_mps2
               : fmin(0.5 * state_response.state.braking_deceleration_mps2,
                      assessment.required_deceleration_mps2)) : 0.0;
        command.state_sequence_number = state_response.state.sequence_number;
        command.command_sequence_number = ++command_sequence;
        command.valid_for_ms = DS_BRAKE_COMMAND_VALIDITY_MS;

        ds_command_response_t command_response;
        memset(&command_response, 0, sizeof(command_response));
        struct timespec command_ipc_start, command_ipc_end;
        clock_gettime(CLOCK_MONOTONIC, &command_ipc_start);
        int command_send_result = MsgSend(coid, &command, sizeof(command),
                                          &command_response, sizeof(command_response));
        clock_gettime(CLOCK_MONOTONIC, &command_ipc_end);
        ds_metrics_record_ipc("plant_brake_command",
                              ds_metrics_timespec_ns(command_ipc_start),
                              ds_metrics_timespec_ns(command_ipc_end),
                              command_send_result != -1 &&
                              command_response.status == DS_STATUS_OK);
        if (command_send_result == -1 ||
            command_response.status != DS_STATUS_OK) {
            perror("[BRAKE] Brake command rejected by plant");
            failed_cycles++;
            break;
        }

        clock_gettime(CLOCK_MONOTONIC, &cycle_end);
        double execution_ms = elapsed_ms(cycle_start, cycle_end);
        cycles++;
        total_execution_ms += execution_ms;
        if (execution_ms > max_execution_ms)
            max_execution_ms = execution_ms;
        struct timespec cycle_deadline = add_ms(next_release, BRAKE_PERIOD_MS);
        int missed = cycle_end.tv_sec > cycle_deadline.tv_sec ||
            (cycle_end.tv_sec == cycle_deadline.tv_sec &&
             cycle_end.tv_nsec > cycle_deadline.tv_nsec);
        if (missed)
            deadline_misses++;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_end);
        ds_metrics_record_task("brake_cycle", release_ns,
                               ds_metrics_timespec_ns(cycle_start),
                               ds_metrics_timespec_ns(cycle_end),
                               ds_metrics_timespec_ns(cycle_deadline),
                               ds_metrics_timespec_ns(cycle_cpu_start),
                               ds_metrics_timespec_ns(cycle_cpu_end));

        printf("[BRAKE] Cycle:%lu Seq:%llu Speed:%.2f m/s "
               "Obstacle:%.2f m RequiredGap:%.2f m RequiredA:%.2f m/s2 "
               "State:%s Command:%s Exec:%.3f ms ReleaseLate:%.3f ms %s\n",
               cycles,
               (unsigned long long)state_response.state.sequence_number,
               state_response.state.speed_mps,
               state_response.state.distance_to_obstacle_m,
               assessment.required_gap_m,
               assessment.required_deceleration_mps2,
               brake_state_name(brake_state),
               command.brake_active ? "BRAKE" : "RELEASE",
               execution_ms,
               release_lateness_ms,
               missed ? "DEADLINE MISS" : "ON TIME");

        next_release = add_ms(next_release, BRAKE_PERIOD_MS);
        while (next_release.tv_sec < cycle_end.tv_sec ||
               (next_release.tv_sec == cycle_end.tv_sec &&
                next_release.tv_nsec <= cycle_end.tv_nsec))
            next_release = add_ms(next_release, BRAKE_PERIOD_MS);
        sleep_until(next_release);
    }

    /* Best-effort explicit release on normal shutdown. The plant's command
       lease remains the fallback if this process exits unexpectedly. */
    if (coid != -1) {
        ds_brake_command_t release_command;
        memset(&release_command, 0, sizeof(release_command));
        release_command.type = DS_MSG_APPLY_BRAKE_COMMAND;
        release_command.brake_active = 0;
        release_command.state_sequence_number = state_response.state.sequence_number;
        release_command.command_sequence_number = ++command_sequence;
        release_command.valid_for_ms = DS_BRAKE_COMMAND_VALIDITY_MS;
        ds_command_response_t release_response;
        (void)MsgSend(coid, &release_command, sizeof(release_command),
                      &release_response, sizeof(release_response));
        name_close(coid);
    }
    ds_metrics_stop();

    printf("\n[BRAKE] Terminated. Cycles:%lu Misses:%lu Failed:%lu\n",
           cycles, deadline_misses, failed_cycles);
    if (cycles > 0)
        printf("[BRAKE] Average execution:%.3f ms Maximum:%.3f ms\n",
               total_execution_ms / (double)cycles, max_execution_ms);
    return failed_cycles ? EXIT_FAILURE : EXIT_SUCCESS;
}
