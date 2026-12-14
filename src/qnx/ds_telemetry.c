#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include "ds_common.h"
#include "ds_sched.h"
#include "ds_metrics.h"

#define LOG_PERIOD_MS 100
#define LOG_PATH "/tmp/deadlineshield_vehicle.csv"
static volatile sig_atomic_t running = 1;
static volatile sig_atomic_t execution_stage;
enum {
    STAGE_STARTUP = 1, STAGE_NAME_OPEN, STAGE_FILE_OPEN, STAGE_HEADER_IO,
    STAGE_MSGSEND, STAGE_CSV_WRITE, STAGE_CSV_FLUSH, STAGE_SLEEP, STAGE_CLEANUP
};

static void stop(int sig)
{
    int saved_errno = errno;
    const char *message;
    size_t length;
    if (sig != SIGINT && sig != SIGTERM)
        return;
    running = 0;
    switch (execution_stage) {
    case STAGE_NAME_OPEN:
        message = "[TELEMETRY] signal handler ran at name_open\n";
        length = sizeof("[TELEMETRY] signal handler ran at name_open\n") - 1U;
        break;
    case STAGE_FILE_OPEN:
        message = "[TELEMETRY] signal handler ran at fopen\n";
        length = sizeof("[TELEMETRY] signal handler ran at fopen\n") - 1U;
        break;
    case STAGE_HEADER_IO:
        message = "[TELEMETRY] signal handler ran at header I/O\n";
        length = sizeof("[TELEMETRY] signal handler ran at header I/O\n") - 1U;
        break;
    case STAGE_MSGSEND:
        message = "[TELEMETRY] signal handler ran at MsgSend\n";
        length = sizeof("[TELEMETRY] signal handler ran at MsgSend\n") - 1U;
        break;
    case STAGE_CSV_WRITE:
    case STAGE_CSV_FLUSH:
        message = "[TELEMETRY] signal handler ran at CSV I/O\n";
        length = sizeof("[TELEMETRY] signal handler ran at CSV I/O\n") - 1U;
        break;
    case STAGE_SLEEP:
        message = "[TELEMETRY] signal handler ran at sleep\n";
        length = sizeof("[TELEMETRY] signal handler ran at sleep\n") - 1U;
        break;
    default:
        message = "[TELEMETRY] signal handler ran at startup/cleanup\n";
        length = sizeof("[TELEMETRY] signal handler ran at startup/cleanup\n") - 1U;
        break;
    }
    (void)write(STDERR_FILENO, message, length);
    errno = saved_errno;
}
static int wait_until(struct timespec *t)
{
    int rc;
    do { rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, t, NULL); }
    while (rc == EINTR && running);
    return rc;
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : LOG_PATH;
    if (argc > 2) { fprintf(stderr, "usage: %s [csv-path]\n", argv[0]); return EXIT_FAILURE; }
    struct sigaction action;
    memset(&action, 0, sizeof(action));
    action.sa_handler = stop;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;
    if (sigaction(SIGINT, &action, NULL) == -1 ||
        sigaction(SIGTERM, &action, NULL) == -1) {
        perror("telemetry sigaction");
        return EXIT_FAILURE;
    }
    sigset_t old_mask, pending, shutdown_set;
    if (sigprocmask(SIG_SETMASK, NULL, &old_mask) == -1) {
        perror("telemetry sigprocmask query");
        return EXIT_FAILURE;
    }
    if (sigpending(&pending) == -1) {
        perror("telemetry sigpending query");
        return EXIT_FAILURE;
    }
    fprintf(stderr, "[TELEMETRY] startup pid=%ld sigterm_blocked=%d sigint_blocked=%d sigterm_pending=%d sigint_pending=%d main-thread-only\n",
            (long)getpid(), sigismember(&old_mask, SIGTERM),
            sigismember(&old_mask, SIGINT), sigismember(&pending, SIGTERM),
            sigismember(&pending, SIGINT));
    if (sigemptyset(&shutdown_set) == -1 ||
        sigaddset(&shutdown_set, SIGINT) == -1 ||
        sigaddset(&shutdown_set, SIGTERM) == -1 ||
        sigprocmask(SIG_UNBLOCK, &shutdown_set, NULL) == -1) {
        perror("telemetry unblock shutdown signals");
        return EXIT_FAILURE;
    }
    (void)ds_sched_configure_current("ds_telemetry", SCHED_RR, 15);
    execution_stage = STAGE_NAME_OPEN;
    int coid = name_open(DS_CHANNEL_NAME, 0);
    if (coid == -1) { perror("telemetry name_open"); return EXIT_FAILURE; }
    execution_stage = STAGE_FILE_OPEN;
    FILE *fp = fopen(path, "w");
    if (!fp) { perror("telemetry fopen"); name_close(coid); return EXIT_FAILURE; }
    execution_stage = STAGE_HEADER_IO;
    fprintf(fp, "monotonic_elapsed_s,simulation_time_s,sequence,x_m,y_m,speed_mps,lateral_velocity_mps,heading_rad,yaw_rate_radps,steering_angle_rad,lateral_acceleration_mps2,distance_to_obstacle_m,closing_speed_mps,lead_speed_mps,lead_deceleration_mps2,available_braking_deceleration_mps2,requested_deceleration_mps2,accepted_deceleration_mps2,applied_deceleration_mps2,measured_deceleration_mps2,brake_active,command_status,command_sequence,accepted_command_sequence\n");
    fflush(fp);
    fprintf(stderr, "[TELEMETRY] ready pid=%ld csv=%s\n", (long)getpid(), path);
    (void)ds_metrics_start("ds_telemetry");
    struct timespec start, release;
    clock_gettime(CLOCK_MONOTONIC, &start); release = start;
    ds_vehicle_request_t req; memset(&req, 0, sizeof(req)); req.type = DS_MSG_GET_VEHICLE_STATE;
    while (running) {
        ds_vehicle_response_t res; memset(&res, 0, sizeof(res));
        struct timespec cycle_start, cycle_cpu_start, ipc_start, ipc_end;
        uint64_t release_ns = ds_metrics_timespec_ns(release);
        clock_gettime(CLOCK_MONOTONIC, &cycle_start);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_start);
        execution_stage = STAGE_MSGSEND;
        clock_gettime(CLOCK_MONOTONIC, &ipc_start);
        long send_result = MsgSend(coid, &req, sizeof(req), &res, sizeof(res));
        int send_error = errno;
        clock_gettime(CLOCK_MONOTONIC, &ipc_end);
        ds_metrics_record_ipc("plant_get_state",
                              ds_metrics_timespec_ns(ipc_start),
                              ds_metrics_timespec_ns(ipc_end),
                              send_result != -1 && res.status == DS_STATUS_OK);
        if (!running) {
            if (send_result == -1 && send_error == EINTR)
                fprintf(stderr, "[TELEMETRY] shutdown observed after MsgSend EINTR\n");
            else
                fprintf(stderr, "[TELEMETRY] shutdown observed after MsgSend reply\n");
            break;
        }
        if (send_result == -1 || res.status != DS_STATUS_OK) {
            perror("telemetry state request");
            break;
        }
        execution_stage = STAGE_CSV_WRITE;
        struct timespec sample_time;
        clock_gettime(CLOCK_MONOTONIC, &sample_time);
        double t = (double)(sample_time.tv_sec - start.tv_sec) +
                   (double)(sample_time.tv_nsec - start.tv_nsec) / 1e9;
        const ds_vehicle_state_t *s = &res.state;
        fprintf(fp, "%.6f,%.6f,%llu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%llu,%llu\n",
                t, s->simulation_time_s,
                (unsigned long long)s->sequence_number, s->x_m, s->y_m, s->speed_mps,
                s->lateral_velocity_mps, s->heading_rad, s->yaw_rate_radps,
                s->steering_angle_rad, s->lateral_acceleration_mps2,
                s->distance_to_obstacle_m, s->closing_speed_mps,
                s->lead_speed_mps, s->lead_deceleration_mps2,
                s->braking_deceleration_mps2, s->requested_deceleration_mps2,
                s->accepted_deceleration_mps2, s->applied_deceleration_mps2,
                s->measured_deceleration_mps2,
                s->brake_active, s->brake_command_status,
                (unsigned long long)s->brake_command_sequence,
                (unsigned long long)s->accepted_command_sequence);
        execution_stage = STAGE_CSV_FLUSH;
        if (fflush(fp) != 0) { perror("telemetry write"); break; }
        struct timespec cycle_end, cycle_cpu_end;
        clock_gettime(CLOCK_MONOTONIC, &cycle_end);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_end);
        ds_metrics_record_task("telemetry_cycle", release_ns,
                               ds_metrics_timespec_ns(cycle_start),
                               ds_metrics_timespec_ns(cycle_end),
                               release_ns + (uint64_t)LOG_PERIOD_MS * 1000000ULL,
                               ds_metrics_timespec_ns(cycle_cpu_start),
                               ds_metrics_timespec_ns(cycle_cpu_end));
        release.tv_nsec += LOG_PERIOD_MS * 1000000L;
        while (release.tv_nsec >= 1000000000L) { release.tv_nsec -= 1000000000L; ++release.tv_sec; }
        execution_stage = STAGE_SLEEP;
        int rc = wait_until(&release);
        if (rc != 0 && rc != EINTR) { errno = rc; perror("telemetry sleep"); break; }
    }
execution_stage = STAGE_CLEANUP;
    fprintf(stderr, "[TELEMETRY] cleanup: closing CSV and IPC connection pid=%ld\n", (long)getpid());
    fclose(fp);
    name_close(coid);
    ds_metrics_stop();
    return EXIT_SUCCESS;
}