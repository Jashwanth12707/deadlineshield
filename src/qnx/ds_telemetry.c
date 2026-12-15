#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include "ds_common.h"
#include "ds_run_id.h"
#include "ds_sched.h"
#include "ds_metrics.h"

#define LOG_PERIOD_MS 100
#define LOG_PATH "/tmp/deadlineshield_vehicle.csv"
static volatile sig_atomic_t running = 1;
static volatile sig_atomic_t stop_signal;
static volatile sig_atomic_t execution_stage;
static int dashboard_socket = -1;
static uint64_t dashboard_sequence;
static uint64_t dashboard_dropped;
static char experiment_id[DS_RUN_ID_CAPACITY];
static const char *vehicle_scenario = "UNKNOWN";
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
    stop_signal = sig;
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
static int open_dashboard_udp(void)
{
    const char *host = getenv("DS_DASHBOARD_HOST");
    const char *port_text = getenv("DS_TELEMETRY_PORT");
    struct sockaddr_in address;
    char *end;
    long port = 5005;
    int flags;
    if (host == NULL || host[0] == '\0') return 0;
    if (port_text != NULL && port_text[0] != '\0') {
        errno = 0;
        port = strtol(port_text, &end, 10);
        if (errno || end == port_text || *end || port < 1 || port > 65535) {
            fprintf(stderr, "[TELEMETRY][WARN] invalid DS_TELEMETRY_PORT; UDP disabled\n");
            return -1;
        }
    }
    memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &address.sin_addr) != 1) {
        fprintf(stderr, "[TELEMETRY][WARN] DS_DASHBOARD_HOST must be an IPv4 address; UDP disabled\n");
        return -1;
    }
    dashboard_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (dashboard_socket == -1) {
        perror("[TELEMETRY][WARN] UDP socket");
        return -1;
    }
    flags = fcntl(dashboard_socket, F_GETFL, 0);
    if (flags == -1 || fcntl(dashboard_socket, F_SETFL, flags | O_NONBLOCK) == -1 ||
        connect(dashboard_socket, (struct sockaddr *)&address, sizeof(address)) == -1) {
        perror("[TELEMETRY][WARN] UDP setup");
        close(dashboard_socket);
        dashboard_socket = -1;
        return -1;
    }
    fprintf(stderr, "[TELEMETRY][INFO] UDP vehicle telemetry target=%s:%ld\n", host, port);
    return 0;
}

static void load_experiment_id(void)
{
    const char *text = getenv("DS_EXPERIMENT_ID");
    char escaped[DS_RUN_ID_MAX_LENGTH * 4U + 4U];
    int result = ds_run_id_load(experiment_id, text);
    if (result < 0) {
        ds_run_id_escape(text, escaped, sizeof(escaped));
        fprintf(stderr, "[TELEMETRY][WARN] invalid DS_EXPERIMENT_ID value=\"%s\"; using %s\n",
                escaped, DS_RUN_ID_DEFAULT);
    }
    fprintf(stderr, "[TELEMETRY][INFO] run_id=%s\n", experiment_id);
}

static void publish_vehicle_udp(const ds_vehicle_state_t *s, double elapsed_s)
{
    char packet[1400];
    struct timespec now;
    int length;
    ssize_t sent;
    if (dashboard_socket == -1) return;
    if (clock_gettime(CLOCK_MONOTONIC, &now) == -1) return;
    ++dashboard_sequence;
    length = snprintf(packet, sizeof(packet),
        "{\"version\":1,\"type\":\"vehicle\",\"source\":\"qnx\",\"run_id\":\"%s\",\"scenario\":\"%s\",\"seq\":%llu,\"mono_ns\":%llu,\"elapsed_s\":%.6f,\"dropped\":%llu,\"stale_after_ms\":750,\"state\":{\"simulation_time_s\":%.6f,\"x_m\":%.9g,\"y_m\":%.9g,\"speed_mps\":%.9g,\"lateral_velocity_mps\":%.9g,\"heading_rad\":%.9g,\"yaw_rate_radps\":%.9g,\"steering_angle_rad\":%.9g,\"lateral_acceleration_mps2\":%.9g,\"distance_to_obstacle_m\":%.9g,\"closing_speed_mps\":%.9g,\"lead_speed_mps\":%.9g,\"lead_deceleration_mps2\":%.9g,\"braking_deceleration_mps2\":%.9g,\"requested_deceleration_mps2\":%.9g,\"accepted_deceleration_mps2\":%.9g,\"applied_deceleration_mps2\":%.9g,\"measured_deceleration_mps2\":%.9g,\"brake_active\":%s,\"command_status\":%d,\"command_sequence\":%llu,\"accepted_command_sequence\":%llu}}",
        experiment_id, vehicle_scenario, (unsigned long long)dashboard_sequence,
        (unsigned long long)now.tv_sec * 1000000000ULL + (unsigned long long)now.tv_nsec,
        elapsed_s, (unsigned long long)dashboard_dropped,
        s->simulation_time_s, s->x_m, s->y_m, s->speed_mps,
        s->lateral_velocity_mps, s->heading_rad, s->yaw_rate_radps,
        s->steering_angle_rad, s->lateral_acceleration_mps2,
        s->distance_to_obstacle_m, s->closing_speed_mps,
        s->lead_speed_mps, s->lead_deceleration_mps2,
        s->braking_deceleration_mps2, s->requested_deceleration_mps2,
        s->accepted_deceleration_mps2, s->applied_deceleration_mps2,
        s->measured_deceleration_mps2, s->brake_active ? "true" : "false",
        s->brake_command_status, (unsigned long long)s->brake_command_sequence,
        (unsigned long long)s->accepted_command_sequence);
    if (length < 0 || (size_t)length >= sizeof(packet)) {
        ++dashboard_dropped;
        return;
    }
    sent = send(dashboard_socket, packet, (size_t)length, 0);
    if (sent != length) ++dashboard_dropped;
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
    int exit_status = EXIT_SUCCESS;
    const char *exit_reason = "signal";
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
    load_experiment_id();
    const char *scenario = getenv("DS_VEHICLE_SCENARIO");
    if (scenario && *scenario && strlen(scenario) <= 32 &&
        strspn(scenario, "ABCDEFGHIJKLMNOPQRSTUVWXYZ_") == strlen(scenario))
        vehicle_scenario = scenario;
    if (sigemptyset(&shutdown_set) == -1 ||
        sigaddset(&shutdown_set, SIGINT) == -1 ||
        sigaddset(&shutdown_set, SIGTERM) == -1 ||
        sigprocmask(SIG_UNBLOCK, &shutdown_set, NULL) == -1) {
        perror("telemetry unblock shutdown signals");
        return EXIT_FAILURE;
    }
    (void)ds_sched_configure_current("ds_telemetry", SCHED_RR, 15);
    (void)open_dashboard_udp();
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
            if (send_result == -1 && send_error == EINTR && running) {
                fprintf(stderr, "[TELEMETRY][WARN] interrupted plant MsgSend; retrying\n");
                continue;
            }
            if (send_result == -1) {
                errno = send_error;
                perror("telemetry state request");
            } else {
                fprintf(stderr, "[TELEMETRY][ERROR] plant returned status=%d\n", res.status);
            }
            exit_status = EXIT_FAILURE;
            exit_reason = send_result == -1 ? "plant_ipc_failure" : "plant_protocol_error";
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
        if (fflush(fp) != 0 || ferror(fp)) {
            perror("telemetry write");
            exit_status = EXIT_FAILURE;
            exit_reason = "csv_write_failure";
            break;
        }
        publish_vehicle_udp(s, t);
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
        if (rc != 0 && rc != EINTR) {
            errno = rc; perror("telemetry sleep");
            exit_status = EXIT_FAILURE;
            exit_reason = "timer_failure";
            break;
        }
    }
execution_stage = STAGE_CLEANUP;
    fprintf(stderr, "[TELEMETRY] cleanup: reason=%s status=%d closing CSV and IPC connection pid=%ld\n",
            exit_reason, exit_status, (long)getpid());
    fprintf(stderr, "[TELEMETRY] signal=%d udp_drops=%llu\n", (int)stop_signal,
            (unsigned long long)dashboard_dropped);
    if (fclose(fp)) { perror("telemetry fclose"); exit_status = EXIT_FAILURE; }
    name_close(coid);
    if (dashboard_socket != -1) close(dashboard_socket);
    ds_metrics_stop();
    return exit_status;
}
