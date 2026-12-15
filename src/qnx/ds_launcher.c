/* DeadlineShield process supervisor for QNX 8.0.
 * Plant readiness is confirmed by the existing GET_VEHICLE_STATE IPC request.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <errno.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>
#include <limits.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/select.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include "ds_common.h"
#include "ds_run_id.h"
#include "ds_sched.h"
#include "ds_supervisor.h"
#include <fcntl.h>
static int control_fd = -1;
/* Only the three clients that outlive guard inherit the read/ack ends.
 * EOF in both directions also handles child exit without a signal race. */
static int drain_request[2] = {-1,-1}, drain_done[2] = {-1,-1};

static int prepare_reporters(void)
{
    char fds[48];
    if (pipe(drain_request) || pipe(drain_done) ||
        drain_request[0] >= FD_SETSIZE || drain_done[0] >= FD_SETSIZE ||
        fcntl(drain_request[1], F_SETFD, FD_CLOEXEC) < 0 ||
        fcntl(drain_done[0], F_SETFD, FD_CLOEXEC) < 0)
        return -1;
    snprintf(fds,sizeof(fds),"%d,%d",drain_request[0],drain_done[1]);
    return setenv("DS_REPORTER_DRAIN",fds,1);
}

static void seal_reporters(void)
{
    unsetenv("DS_REPORTER_DRAIN");
    if (drain_request[0]>=0) close(drain_request[0]);
    if (drain_done[1]>=0) close(drain_done[1]);
    drain_request[0]=drain_done[1]=-1;
}

static int drain_reporters(void)
{
    char byte;
    fd_set readers;
    struct timeval timeout = {1,0};
    seal_reporters();
    close(drain_request[1]);
    FD_ZERO(&readers);
    FD_SET(drain_done[0],&readers);
    int ok = select(drain_done[0]+1,&readers,NULL,NULL,&timeout)>0 &&
             read(drain_done[0],&byte,1)==0;
    close(drain_done[0]);
    if (!ok) fprintf(stderr,"[LAUNCHER][ERROR] reporter drain incomplete\n");
    return ok ? 0 : -1;
}

#define DS_MAX_CHILDREN 8
#define DS_READY_TIMEOUT_S 10
#define DS_STOP_TIMEOUT_S 3
#define DS_POLL_NS 50000000L

typedef struct { const char *name; pid_t pid; int required; } child_t;
static child_t children[DS_MAX_CHILDREN];
static size_t child_count;
static volatile sig_atomic_t stop_requested;
static char binary_dir[PATH_MAX] = ".";
static const char *scenario = "NORMAL";
static const char *friction;
static const char *mode = "normal";
static int want_infotainment, want_inject;
static char infotainment_period[16] = "20", infotainment_work[16] = "8";
static char inject_period[16] = "10", inject_work[16] = "5";
static const char *supervisor_mode_arg;
static const char *supervisor_auto_arg;
static const char *supervisor_miss_arg;
static const char *supervisor_window_arg;
static const char *supervisor_delay_arg;
static const char *supervisor_cpu_arg;
static const char *experiment_id_arg;
static unsigned experiment_duration_s;

static void on_signal(int sig) { (void)sig; stop_requested = 1; }
static int remove_child(size_t i, int status, int expected_stop);
static void log_line(const char *level, const char *msg, const char *name, long value)
{ if(name && value) fprintf(stdout,"[LAUNCHER][%s] %s %s pid=%ld\n",level,msg,name,value); else if(name) fprintf(stdout,"[LAUNCHER][%s] %s %s\n",level,msg,name); else fprintf(stdout,"[LAUNCHER][%s] %s\n",level,msg); fflush(stdout); }
static int scenario_valid(const char *s)
{
    static const char *const names[] = { "NORMAL", "LANE_CHANGE", "SLALOM", "EMERGENCY_BRAKE", "BRAKE_AND_TURN", "MOVING_OBSTACLE", "STEERING_DISTURBANCE", "TIRE_BLOWOUT", "POTHOLE", "SENSOR_NOISE", "SENSOR_FAILURE", "FRICTION_DROP", "OBSTACLE_AVOIDANCE" };
    size_t i; for (i = 0; i < sizeof(names)/sizeof(names[0]); ++i) if (strcmp(s, names[i]) == 0) return 1;
    return 0;
}
static int valid_number(const char *s, double lo, double hi)
{ char *end; double v; errno = 0; v = strtod(s, &end); return !errno && end != s && *end == '\0' && v >= lo && v <= hi; }
static int valid_integer(const char *s, long lo, long hi)
{ char *end; long v; errno = 0; v = strtol(s, &end, 10); return !errno && end != s && *end == '\0' && v >= lo && v <= hi; }
static int valid_experiment_id(const char *s)
{
    return ds_run_id_is_valid(s);
}
static void usage(const char *p)
{
    fprintf(stderr, "Usage: %s [--mode normal|stress|fault] [--scenario NAME] [--friction MU] [--bin-dir DIR] [--infotainment] [--inject] [--ready-timeout SEC]\n", p);
    fprintf(stderr, "  [--supervisor-mode monitor|intervention] [--auto-supervision on|off]\n");
    fprintf(stderr, "  [--miss-threshold N] [--window-size N] [--delay-threshold-ms N] [--cpu-threshold-pct P]\n");
    fprintf(stderr, "  [--inject-period-ms N] [--inject-work-ms N] [--infotainment-period-ms N] [--infotainment-work-ms N]\n");
    fprintf(stderr, "  [--duration-s SEC] [--experiment-id TAG]\n");
    fprintf(stderr, "Commands: status, start infotainment|inject [period_ms work_ms], start task, tune infotainment|inject period_ms work_ms, stop workload, quit\n");
}
static int parse_options(int argc, char **argv, int *ready_timeout)
{
    int i; *ready_timeout = DS_READY_TIMEOUT_S;
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--help")) { usage(argv[0]); exit(EXIT_SUCCESS); }
        else if (!strcmp(argv[i], "--scenario") && i+1 < argc) scenario = argv[++i];
        else if (!strcmp(argv[i], "--friction") && i+1 < argc) friction = argv[++i];
        else if (!strcmp(argv[i], "--mode") && i+1 < argc) mode = argv[++i];
        else if (!strcmp(argv[i], "--supervisor-mode") && i+1 < argc) supervisor_mode_arg = argv[++i];
        else if (!strcmp(argv[i], "--auto-supervision") && i+1 < argc) supervisor_auto_arg = argv[++i];
        else if (!strcmp(argv[i], "--miss-threshold") && i+1 < argc) supervisor_miss_arg = argv[++i];
        else if (!strcmp(argv[i], "--window-size") && i+1 < argc) supervisor_window_arg = argv[++i];
        else if (!strcmp(argv[i], "--delay-threshold-ms") && i+1 < argc) supervisor_delay_arg = argv[++i];
        else if (!strcmp(argv[i], "--cpu-threshold-pct") && i+1 < argc) supervisor_cpu_arg = argv[++i];
        else if (!strcmp(argv[i], "--experiment-id") && i+1 < argc) experiment_id_arg = argv[++i];
        else if (!strcmp(argv[i], "--duration-s") && i+1 < argc) {
            const char *v = argv[++i]; if (!valid_integer(v, 1, 3600)) return -1;
            experiment_duration_s = (unsigned)strtol(v, NULL, 10);
        }
        else if (!strcmp(argv[i], "--infotainment-period-ms") && i+1 < argc) {
            const char *v = argv[++i]; if (!valid_integer(v, 2, 10000)) return -1;
            snprintf(infotainment_period, sizeof(infotainment_period), "%s", v);
        }
        else if (!strcmp(argv[i], "--infotainment-work-ms") && i+1 < argc) {
            const char *v = argv[++i]; if (!valid_integer(v, 0, 10000)) return -1;
            snprintf(infotainment_work, sizeof(infotainment_work), "%s", v);
        }
        else if (!strcmp(argv[i], "--inject-period-ms") && i+1 < argc) {
            const char *v = argv[++i]; if (!valid_integer(v, 1, 60000)) return -1;
            snprintf(inject_period, sizeof(inject_period), "%s", v);
        }
        else if (!strcmp(argv[i], "--inject-work-ms") && i+1 < argc) {
            const char *v = argv[++i]; if (!valid_integer(v, 0, 60000)) return -1;
            snprintf(inject_work, sizeof(inject_work), "%s", v);
        }
        else if (!strcmp(argv[i], "--bin-dir") && i+1 < argc) {
            if (strlen(argv[++i]) + sizeof("/ds_infotainment") > sizeof(binary_dir)) return -1;
            strcpy(binary_dir, argv[i]);
        }
        else if (!strcmp(argv[i], "--ready-timeout") && i+1 < argc) {
            const char *v = argv[++i]; if (!valid_integer(v, 1, 120)) return -1; *ready_timeout = (int)strtol(v, NULL, 10);
        }
        else if (!strcmp(argv[i], "--infotainment")) want_infotainment = 1;
        else if (!strcmp(argv[i], "--inject")) want_inject = 1;
        else if (!strcmp(argv[i],"--control-fd") && i+1 < argc) {
            if (!valid_integer(argv[++i],3,FD_SETSIZE-1)) return -1;
            control_fd = atoi(argv[i]);
            if (fcntl(control_fd,F_SETFD,FD_CLOEXEC)<0) return -1;
            signal(SIGPIPE,SIG_IGN);
        }
        else return -1;
    }
    if (!scenario_valid(scenario) || (friction && !valid_number(friction, 0.10, 1.20)) ||
        (strcmp(mode,"normal") && strcmp(mode,"stress") && strcmp(mode,"fault"))) return -1;
    if (supervisor_mode_arg && strcmp(supervisor_mode_arg, "monitor") &&
        strcmp(supervisor_mode_arg, "intervention")) return -1;
    if (supervisor_auto_arg && strcmp(supervisor_auto_arg, "on") &&
        strcmp(supervisor_auto_arg, "off")) return -1;
    if (supervisor_miss_arg && !valid_integer(supervisor_miss_arg, 1, 20)) return -1;
    if (supervisor_window_arg && !valid_integer(supervisor_window_arg, 1, 20)) return -1;
    if (supervisor_delay_arg && !valid_integer(supervisor_delay_arg, 1, 10000)) return -1;
    if (supervisor_cpu_arg && !valid_number(supervisor_cpu_arg, 1.0, 100.0)) return -1;
    if (experiment_id_arg && !valid_experiment_id(experiment_id_arg)) return -1;
    if (strtol(infotainment_work, NULL, 10) > strtol(infotainment_period, NULL, 10) ||
        strtol(inject_work, NULL, 10) > strtol(inject_period, NULL, 10)) return -1;
    if ((supervisor_miss_arg ? strtol(supervisor_miss_arg, NULL, 10) : 3L) >
        (supervisor_window_arg ? strtol(supervisor_window_arg, NULL, 10) : 20L)) return -1;
    if (!strcmp(mode,"stress")) want_infotainment = 1;
    if (!strcmp(mode,"fault")) { want_infotainment = 1; want_inject = 1; }
    return 0;
}
static int build_path(char *out, size_t cap, const char *name)
{
    size_t dir_len = strlen(binary_dir), name_len = strlen(name);
    if (dir_len + 1U + name_len + 1U > cap) return -1;
    memcpy(out, binary_dir, dir_len);
    out[dir_len] = '/';
    memcpy(out + dir_len + 1U, name, name_len + 1U);
    return 0;
}
static int child_index(const char *name)
{ size_t i; for (i=0;i<child_count;++i) if (!strcmp(children[i].name,name)) return (int)i; return -1; }
static int start_child(const char *name, char *const args[], int required)
{
    char path[PATH_MAX];
    pid_t pid;
    int i, restore_failed = 0;
    int saved_errno;
    sigset_t lifecycle_signals, parent_mask, child_mask;
    struct sigaction default_action;

    if (child_index(name) >= 0) {
        log_line("INFO", "already running", name, 0);
        return 0;
    }
    if (child_count >= DS_MAX_CHILDREN) {
        log_line("ERROR", "child table full", NULL, 0);
        return -1;
    }
    if (build_path(path, sizeof(path), name) != 0) {
        log_line("ERROR", "executable path exceeds PATH_MAX", name, 0);
        return -1;
    }

    /* Keep a pre-exec SIGTERM/SIGINT pending until the fork child has reset
     * the launcher's handlers. Otherwise on_signal() can consume it in the
     * child and execv() then starts a process that never sees shutdown. */
    if (sigemptyset(&lifecycle_signals) == -1 ||
        sigaddset(&lifecycle_signals, SIGINT) == -1 ||
        sigaddset(&lifecycle_signals, SIGTERM) == -1 ||
        sigprocmask(SIG_BLOCK, &lifecycle_signals, &parent_mask) == -1) {
        perror("[LAUNCHER] block child lifecycle signals");
        return -1;
    }
    child_mask = parent_mask;
    (void)sigdelset(&child_mask, SIGINT);
    (void)sigdelset(&child_mask, SIGTERM);

    pid = fork();
    if (pid == -1) {
        saved_errno = errno;
        if (sigprocmask(SIG_SETMASK, &parent_mask, NULL) == -1)
            perror("[LAUNCHER] restore signal mask after fork failure");
        errno = saved_errno;
        perror("[LAUNCHER] fork");
        return -1;
    }
    if (pid == 0) {
        const char *log_dir = getenv("DS_CHILD_LOG_DIR");
        if (log_dir && *log_dir) {
            char log_path[PATH_MAX];
            int length = snprintf(log_path, sizeof(log_path), "%s/%s.err", log_dir, name);
            if (length < 0 || (size_t)length >= sizeof(log_path)) _exit(126);
            int fd = open(log_path, O_WRONLY | O_CREAT | O_APPEND, 0600);
            if (fd < 0 || dup2(fd, STDERR_FILENO) == -1) _exit(126);
            if (fd != STDERR_FILENO) close(fd);
        }
        memset(&default_action, 0, sizeof(default_action));
        default_action.sa_handler = SIG_DFL;
        sigemptyset(&default_action.sa_mask);
        if (sigaction(SIGINT, &default_action, NULL) == -1 ||
            sigaction(SIGTERM, &default_action, NULL) == -1 ||
            sigprocmask(SIG_SETMASK, &child_mask, NULL) == -1)
            _exit(126);
        execv(path, args);
        perror(path);
        _exit(127);
    }

    if (sigprocmask(SIG_SETMASK, &parent_mask, NULL) == -1) {
        perror("[LAUNCHER] restore signal mask after fork");
        restore_failed = 1;
    }
    i = (int)child_count++;
    children[i].name = name;
    children[i].pid = pid;
    children[i].required = required;
    log_line("INFO", "started", name, (long)pid);
    return restore_failed ? -1 : 0;
}
static int plant_ready(void)
{
    int coid = name_open(DS_CHANNEL_NAME, 0); ds_vehicle_request_t req; ds_vehicle_response_t res;
    if (coid == -1) return 0;
    memset(&req,0,sizeof(req)); memset(&res,0,sizeof(res)); req.type = DS_MSG_GET_VEHICLE_STATE;
    if (MsgSend(coid,&req,sizeof(req),&res,sizeof(res)) == -1 || res.status != DS_STATUS_OK) { name_close(coid); return 0; }
    name_close(coid); return 1;
}
static int wait_plant_ready(int timeout_s)
{
    struct timespec start, now, pause; clock_gettime(CLOCK_MONOTONIC,&start);
    pause.tv_sec=0; pause.tv_nsec=DS_POLL_NS;
    for (;;) {
        if (stop_requested) return -1;
        int st; pid_t r=waitpid(children[0].pid,&st,WNOHANG);
        if (r == children[0].pid) {
            int intentional_stop = stop_requested;
            remove_child(0,st,intentional_stop);
            if(!intentional_stop)
                log_line("ERROR","plant exited before IPC ready",NULL,0);
            return -1;
        }
        if (plant_ready()) { log_line("READY","plant IPC responds on",DS_CHANNEL_NAME,0); return 0; }
        clock_gettime(CLOCK_MONOTONIC,&now);
        if (now.tv_sec-start.tv_sec >= timeout_s) { log_line("ERROR","plant readiness timeout",NULL,0); return -1; }
        if (stop_requested) return -1;
        nanosleep(&pause,NULL);
    }
}
static int remove_child(size_t i, int status, int expected_stop)
{
    int exited_ok = WIFEXITED(status) && WEXITSTATUS(status) == 0;
    int signaled_as_requested = expected_stop && WIFSIGNALED(status) &&
                                WTERMSIG(status) == SIGTERM;
    long code = WIFEXITED(status) ? WEXITSTATUS(status) :
                (WIFSIGNALED(status) ? WTERMSIG(status) : -1);
    const char *message = exited_ok ? "child exited cleanly" :
        (signaled_as_requested ? "child stopped on SIGTERM" :
                                 "child terminated unexpectedly");
    printf("[LAUNCHER][%s] %s %s pid=%ld %s=%ld\n",
        exited_ok || signaled_as_requested ? "HEALTH" : "ERROR", message,
        children[i].name,(long)children[i].pid,WIFEXITED(status)?"exit":"signal",code);
    fflush(stdout);
    children[i]=children[child_count-1]; --child_count;
    return exited_ok || signaled_as_requested;
}
static int poll_children(int fail_on_required)
{
    size_t i=0; int failure=0;
    while (i<child_count) { int st; pid_t r=waitpid(children[i].pid,&st,WNOHANG);
        if (r==children[i].pid) {
            int req=children[i].required;
            int intentional_stop=stop_requested;
            remove_child(i,st,intentional_stop);
            if(req && !intentional_stop) failure=1;
        }
        else ++i;
    }
    return failure && fail_on_required ? -1 : 0;
}
static int stop_named(const char *name)
{
    int ix=child_index(name);
    if(ix<0) return 0;
    pid_t pid=children[ix].pid;
    int status;
    struct timespec start,now,pause;
    pid_t r=waitpid(pid,&status,WNOHANG);
    if(r==pid) return remove_child((size_t)ix,status,0) ? 0 : -1;
    if(r==-1 && errno!=EINTR)
        log_line("ERROR","waitpid failed before shutdown; attempting termination",name,(long)pid);
    log_line("INFO","stopping",name,(long)pid);
    /* A supervisor may have suspended an optional child with SIGSTOP. Resume
     * it first so its SIGTERM handler and cleanup path can run. */
    if(kill(pid,SIGCONT)==-1 && errno!=ESRCH)
        log_line("ERROR","SIGCONT failed before termination",name,(long)pid);
    if(kill(pid,SIGTERM)==-1 && errno!=ESRCH)
        log_line("ERROR","SIGTERM failed",name,(long)pid);
    clock_gettime(CLOCK_MONOTONIC,&start);
    pause.tv_sec=0; pause.tv_nsec=50000000L;
    for (;;) {
        r=waitpid(pid,&status,WNOHANG);
        if(r==pid) return remove_child((size_t)ix,status,1) ? 0 : -1;
        if(r==-1 && errno!=EINTR) break;
        clock_gettime(CLOCK_MONOTONIC,&now);
        if(now.tv_sec-start.tv_sec>=DS_STOP_TIMEOUT_S) break;
        nanosleep(&pause,NULL);
    }
    log_line("ERROR","child did not stop before timeout; sending SIGKILL",name,(long)pid);
    (void)kill(pid,SIGKILL);
    do { r=waitpid(pid,&status,0); } while(r==-1 && errno==EINTR);
    if(r==pid) remove_child((size_t)ix,status,0);
    else {
        log_line("ERROR","failed to reap child",name,(long)pid);
        children[ix]=children[child_count-1]; --child_count;
    }
    return -1;
}
static int stop_all(void)
{
    static const char *const order[] = {
        "ds_inject", "ds_infotainment", "ds_task",
        "ds_telemetry", "ds_guard", "ds_stability",
        "ds_brake", "ds_plant"
    };
    size_t i;
    int failed=drain_reporters()!=0;
    for(i=0;i<sizeof(order)/sizeof(order[0]);++i)
        if(child_index(order[i])>=0 && stop_named(order[i])!=0) failed=1;
    while(child_count)
        if(stop_named(children[child_count-1].name)!=0) failed=1;
    return failed ? -1 : 0;
}
static int start_workload(const char *which)
{
    char *inf[] = { "ds_infotainment", (char *)infotainment_period, (char *)infotainment_work, NULL };
    char *inj[] = { "ds_inject", (char *)inject_period, (char *)inject_work, NULL };
    char *task[] = { "ds_task", NULL };
    if (!strcmp(which,"infotainment")) {
        printf("[LAUNCHER][WORKLOAD] name=ds_infotainment period_ms=%s work_ms=%s\n",
               infotainment_period, infotainment_work); fflush(stdout);
        return start_child("ds_infotainment",inf,0);
    }
    if (!strcmp(which,"inject")) {
        printf("[LAUNCHER][WORKLOAD] name=ds_inject period_ms=%s work_ms=%s\n",
               inject_period, inject_work); fflush(stdout);
        return start_child("ds_inject",inj,0);
    }
    if (!strcmp(which,"task")) return start_child("ds_task",task,0);
    return -1;
}
static int configure_workload(const char *which, const char *period, const char *work,
                              int restart_if_running)
{
    char *stored_period, *stored_work;
    const char *process_name;
    long min_period, max_period, parsed_period, parsed_work;
    int running_index;
    if (!strcmp(which, "infotainment")) {
        stored_period = infotainment_period; stored_work = infotainment_work;
        process_name = "ds_infotainment";
        min_period = 2; max_period = 10000;
    } else if (!strcmp(which, "inject")) {
        stored_period = inject_period; stored_work = inject_work;
        process_name = "ds_inject";
        min_period = 1; max_period = 60000;
    } else return -1;
    if (!valid_integer(period, min_period, max_period) ||
        !valid_integer(work, 0, max_period)) return -1;
    parsed_period = strtol(period, NULL, 10);
    parsed_work = strtol(work, NULL, 10);
    if (parsed_work > parsed_period) return -1;
    running_index = child_index(!strcmp(which, "inject") ? "ds_inject" : "ds_infotainment");
    if (running_index >= 0 && !restart_if_running) {
        log_line("ERROR", "stop workload or use tune before changing intensity", which, 0);
        return -1;
    }
    if (running_index >= 0 && stop_named(!strcmp(which, "inject") ? "ds_inject" : "ds_infotainment") != 0)
        return -1;
    snprintf(stored_period, 16, "%ld", parsed_period);
    snprintf(stored_work, 16, "%ld", parsed_work);
    printf("[LAUNCHER][WORKLOAD] tuned name=%s period_ms=%s work_ms=%s\n",
           process_name, stored_period, stored_work);
    fflush(stdout);
    if (running_index >= 0) return start_workload(which);
    return 0;
}
static void show_status(void)
{ size_t i; printf("[LAUNCHER][HEALTH] mode=%s scenario=%s children=%lu plant_ipc=%s\n",mode,scenario,(unsigned long)child_count,plant_ready()?"ready":"unavailable"); for(i=0;i<child_count;++i) printf("  %-18s pid=%ld role=%s\n",children[i].name,(long)children[i].pid,children[i].required?"core":"optional"); fflush(stdout); }
static int measured(const child_t *child)
{
    ds_sample_query_t q = { .type=DS_SUP_MSG_SAMPLES, .pid=child->pid };
    ds_supervisor_reply_t reply = {0};
    snprintf(q.source,sizeof(q.source),"%s",child->name);
    int c = name_open(DS_SUPERVISOR_CHANNEL,0);
    if (c < 0) return 0;
    uint64_t timeout = 200000000ULL;
    int ok = TimerTimeout(CLOCK_MONOTONIC,_NTO_TIMEOUT_SEND|_NTO_TIMEOUT_REPLY,
                          NULL,&timeout,NULL)==0 &&
             MsgSend(c,&q,sizeof(q),&reply,sizeof(reply))==0 && reply.sequence;
    name_close(c);
    return ok;
}

static int await_samples(const char *only)
{
    struct timespec pause = {0,DS_POLL_NS};
    for (int n=0; n<100 && !stop_requested; ++n) {
        if (!only && poll_children(1)) return -1;
        int count=0;
        for (size_t i=0;i<child_count;i++) {
            if (only && strcmp(only,children[i].name)) continue;
            if (!measured(&children[i])) {
                if (n==99) log_line("ERROR","no task records",children[i].name,children[i].pid);
                break;
            }
            ++count;
        }
        if (count==(only?1:(int)child_count)) return 0;
        if (only && child_index(only)<0) return -1;
        nanosleep(&pause,NULL);
    }
    return -1;
}

static int remote_operation(void)
{
    char op;
    if (read(control_fd,&op,1)!=1) return -1;
    const char *names[]={"ds_inject","ds_infotainment","ds_task"};
    int rc=-1;
    if (op>='0' && op<='5') {
        const char *name=names[(op-'0')%3];
        if (op<'3') {
            if (child_index(name)<0 && start_workload(name+3)==0) {
                rc=await_samples(name);
                if (rc) stop_named(name);
            }
        } else if (child_index(name)>=0) rc=stop_named(name);
    }
    return write(control_fd,rc?"E":"K",1)==1?0:-1;
}

static int command_loop(unsigned duration_s)
{
    char line[128]; int stdin_open=control_fd<0;
    if (control_fd>=0 && (await_samples(NULL) || stop_requested || write(control_fd,"R",1)!=1)) return -1;
    struct timespec experiment_start;
    clock_gettime(CLOCK_MONOTONIC, &experiment_start);
    printf("[LAUNCHER] Commands: status, start infotainment|inject [period_ms work_ms], start task, tune infotainment|inject period_ms work_ms, stop workload, quit\n");
    fflush(stdout);
    while(!stop_requested) {
        fd_set rfds; struct timeval tv; int r;
        FD_ZERO(&rfds); if(stdin_open) FD_SET(STDIN_FILENO,&rfds);
        tv.tv_sec=0; tv.tv_usec=200000;
        if(control_fd>=0) FD_SET(control_fd,&rfds);
        r=select(control_fd>=0?control_fd+1:stdin_open?1:0,&rfds,NULL,NULL,&tv);
        if(r<0 && errno!=EINTR) { perror("launcher select"); return -1; }
        if(r>0 && control_fd>=0 && remote_operation()) return -1;
        if(r>0 && stdin_open) {
            if(!fgets(line,sizeof(line),stdin)) { stdin_open=0; clearerr(stdin); }
            else {
                char *tokens[5], *save=NULL, *token; unsigned count=0;
                token=strtok_r(line," \t\r\n",&save);
                while(token && count<5U) { tokens[count++]=token; token=strtok_r(NULL," \t\r\n",&save); }
                if(count==1U && (!strcmp(tokens[0],"quit")||!strcmp(tokens[0],"exit"))) return 0;
                else if(count==1U && !strcmp(tokens[0],"status")) show_status();
                else if((count==2U || count==4U) && !strcmp(tokens[0],"start")) {
                    if(count==4U && configure_workload(tokens[1],tokens[2],tokens[3],0)!=0)
                        fprintf(stderr,"[LAUNCHER] invalid workload parameters or workload already running\n");
                    else if(start_workload(tokens[1])!=0)
                        fprintf(stderr,"[LAUNCHER] unknown workload or start failed\n");
                }
                else if(count==4U && !strcmp(tokens[0],"tune")) {
                    if(configure_workload(tokens[1],tokens[2],tokens[3],1)!=0)
                        fprintf(stderr,"[LAUNCHER] workload tuning failed\n");
                }
                else if(count==2U && !strcmp(tokens[0],"stop") &&
                        (!strcmp(tokens[1],"infotainment")||!strcmp(tokens[1],"inject")||!strcmp(tokens[1],"task"))) {
                    const char *name=!strcmp(tokens[1],"inject")?"ds_inject":
                        !strcmp(tokens[1],"task")?"ds_task":"ds_infotainment";
                    if(stop_named(name)!=0) fprintf(stderr,"[LAUNCHER] workload stop failed: %s\n",name);
                }
                else fprintf(stderr,"[LAUNCHER] unknown command\n");
            }
        }
        /* A termination signal can interrupt select while children are
         * beginning their ordered shutdown. Do not turn that expected IPC
         * teardown into a runtime-health failure. */
        if(stop_requested) break;
        if (poll_children(1)) { log_line("ERROR","required process exited; shutting down",NULL,0); return -1; }
        if (duration_s != 0U) {
            struct timespec current;
            clock_gettime(CLOCK_MONOTONIC, &current);
            if (current.tv_sec - experiment_start.tv_sec - (current.tv_nsec < experiment_start.tv_nsec) >= (time_t)duration_s) {
                log_line("INFO", "experiment duration reached; stopping", NULL, 0);
                return 0;
            }
        }
        if(stop_requested) break;
        if(!plant_ready() && !stop_requested) { log_line("ERROR","plant IPC became unavailable",NULL,0); return -1; }
    }
    return 0;
}
int main(int argc,char **argv)
{
    int timeout, rc=EXIT_FAILURE; char *plant_args[4];
    char effective_experiment_id[DS_RUN_ID_CAPACITY];
    char escaped_experiment_id[DS_RUN_ID_MAX_LENGTH * 4U + 4U];
    int experiment_id_status;
    signal(SIGINT,on_signal); signal(SIGTERM,on_signal);
    if(parse_options(argc,argv,&timeout)) { usage(argv[0]); return EXIT_FAILURE; }
    experiment_id_status = ds_run_id_load(effective_experiment_id,
        experiment_id_arg != NULL ? experiment_id_arg : getenv("DS_EXPERIMENT_ID"));
    if (experiment_id_status < 0) {
        ds_run_id_escape(getenv("DS_EXPERIMENT_ID"), escaped_experiment_id,
                         sizeof(escaped_experiment_id));
        fprintf(stderr, "[LAUNCHER][WARN] invalid inherited DS_EXPERIMENT_ID value=\"%s\"; using %s\n",
                escaped_experiment_id, DS_RUN_ID_DEFAULT);
    }
    if (setenv("DS_EXPERIMENT_ID", effective_experiment_id, 1) == -1 ||
        setenv("DS_VEHICLE_SCENARIO", scenario, 1) == -1) {
        perror("[LAUNCHER] set DS_EXPERIMENT_ID");
        return EXIT_FAILURE;
    }
    if ((supervisor_mode_arg && setenv("DS_SUPERVISOR_MODE", supervisor_mode_arg, 1) == -1) ||
        (supervisor_auto_arg && setenv("DS_SUPERVISOR_AUTO", supervisor_auto_arg, 1) == -1) ||
        (supervisor_miss_arg && setenv("DS_SUPERVISOR_MISS_THRESHOLD", supervisor_miss_arg, 1) == -1) ||
        (supervisor_window_arg && setenv("DS_SUPERVISOR_WINDOW", supervisor_window_arg, 1) == -1) ||
        (supervisor_delay_arg && setenv("DS_SUPERVISOR_DELAY_THRESHOLD_MS", supervisor_delay_arg, 1) == -1) ||
        (supervisor_cpu_arg && setenv("DS_SUPERVISOR_CPU_THRESHOLD_PCT", supervisor_cpu_arg, 1) == -1)) {
        perror("[LAUNCHER] set supervisor configuration");
        return EXIT_FAILURE;
    }
    (void)ds_sched_configure_current("ds_launcher", SCHED_RR, 20);
    printf("[LAUNCHER][START] mode=%s scenario=%s friction=%s experiment_id=%s duration_s=%u\n",
           mode,scenario,friction?friction:"default",
           effective_experiment_id, experiment_duration_s);
    plant_args[0]="ds_plant"; plant_args[1]=(char *)scenario; plant_args[2]=(char *)friction; plant_args[3]=NULL;
    if(!friction) plant_args[2]=NULL;
    if (prepare_reporters()) { perror("reporter pipes"); return EXIT_FAILURE; }
    if(start_child("ds_plant",plant_args,1)) goto shutdown;
    if(wait_plant_ready(timeout)) {
        if(stop_requested) rc=EXIT_SUCCESS;
        goto shutdown;
    }
    { char *a[]={"ds_brake",NULL}; if(start_child("ds_brake",a,1)) goto shutdown; }
    { char *a[]={"ds_stability",NULL}; if(start_child("ds_stability",a,1)) goto shutdown; }
    seal_reporters();
    { char *a[]={"ds_guard",NULL}; if(start_child("ds_guard",a,1)) goto shutdown; }
    { char *a[]={"ds_telemetry",NULL}; if(start_child("ds_telemetry",a,1)) goto shutdown; }
    if(!strcmp(mode,"stress")) { char *a[]={"ds_task",NULL}; if(start_child("ds_task",a,0)) goto shutdown; }
    if(want_infotainment && start_workload("infotainment")) goto shutdown;
    if(want_inject && start_workload("inject")) goto shutdown;
    show_status(); rc=command_loop(experiment_duration_s)==0?EXIT_SUCCESS:EXIT_FAILURE;
shutdown:
    log_line("INFO","shutting down children",NULL,0);
    if(stop_all()!=0) {
        log_line("ERROR","shutdown completed with child failures",NULL,0);
        rc=EXIT_FAILURE;
    } else {
        log_line("INFO","shutdown complete",NULL,0);
    }
    return rc;
}
