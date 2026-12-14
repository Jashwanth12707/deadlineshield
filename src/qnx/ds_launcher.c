/* DeadlineShield process supervisor for QNX 8.0.
 * Plant readiness is confirmed by the existing GET_VEHICLE_STATE IPC request.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <errno.h>
#include <time.h>
#include <unistd.h>
#include <limits.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/select.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include "ds_common.h"
#include "ds_sched.h"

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
static const char *infotainment_period = "20", *infotainment_work = "8";
static const char *inject_period = "10", *inject_work = "5";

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
static void usage(const char *p)
{
    fprintf(stderr, "Usage: %s [--mode normal|stress|fault] [--scenario NAME] [--friction MU] [--bin-dir DIR] [--infotainment] [--inject] [--ready-timeout SEC]\n", p);
    fprintf(stderr, "Commands while running: status, start infotainment|inject, stop infotainment|inject, quit\n");
}
static int parse_options(int argc, char **argv, int *ready_timeout)
{
    int i; *ready_timeout = DS_READY_TIMEOUT_S;
    for (i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--help")) { usage(argv[0]); exit(EXIT_SUCCESS); }
        else if (!strcmp(argv[i], "--scenario") && i+1 < argc) scenario = argv[++i];
        else if (!strcmp(argv[i], "--friction") && i+1 < argc) friction = argv[++i];
        else if (!strcmp(argv[i], "--mode") && i+1 < argc) mode = argv[++i];
        else if (!strcmp(argv[i], "--bin-dir") && i+1 < argc) {
            if (strlen(argv[++i]) + sizeof("/ds_infotainment") > sizeof(binary_dir)) return -1;
            strcpy(binary_dir, argv[i]);
        }
        else if (!strcmp(argv[i], "--ready-timeout") && i+1 < argc) {
            char *e; long n = strtol(argv[++i], &e, 10); if (*e || n < 1 || n > 120) return -1; *ready_timeout = (int)n;
        }
        else if (!strcmp(argv[i], "--infotainment")) want_infotainment = 1;
        else if (!strcmp(argv[i], "--inject")) want_inject = 1;
        else return -1;
    }
    if (!scenario_valid(scenario) || (friction && !valid_number(friction, 0.10, 1.20)) ||
        (strcmp(mode,"normal") && strcmp(mode,"stress") && strcmp(mode,"fault"))) return -1;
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
    log_line(exited_ok || signaled_as_requested ? "HEALTH" : "ERROR",
             message, children[i].name, code);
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
    int failed=0;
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
    if (!strcmp(which,"infotainment")) return start_child("ds_infotainment",inf,0);
    if (!strcmp(which,"inject")) return start_child("ds_inject",inj,0);
    return -1;
}
static void show_status(void)
{ size_t i; printf("[LAUNCHER][HEALTH] mode=%s scenario=%s children=%lu plant_ipc=%s\n",mode,scenario,(unsigned long)child_count,plant_ready()?"ready":"unavailable"); for(i=0;i<child_count;++i) printf("  %-18s pid=%ld role=%s\n",children[i].name,(long)children[i].pid,children[i].required?"core":"optional"); fflush(stdout); }
static int command_loop(void)
{
    char line[128]; int stdin_open=1; printf("[LAUNCHER] Commands: status, start infotainment|inject, stop infotainment|inject, quit\n");
    while(!stop_requested) { fd_set rfds; struct timeval tv; FD_ZERO(&rfds); if(stdin_open) FD_SET(STDIN_FILENO,&rfds); tv.tv_sec=0; tv.tv_usec=200000;
        int r=select(stdin_open?STDIN_FILENO+1:0,&rfds,NULL,NULL,&tv); if(r>0 && stdin_open) { if(!fgets(line,sizeof(line),stdin)) { stdin_open=0; clearerr(stdin); }
            else { char *nl=strchr(line,'\n'); if(nl)*nl='\0'; char *arg=strchr(line,' '); if(arg){*arg++='\0';while(*arg==' ')++arg;}
                if(!strcmp(line,"quit")||!strcmp(line,"exit")) return 0;
                else if(!strcmp(line,"status")) show_status();
                else if(!strcmp(line,"start")&&arg) { if(start_workload(arg)) fprintf(stderr,"[LAUNCHER] unknown workload or start failed\n"); }
                else if(!strcmp(line,"stop")&&arg&&(!strcmp(arg,"infotainment")||!strcmp(arg,"inject"))) stop_named(!strcmp(arg,"inject")?"ds_inject":"ds_infotainment");
                else fprintf(stderr,"[LAUNCHER] unknown command\n");
            }
        }
        /* A termination signal can interrupt select while children are
         * beginning their ordered shutdown. Do not turn that expected IPC
         * teardown into a runtime-health failure. */
        if(stop_requested) break;
        int child_failure=poll_children(1);
        if(child_failure && !stop_requested) { log_line("ERROR","required process exited; shutting down",NULL,0); return -1; }
        if(stop_requested) break;
        if(!plant_ready() && !stop_requested) { log_line("ERROR","plant IPC became unavailable",NULL,0); return -1; }
    }
    return 0;
}
int main(int argc,char **argv)
{
    int timeout, rc=EXIT_FAILURE; char *plant_args[4];
    signal(SIGINT,on_signal); signal(SIGTERM,on_signal);
    if(parse_options(argc,argv,&timeout)) { usage(argv[0]); return EXIT_FAILURE; }
    (void)ds_sched_configure_current("ds_launcher", SCHED_RR, 20);
    printf("[LAUNCHER][START] mode=%s scenario=%s friction=%s\n",mode,scenario,friction?friction:"default");
    plant_args[0]="ds_plant"; plant_args[1]=(char *)scenario; plant_args[2]=(char *)friction; plant_args[3]=NULL;
    if(!friction) plant_args[2]=NULL;
    if(start_child("ds_plant",plant_args,1)) goto shutdown;
    if(wait_plant_ready(timeout)) {
        if(stop_requested) rc=EXIT_SUCCESS;
        goto shutdown;
    }
    { char *a[]={"ds_brake",NULL}; if(start_child("ds_brake",a,1)) goto shutdown; }
    { char *a[]={"ds_stability",NULL}; if(start_child("ds_stability",a,1)) goto shutdown; }
    { char *a[]={"ds_guard",NULL}; if(start_child("ds_guard",a,1)) goto shutdown; }
    { char *a[]={"ds_telemetry",NULL}; if(start_child("ds_telemetry",a,1)) goto shutdown; }
    if(!strcmp(mode,"stress")) { char *a[]={"ds_task",NULL}; if(start_child("ds_task",a,0)) goto shutdown; }
    if(want_infotainment && start_workload("infotainment")) goto shutdown;
    if(want_inject && start_workload("inject")) goto shutdown;
    show_status(); rc=command_loop()==0?EXIT_SUCCESS:EXIT_FAILURE;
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
