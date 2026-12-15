#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <stdint.h>
#include <stddef.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include "ds_common.h"
#include "ds_run_id.h"
#include "ds_supervisor.h"
#include "ds_sched.h"
#include "ds_metrics.h"

#define PERIOD_MS 100
#define OUTPUT "/tmp/deadlineshield_guard.csv"
#define DS_SUP_METRIC_QUEUE 256U
#define DS_SUP_WINDOW_MAX 20U
#define DS_SUP_ACTION_QUEUE 8U
#define DS_SUP_DEFAULT_MISSES 3U
#define DS_SUP_DEFAULT_DELAY_MS 5U
#define DS_SUP_DEFAULT_CPU_PCT 8.0
#define DS_SUP_STALE_NS 2000000000ULL
#define DS_SUP_RECOVERY_NS 5000000000ULL
#define DS_SUP_RESTORE_GAP_NS 2000000000ULL
#define DS_SUP_STOP_PULSE (_PULSE_CODE_MINAVAIL + 17)

typedef struct {
    uint64_t finish_ns;
    uint64_t release_ns;
    uint64_t wall_ns;
    uint64_t delay_ns;
    uint64_t cpu_ns;
    uint64_t ipc_ns;
    int miss;
    int status;
} timing_sample_t;

typedef struct {
    char name[DS_SUPERVISOR_SOURCE_SIZE];
    int critical;
    int pid;
    int policy;
    int priority;
    int known;
    int paused;
    int control_pending;
    int active;
    int miss_count;
    int delay_count;
    unsigned samples;
    unsigned next;
    timing_sample_t window[DS_SUP_WINDOW_MAX];
    uint64_t last_seen_ns;
    uint64_t last_task_ns;
    uint64_t latest_sequence;
    uint64_t source_dropped;
    uint64_t reporter_dropped;
    uint64_t pause_order;
    double cpu_pct;
    double throughput_hz;
    uint64_t latest_wall_ns;
    uint64_t latest_delay_ns;
    uint64_t latest_ipc_ns;
    uint64_t oldest_miss_finish_ns;
    uint64_t oldest_delay_finish_ns;
    int latest_status;
} workload_t;

typedef struct {
    int slot;
    int action;
    int pid;
    char reason[DS_SUPERVISOR_REASON_SIZE];
} workload_action_t;

static volatile sig_atomic_t running = 1;
static pthread_mutex_t metrics_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t state_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t action_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t action_ready = PTHREAD_COND_INITIALIZER;
static ds_supervisor_metric_t metric_queue[DS_SUP_METRIC_QUEUE];
static unsigned metric_head;
static unsigned metric_count;
static volatile unsigned long metric_queue_dropped;
static workload_action_t action_queue[DS_SUP_ACTION_QUEUE];
static unsigned action_head;
static unsigned action_count;
static int action_thread_running = 1;
static pthread_t metrics_server_thread;
static pthread_t action_thread;
static pthread_t exporter_thread;
static int exporter_started;
static int dashboard_socket = -1;
static struct sockaddr_in dashboard_address;
static uint64_t dashboard_sequence;
static uint64_t dashboard_dropped;
static char experiment_id[DS_RUN_ID_CAPACITY];
static name_attach_t *metrics_attachment;
static workload_t workloads[] = {
    { .name = "ds_plant", .critical = 1 },
    { .name = "ds_brake", .critical = 1 },
    { .name = "ds_stability", .critical = 1 },
    { .name = "ds_guard", .critical = 1 },
    { .name = "ds_telemetry", .critical = 0 },
    { .name = "ds_infotainment", .critical = 0 },
    { .name = "ds_inject", .critical = 0 },
    { .name = "ds_task", .critical = 0 }
};
static const unsigned workload_count = sizeof(workloads) / sizeof(workloads[0]);
static int automatic_enabled = 1;
static int intervention_mode = DS_SUP_MODE_INTERVENTION;
static unsigned miss_threshold = DS_SUP_DEFAULT_MISSES;
static unsigned window_size = DS_SUP_WINDOW_MAX;
static unsigned delay_threshold_ms = DS_SUP_DEFAULT_DELAY_MS;
static double contention_cpu_threshold_pct = DS_SUP_DEFAULT_CPU_PCT;
static uint64_t recovery_since_ns;
static uint64_t last_restore_ns;
static uint64_t next_pause_order;
static uint64_t event_sequence;
static uint64_t last_event_ns;
static char contention_level[16] = "clear";
static char last_event[48] = "startup";
static char last_reason[DS_SUPERVISOR_REASON_SIZE] = "";
static char last_reported_level[16] = "clear";
static char degradation_cause[16] = "clear";
static uint64_t detection_latency_ns;
static uint64_t intervention_latency_ns;
static uint64_t recovery_latency_ns;
static uint64_t last_detection_ns;
static int threshold_trip_active;

static void stop(int sig) { (void)sig; running = 0; }
static int64_t ns(struct timespec t)
{ return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec; }
static struct timespec from_ns(int64_t v)
{
    struct timespec t;
    t.tv_sec = (time_t)(v / 1000000000LL);
    t.tv_nsec = (long)(v % 1000000000LL);
    return t;
}
static uint64_t mono_ns(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t) == -1) return 0;
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}
static void load_experiment_id(void)
{
    const char *text = getenv("DS_EXPERIMENT_ID");
    char escaped[DS_RUN_ID_MAX_LENGTH * 4U + 4U];
    int result = ds_run_id_load(experiment_id, text);
    if (result < 0) {
        ds_run_id_escape(text, escaped, sizeof(escaped));
        fprintf(stderr, "[SUPERVISOR][WARN] invalid DS_EXPERIMENT_ID value=\"%s\"; using %s\n",
                escaped, DS_RUN_ID_DEFAULT);
    }
    fprintf(stderr, "[SUPERVISOR][INFO] run_id=%s\n", experiment_id);
}
static double ms_between(struct timespec a, struct timespec b)
{ return (double)(ns(b) - ns(a)) / 1.0e6; }

static void record_event(const char *event, const char *reason)
{
    uint64_t now = mono_ns();
    uint64_t sequence;
    pthread_mutex_lock(&state_lock);
    sequence = ++event_sequence;
    last_event_ns = now;
    snprintf(last_event, sizeof(last_event), "%s", event);
    snprintf(last_reason, sizeof(last_reason), "%s", reason ? reason : "");
    pthread_mutex_unlock(&state_lock);
    fprintf(stderr, "[SUPERVISOR][EVENT] seq=%llu event=%s reason=%s mono_ns=%llu\n",
            (unsigned long long)sequence, event,
            reason ? reason : "unspecified", (unsigned long long)now);
}

static int find_workload(const char *name);
static void *metrics_server(void *unused)
{
    unsigned long received_ok[sizeof(workloads)/sizeof(workloads[0])] = {0};
    unsigned long rejected = 0;
    (void)unused;
    (void)ds_sched_configure_current("ds_guard_metric_rx", SCHED_RR, 10);
    /* Keep replying through ds_metrics_stop(), including our own reporter. */
    for (;;) {
        ds_supervisor_metric_t incoming;
        ds_supervisor_reply_t reply;
        struct _msg_info info;
        rcvid_t rcvid;
        int queue_lock_rc;
        memset(&incoming, 0, sizeof(incoming));
        memset(&reply, 0, sizeof(reply));
        rcvid = MsgReceive(metrics_attachment->chid, &incoming,
                           sizeof(incoming), &info);
        if (rcvid == -1) {
            if (errno == EINTR) continue;
            if (!running) break;
            perror("[SUPERVISOR] metrics MsgReceive");
            continue;
        }
        if (rcvid == 0) {
            const struct _pulse *pulse = (const struct _pulse *)&incoming;
            if (pulse->code == DS_SUP_STOP_PULSE && !running) break;
            if (pulse->code == _PULSE_CODE_DISCONNECT) ConnectDetach(pulse->scoid);
            continue;
        }
        if (incoming.type == DS_SUP_MSG_SAMPLES && info.srcmsglen == sizeof(ds_sample_query_t)) {
            ds_sample_query_t q;
            memcpy(&q, &incoming, sizeof(q));
            int slot = memchr(q.source, 0, sizeof(q.source)) ? find_workload(q.source) : -1;
            pthread_mutex_lock(&state_lock);
            if (slot >= 0 && workloads[slot].pid == q.pid && workloads[slot].active &&
                mono_ns() - workloads[slot].last_task_ns < DS_SUP_STALE_NS)
                reply.sequence = workloads[slot].latest_sequence;
            pthread_mutex_unlock(&state_lock);
            MsgReply(rcvid, 0, &reply, sizeof(reply));
            continue;
        }
        int index = memchr(incoming.source, 0, sizeof(incoming.source)) ?
                    find_workload(incoming.source) : -1;
        reply.sequence = incoming.sequence;
        if (info.msglen != (int)sizeof(incoming) ||
            info.srcmsglen != sizeof(incoming) || incoming.pid != info.pid ||
            !incoming.finish_ns || incoming.finish_ns > mono_ns() ||
            !incoming.sequence || (strncmp(incoming.kind,"task",sizeof(incoming.kind)) &&
                                   strncmp(incoming.kind,"ipc",sizeof(incoming.kind))) ||
            incoming.type != DS_SUP_MSG_METRIC ||
            incoming.size != sizeof(incoming) ||
            incoming.source[0] == '\0' || incoming.kind[0] == '\0' ||
            memchr(incoming.source, '\0', sizeof(incoming.source)) == NULL ||
            memchr(incoming.kind, '\0', sizeof(incoming.kind)) == NULL) {
            reply.status = -1;
            snprintf(reply.message, sizeof(reply.message), "invalid metric message fields or size");
            ++rejected;
            if (rejected == 1 || rejected % 100 == 0)
                fprintf(stderr, "[SUPERVISOR][METRIC_REJECT] source=%.31s kind=%.15s type=%u size=%u msglen=%ld expected=%lu rejects=%lu\n",
                        incoming.source, incoming.kind, incoming.type,
                        incoming.size, (long)info.msglen,
                        (unsigned long)sizeof(incoming), rejected);
        } else if (index < 0) {
            reply.status = -1;
            snprintf(reply.message,sizeof(reply.message),"unknown workload");
            if (++rejected == 1 || rejected % 100 == 0)
                fprintf(stderr,"[SUPERVISOR][METRIC_UNKNOWN_SOURCE] source=%.31s\n",incoming.source);
        } else if ((queue_lock_rc = pthread_mutex_lock(&metrics_lock)) != 0) {
            /* This is a local, short queue lock. Rejecting a valid MsgSend
             * merely because the sampling thread briefly owns it loses the
             * producer's only copy of that metric and can leave a workload
             * permanently unknown. */
            reply.status = -1;
            (void)__sync_fetch_and_add(&metric_queue_dropped, 1UL);
            snprintf(reply.message, sizeof(reply.message), "metrics queue lock failed");
            ++rejected;
            if (rejected == 1 || rejected % 100 == 0)
                fprintf(stderr, "[SUPERVISOR][METRIC_REJECT] source=%.31s seq=%llu stage=queue_lock rc=%d rejects=%lu\n",
                        incoming.source, (unsigned long long)incoming.sequence,
                        queue_lock_rc, rejected);
        } else if (metric_count == DS_SUP_METRIC_QUEUE) {
            pthread_mutex_unlock(&metrics_lock);
            reply.status = -1;
            (void)__sync_fetch_and_add(&metric_queue_dropped, 1UL);
            snprintf(reply.message, sizeof(reply.message), "metrics queue full");
            ++rejected;
            if (rejected == 1 || rejected % 100 == 0)
                fprintf(stderr, "[SUPERVISOR][METRIC_REJECT] source=%.31s seq=%llu stage=queue_full capacity=%u rejects=%lu\n",
                        incoming.source, (unsigned long long)incoming.sequence,
                        DS_SUP_METRIC_QUEUE, rejected);
        } else {
            unsigned tail = (metric_head + metric_count) % DS_SUP_METRIC_QUEUE;
            unsigned queue_depth;
            metric_queue[tail] = incoming;
            ++metric_count;
            queue_depth = metric_count;
            pthread_mutex_unlock(&metrics_lock);
            reply.status = 0;
            snprintf(reply.message, sizeof(reply.message), "accepted");
            /* Do not hold a synchronous sender behind stderr output. */
            if (MsgReply(rcvid, 0, &reply, sizeof(reply)) == -1) {
                fprintf(stderr, "[SUPERVISOR][METRIC_REPLY_FAIL] source=%.31s seq=%llu errno=%d (%s)\n",
                        incoming.source, (unsigned long long)incoming.sequence, errno, strerror(errno));
                continue;
            }
            ++received_ok[index];
            if (received_ok[index] == 1 || received_ok[index] == 10)
                ds_metric_log("[SUPERVISOR][METRIC_RX_OK] source=%s seq=%llu kind=%s queue=%u total=%lu pid=%ld\n",
                        incoming.source, (unsigned long long)incoming.sequence,
                        incoming.kind, queue_depth, received_ok[index], (long)incoming.pid);
            continue;
        }
        if (MsgReply(rcvid, 0, &reply, sizeof(reply)) == -1)
            fprintf(stderr, "[SUPERVISOR][METRIC_REPLY_FAIL] source=%.31s seq=%llu errno=%d (%s)\n",
                    incoming.source, (unsigned long long)incoming.sequence,
                    errno, strerror(errno));
    }
    return NULL;
}

static int enqueue_action(unsigned slot, int action, int pid, const char *reason)
{
    unsigned tail;
    if (pthread_mutex_trylock(&action_lock) != 0) return -1;
    if (action_count == DS_SUP_ACTION_QUEUE) {
        pthread_mutex_unlock(&action_lock);
        return -1;
    }
    tail = (action_head + action_count) % DS_SUP_ACTION_QUEUE;
    action_queue[tail].slot = (int)slot;
    action_queue[tail].action = action;
    action_queue[tail].pid = pid;
    snprintf(action_queue[tail].reason, sizeof(action_queue[tail].reason),
             "%s", reason ? reason : "policy action");
    ++action_count;
    pthread_cond_signal(&action_ready);
    pthread_mutex_unlock(&action_lock);
    return 0;
}

static int parse_env_unsigned(const char *name, unsigned fallback,
                              unsigned minimum, unsigned maximum,
                              unsigned *value)
{
    const char *text = getenv(name);
    char *end;
    unsigned long parsed;
    if (text == NULL || text[0] == '\0') {
        *value = fallback;
        return 0;
    }
    errno = 0;
    parsed = strtoul(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' ||
        parsed < minimum || parsed > maximum) {
        fprintf(stderr, "[SUPERVISOR][ERROR] invalid %s=%s (range %u..%u)\n",
                name, text, minimum, maximum);
        return -1;
    }
    *value = (unsigned)parsed;
    return 0;
}

static int configure_policy_from_environment(void)
{
    const char *text;
    char *end;
    unsigned parsed_window;
    unsigned parsed_misses;
    unsigned parsed_delay;
    double parsed_cpu;

    text = getenv("DS_SUPERVISOR_AUTO");
    if (text != NULL && text[0] != '\0') {
        if (!strcmp(text, "1") || !strcmp(text, "on") || !strcmp(text, "true"))
            automatic_enabled = 1;
        else if (!strcmp(text, "0") || !strcmp(text, "off") || !strcmp(text, "false"))
            automatic_enabled = 0;
        else {
            fprintf(stderr, "[SUPERVISOR][ERROR] invalid DS_SUPERVISOR_AUTO=%s (use on|off)\n", text);
            return -1;
        }
    }
    text = getenv("DS_SUPERVISOR_MODE");
    if (text != NULL && text[0] != '\0') {
        if (!strcmp(text, "monitor"))
            intervention_mode = DS_SUP_MODE_MONITOR;
        else if (!strcmp(text, "intervention"))
            intervention_mode = DS_SUP_MODE_INTERVENTION;
        else {
            fprintf(stderr, "[SUPERVISOR][ERROR] invalid DS_SUPERVISOR_MODE=%s (use monitor|intervention)\n", text);
            return -1;
        }
    }
    if (parse_env_unsigned("DS_SUPERVISOR_WINDOW", DS_SUP_WINDOW_MAX,
                           1U, DS_SUP_WINDOW_MAX, &parsed_window) != 0 ||
        parse_env_unsigned("DS_SUPERVISOR_MISS_THRESHOLD", DS_SUP_DEFAULT_MISSES,
                           1U, DS_SUP_WINDOW_MAX, &parsed_misses) != 0 ||
        parse_env_unsigned("DS_SUPERVISOR_DELAY_THRESHOLD_MS", DS_SUP_DEFAULT_DELAY_MS,
                           1U, 10000U, &parsed_delay) != 0)
        return -1;
    if (parsed_misses > parsed_window) {
        fprintf(stderr, "[SUPERVISOR][ERROR] DS_SUPERVISOR_MISS_THRESHOLD must not exceed DS_SUPERVISOR_WINDOW\n");
        return -1;
    }
    window_size = parsed_window;
    miss_threshold = parsed_misses;
    delay_threshold_ms = parsed_delay;

    text = getenv("DS_SUPERVISOR_CPU_THRESHOLD_PCT");
    if (text != NULL && text[0] != '\0') {
        errno = 0;
        parsed_cpu = strtod(text, &end);
        if (errno != 0 || end == text || *end != '\0' ||
            parsed_cpu < 1.0 || parsed_cpu > 100.0) {
            fprintf(stderr, "[SUPERVISOR][ERROR] invalid DS_SUPERVISOR_CPU_THRESHOLD_PCT=%s (range 1..100)\n", text);
            return -1;
        }
        contention_cpu_threshold_pct = parsed_cpu;
    }
    return 0;
}

static void *action_worker(void *unused)
{
    (void)unused;
    (void)ds_sched_configure_current("ds_guard_workload_control", SCHED_RR, 8);
    for (;;) {
        workload_action_t action;
        workload_t *workload;
        int pid, sig, result, saved_errno;
        pthread_mutex_lock(&action_lock);
        while (action_count == 0 && action_thread_running)
            pthread_cond_wait(&action_ready, &action_lock);
        if (action_count == 0 && !action_thread_running) {
            pthread_mutex_unlock(&action_lock);
            break;
        }
        action = action_queue[action_head];
        action_head = (action_head + 1U) % DS_SUP_ACTION_QUEUE;
        --action_count;
        pthread_mutex_unlock(&action_lock);

        if (action.slot < 0 || (unsigned)action.slot >= workload_count) continue;
        workload = &workloads[action.slot];
        pthread_mutex_lock(&state_lock);
        pid = action.pid;
        if (pid <= 0 || workload->critical || !workload->known || !workload->active ||
            workload->pid != action.pid ||
            (action.action == DS_SUP_ACTION_PAUSE && workload->paused) ||
            (action.action == DS_SUP_ACTION_RESUME && !workload->paused)) {
            if (workload->pid == pid) workload->control_pending = 0;
            pthread_mutex_unlock(&state_lock);
            continue;
        }
        pthread_mutex_unlock(&state_lock);
        sig = action.action == DS_SUP_ACTION_PAUSE ? SIGSTOP : SIGCONT;
        result = kill((pid_t)pid, sig);
        saved_errno = errno;
        if (result == 0) {
            uint64_t control_latency = 0;
            uint64_t action_ns = mono_ns();
            pthread_mutex_lock(&state_lock);
            if (workload->pid != pid || !workload->active) {
                pthread_mutex_unlock(&state_lock);
                continue;
            }
            workload->paused = action.action == DS_SUP_ACTION_PAUSE;
            workload->control_pending = 0;
            if (workload->paused) workload->pause_order = ++next_pause_order;
            if (action.action == DS_SUP_ACTION_PAUSE && last_detection_ns != 0 &&
                action_ns >= last_detection_ns) {
                intervention_latency_ns = action_ns - last_detection_ns;
                control_latency = intervention_latency_ns;
            }
            pthread_mutex_unlock(&state_lock);
            if (action.action == DS_SUP_ACTION_PAUSE)
                record_event("intervention_applied", action.reason);
            else
                record_event("workload_restored", action.reason);
            fprintf(stderr, "[SUPERVISOR][CONTROL] %s %s pid=%d outcome=signal_accepted latency_ns=%llu reason=%s\n",
                    action.action == DS_SUP_ACTION_PAUSE ? "suspended" : "resumed",
                    workload->name, pid, (unsigned long long)control_latency, action.reason);
        } else {
            pthread_mutex_lock(&state_lock);
            if (workload->pid == pid) workload->control_pending = 0;
            pthread_mutex_unlock(&state_lock);
            fprintf(stderr, "[SUPERVISOR][CONTROL][ERROR] %s %s pid=%d: %s\n",
                    action.action == DS_SUP_ACTION_PAUSE ? "suspend" : "resume",
                    workload->name, pid, strerror(saved_errno));
            record_event("intervention_failed", strerror(saved_errno));
        }
    }
    return NULL;
}

static int find_workload(const char *name)
{
    unsigned i;
    for (i = 0; i < workload_count; ++i)
        if (strcmp(workloads[i].name, name) == 0) return (int)i;
    return -1;
}

static void process_metric(const ds_supervisor_metric_t *m)
{
    static unsigned long unknown_sources;
    int index = find_workload(m->source);
    workload_t *w;
    timing_sample_t *s;
    unsigned i, retained;
    uint64_t cpu = 0, span = 0, first_finish = 0, last_finish = 0;
    int misses = 0, delays = 0;
    if (index < 0) {
        ++unknown_sources;
        if (unknown_sources == 1 || unknown_sources % 100 == 0)
            fprintf(stderr, "[SUPERVISOR][METRIC_UNKNOWN_SOURCE] source=%.31s kind=%.15s seq=%llu count=%lu\n",
                    m->source, m->kind, (unsigned long long)m->sequence,
                    unknown_sources);
        return;
    }
    w = &workloads[index];
    pthread_mutex_lock(&state_lock);
    /* A new PID must not inherit a previous workload's pause or samples. */
    if (w->known && w->pid != m->pid)
        memset((char *)w + offsetof(workload_t,pid),0,sizeof(*w)-offsetof(workload_t,pid));
    w->known = 1;
    w->active = 1;
    w->pid = m->pid;
    w->last_seen_ns = m->finish_ns;
    w->source_dropped = m->source_dropped;
    w->reporter_dropped = m->reporter_dropped;
    if (!strcmp(m->kind, "ipc")) {
        w->latest_ipc_ns = m->ipc_latency_ns;
        w->latest_status = m->status;
    } else if (!strcmp(m->kind, "task")) {
        s = &w->window[w->next];
        s->finish_ns = m->finish_ns;
        s->release_ns = m->release_ns;
        s->wall_ns = m->wall_exec_ns;
        s->delay_ns = m->release_delay_ns;
        s->cpu_ns = m->thread_cpu_ns;
        s->ipc_ns = 0;
        s->miss = m->deadline_miss;
        s->status = m->status;
        w->next = (w->next + 1U) % DS_SUP_WINDOW_MAX;
        if (w->samples < DS_SUP_WINDOW_MAX) ++w->samples;
        w->policy = m->policy;
        w->priority = m->priority;
        w->last_task_ns = m->finish_ns;
        w->latest_sequence = m->sequence;
        w->latest_wall_ns = m->wall_exec_ns;
        w->latest_delay_ns = m->release_delay_ns;
        w->latest_status = m->status;
        retained = w->samples < window_size ? w->samples : window_size;
        w->oldest_miss_finish_ns = 0;
        w->oldest_delay_finish_ns = 0;
        for (i = 0; i < retained; ++i) {
            unsigned slot = (w->next + DS_SUP_WINDOW_MAX - retained + i) % DS_SUP_WINDOW_MAX;
            timing_sample_t *q = &w->window[slot];
            cpu += q->cpu_ns;
            if (q->miss) {
                ++misses;
                if (w->oldest_miss_finish_ns == 0)
                    w->oldest_miss_finish_ns = q->finish_ns;
            }
            if (q->delay_ns >= (uint64_t)delay_threshold_ms * 1000000ULL) {
                ++delays;
                if (w->oldest_delay_finish_ns == 0)
                    w->oldest_delay_finish_ns = q->finish_ns;
            }
            if (i == 0) first_finish = q->finish_ns;
            last_finish = q->finish_ns;
        }
        if (retained > 1U) {
            unsigned first = (w->next + DS_SUP_WINDOW_MAX - retained) % DS_SUP_WINDOW_MAX;
            unsigned last = (w->next + DS_SUP_WINDOW_MAX - 1U) % DS_SUP_WINDOW_MAX;
            span = w->window[last].release_ns >= w->window[first].release_ns
                ? w->window[last].release_ns - w->window[first].release_ns : 0;
            if (span != 0) span += span / (retained - 1U);
        }
        w->miss_count = misses;
        w->delay_count = delays;
        w->cpu_pct = span ? 100.0 * (double)cpu / (double)span : 0.0;
        w->throughput_hz = retained > 1U && last_finish > first_finish
            ? (double)(retained - 1U) * 1.0e9 / (double)(last_finish - first_finish)
            : 0.0;
    }
    pthread_mutex_unlock(&state_lock);
}

static void drain_metrics(void)
{
    /* 19 core records + 15 fault-mode records per nominal 100 ms. */
    static ds_supervisor_metric_t batch[DS_SUP_METRIC_QUEUE];
    unsigned count = 0, i;
    if (pthread_mutex_trylock(&metrics_lock) != 0) return;
    while (metric_count && count < sizeof(batch) / sizeof(batch[0])) {
        batch[count++] = metric_queue[metric_head];
        metric_head = (metric_head + 1U) % DS_SUP_METRIC_QUEUE;
        --metric_count;
    }
    pthread_mutex_unlock(&metrics_lock);
    for (i = 0; i < count; ++i) process_metric(&batch[i]);
}

static int open_dashboard_udp(void)
{
    const char *host = getenv("DS_DASHBOARD_HOST");
    const char *port_text = getenv("DS_TELEMETRY_PORT");
    char *end;
    long port = 5005;
    int flags;
    if (host == NULL || host[0] == '\0') return 0;
    if (port_text != NULL && port_text[0] != '\0') {
        errno = 0;
        port = strtol(port_text, &end, 10);
        if (errno || end == port_text || *end || port < 1 || port > 65535) {
            fprintf(stderr, "[SUPERVISOR][WARN] invalid DS_TELEMETRY_PORT; UDP disabled\n");
            return -1;
        }
    }
    memset(&dashboard_address, 0, sizeof(dashboard_address));
    dashboard_address.sin_family = AF_INET;
    dashboard_address.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &dashboard_address.sin_addr) != 1) {
        fprintf(stderr, "[SUPERVISOR][WARN] DS_DASHBOARD_HOST must be IPv4; UDP disabled\n");
        return -1;
    }
    dashboard_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (dashboard_socket == -1) {
        perror("[SUPERVISOR][WARN] UDP socket");
        return -1;
    }
    flags = fcntl(dashboard_socket, F_GETFL, 0);
    if (flags == -1 || fcntl(dashboard_socket, F_SETFL, flags | O_NONBLOCK) == -1) {
        perror("[SUPERVISOR][WARN] UDP nonblocking setup");
        close(dashboard_socket); dashboard_socket = -1; return -1;
    }
    fprintf(stderr, "[SUPERVISOR][INFO] UDP workload telemetry target=%s:%ld\n", host, port);
    return 0;
}

static const char *policy_text(int policy)
{
    switch (policy) {
    case SCHED_FIFO: return "FIFO";
    case SCHED_RR: return "RR";
    case SCHED_OTHER: return "OTHER";
    default: return "unknown";
    }
}

static void *dashboard_exporter(void *unused)
{
    unsigned long exported_packets = 0;
    unsigned long export_failures = 0;
    (void)unused;
    (void)ds_sched_configure_current("ds_guard_udp_export", SCHED_RR, 6);
    while (running) {
        workload_t copy[sizeof(workloads) / sizeof(workloads[0])];
        char packet[4096];
        char event[sizeof(last_event)];
        char reason[sizeof(last_reason)];
        char level[sizeof(contention_level)];
        char cause[sizeof(degradation_cause)];
        uint64_t seq = ++dashboard_sequence;
        uint64_t now;
        uint64_t event_seq, event_time, detection_latency, intervention_latency;
        uint64_t recovery_latency;
        unsigned miss_copy, window_copy, delay_copy;
        double cpu_threshold;
        unsigned i;
        size_t used;
        int auto_enabled, mode, n;
        ssize_t sent;
        struct timespec pause = { 0, 100000000L };
        pthread_mutex_lock(&state_lock);
        memcpy(copy, workloads, sizeof(copy));
        now = mono_ns();
        memcpy(event, last_event, sizeof(event)); event[sizeof(event)-1] = '\0';
        memcpy(reason, last_reason, sizeof(reason)); reason[sizeof(reason)-1] = '\0';
        memcpy(level, contention_level, sizeof(level)); level[sizeof(level)-1] = '\0';
        memcpy(cause, degradation_cause, sizeof(cause)); cause[sizeof(cause)-1] = '\0';
        auto_enabled = automatic_enabled;
        mode = intervention_mode;
        event_seq = event_sequence;
        event_time = last_event_ns;
        detection_latency = detection_latency_ns;
        intervention_latency = intervention_latency_ns;
        recovery_latency = recovery_latency_ns;
        miss_copy = miss_threshold;
        window_copy = window_size;
        delay_copy = delay_threshold_ms;
        cpu_threshold = contention_cpu_threshold_pct;
        pthread_mutex_unlock(&state_lock);
        n = snprintf(packet, sizeof(packet),
            "{\"version\":1,\"type\":\"system\",\"source\":\"qnx\",\"run_id\":\"%s\",\"seq\":%llu,\"mono_ns\":%llu,\"dropped\":%llu,\"queue_dropped\":%lu,\"stale_after_ms\":2000,\"supervisor\":{\"enabled\":%s,\"mode\":\"%s\",\"contention\":\"%s\",\"cause\":\"%s\",\"event_seq\":%llu,\"event\":\"%s\",\"reason\":\"%s\",\"event_mono_ns\":%llu,\"detection_latency_ns\":%llu,\"intervention_latency_ns\":%llu,\"recovery_latency_ns\":%llu,\"miss_threshold\":%u,\"window_size\":%u,\"delay_threshold_ms\":%u,\"cpu_threshold_pct\":%.3f},\"workloads\":[",
            experiment_id, (unsigned long long)seq, (unsigned long long)now,
            (unsigned long long)dashboard_dropped,
            __sync_fetch_and_add(&metric_queue_dropped, 0UL),
            auto_enabled ? "true" : "false",
            mode == DS_SUP_MODE_INTERVENTION ? "intervention" : "monitor",
            level, cause, (unsigned long long)event_seq, event, reason,
            (unsigned long long)event_time,
            (unsigned long long)detection_latency,
            (unsigned long long)intervention_latency,
            (unsigned long long)recovery_latency, miss_copy, window_copy,
            delay_copy, cpu_threshold);
        if (n < 0 || (size_t)n >= sizeof(packet)) {
            ++dashboard_dropped;
            ++export_failures;
            if (export_failures == 1 || export_failures % 100 == 0)
                fprintf(stderr, "[SUPERVISOR][UDP_EXPORT_FAIL] stage=supervisor_header seq=%llu failures=%lu\n",
                        (unsigned long long)seq, export_failures);
            goto export_wait;
        }
        used = (size_t)n;
        for (i = 0; i < workload_count; ++i) {
            workload_t *w = &copy[i];
            const char *state = !w->known ? "unknown" : !w->active ? "stopped" :
                w->paused ? "paused" : (!w->last_task_ns || now - w->last_task_ns > DS_SUP_STALE_NS) ? "stale" : "running";
            const char *health = !w->known ? "unknown" : !w->active ? "stopped" :
                w->paused ? "paused" : w->critical &&
                (w->miss_count >= (int)miss_threshold || w->delay_count >= (int)miss_threshold)
                ? "degraded" : "healthy";
            uint64_t age_ms = w->last_task_ns && now >= w->last_task_ns
                ? (now - w->last_task_ns) / 1000000ULL : 0;
            n = snprintf(packet + used, sizeof(packet) - used,
                "%s{\"name\":\"%s\",\"pid\":%d,\"criticality\":\"%s\",\"policy\":\"%s\",\"priority\":%d,\"state\":\"%s\",\"health\":\"%s\",\"cpu_util_pct\":%.3f,\"throughput_hz\":%.3f,\"exec_ns\":%llu,\"scheduling_delay_ns\":%llu,\"ipc_rtt_ns\":%llu,\"deadline_misses_window\":%d,\"sample_seq\":%llu,\"sample_age_ms\":%llu,\"source_dropped\":%llu,\"reporter_dropped\":%llu,\"memory_mb\":null}",
                i ? "," : "", w->name, w->known ? w->pid : 0,
                w->critical ? "critical" : "noncritical", policy_text(w->policy),
                w->priority, state, health, w->cpu_pct, w->throughput_hz,
                (unsigned long long)w->latest_wall_ns,
                (unsigned long long)w->latest_delay_ns,
                (unsigned long long)w->latest_ipc_ns, w->miss_count,
                (unsigned long long)w->latest_sequence,
                (unsigned long long)age_ms,
                (unsigned long long)w->source_dropped,
                (unsigned long long)w->reporter_dropped);
            if (n < 0 || (size_t)n >= sizeof(packet) - used) {
                used = sizeof(packet);
                break;
            }
            used += (size_t)n;
        }
        if (used < sizeof(packet)) {
            n = snprintf(packet + used, sizeof(packet) - used, "]}");
            if (n < 0 || (size_t)n >= sizeof(packet) - used) used = sizeof(packet);
            else used += (size_t)n;
        }
        if (used >= sizeof(packet)) {
            ++dashboard_dropped;
            ++export_failures;
            if (export_failures == 1 || export_failures % 100 == 0)
                fprintf(stderr, "[SUPERVISOR][UDP_EXPORT_FAIL] stage=workload_serialization seq=%llu failures=%lu\n",
                        (unsigned long long)seq, export_failures);
            goto export_wait;
        }
        sent = sendto(dashboard_socket, packet, used, 0,
                      (struct sockaddr *)&dashboard_address, sizeof(dashboard_address));
        if (sent != (ssize_t)used) {
            int saved_errno = errno;
            ++dashboard_dropped;
            ++export_failures;
            if (export_failures == 1 || export_failures % 100 == 0)
                fprintf(stderr, "[SUPERVISOR][UDP_EXPORT_FAIL] stage=sendto seq=%llu bytes=%lu sent=%ld errno=%d (%s) failures=%lu\n",
                        (unsigned long long)seq, (unsigned long)used,
                        (long)sent, saved_errno, strerror(saved_errno),
                        export_failures);
        } else {
            ++exported_packets;
            if (exported_packets == 1 || exported_packets % 100 == 0) {
                unsigned known = 0;
                for (i = 0; i < workload_count; ++i)
                    if (copy[i].known) ++known;
                fprintf(stderr, "[SUPERVISOR][UDP_EXPORT_OK] seq=%llu bytes=%lu known_workloads=%u/%u total=%lu\n",
                        (unsigned long long)seq, (unsigned long)used,
                        known, workload_count, exported_packets);
            }
        }
export_wait:
        while (nanosleep(&pause, &pause) == -1 && errno == EINTR && running) { }
    }
    return NULL;
}

static int optional_cpu_loaded(uint64_t now)
{
    unsigned i;
    int loaded = 0;
    pthread_mutex_lock(&state_lock);
    for (i = 0; i < workload_count; ++i) {
        if (!workloads[i].critical && workloads[i].active && !workloads[i].paused &&
            workloads[i].last_task_ns != 0 &&
            now - workloads[i].last_task_ns <= DS_SUP_STALE_NS &&
            workloads[i].cpu_pct >= contention_cpu_threshold_pct) {
            loaded = 1;
            break;
        }
    }
    pthread_mutex_unlock(&state_lock);
    return loaded;
}

static int choose_to_pause(void)
{
    static const char *const order[] = { "ds_inject", "ds_infotainment", "ds_task" };
    unsigned i;
    int selected = -1;
    pthread_mutex_lock(&state_lock);
    for (i = 0; i < sizeof(order) / sizeof(order[0]); ++i) {
        int ix = find_workload(order[i]);
        if (ix >= 0 && workloads[ix].active && !workloads[ix].paused &&
            !workloads[ix].control_pending && workloads[ix].known) { selected = ix; break; }
    }
    pthread_mutex_unlock(&state_lock);
    return selected;
}

static int choose_to_resume(void)
{
    unsigned i;
    int selected = -1;
    uint64_t earliest = UINT64_MAX;
    for (i = 0; i < workload_count; ++i) {
        if (!workloads[i].critical && workloads[i].paused &&
            workloads[i].pause_order < earliest) {
            selected = (int)i;
            earliest = workloads[i].pause_order;
        }
    }
    return selected;
}

static void evaluate_policy(uint64_t now)
{
    unsigned i;
    int trip = 0, schedule_pressure = 0, candidate;
    int any_degraded = 0, all_critical_current = 1, optional_load;
    int auto_copy, mode_copy;
    unsigned miss_copy, window_copy, delay_copy;
    uint64_t first_bad_finish_ns = 0;
    int level_changed, trip_transition;
    char previous_level[16];
    char cause[16] = "clear";
    char reason[DS_SUPERVISOR_REASON_SIZE] = "no repeated critical degradation";
    char level[16] = "clear";

    pthread_mutex_lock(&state_lock);
    auto_copy = automatic_enabled;
    mode_copy = intervention_mode;
    miss_copy = miss_threshold;
    window_copy = window_size;
    delay_copy = delay_threshold_ms;
    for (i = 0; i < workload_count; ++i) {
        workload_t *w = &workloads[i];
        if (!w->critical) continue;
        if (!w->known || !w->active || w->last_task_ns == 0 ||
            now - w->last_task_ns > DS_SUP_STALE_NS) {
            all_critical_current = 0;
            continue;
        }
        if (w->miss_count > 0 || w->delay_count > 0)
            any_degraded = 1;
        if (w->miss_count >= (int)miss_copy || w->delay_count >= (int)miss_copy) {
            trip = 1;
            if (w->delay_count >= (int)miss_copy) {
                schedule_pressure = 1;
                if (first_bad_finish_ns == 0 ||
                    (w->oldest_delay_finish_ns != 0 && w->oldest_delay_finish_ns < first_bad_finish_ns))
                    first_bad_finish_ns = w->oldest_delay_finish_ns;
            }
            if (w->miss_count >= (int)miss_copy &&
                (first_bad_finish_ns == 0 ||
                 (w->oldest_miss_finish_ns != 0 && w->oldest_miss_finish_ns < first_bad_finish_ns)))
                first_bad_finish_ns = w->oldest_miss_finish_ns;
            if (w->miss_count >= (int)miss_copy && w->delay_count >= (int)miss_copy)
                snprintf(cause, sizeof(cause), "mixed");
            else if (w->delay_count >= (int)miss_copy && strcmp(cause, "mixed") != 0)
                snprintf(cause, sizeof(cause), "scheduling");
            else if (w->miss_count >= (int)miss_copy && strcmp(cause, "mixed") != 0 &&
                     strcmp(cause, "scheduling") != 0)
                snprintf(cause, sizeof(cause), "execution");
            snprintf(reason, sizeof(reason),
                     "%s repeated misses=%d/%u delay=%d/%u delay_trip_ms=%u wall=%.2fms cpu=%.2fms",
                     w->name, w->miss_count, window_copy, w->delay_count,
                     window_copy, delay_copy, (double)w->latest_wall_ns / 1e6,
                     (double)w->window[(w->next + DS_SUP_WINDOW_MAX - 1U) % DS_SUP_WINDOW_MAX].cpu_ns / 1e6);
        }
    }
    pthread_mutex_unlock(&state_lock);

    if (!trip && any_degraded) {
        snprintf(cause, sizeof(cause), "observed");
        snprintf(reason, sizeof(reason), "isolated critical timing excursion; repeated-event threshold not reached");
    }
    optional_load = optional_cpu_loaded(now);
    if (trip && (schedule_pressure || optional_load))
        snprintf(level, sizeof(level), "high");
    else if (trip || any_degraded)
        snprintf(level, sizeof(level), "watch");
    pthread_mutex_lock(&state_lock);
    snprintf(contention_level, sizeof(contention_level), "%s", level);
    snprintf(degradation_cause, sizeof(degradation_cause), "%s", cause);
    if (trip || any_degraded || !all_critical_current) recovery_since_ns = 0;
    snprintf(previous_level, sizeof(previous_level), "%s", last_reported_level);
    level_changed = strcmp(previous_level, level) != 0;
    if (level_changed && !strcmp(level, "clear") && !all_critical_current)
        level_changed = 0;
    trip_transition = trip && !threshold_trip_active;
    threshold_trip_active = trip;
    if (trip_transition) {
        last_detection_ns = now;
        intervention_latency_ns = recovery_latency_ns = detection_latency_ns = 0;
        if (first_bad_finish_ns != 0 && now >= first_bad_finish_ns)
            detection_latency_ns = now - first_bad_finish_ns;
    }
    if (level_changed) {
        snprintf(last_reported_level, sizeof(last_reported_level), "%s", level);
        if (strcmp(level, "clear") != 0) {
            if (!trip_transition && first_bad_finish_ns != 0 && now >= first_bad_finish_ns)
                detection_latency_ns = now - first_bad_finish_ns;
        } else if (all_critical_current && last_detection_ns != 0 && now >= last_detection_ns) {
            recovery_latency_ns = now - last_detection_ns;
        }
    }
    pthread_mutex_unlock(&state_lock);

    if (trip_transition) {
        record_event("degradation_detected", reason);
    } else if (level_changed) {
        if (!strcmp(level, "clear"))
            record_event("recovery_detected", reason);
        else if (!trip && any_degraded)
            record_event("timing_watch", reason);
        else if (!strcmp(previous_level, "clear"))
            record_event("degradation_detected", reason);
        else
            record_event("contention_level_changed", reason);
    }
    if (trip && auto_copy && mode_copy == DS_SUP_MODE_INTERVENTION &&
        (schedule_pressure || optional_load)) {
        candidate = choose_to_pause();
        if (candidate >= 0) {
            char why[DS_SUPERVISOR_REASON_SIZE];
            int target_pid;
            snprintf(why, sizeof(why), "%.*s; noncritical load", 100, reason);
            pthread_mutex_lock(&state_lock);
            workloads[candidate].control_pending = 1;
            target_pid = workloads[candidate].pid;
            pthread_mutex_unlock(&state_lock);
            if (enqueue_action((unsigned)candidate, DS_SUP_ACTION_PAUSE, target_pid, why) == 0) {
                record_event("contention_detected", why);
                fprintf(stderr, "[SUPERVISOR][POLICY] decision=suspend target=%s cause=%s\n",
                        workloads[candidate].name,
                        schedule_pressure ? "scheduling_degradation" : "repeated_deadline_misses_with_noncritical_load");
            } else {
                pthread_mutex_lock(&state_lock);
                workloads[candidate].control_pending = 0;
                pthread_mutex_unlock(&state_lock);
            }
        }
    }

    if (!trip && !any_degraded && all_critical_current) {
        int paused;
        pthread_mutex_lock(&state_lock);
        paused = choose_to_resume();
        if (paused >= 0) {
            if (recovery_since_ns == 0) recovery_since_ns = now;
        } else {
            recovery_since_ns = 0;
        }
        pthread_mutex_unlock(&state_lock);
        if (paused >= 0 && recovery_since_ns != 0 &&
            now - recovery_since_ns >= DS_SUP_RECOVERY_NS &&
            (last_restore_ns == 0 || now - last_restore_ns >= DS_SUP_RESTORE_GAP_NS)) {
            int target_pid;
            pthread_mutex_lock(&state_lock);
            workloads[paused].control_pending = 1;
            target_pid = workloads[paused].pid;
            pthread_mutex_unlock(&state_lock);
            if (enqueue_action((unsigned)paused, DS_SUP_ACTION_RESUME, target_pid,
                    "critical timing recovered; progressive restore") == 0) {
                last_restore_ns = now;
            } else {
                pthread_mutex_lock(&state_lock);
                workloads[paused].control_pending = 0;
                pthread_mutex_unlock(&state_lock);
            }
        }
    }
}

static void update_process_health(uint64_t now)
{
    unsigned i;
    pthread_mutex_lock(&state_lock);
    for (i = 0; i < workload_count; ++i) {
        workload_t *w = &workloads[i];
        if (!w->known || !w->active || w->pid <= 0) continue;
        if (now - w->last_seen_ns > DS_SUP_STALE_NS && kill((pid_t)w->pid, 0) == -1 && errno == ESRCH) {
            w->active = 0;
            w->paused = 0;
        }
    }
    pthread_mutex_unlock(&state_lock);
}

static void log_health(uint64_t now)
{
    unsigned i;
    unsigned long dropped = __sync_fetch_and_add(&metric_queue_dropped, 0UL);
    pthread_mutex_lock(&state_lock);
    printf("[SUPERVISOR][HEALTH] level=%s auto=%d mode=%s dropped=%lu event=%s\n",
           contention_level, automatic_enabled,
           intervention_mode == DS_SUP_MODE_INTERVENTION ? "intervention" : "monitor",
           dropped, last_event);
    for (i = 0; i < workload_count; ++i) {
        workload_t *w = &workloads[i];
        const char *state = !w->known ? "unknown" : !w->active ? "stopped" :
            w->paused ? "paused" : (!w->last_task_ns || now - w->last_task_ns > DS_SUP_STALE_NS) ? "stale" : "running";
        if (!w->known) continue;
        printf("[SUPERVISOR][WORKLOAD] name=%s pid=%d class=%s state=%s policy=%d priority=%d cpu_pct=%.2f exec_ns=%llu delay_ns=%llu ipc_ns=%llu misses=%d samples=%u\n",
               w->name, w->pid, w->critical ? "critical" : "noncritical", state,
               w->policy, w->priority, w->cpu_pct,
               (unsigned long long)w->latest_wall_ns,
               (unsigned long long)w->latest_delay_ns,
               (unsigned long long)w->latest_ipc_ns,
               w->miss_count, w->samples);
    }
    pthread_mutex_unlock(&state_lock);
    fflush(stdout);
}

int main(int argc, char **argv)
{
    const char *path = argc > 1 ? argv[1] : OUTPUT;
    int coid = -1, service_coid = -1, result = EXIT_SUCCESS;
    FILE *fp;
    struct timespec start, release;
    uint64_t last_health_log_ns = 0;
    ds_vehicle_request_t req;
    if (argc > 2) { fprintf(stderr, "usage: %s [csv-path]\n", argv[0]); return EXIT_FAILURE; }
    load_experiment_id();
    if (configure_policy_from_environment() != 0)
        return EXIT_FAILURE;
    signal(SIGINT, stop); signal(SIGTERM, stop);
    (void)ds_sched_configure_current("ds_guard", SCHED_FIFO, 35);
    coid = name_open(DS_CHANNEL_NAME, 0);
    if (coid == -1) { perror("guard plant name_open"); return EXIT_FAILURE; }
    fp = fopen(path, "w");
    if (!fp) { perror("guard fopen"); name_close(coid); return EXIT_FAILURE; }
    fputs("scheduled_release_elapsed_s,actual_start_elapsed_s,ipc_start_elapsed_s,ipc_complete_elapsed_s,cycle_complete_elapsed_s,next_release_elapsed_s,release_lateness_ms,deadline_lateness_ms,plant_available,plant_latency_ms,state_sequence,sequence_advance,missed_deadline_periods\n", fp);
    fflush(fp);

    metrics_attachment = name_attach(NULL, DS_SUPERVISOR_CHANNEL, 0);
    if (metrics_attachment == NULL) {
        perror("[SUPERVISOR] metrics name_attach");
        fclose(fp); name_close(coid); return EXIT_FAILURE;
    }
    service_coid = ConnectAttach(ND_LOCAL_NODE, getpid(), metrics_attachment->chid,
                                 _NTO_SIDE_CHANNEL, 0);
    if (service_coid == -1) {
        perror("[SUPERVISOR] metrics self ConnectAttach");
        name_detach(metrics_attachment, 0); fclose(fp); name_close(coid);
        return EXIT_FAILURE;
    }
    if (pthread_create(&metrics_server_thread, NULL, metrics_server, NULL) != 0) {
        perror("[SUPERVISOR] metrics server pthread_create");
        ConnectDetach(service_coid); name_detach(metrics_attachment, 0);
        fclose(fp); name_close(coid); return EXIT_FAILURE;
    }
    if (pthread_create(&action_thread, NULL, action_worker, NULL) != 0) {
        perror("[SUPERVISOR] action worker pthread_create");
        running = 0;
        (void)MsgSendPulse(service_coid, SIGEV_PULSE_PRIO_INHERIT,
                           DS_SUP_STOP_PULSE, 0);
        pthread_join(metrics_server_thread, NULL);
        ConnectDetach(service_coid); name_detach(metrics_attachment, 0);
        fclose(fp); name_close(coid); return EXIT_FAILURE;
    }

    clock_gettime(CLOCK_MONOTONIC, &start);
    release = start;
    memset(&req, 0, sizeof(req)); req.type = DS_MSG_GET_VEHICLE_STATE;
    (void)ds_metrics_start("ds_guard");
    if (open_dashboard_udp() == 0 && dashboard_socket != -1) {
        if (pthread_create(&exporter_thread, NULL, dashboard_exporter, NULL) == 0)
            exporter_started = 1;
        else
            fprintf(stderr, "[SUPERVISOR][WARN] UDP exporter thread unavailable\n");
    }
    fprintf(stderr, "[SUPERVISOR][START] metric channel=%s mode=%s auto=%d window=%u miss_trip=%u delay_trip_ms=%u cpu_trip_pct=%.3f\n",
            DS_SUPERVISOR_CHANNEL,
            intervention_mode == DS_SUP_MODE_INTERVENTION ? "intervention" : "monitor",
            automatic_enabled, window_size, miss_threshold, delay_threshold_ms,
            contention_cpu_threshold_pct);

    while (running) {
        struct timespec actual_start, ipc_start, ipc_complete, cycle_complete;
        struct timespec cycle_cpu_start, cycle_cpu_end, deadline;
        ds_vehicle_response_t res;
        uint64_t current_ns, seq = 0;
        uint64_t missed_periods;
        double release_late, deadline_late;
        int send_result, ok;
        clock_gettime(CLOCK_MONOTONIC, &actual_start);
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_start);
        deadline = from_ns(ns(release) + PERIOD_MS * 1000000LL);
        memset(&res, 0, sizeof(res));
        req.type = DS_MSG_GET_VEHICLE_STATE;
        clock_gettime(CLOCK_MONOTONIC, &ipc_start);
        send_result = MsgSend(coid, &req, sizeof(req), &res, sizeof(res));
        ok = send_result != -1 && res.status == DS_STATUS_OK;
        clock_gettime(CLOCK_MONOTONIC, &ipc_complete);
        ds_metrics_record_ipc("plant_get_state", ds_metrics_timespec_ns(ipc_start),
                              ds_metrics_timespec_ns(ipc_complete), ok);
        if (ok) seq = res.state.sequence_number;
        clock_gettime(CLOCK_MONOTONIC, &cycle_complete);
        release_late = ms_between(release, actual_start);
        if (release_late < 0.0) release_late = 0.0;
        deadline_late = ms_between(deadline, cycle_complete);
        if (deadline_late < 0.0) deadline_late = 0.0;
        missed_periods = ns(cycle_complete) > ns(deadline)
            ? (uint64_t)((ns(cycle_complete) - ns(release)) / (PERIOD_MS * 1000000LL)) : 0;
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cycle_cpu_end);
        ds_metrics_record_task("guard_cycle", ns(release), ns(actual_start),
                               ns(cycle_complete), ns(deadline),
                               ds_metrics_timespec_ns(cycle_cpu_start),
                               ds_metrics_timespec_ns(cycle_cpu_end));
        {
            struct timespec next_release = from_ns(ns(release) + PERIOD_MS * 1000000LL);
            struct timespec now;
            clock_gettime(CLOCK_MONOTONIC, &now);
            while (ns(next_release) <= ns(now))
                next_release = from_ns(ns(next_release) + PERIOD_MS * 1000000LL);
            fprintf(fp, "%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.3f,%.3f,%d,%.3f,%llu,%llu,%llu\n",
                    ms_between(start, release) / 1000.0,
                    ms_between(start, actual_start) / 1000.0,
                    ms_between(start, ipc_start) / 1000.0,
                    ms_between(start, ipc_complete) / 1000.0,
                    ms_between(start, cycle_complete) / 1000.0,
                    ms_between(start, next_release) / 1000.0,
                    release_late, deadline_late, ok,
                    ms_between(ipc_start, ipc_complete),
                    (unsigned long long)seq, 0ULL,
                    (unsigned long long)missed_periods);
            fflush(fp);
            release = next_release;
        }
        drain_metrics();
        current_ns = mono_ns();
        update_process_health(current_ns);
        evaluate_policy(current_ns);
        if (last_health_log_ns == 0 || current_ns - last_health_log_ns >= 1000000000ULL) {
            log_health(current_ns);
            last_health_log_ns = current_ns;
        }
        if (!ok && running) fprintf(stderr, "[GUARD] plant state IPC unavailable\n");
        {
            int sleep_rc;
            struct timespec target = release;
            do { sleep_rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &target, NULL); }
            while (sleep_rc == EINTR && running);
            if (sleep_rc && sleep_rc != EINTR) {
                errno = sleep_rc; perror("guard sleep"); result = EXIT_FAILURE; break;
            }
        }
    }

    fprintf(stderr, "[SUPERVISOR][STOP] reason=signal-or-loop-exit\n");
    ds_metrics_stop();
    if (exporter_started) pthread_join(exporter_thread, NULL);
    if (dashboard_socket != -1) close(dashboard_socket);
    pthread_mutex_lock(&action_lock);
    action_thread_running = 0;
    pthread_cond_broadcast(&action_ready);
    pthread_mutex_unlock(&action_lock);
    pthread_join(action_thread, NULL);
    (void)MsgSendPulse(service_coid, SIGEV_PULSE_PRIO_INHERIT,
                       DS_SUP_STOP_PULSE, 0);
    pthread_join(metrics_server_thread, NULL);
    name_detach(metrics_attachment, 0);
    ConnectDetach(service_coid);
    fprintf(stderr, "[SUPERVISOR][SUMMARY] event_seq=%llu metric_queue_dropped=%lu\n",
            (unsigned long long)event_sequence,
            __sync_fetch_and_add(&metric_queue_dropped, 0UL));
    fclose(fp);
    name_close(coid);
    return result;
}
