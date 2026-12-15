#ifndef DS_METRICS_H
#define DS_METRICS_H

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "ds_sched.h"
#include "ds_supervisor.h"
#if defined(__QNXNTO__)
#include <sys/dispatch.h>
#include <sys/select.h>
#include <stdlib.h>
#include <sys/neutrino.h>
#endif

#define DS_METRICS_CAPACITY 256U
#define DS_METRICS_BATCH 16U
#define DS_METRICS_LABEL_SIZE 48U

/* Fixed-size records are copied into a bounded queue. Producers use
 * pthread_mutex_trylock(), so a full queue or busy reporter drops a sample
 * instead of blocking a control loop. File I/O is performed only by reporter. */
typedef struct {
    char kind[16];
    char label[DS_METRICS_LABEL_SIZE];
    uint64_t sequence;
    uint64_t release_ns;
    uint64_t start_ns;
    uint64_t finish_ns;
    uint64_t deadline_ns;
    uint64_t wall_exec_ns;
    uint64_t release_delay_ns;
    uint64_t thread_cpu_ns;
    uint64_t ipc_latency_ns;
    unsigned long dropped_total;
    int status;
    int deadline_miss;
    int32_t pid;
    int32_t sched_policy;
    int32_t sched_priority;
} ds_metric_record_t;

typedef struct {
    pthread_mutex_t lock;
    pthread_t reporter;
    ds_metric_record_t records[DS_METRICS_CAPACITY];
    unsigned head;
    unsigned count;
    volatile int running;
    volatile unsigned long dropped;
    volatile unsigned long supervisor_dropped;
    volatile uint64_t next_sequence;
    int started;
    char source[DS_METRICS_LABEL_SIZE];
    char path[160];
} ds_metrics_context_t;

static ds_metrics_context_t ds_metrics_context = {
    .lock = PTHREAD_MUTEX_INITIALIZER
};

static inline uint64_t ds_metrics_clock_ns(clockid_t clock_id)
{
    struct timespec value;
    if (clock_gettime(clock_id, &value) == -1)
        return 0;
    return (uint64_t)value.tv_sec * 1000000000ULL + (uint64_t)value.tv_nsec;
}

static inline uint64_t ds_metrics_timespec_ns(struct timespec value)
{
    return (uint64_t)value.tv_sec * 1000000000ULL + (uint64_t)value.tv_nsec;
}

static inline void ds_metrics_copy_text(char *dst, size_t dst_size,
                                        const char *src)
{
    size_t i = 0;
    if (dst_size == 0)
        return;
    if (src != NULL) {
        while (i + 1U < dst_size && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

static inline void ds_metrics_capture_thread(ds_metric_record_t *record)
{
    struct sched_param param;
    int policy = -1;
    memset(&param, 0, sizeof(param));
    record->pid = (int32_t)getpid();
    if (pthread_getschedparam(pthread_self(), &policy, &param) == 0) {
        record->sched_policy = policy;
        record->sched_priority = param.sched_priority;
    }
}

#if defined(__QNXNTO__)
/* Write each record as a single operation on the launcher's shared stderr. */
static inline void ds_metric_log(const char *format, ...)
{
    char line[256];
    va_list args;
    va_start(args, format);
    int length = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (length > 0 && (size_t)length < sizeof(line)) {
        ssize_t result;
        do {
            result = write(STDERR_FILENO, line, (size_t)length);
        } while (result == -1 && errno == EINTR);
    }
}

static inline int ds_metrics_publish_supervisor(int *coid,
                                                const char *source,
                                                const ds_metric_record_t *r)
{
    ds_supervisor_metric_t message;
    ds_supervisor_reply_t reply;
    static unsigned long send_successes;
    static unsigned long send_failures;
    static unsigned long bad_connections;
    if (*coid < 0) {
        *coid = name_open(DS_SUPERVISOR_CHANNEL, 0);
        if (*coid < 0) {
            int saved_errno = errno;
            ++send_failures;
            if (send_failures == 1 || send_failures % 100 == 0)
                fprintf(stderr, "[METRICS][SEND_FAIL] source=%s seq=%llu stage=name_open channel=%s errno=%d (%s) failures=%lu\n",
                        source, (unsigned long long)r->sequence,
                        DS_SUPERVISOR_CHANNEL, saved_errno, strerror(saved_errno),
                        send_failures);
            errno = saved_errno;
            return -1;
        }
    }
    memset(&message, 0, sizeof(message));
    memset(&reply, 0, sizeof(reply));
    message.type = DS_SUP_MSG_METRIC;
    message.size = (uint32_t)sizeof(message);
    message.pid = r->pid;
    message.policy = r->sched_policy;
    message.priority = r->sched_priority;
    message.status = r->status;
    message.sequence = r->sequence;
    message.release_ns = r->release_ns;
    message.start_ns = r->start_ns;
    message.finish_ns = r->finish_ns;
    message.deadline_ns = r->deadline_ns;
    message.wall_exec_ns = r->wall_exec_ns;
    message.release_delay_ns = r->release_delay_ns;
    message.thread_cpu_ns = r->thread_cpu_ns;
    message.ipc_latency_ns = r->ipc_latency_ns;
    message.source_dropped = r->dropped_total;
    message.reporter_dropped = __sync_add_and_fetch(
        &ds_metrics_context.supervisor_dropped, 0UL);
    message.deadline_miss = r->deadline_miss;
    ds_metrics_copy_text(message.kind, sizeof(message.kind), r->kind);
    ds_metrics_copy_text(message.source, sizeof(message.source), source);
    ds_metrics_copy_text(message.label, sizeof(message.label), r->label);
    uint64_t timeout = 200000000ULL;
    int timer_rc = TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                                NULL, &timeout, NULL);
    if (timer_rc == -1 ||
        MsgSend(*coid, &message, sizeof(message), &reply, sizeof(reply)) == -1) {
        int saved_errno = errno;
        name_close(*coid);
        *coid = -1;
        ++send_failures;
        if ((saved_errno == EBADF && ++bad_connections == 1) ||
            send_failures == 1 || send_failures % 100 == 0)
            fprintf(stderr, "[METRICS][SEND_FAIL] source=%s seq=%llu kind=%s stage=%s errno=%d (%s) failures=%lu\n",
                    source, (unsigned long long)r->sequence, r->kind,
                    timer_rc == -1 ? "TimerTimeout" : "MsgSend",
                    saved_errno, strerror(saved_errno), send_failures);
        errno = saved_errno;
        return -1;
    }
    reply.message[sizeof(reply.message)-1] = 0;
    if (reply.status != 0 || reply.sequence != message.sequence) {
        int status = reply.status;
        ++send_failures;
        if (send_failures == 1 || send_failures % 100 == 0)
            fprintf(stderr, "[METRICS][SEND_REJECTED] source=%s seq=%llu kind=%s reply_status=%d reply_message=%s failures=%lu\n",
                    source, (unsigned long long)r->sequence, r->kind,
                    status, reply.message, send_failures);
        return -1;
    }
    ++send_successes;
    if (send_successes == 1 || send_successes == 10)
        ds_metric_log("[METRICS][SEND_OK] source=%s seq=%llu kind=%s total=%lu pid=%ld\n",
                source, (unsigned long long)r->sequence, r->kind, send_successes, (long)r->pid);
    return 0;
}
#endif

static inline int ds_metrics_has_records(void)
{
    int has_records;
    if (pthread_mutex_lock(&ds_metrics_context.lock) != 0)
        return 0;
    has_records = ds_metrics_context.count != 0;
    pthread_mutex_unlock(&ds_metrics_context.lock);
    return has_records;
}

static inline void *ds_metrics_reporter(void *unused)
{
    FILE *fp;
#if defined(__QNXNTO__)
    int supervisor_coid = -1;
    int request = -1, done = -1, publishing = 1;
    const char *fds = getenv("DS_REPORTER_DRAIN");
    if (fds && sscanf(fds,"%d,%d",&request,&done)!=2) request = done = -1;
#endif
    (void)unused;

    (void)ds_sched_configure_current("ds_metrics_reporter", SCHED_RR, 5);
    fp = fopen(ds_metrics_context.path, "w");
    if (fp != NULL) {
        fputs("kind,source,pid,sequence,label,release_ns,start_ns,finish_ns,deadline_ns,wall_exec_ns,release_delay_ns,thread_cpu_ns,ipc_latency_ns,status,deadline_miss,dropped_total\n", fp);
        fflush(fp);
    } else {
        fprintf(stderr, "[METRICS][WARN] source=%s cannot open %s: %s; samples will be discarded\n",
                ds_metrics_context.source, ds_metrics_context.path, strerror(errno));
    }

    for (;;) {
        ds_metric_record_t batch[DS_METRICS_BATCH];
        unsigned batch_count = 0;
        unsigned i;
        int running = __sync_add_and_fetch(&ds_metrics_context.running, 0);

        if (pthread_mutex_lock(&ds_metrics_context.lock) == 0) {
            while (ds_metrics_context.count != 0 && batch_count < DS_METRICS_BATCH) {
                batch[batch_count++] = ds_metrics_context.records[ds_metrics_context.head];
                ds_metrics_context.head = (ds_metrics_context.head + 1U) % DS_METRICS_CAPACITY;
                --ds_metrics_context.count;
            }
            pthread_mutex_unlock(&ds_metrics_context.lock);
        }

#if defined(__QNXNTO__)
        /* Only the reporter touches the coid. Acknowledge after closing it,
         * keep logging CSV until the normal application shutdown. */
        if (request >= 0 && request < FD_SETSIZE) {
            fd_set readers;
            struct timeval poll = {0,0};
            FD_ZERO(&readers);
            FD_SET(request,&readers);
            if (select(request+1,&readers,NULL,NULL,&poll)>0) {
                publishing = 0;
                if (supervisor_coid >= 0) name_close(supervisor_coid);
                supervisor_coid = -1;
                close(request);
                ds_metric_log("[METRICS][DRAINED] source=%s pid=%ld\n",
                        ds_metrics_context.source,(long)getpid());
                close(done);
                request = done = -1;
            }
        }
#endif
        for (i = 0; i < batch_count; ++i) {
            const ds_metric_record_t *r = &batch[i];
            if (fp != NULL)
                fprintf(fp, "%s,%s,%ld,%llu,%s,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%d,%d,%lu\n",
                        r->kind, ds_metrics_context.source, (long)getpid(),
                        (unsigned long long)r->sequence, r->label,
                        (unsigned long long)r->release_ns,
                        (unsigned long long)r->start_ns,
                        (unsigned long long)r->finish_ns,
                        (unsigned long long)r->deadline_ns,
                        (unsigned long long)r->wall_exec_ns,
                        (unsigned long long)r->release_delay_ns,
                        (unsigned long long)r->thread_cpu_ns,
                        (unsigned long long)r->ipc_latency_ns,
                        r->status, r->deadline_miss, r->dropped_total);
#if defined(__QNXNTO__)
            if (publishing && ds_metrics_publish_supervisor(&supervisor_coid,
                    ds_metrics_context.source, r) != 0)
                (void)__sync_fetch_and_add(&ds_metrics_context.supervisor_dropped, 1UL);
#endif
        }
        if (fp != NULL && batch_count != 0)
            fflush(fp);

        if (!running && batch_count == 0 && !ds_metrics_has_records())
            break;
        if (batch_count == 0) {
            struct timespec pause = { 0, 10000000L };
            while (nanosleep(&pause, &pause) == -1 && errno == EINTR) { }
        }
    }

#if defined(__QNXNTO__)
    if (supervisor_coid >= 0) name_close(supervisor_coid);
    if (request >= 0) close(request);
    if (done >= 0) close(done);
#endif
    if (fp != NULL) {
        unsigned long dropped = __sync_add_and_fetch(&ds_metrics_context.dropped, 0);
        if (dropped != 0)
            fprintf(fp, "drop_summary,%s,%ld,0,queue_or_lock_contention,0,0,0,0,0,0,0,0,0,0,%lu\n",
                    ds_metrics_context.source, (long)getpid(), dropped);
        fclose(fp);
    }
    return NULL;
}

static inline int ds_metrics_start(const char *source)
{
    pthread_attr_t attr;
    struct sched_param reporter_param;
    sigset_t lifecycle_signals;
    sigset_t old_mask;
    int attr_ready = 0;
    int explicit_attr = 0;
    int rc;
    int mask_rc;

    if (ds_metrics_context.started)
        return 0;

    ds_metrics_copy_text(ds_metrics_context.source,
                         sizeof(ds_metrics_context.source), source);
    (void)snprintf(ds_metrics_context.path, sizeof(ds_metrics_context.path),
                   "/tmp/deadlineshield_metrics_%ld.csv", (long)getpid());
    ds_metrics_context.head = 0;
    ds_metrics_context.count = 0;
    ds_metrics_context.dropped = 0;
    ds_metrics_context.supervisor_dropped = 0;
    ds_metrics_context.next_sequence = 0;
    ds_metrics_context.running = 1;

    if (pthread_attr_init(&attr) == 0) {
        attr_ready = 1;
        memset(&reporter_param, 0, sizeof(reporter_param));
        reporter_param.sched_priority = 5;
        if (pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) == 0 &&
            pthread_attr_setschedpolicy(&attr, SCHED_RR) == 0 &&
            pthread_attr_setschedparam(&attr, &reporter_param) == 0)
            explicit_attr = 1;
    }

    /* New reporter threads inherit this mask. Keep shutdown signals directed
     * to the application thread so a reporter cannot strand a blocked MsgSend. */
    (void)sigemptyset(&lifecycle_signals);
    (void)sigaddset(&lifecycle_signals, SIGINT);
    (void)sigaddset(&lifecycle_signals, SIGTERM);
    mask_rc = pthread_sigmask(SIG_BLOCK, &lifecycle_signals, &old_mask);
    if (mask_rc != 0) {
        fprintf(stderr, "[METRICS][WARN] cannot block lifecycle signals during reporter creation: %s\n",
                strerror(mask_rc));
    }

    rc = pthread_create(&ds_metrics_context.reporter,
                        explicit_attr ? &attr : NULL,
                        ds_metrics_reporter, NULL);
    if (rc != 0 && explicit_attr) {
        fprintf(stderr, "[METRICS][WARN] explicit reporter scheduling failed: %s; retrying with inherited settings\n",
                strerror(rc));
        rc = pthread_create(&ds_metrics_context.reporter, NULL,
                            ds_metrics_reporter, NULL);
    }

    if (mask_rc == 0)
        (void)pthread_sigmask(SIG_SETMASK, &old_mask, NULL);
    if (attr_ready)
        (void)pthread_attr_destroy(&attr);

    if (rc != 0) {
        ds_metrics_context.running = 0;
        fprintf(stderr, "[METRICS][WARN] source=%s reporter unavailable: %s\n",
                ds_metrics_context.source, strerror(rc));
        return -1;
    }

    ds_metrics_context.started = 1;
    fprintf(stderr, "[METRICS][INFO] source=%s bounded_capacity=%u output=%s\n",
            ds_metrics_context.source, DS_METRICS_CAPACITY,
            ds_metrics_context.path);
    return 0;
}

static inline void ds_metrics_enqueue(ds_metric_record_t *record)
{
    if (!ds_metrics_context.started)
        return;
    if (pthread_mutex_trylock(&ds_metrics_context.lock) != 0) {
        (void)__sync_fetch_and_add(&ds_metrics_context.dropped, 1UL);
        return;
    }
    if (ds_metrics_context.count == DS_METRICS_CAPACITY) {
        pthread_mutex_unlock(&ds_metrics_context.lock);
        (void)__sync_fetch_and_add(&ds_metrics_context.dropped, 1UL);
        return;
    }
    record->sequence = __sync_add_and_fetch(&ds_metrics_context.next_sequence, 1ULL);
    record->dropped_total = __sync_add_and_fetch(&ds_metrics_context.dropped, 0UL);
    ds_metrics_context.records[(ds_metrics_context.head + ds_metrics_context.count) % DS_METRICS_CAPACITY] = *record;
    ++ds_metrics_context.count;
    pthread_mutex_unlock(&ds_metrics_context.lock);
}

static inline void ds_metrics_record_task(const char *label,
                                          uint64_t release_ns,
                                          uint64_t start_ns,
                                          uint64_t finish_ns,
                                          uint64_t deadline_ns,
                                          uint64_t cpu_start_ns,
                                          uint64_t cpu_finish_ns)
{
    ds_metric_record_t record;
    memset(&record, 0, sizeof(record));
    ds_metrics_copy_text(record.kind, sizeof(record.kind), "task");
    ds_metrics_copy_text(record.label, sizeof(record.label), label);
    record.release_ns = release_ns;
    record.start_ns = start_ns;
    record.finish_ns = finish_ns;
    record.deadline_ns = deadline_ns;
    record.wall_exec_ns = finish_ns >= start_ns ? finish_ns - start_ns : 0;
    record.release_delay_ns = start_ns >= release_ns ? start_ns - release_ns : 0;
    record.thread_cpu_ns = cpu_finish_ns >= cpu_start_ns
        ? cpu_finish_ns - cpu_start_ns : 0;
    record.deadline_miss = finish_ns > deadline_ns;
    ds_metrics_capture_thread(&record);
    ds_metrics_enqueue(&record);
}

static inline void ds_metrics_record_ipc(const char *label,
                                         uint64_t start_ns,
                                         uint64_t finish_ns,
                                         int status)
{
    ds_metric_record_t record;
    memset(&record, 0, sizeof(record));
    ds_metrics_copy_text(record.kind, sizeof(record.kind), "ipc");
    ds_metrics_copy_text(record.label, sizeof(record.label), label);
    record.start_ns = start_ns;
    record.finish_ns = finish_ns;
    record.ipc_latency_ns = finish_ns >= start_ns ? finish_ns - start_ns : 0;
    record.status = status;
    ds_metrics_capture_thread(&record);
    ds_metrics_enqueue(&record);
}

static inline void ds_metrics_stop(void)
{
    int rc;
    if (!ds_metrics_context.started)
        return;
    (void)__sync_lock_test_and_set(&ds_metrics_context.running, 0);
    rc = pthread_join(ds_metrics_context.reporter, NULL);
    if (rc != 0)
        fprintf(stderr, "[METRICS][WARN] reporter join failed: %s\n", strerror(rc));
    ds_metrics_context.started = 0;
}

#endif
