#ifndef DS_SUPERVISOR_H
#define DS_SUPERVISOR_H

#include <stdint.h>

#define DS_SUPERVISOR_CHANNEL "deadlineshield_supervisor"
#define DS_SUPERVISOR_SOURCE_SIZE 32U
#define DS_SUPERVISOR_LABEL_SIZE 48U
#define DS_SUPERVISOR_REASON_SIZE 128U

enum { DS_SUP_MSG_METRIC = 1, DS_SUP_MSG_SAMPLES = 2 };
typedef struct { uint32_t type; int32_t pid; char source[DS_SUPERVISOR_SOURCE_SIZE]; } ds_sample_query_t;

enum {
    DS_SUP_MODE_MONITOR = 0,
    DS_SUP_MODE_INTERVENTION = 1
};

enum {
    DS_SUP_ACTION_PAUSE = 1,
    DS_SUP_ACTION_RESUME = 2
};

/* Local QNX-only message. This is deliberately separate from ds_common.h so
 * the established vehicle IPC ABI remains unchanged. */
typedef struct {
    uint32_t type;
    uint32_t size;
    int32_t pid;
    int32_t policy;
    int32_t priority;
    int32_t status;
    uint64_t sequence;
    uint64_t release_ns;
    uint64_t start_ns;
    uint64_t finish_ns;
    uint64_t deadline_ns;
    uint64_t wall_exec_ns;
    uint64_t release_delay_ns;
    uint64_t thread_cpu_ns;
    uint64_t ipc_latency_ns;
    uint64_t source_dropped;
    uint64_t reporter_dropped;
    int32_t deadline_miss;
    char kind[16];
    char source[DS_SUPERVISOR_SOURCE_SIZE];
    char label[DS_SUPERVISOR_LABEL_SIZE];
} ds_supervisor_metric_t;

typedef struct {
    int32_t status;
    int32_t actual_state;
    int32_t pid;
    uint64_t sequence;
    char message[DS_SUPERVISOR_REASON_SIZE];
} ds_supervisor_reply_t;

#endif
