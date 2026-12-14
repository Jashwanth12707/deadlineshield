#ifndef DS_SCHED_H
#define DS_SCHED_H

#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>

static inline const char *ds_sched_policy_name(int policy)
{
    switch (policy) {
    case SCHED_FIFO: return "FIFO";
    case SCHED_RR: return "RR";
    case SCHED_OTHER: return "OTHER";
#ifdef SCHED_SPORADIC
    case SCHED_SPORADIC: return "SPORADIC";
#endif
    default: return "UNKNOWN";
    }
}

/* Apply a per-thread policy/priority and always report the effective values.
 * If the request is denied, the process keeps running with its inherited
 * settings, but the warning makes the experiment configuration explicit. */
static inline int ds_sched_configure_current(const char *thread_name,
                                             int policy,
                                             int priority)
{
    struct sched_param requested;
    struct sched_param actual;
    int rc;
    int query_rc;
    int actual_policy = -1;

    memset(&requested, 0, sizeof(requested));
    memset(&actual, 0, sizeof(actual));
    requested.sched_priority = priority;

    rc = pthread_setschedparam(pthread_self(), policy, &requested);
    query_rc = pthread_getschedparam(pthread_self(), &actual_policy, &actual);

    if (rc == 0 && query_rc == 0) {
        fprintf(stderr,
                "[SCHED][READY] thread=%s requested=%s/%d actual=%s/%d\n",
                thread_name, ds_sched_policy_name(policy), priority,
                ds_sched_policy_name(actual_policy), actual.sched_priority);
        return 0;
    }

    if (query_rc == 0) {
        fprintf(stderr,
                "[SCHED][WARN] thread=%s requested=%s/%d failed=%s; "
                "actual=%s/%d (inherited settings retained)\n",
                thread_name, ds_sched_policy_name(policy), priority,
                strerror(rc), ds_sched_policy_name(actual_policy),
                actual.sched_priority);
    } else if (rc != 0) {
        fprintf(stderr,
                "[SCHED][WARN] thread=%s requested=%s/%d rejected=%s; "
                "effective settings could not be queried: %s\n",
                thread_name, ds_sched_policy_name(policy), priority,
                strerror(rc), strerror(query_rc));
    } else {
        fprintf(stderr,
                "[SCHED][WARN] thread=%s requested=%s/%d applied but "
                "effective settings could not be queried: %s\n",
                thread_name, ds_sched_policy_name(policy), priority,
                strerror(query_rc));
    }
    return -1;
}

#endif
