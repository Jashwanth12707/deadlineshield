#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <errno.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include "../ds_common.h"

static int get_state(int coid, ds_vehicle_state_t *state)
{
    ds_vehicle_request_t req = { .type = DS_MSG_GET_VEHICLE_STATE };
    ds_vehicle_response_t res;
    memset(&res, 0, sizeof(res));
    if (MsgSend(coid, &req, sizeof(req), &res, sizeof(res)) == -1 ||
        res.status != DS_STATUS_OK)
        return -1;
    *state = res.state;
    return 0;
}

static int send_command(int coid, uint64_t state_sequence, uint64_t command_sequence,
                        int active, double deceleration, uint32_t validity,
                        ds_command_response_t *response)
{
    ds_brake_command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.type = DS_MSG_APPLY_BRAKE_COMMAND;
    cmd.state_sequence_number = state_sequence;
    cmd.command_sequence_number = command_sequence;
    cmd.brake_active = active;
    cmd.requested_deceleration_mps2 = deceleration;
    cmd.valid_for_ms = validity;
    memset(response, 0, sizeof(*response));
    return MsgSend(coid, &cmd, sizeof(cmd), response, sizeof(*response));
}

static void pause_ms(long ms)
{
    struct timespec t = { ms / 1000, (ms % 1000) * 1000000L };
    while (nanosleep(&t, &t) == -1 && errno == EINTR) { }
}

int main(void)
{
    int coid = -1, tries;
    for (tries = 0; tries < 500 && coid == -1; ++tries) {
        coid = name_open(DS_CHANNEL_NAME, 0);
        if (coid == -1) pause_ms(10);
    }
    if (coid == -1) { perror("IPC test name_open"); return EXIT_FAILURE; }

    ds_vehicle_state_t state;
    if (get_state(coid, &state) != 0) {
        fprintf(stderr, "state request failed\n"); name_close(coid); return EXIT_FAILURE;
    }
    printf("[IPC TEST] state response seq=%llu\n",
           (unsigned long long)state.sequence_number);

    /* ds_vehicle_request_t is exactly one int. Add a trailing word so this
     * remains a recognizable GET_STATE message but has an invalid size. */
    struct { int type; uint32_t extra; } oversized_request = {
        DS_MSG_GET_VEHICLE_STATE, 0U
    };
    ds_vehicle_response_t malformed_response;
    memset(&malformed_response, 0, sizeof(malformed_response));
    if (sizeof(oversized_request) == sizeof(ds_vehicle_request_t) ||
        MsgSend(coid, &oversized_request, sizeof(oversized_request),
                &malformed_response, sizeof(malformed_response)) == -1 ||
        malformed_response.status != DS_STATUS_ERROR) {
        fprintf(stderr, "malformed state request did not receive a typed error\n");
        goto fail;
    }

    ds_command_response_t response;
    if (send_command(coid, state.sequence_number, 1, 1, 1.0, 250, &response) == -1 ||
        response.status != DS_STATUS_OK || response.accepted_command_sequence != 1 ||
        !response.accepted_brake_active || response.accepted_deceleration_mps2 != 1.0) {
        fprintf(stderr, "valid brake command was not accepted\n"); goto fail;
    }
    if (send_command(coid, state.sequence_number, 1, 1, 1.0, 250, &response) == -1 ||
        response.status != DS_STATUS_ERROR) {
        fprintf(stderr, "duplicate command was not rejected\n"); goto fail;
    }
    if (send_command(coid, state.sequence_number + 1000000, 2, 1, 1.0, 250,
                      &response) == -1 || response.status != DS_STATUS_ERROR) {
        fprintf(stderr, "future-state command was not rejected\n"); goto fail;
    }
    if (send_command(coid, state.sequence_number, 3, 1, NAN, 250, &response) == -1 ||
        response.status != DS_STATUS_ERROR) {
        fprintf(stderr, "non-finite command was not rejected\n"); goto fail;
    }
    if (send_command(coid, state.sequence_number, 4, 1, 1.0, 1001, &response) == -1 ||
        response.status != DS_STATUS_ERROR) {
        fprintf(stderr, "overlong command lease was not rejected\n"); goto fail;
    }

    for (tries = 0; tries < 100; ++tries) {
        if (get_state(coid, &state) != 0) goto fail;
        if (state.sequence_number > 50) break;
        pause_ms(20);
    }
    if (state.sequence_number <= 50) {
        fprintf(stderr, "plant did not advance enough to test stale state\n"); goto fail;
    }
    if (send_command(coid, 0, 5, 1, 1.0, 250, &response) == -1 ||
        response.status != DS_STATUS_ERROR) {
        fprintf(stderr, "stale-state command was not rejected\n"); goto fail;
    }
    if (get_state(coid, &state) != 0 ||
        send_command(coid, state.sequence_number, 6, 0, 0.0, 250, &response) == -1 ||
        response.status != DS_STATUS_OK) {
        fprintf(stderr, "explicit release was not accepted\n"); goto fail;
    }
    if (get_state(coid, &state) != 0 ||
        send_command(coid, state.sequence_number, 7, 1, 1.0, 100, &response) == -1 ||
        response.status != DS_STATUS_OK) {
        fprintf(stderr, "lease test command was not accepted\n"); goto fail;
    }
    pause_ms(350);
    if (get_state(coid, &state) != 0 || state.brake_active) {
        fprintf(stderr, "expired brake command remained active\n"); goto fail;
    }
    name_close(coid);
    puts("[IPC TEST] acceptance, rejection, staleness, release, and expiry passed");
    return EXIT_SUCCESS;
fail:
    name_close(coid);
    return EXIT_FAILURE;
}
