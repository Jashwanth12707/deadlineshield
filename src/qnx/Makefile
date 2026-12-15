# Single QNX build graph; binaries land under repository build/<cpu>-<profile>.
CC = qcc -Vgcc_nto$(PLATFORM)
CFLAGS_COMMON = -Wall -Wextra
CFLAGS_debug = -g -O0
CFLAGS_release = -O2
CFLAGS ?= $(CFLAGS_COMMON) $(CFLAGS_$(BUILD_PROFILE))
LDLIBS = -lm
NETWORK_LIBS = -lsocket
PLATFORM ?= x86_64
BUILD_PROFILE ?= debug
OUTPUT_DIR ?= ../../build/automotive-$(PLATFORM)-$(BUILD_PROFILE)
ifeq ($(OS),Windows_NT)
HOST_EXE_SUFFIX = .exe
endif
PROGRAMS = ds_task ds_plant ds_brake ds_stability ds_guard ds_infotainment ds_inject ds_telemetry ds_launcher
PROGRAMS += ds_control
TARGETS = $(PROGRAMS:%=$(OUTPUT_DIR)/%)

.PHONY: all clean test host-test
all: $(TARGETS)

$(OUTPUT_DIR):
	mkdir -p "$@"

$(OUTPUT_DIR)/ds_task: ds_task.c ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" $<
$(OUTPUT_DIR)/ds_plant: ds_plant.c ds_common.h ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_plant.c $(LDLIBS)
$(OUTPUT_DIR)/ds_brake: ds_brake.c ds_common.h ds_brake_model.h ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_brake.c $(LDLIBS)
$(OUTPUT_DIR)/ds_stability: ds_stability.c ds_common.h ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_stability.c $(LDLIBS)
$(OUTPUT_DIR)/ds_guard: ds_guard.c ds_common.h ds_run_id.h ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_guard.c $(LDLIBS) $(NETWORK_LIBS)
$(OUTPUT_DIR)/ds_infotainment: ds_infotainment.c ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_infotainment.c $(LDLIBS)
$(OUTPUT_DIR)/ds_inject: ds_inject.c ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_inject.c
$(OUTPUT_DIR)/ds_telemetry: ds_telemetry.c ds_common.h ds_run_id.h ds_sched.h ds_metrics.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_telemetry.c $(LDLIBS) $(NETWORK_LIBS)
$(OUTPUT_DIR)/ds_control: ds_control.c | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_control.c $(NETWORK_LIBS) -lcrypto
$(OUTPUT_DIR)/ds_launcher: ds_launcher.c ds_common.h ds_run_id.h ds_sched.h ds_supervisor.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" ds_launcher.c

$(OUTPUT_DIR)/test_plant_ipc: tests/test_plant_ipc.c ds_common.h | $(OUTPUT_DIR)
	$(CC) $(CFLAGS) -o "$@" tests/test_plant_ipc.c

test: all $(OUTPUT_DIR)/test_plant_ipc
	sh tests/test_launcher.sh

host-test: $(OUTPUT_DIR)
	$(HOST_CC) -std=c99 -Wall -Wextra -pedantic -I. -o "$(OUTPUT_DIR)/test_brake_model" tests/test_brake_model.c -lm
	$(OUTPUT_DIR)/test_brake_model$(HOST_EXE_SUFFIX)
	$(HOST_CC) -std=c99 -Wall -Wextra -pedantic -DDS_HOST_MODEL_TEST -I. -o "$(OUTPUT_DIR)/test_plant_model" tests/test_plant_model.c -lm
	$(OUTPUT_DIR)/test_plant_model$(HOST_EXE_SUFFIX)

clean:
	rm -rf "$(OUTPUT_DIR)"
