#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
tmp="/tmp/ds_launcher_test_$$"
bin=${DS_BIN_DIR:-../../build/automotive-x86_64-debug}
launcher="$bin/ds_launcher"
mkdir -p "$tmp"
plant_pid=
launcher_pid=
telemetry_pid=
cleanup() {
    if [ -n "$launcher_pid" ]; then
        kill -TERM "$launcher_pid" 2>/dev/null || true
        wait "$launcher_pid" 2>/dev/null || true
    fi
    if [ -n "$plant_pid" ]; then
        kill -TERM "$plant_pid" 2>/dev/null || true
        wait "$plant_pid" 2>/dev/null || true
    fi
    if [ -n "$telemetry_pid" ]; then
        kill -TERM "$telemetry_pid" 2>/dev/null || true
        wait "$telemetry_pid" 2>/dev/null || true
    fi
    rm -rf "$tmp"
}
trap cleanup EXIT HUP INT TERM

echo "[TEST] usage and invalid scenario"
"$launcher" --help >/dev/null
if "$launcher" --scenario NOT_A_SCENARIO >/dev/null 2>&1; then
    echo "invalid scenario was accepted" >&2; exit 1
fi
if "$launcher" --supervisor-mode network >/dev/null 2>&1; then
    echo "invalid supervisor mode was accepted" >&2; exit 1
fi
if "$launcher" --inject-period-ms 10 --inject-work-ms 11 >/dev/null 2>&1; then
    echo "work duration greater than period was accepted" >&2; exit 1
fi
if "$launcher" --window-size 2 >/dev/null 2>&1; then
    echo "miss threshold larger than window was accepted" >&2; exit 1
fi
if "$launcher" --duration-s 0 >/dev/null 2>&1; then
    echo "invalid experiment duration was accepted" >&2; exit 1
fi
if "$launcher" --experiment-id 'bad tag' >/dev/null 2>&1; then
    echo "invalid experiment ID was accepted" >&2; exit 1
fi

echo "[TEST] plant state and brake-command protocol"
"$bin/ds_plant" NORMAL >"$tmp/ipc-plant.log" 2>&1 &
plant_pid=$!
"$bin/test_plant_ipc"
kill -TERM "$plant_pid"
wait "$plant_pid"
plant_pid=
grep -q 'Shutdown complete' "$tmp/ipc-plant.log"

echo "[TEST] telemetry reports unexpected plant IPC loss as failure"
"$bin/ds_plant" NORMAL >"$tmp/telemetry-plant.log" 2>&1 &
plant_pid=$!
"$bin/test_plant_ipc"
"$bin/ds_telemetry" "$tmp/telemetry.csv" >"$tmp/telemetry-failure.log" 2>&1 &
telemetry_pid=$!
i=0
while ! grep -Fq '[TELEMETRY] ready' "$tmp/telemetry-failure.log"; do
    i=$((i + 1)); test "$i" -lt 50 || { echo "telemetry readiness timed out" >&2; exit 1; }
    sleep 0.1
done
kill -TERM "$plant_pid"
wait "$plant_pid"
plant_pid=
if wait "$telemetry_pid"; then
    echo "telemetry treated unexpected plant IPC loss as a successful exit" >&2; exit 1
fi
telemetry_pid=
grep -Fq '[TELEMETRY] cleanup: reason=plant_ipc_failure status=1' "$tmp/telemetry-failure.log"

echo "[TEST] startup order, IPC readiness, and immediate orderly quit"
printf 'quit\n' | "$launcher" --bin-dir "$bin" --mode normal >"$tmp/normal.log" 2>&1
plant_line=$(grep -n 'started ds_plant' "$tmp/normal.log" | head -1 | cut -d: -f1)
ready_line=$(grep -n 'plant IPC responds' "$tmp/normal.log" | head -1 | cut -d: -f1)
brake_line=$(grep -n 'started ds_brake' "$tmp/normal.log" | head -1 | cut -d: -f1)
test "$plant_line" -lt "$ready_line" && test "$ready_line" -lt "$brake_line"
grep -q 'shutdown complete' "$tmp/normal.log"
if ! grep -Eq 'child (exited cleanly|stopped on SIGTERM) ds_telemetry' "$tmp/normal.log"; then
    echo "telemetry did not exit cleanly during immediate quit" >&2; exit 1
fi
if grep -q 'child did not stop before timeout.*ds_telemetry' "$tmp/normal.log"; then
    echo "telemetry required forced termination during orderly quit" >&2; exit 1
fi
if grep -q 'plant IPC became unavailable' "$tmp/normal.log"; then
    echo "intentional quit was reported as plant IPC failure" >&2; exit 1
fi

echo "[TEST] supervisor receives metrics for all core workloads"
mkdir "$tmp/children"
DS_CHILD_LOG_DIR="$tmp/children" "$launcher" --bin-dir "$bin" --mode normal --duration-s 5 </dev/null >"$tmp/metrics.log" 2>"$tmp/metrics.err" || {
    cat "$tmp/metrics.log" "$tmp/metrics.err" "$tmp/children/"*.err >&2
    exit 1
}
cat "$tmp/metrics.log" "$tmp/metrics.err" "$tmp/children/"*.err
if grep -Eq 'SEND_FAIL.*stage=MsgSend errno=9 |METRIC_REPLY_FAIL|reporter drain incomplete' "$tmp/metrics.err" "$tmp/children/"*.err; then
    echo "metric channel failed during normal operation or shutdown" >&2
    exit 1
fi
for workload in ds_plant ds_brake ds_stability ds_guard ds_telemetry; do
    pid=$(sed -n "s/.*started $workload pid=\([0-9][0-9]*\).*/\1/p" "$tmp/metrics.log")
    test "$pid" -gt 0
    if ! grep -Eq "\[METRICS\]\[SEND_OK\] source=$workload seq=[1-9][0-9]* .* pid=$pid$" "$tmp/children/$workload.err"; then
        echo "metric reporter did not successfully send a record for $workload" >&2
        exit 1
    fi
    if ! grep -Eq "\[SUPERVISOR\]\[METRIC_RX_OK\] source=$workload seq=[1-9][0-9]* .* pid=$pid$" "$tmp/children/ds_guard.err"; then
        echo "supervisor did not successfully receive a record for $workload" >&2
        exit 1
    fi
    case "$workload" in
        ds_plant|ds_stability|ds_brake)
            grep -Fq "[METRICS][DRAINED] source=$workload pid=$pid" "$tmp/children/$workload.err" ;;
    esac
    grep -Eq "^task,$workload,$pid,[1-9]" "/tmp/deadlineshield_metrics_$pid.csv"
    if ! grep -Eq "WORKLOAD\] name=$workload pid=$pid .*state=running .*samples=[1-9]" "$tmp/metrics.log"; then
        echo "supervisor did not observe metric records for $workload" >&2
        exit 1
    fi
done

echo "[TEST] bounded-duration experiment exits gracefully"
"$launcher" --bin-dir "$bin" --mode normal --duration-s 1 --experiment-id TEST-DURATION \
    </dev/null >"$tmp/duration.log" 2>&1
grep -Fq 'experiment duration reached; stopping' "$tmp/duration.log"
grep -Fq 'shutdown complete' "$tmp/duration.log"

echo "[TEST] optional workload commands and live intensity tuning"
{ sleep 1; echo 'start infotainment 20 8'; sleep 1; echo 'status'; echo 'tune infotainment 10 4'; sleep 1; echo 'stop infotainment'; echo 'start task'; echo 'stop task'; echo quit; } |
    "$launcher" --bin-dir "$bin" --mode normal >"$tmp/optional.log" 2>&1
grep -q 'started ds_infotainment' "$tmp/optional.log"
grep -q '\[LAUNCHER\]\[WORKLOAD\] tuned name=ds_infotainment period_ms=10 work_ms=4' "$tmp/optional.log"
test "$(grep -c 'started ds_infotainment' "$tmp/optional.log")" -eq 2
grep -q 'stopping ds_infotainment' "$tmp/optional.log"
grep -q 'started ds_task' "$tmp/optional.log"
grep -Eq 'stopping ds_task|child exited cleanly ds_task' "$tmp/optional.log"

echo "[TEST] stress and fault mode workload selection"
printf 'quit\n' | "$launcher" --bin-dir "$bin" --mode stress >"$tmp/stress.log" 2>&1
grep -q 'started ds_task' "$tmp/stress.log"
{ sleep 1; echo quit; } | "$launcher" --bin-dir "$bin" --mode fault \
    --scenario MOVING_OBSTACLE --friction 0.65 \
    --supervisor-mode monitor --auto-supervision off \
    --miss-threshold 2 --window-size 8 --delay-threshold-ms 4 --cpu-threshold-pct 12 \
    --inject-period-ms 20 --inject-work-ms 10 \
    --infotainment-period-ms 20 --infotainment-work-ms 8 >"$tmp/fault.log" 2>&1
grep -q 'started ds_infotainment' "$tmp/fault.log"
grep -q 'started ds_inject' "$tmp/fault.log"
grep -q '\[SUPERVISOR\]\[START\].*mode=monitor auto=0 window=8 miss_trip=2 delay_trip_ms=4 cpu_trip_pct=12.000' "$tmp/fault.log"
grep -q '\[LAUNCHER\]\[WORKLOAD\] name=ds_inject period_ms=20 work_ms=10' "$tmp/fault.log"
{ sleep 1; echo quit; } | "$launcher" --bin-dir "$bin" --mode fault \
    --scenario MOVING_OBSTACLE --friction 0.65 \
    --supervisor-mode intervention --auto-supervision on \
    --miss-threshold 2 --window-size 8 --delay-threshold-ms 4 --cpu-threshold-pct 12 \
    --inject-period-ms 20 --inject-work-ms 10 \
    --infotainment-period-ms 20 --infotainment-work-ms 8 >"$tmp/fault-protected.log" 2>&1
grep -q '\[SUPERVISOR\]\[START\].*mode=intervention auto=1 window=8 miss_trip=2 delay_trip_ms=4 cpu_trip_pct=12.000' "$tmp/fault-protected.log"
grep -q '\[LAUNCHER\]\[WORKLOAD\] name=ds_inject period_ms=20 work_ms=10' "$tmp/fault-protected.log"
grep -Fq 'shutdown complete' "$tmp/fault-protected.log"
if grep -Eq 'child did not stop before timeout; sending SIGKILL ds_(inject|infotainment|task)' "$tmp/fault-protected.log"; then
    echo "protected-mode shutdown escalated an optional workload to SIGKILL" >&2; exit 1
fi
inject_stop=$(grep -n 'stopping ds_inject' "$tmp/fault.log" | head -1 | cut -d: -f1)
infotainment_stop=$(grep -n 'stopping ds_infotainment' "$tmp/fault.log" | head -1 | cut -d: -f1)
telemetry_stop=$(grep -n 'stopping ds_telemetry' "$tmp/fault.log" | head -1 | cut -d: -f1)
guard_stop=$(grep -n 'stopping ds_guard' "$tmp/fault.log" | head -1 | cut -d: -f1)
stability_stop=$(grep -n 'stopping ds_stability' "$tmp/fault.log" | head -1 | cut -d: -f1)
brake_stop=$(grep -n 'stopping ds_brake' "$tmp/fault.log" | head -1 | cut -d: -f1)
plant_stop=$(grep -n 'stopping ds_plant' "$tmp/fault.log" | head -1 | cut -d: -f1)
test "$inject_stop" -lt "$telemetry_stop" &&
    test "$infotainment_stop" -lt "$telemetry_stop" &&
    test "$telemetry_stop" -lt "$guard_stop" &&
    test "$guard_stop" -lt "$stability_stop" &&
    test "$stability_stop" -lt "$brake_stop" &&
    test "$brake_stop" -lt "$plant_stop"

echo "[TEST] SIGTERM shutdown reaps tracked core children"
"$launcher" --bin-dir "$bin" --mode normal </dev/null >"$tmp/signal.log" 2>&1 &
launcher_pid=$!
i=0
while ! grep -Fq '[TELEMETRY] ready' "$tmp/signal.log"; do
    i=$((i + 1)); test "$i" -lt 50 || { echo "telemetry readiness timed out" >&2; exit 1; }
    sleep 0.1
done
telemetry_ready_line=$(grep -nF '[TELEMETRY] ready' "$tmp/signal.log" | head -1 | cut -d: -f1)
kill -TERM "$launcher_pid"
if ! wait "$launcher_pid"; then
    echo "launcher failed during SIGTERM shutdown" >&2; exit 1
fi
launcher_pid=
grep -Fq 'shutdown complete' "$tmp/signal.log"
telemetry_stop_line=$(grep -nF 'stopping ds_telemetry' "$tmp/signal.log" | head -1 | cut -d: -f1)
test -n "$telemetry_stop_line"
test "$telemetry_ready_line" -lt "$telemetry_stop_line"
grep -Fq 'signal handler ran at ' "$tmp/signal.log"
grep -Fq 'cleanup: reason=signal status=0 closing CSV and IPC connection' "$tmp/signal.log"
for child in ds_telemetry ds_guard ds_stability ds_brake ds_plant; do
    if ! grep -Fq "child exited cleanly $child" "$tmp/signal.log"; then
        echo "tracked core child was not reaped cleanly: $child" >&2; exit 1
    fi
done
if grep -Eq 'child did not stop before timeout; sending SIGKILL ds_(telemetry|guard|stability|brake|plant)' "$tmp/signal.log"; then
    echo "SIGKILL escalation occurred during orderly shutdown" >&2; exit 1
fi
if grep -Fq 'plant IPC became unavailable' "$tmp/signal.log"; then
    echo "SIGTERM shutdown was reported as plant IPC failure" >&2; exit 1
fi
echo "[TEST] early clean telemetry exit fails the experiment"
"$launcher" --bin-dir "$bin" --mode normal --duration-s 12 </dev/null >"$tmp/early.log" 2>&1 &
launcher_pid=$!
i=0
while ! grep -Fq '[TELEMETRY] ready' "$tmp/early.log"; do
    i=$((i+1))
    test "$i" -lt 60 || exit 1
    sleep 0.1
done
early_pid=$(sed -n 's/.*started ds_telemetry pid=//p' "$tmp/early.log" | head -1)
kill -TERM "$early_pid"
if wait "$launcher_pid"; then echo "unexpected telemetry exit accepted" >&2; exit 1; fi
launcher_pid=
grep -Fq 'cleanup: reason=signal status=0' "$tmp/early.log"
grep -Fq 'required process exited; shutting down' "$tmp/early.log"
grep -Fq 'shutdown complete' "$tmp/early.log"

echo "[TEST] unexpected plant termination remains an error"
"$launcher" --bin-dir "$bin" --mode normal </dev/null >"$tmp/plant-exit.log" 2>&1 &
launcher_pid=$!
i=0
while ! grep -q 'started ds_telemetry' "$tmp/plant-exit.log"; do
    i=$((i + 1)); test "$i" -lt 50 || { echo "launcher startup timed out" >&2; exit 1; }
    sleep 0.1
done
plant_pid=$(sed -n 's/.*started ds_plant pid=//p' "$tmp/plant-exit.log" | head -1)
test -n "$plant_pid"
kill -TERM "$plant_pid"
if wait "$launcher_pid"; then
    echo "launcher accepted unexpected plant termination" >&2; exit 1
fi
launcher_pid=
plant_pid=
if ! grep -q 'required process exited; shutting down' "$tmp/plant-exit.log" &&
   ! grep -q 'plant IPC became unavailable' "$tmp/plant-exit.log"; then
    echo "unexpected plant termination was not reported" >&2; exit 1
fi
grep -q 'shutdown complete' "$tmp/plant-exit.log"

echo "[TEST] required-process startup failure cleanup"
mkdir "$tmp/incomplete"
for p in ds_plant ds_brake ds_guard ds_telemetry; do cp "$bin/$p" "$tmp/incomplete/$p"; done
if "$launcher" --bin-dir "$tmp/incomplete" --ready-timeout 2 </dev/null >"$tmp/failure.log" 2>&1; then
    echo "launcher unexpectedly accepted missing ds_stability" >&2; exit 1
fi
grep -q 'shutting down children' "$tmp/failure.log"
grep -q 'shutdown complete' "$tmp/failure.log"

echo "[TEST] all launcher checks passed"
