# DeadlineShield QNX process launcher

DeadlineShield monitors periodic automotive applications on QNX 8.0 and can suspend background workloads when it detects repeated timing degradation. A simulated lead-vehicle braking scenario connects the vehicle model, controllers, native QNX IPC and workload supervisor. The Windows dashboard displays measured vehicle state, workload timing, authenticated experiment status and recorded comparisons.

Start with [DEMO.md](DEMO.md) for installation, authenticated control, measurement definitions and experiment commands. [Recorded QNX trial evidence](results/competition/README.md) includes nine completed A/B/C runs, raw received telemetry, actual control acknowledgements, QNX build output and measurement limitations. The results are exploratory and mixed. They demonstrate workload intervention without establishing an across-the-board timing improvement.

## Build

The source of truth is `D:/projects/deadlineshield`; the Momentics project
links its C files and shared build-output folder to that repository. Build
from the repository root with the Momentics-configured `qcc`:

```sh
cd D:/projects/deadlineshield
make clean
make all
```

The nine simulation programs and optional `ds_control` service are written to
`D:/projects/deadlineshield/build/automotive-x86_64-debug`.
See [Demo setup](DEMO.md) for the complete deployment and A/B/C verification commands.
The workspace exposes the same folder as `build/deadlineshield-x86_64-debug`;
it does not maintain a second binary set. Run the integration tests on QNX:

```sh
make test
```

`ds_launcher` expects process binaries in its current directory by default.
Momentics uploads the launcher and its eight sibling executables to
`/tmp/deadlineshield`, sets that as the target working directory, and passes
`--bin-dir /tmp/deadlineshield` so its child lookups are explicit. It uses
`fork`/`execv`, existing QNX named-channel IPC, `waitpid`, and POSIX signals.

## Startup order

The launcher starts `ds_plant` first and waits for a successful request/reply
on `deadlineshield_plant`. It then starts `ds_brake`, `ds_stability`,
`ds_guard`, and `ds_telemetry`. These clients call `name_open` on that channel
and have no separate server readiness endpoint. An unexpected core child exit
or loss of plant IPC triggers shutdown. Readiness timeout defaults to 10
seconds and accepts 1 through 120 seconds.

## Modes and commands

```sh
./ds_launcher
./ds_launcher --scenario MOVING_OBSTACLE --friction 0.65
./ds_launcher --mode stress
./ds_launcher --mode fault --scenario SENSOR_NOISE
./ds_launcher --mode normal --infotainment --inject
./ds_launcher --bin-dir /opt/deadlineshield --ready-timeout 20
```

Normal starts the core processes. Stress adds infotainment and the finite
20-cycle `ds_task`. Fault adds infotainment and the CPU injection process.
Scenarios accepted by the actual plant are `NORMAL`, `LANE_CHANGE`, `SLALOM`,
`EMERGENCY_BRAKE`, `BRAKE_AND_TURN`, `MOVING_OBSTACLE`,
`STEERING_DISTURBANCE`, `TIRE_BLOWOUT`, `POTHOLE`, `SENSOR_NOISE`,
`SENSOR_FAILURE`, `FRICTION_DROP`, and `OBSTACLE_AVOIDANCE`.

At the console, use `status`, `start infotainment|inject [period_ms work_ms]`,
`start task`, `tune infotainment|inject period_ms work_ms`,
`stop infotainment|inject|task`, or `quit`. Ctrl-C and SIGTERM also shut down.
The launcher sends SIGTERM to tracked children, waits up to three seconds per
child, then SIGKILLs and reaps any remaining process. Closing stdin disables
console controls while supervision continues. Startup failures use the same
cleanup path. Logs include process PIDs, plant IPC readiness, health changes,
and shutdown.

Workload argument defaults and bounds match the source: `ds_infotainment
[period_ms 2..10000] [work_ms <= period]` defaults to 20/8 ms; `ds_inject
[period_ms 1..60000] [work_ms <= period]` defaults to 10/5 ms. The launcher
passes those parameters to optional processes and accepts explicit values on
its command line or local console. `ds_task` takes no arguments.

## Tests

`make test` first checks real plant state IPC and brake-command acceptance,
rejection, stale sequence handling, explicit release, expiry, and plant SIGTERM
shutdown. It then checks launcher option rejection, startup order and IPC
readiness, optional workload start/stop/tuning, normal/stress/fault selection,
monitor/protected configuration, bounded-duration shutdown, intentional
shutdown order and clean status, unexpected plant termination detection, and
partial-startup cleanup. These integration
tests must run on QNX because they use the real plant IPC; they also write the
processes' normal `/tmp` outputs. Build `test_plant_ipc` with `make test`, upload
that test executable and `src/qnx/tests/test_launcher.sh` alongside the nine
product executables, then run on the VM:

```sh
DS_BIN_DIR=/tmp/deadlineshield sh /tmp/deadlineshield/tests/test_launcher.sh
```

The controller safety-envelope math is isolated in `ds_brake_model.h` and can
be exercised on the development host:

```sh
make host-test HOST_CC=C:/MinGW/bin/gcc
```

Use `HOST_CC=cc` on hosts where the C compiler is named `cc`.

The host tests cover straight constant-speed travel, acceleration, deceleration,
stopping, steering, combined braking and turning, low-friction braking, the
low-speed branch, braking followed by RELEASE/coasting, and relative
closing/opening and lead-braking controller decisions. They execute the plant's actual derivative and RK4 integration
functions behind a host-test compile guard. They do not validate QNX IPC,
target scheduling, or behavior on the VM.

## Engineering assumptions and observability

The plant uses SI units. Its configured values are: mass 1093 kg, yaw inertia
1791 kg·m², CG distances 1.156 m front and 1.422 m rear, wheelbase 2.578 m,
CG height 0.574 m, normalized axle cornering factors 21.89 rad⁻¹, gravity
9.81 m/s², nominal friction coefficient 0.95, acceleration limits 11.5 m/s²,
steering angle limit 1.066 rad, steering rate limit 0.4 rad/s, and integration
step 0.01 s. The repository contains no traceable source for the vehicle
parameter values; they are prototype assumptions and are not attributed to a
production vehicle.

The dynamic branch treats the cornering factors as normalized stiffness
(1/rad), multiplies by axle normal load to obtain N/rad, applies longitudinal
load transfer, and limits each axle's combined longitudinal/lateral tire force
to its friction circle. Longitudinal driver/brake input is a requested body
acceleration, translated to signed axle forces and limited by friction. The
plant uses a kinematic derivative through 0.5 m/s and blends it smoothly into
the dynamic model over 0.5–1.5 m/s; integrated forward speed is clamped at
zero. Host tests check derivative continuity around both blend boundaries.
The plant has no engine, aerodynamic-drag, or rolling-resistance model. Once a
brake command is RELEASE and straight-line input force is zero, the vehicle
coasts at constant speed by design; it does not slow to a stop without an
external force.

For the moving-obstacle envelope, the controller uses relative speed and the
plant-reported lead speed/deceleration. It assumes constant ego deceleration
after a 0.20 s response delay, the lead continues its reported constant
deceleration, and it includes a 5 m gap margin plus an 8 m warning buffer.
These are prototype assumptions, not validated safety thresholds. The lead
trajectory remains the scripted 20-to-12 m/s scenario, not a separately
integrated vehicle model. Controlled braking requests at most half of current
available deceleration; the controller selects emergency braking when its
estimated required deceleration reaches half of that capability.
The plant estimates remaining longitudinal capability from the friction circle
and measured lateral acceleration, with a 0.1 m/s² reporting floor.

The state IPC structure now publishes simulation time, lead speed/deceleration,
requested/accepted/applied deceleration, measured speed-derived deceleration,
brake active/released flag, command status, and requested/accepted command sequences. This is
a shared-memory-layout compatibility change: all nine executables must be
rebuilt and deployed together. Existing channel and message type identifiers
remain unchanged.

`deadlineshield_vehicle.csv` reports elapsed monotonic wall time separately from
simulation time and distinguishes requested, accepted, applied, and
speed-derived measured deceleration. `deadlineshield_guard.csv` reports
scheduled releases, cycle and IPC timings, release lateness, deadline lateness,
plant availability, and state sequence advancement. The guard does not report
CPU utilization or enforce resource limits. The stability monitor's score
thresholds and sideslip criterion remain illustrative.

## Runtime scheduling and timing (Milestone 1)

The current QNX build requests these per-thread settings. Priorities are initial
simulation values; they are experimental,
not safety guarantees. Each process logs requested and effective settings with
`[SCHED][READY]`. If QNX denies a request, it logs `[SCHED][WARN]` and continues
with the inherited settings; do not treat that run as using the requested
priority. `ds_plant` has a simulation thread at FIFO/30 and an IPC thread at
FIFO/20; QNX message passing may raise the server thread's effective priority
to a client's priority. Each metrics reporter requests RR/5.

| Thread | Policy / priority |
|---|---:|
| ds_brake | FIFO / 40 |
| ds_stability | FIFO / 38 |
| ds_guard | FIFO / 35 |
| ds_plant simulation | FIFO / 30 |
| ds_plant IPC server base | FIFO / 20 |
| ds_launcher | RR / 20 |
| ds_telemetry | RR / 15 |
| ds_infotainment | RR / 10 |
| ds_task, ds_inject | RR / 8 |
| Per-process metrics reporter | RR / 5 |

Capture the QNX target baseline with `pidin info`, `pidin sched`, `pidin memory`,
and `pidin ttimes`. For a process, use `pidin -p <pid> sched` (`-p` takes a PID)
to inspect thread priorities and policies. The IPC server's effective priority
may change after synchronous messages from higher-priority clients.

Every periodic application enqueues timing records into a fixed 256-record
in-process queue using a nonblocking try-lock. A low-priority reporter writes
`/tmp/deadlineshield_metrics_<pid>.csv`; slow or unavailable output causes drops,
not a wait in the application loop. A final `drop_summary` row reports queue or
lock contention. Records distinguish monotonic wall execution, release-to-start
scheduling delay, calling-thread CPU time from `CLOCK_THREAD_CPUTIME_ID`, and
`MsgSend` round-trip latency. These are separate measurements. The QNX-to-Windows
UDP transport is a later milestone; this milestone does not contact the
Dashboard.

## Validation boundary

Host tests validate the portable braking calculation only. The plant force
model, low-speed transition, command lease/expiry over QNX IPC, process
shutdown, launcher integration, and the normal/stress/fault experiments still
require execution on the QNX 8.0 VM. No target experiment result should be
inferred from a successful build or host unit test.

## Milestone 1 QNX VM build and verification

The QNX 8.0 x86_64 executables for this milestone were built into the workspace
folder `build/m1-x86_64-debug`. To reproduce the build from PowerShell, set the
SDK environment, create the output folder, then invoke the repository QNX
Makefile:

```powershell
$env:QNX_HOST = 'C:\Users\jashw\qnx800\host\win64\x86_64'
$env:QNX_TARGET = 'C:\Users\jashw\qnx800\target\qnx'
$env:Path = "$env:QNX_HOST\usr\bin;$env:Path"
$out = 'C:\QNX\workspace\DeadlineShield_QNX\build\m1-x86_64-debug'
New-Item -ItemType Directory -Force -Path $out | Out-Null
& "$env:QNX_HOST\usr\bin\make.exe" `
  -C D:/projects/deadlineshield/src/qnx all `
  PLATFORM=x86_64 BUILD_PROFILE=debug OUTPUT_DIR=$out SHELL=cmd.exe
```

In the `ds_launcher` QNX Application Run Configuration, select target `qnx8_vm`,
application `build/m1-x86_64-debug/ds_launcher`, target upload directory and
working directory `/tmp/deadlineshield`, and add the other eight executables
from the same local build folder to the Upload tab with matching remote paths.
Set application arguments to:

```text
--bin-dir /tmp/deadlineshield --mode normal --scenario MOVING_OBSTACLE
```

Before the first run, capture the target baseline in a QNX shell:

```sh
pidin info
pidin sched
pidin memory
pidin ttimes
command -v slogger2
command -v slog2info
command -v tracelogger
pidin | grep slogger2
```

Upload all nine binaries, then on the target run:

```sh
chmod +x /tmp/deadlineshield/ds_*
cd /tmp/deadlineshield
./ds_launcher --bin-dir /tmp/deadlineshield --mode normal --scenario MOVING_OBSTACLE
```

Check the startup log for
`[SCHED][READY]` lines and record every `[SCHED][WARN]` line; a warning means
the requested policy or priority was not verified. While the system is running,
capture `pidin sched`, then inspect `/tmp/deadlineshield_metrics_<pid>.csv` for
each application PID. Type `quit` in the launcher console for graceful shutdown,
then run `pidin | grep ds_` to confirm no tracked process remains. Preserve the
raw baseline, scheduling logs, and metrics CSVs for comparison.

This repository build is compile-verified. The target baseline, runtime priority
permissions, metrics output, and graceful shutdown still require the QNX VM run.

## Momentics launcher setup

Use the `DeadlineShield_QNX` project and the `x86_64-debug` build. Create or
update a `ds_launcher` QNX Application Run Configuration with target `qnx8_vm`,
application `build/deadlineshield-x86_64-debug/ds_launcher`, upload directory
`/tmp/deadlineshield`, and working directory `/tmp/deadlineshield`. In its
Upload tab, enable “Upload shared libraries or other files” and add the eight
other executables from `build/deadlineshield-x86_64-debug` with matching
`/tmp/deadlineshield/<name>` remote paths. Leave the launcher itself as the
uploaded executable, turn off stripping when debugging, and do not remove
uploaded components after the session because child processes need the files
for their full lifetime.

## Supervisor, experiments, and Windows dashboard

`ds_guard` remains the local supervisor. The existing plant IPC is unchanged.
Each process records measurements into its bounded metrics queue; a low-priority
reporter sends those records to the guard over a separate local QNX named
channel. Queue contention or overflow drops a record instead of blocking the
application loop. The guard drains metrics on its periodic loop, evaluates the
policy there, and sends pause/resume work to a separate action thread.

The policy watches critical workload deadline misses and release-to-start delay
over a rolling window. Defaults are three misses or three release delays of at
least 5 ms within 20 samples. A single timing spike is reported as `watch`, not
as a contention finding. Repeated release delay is classified as scheduling
degradation; repeated deadline misses without repeated release delay are
classified as execution degradation; both is mixed. High contention requires
repeated degradation plus scheduling pressure or an active non-critical
workload whose measured calling-thread CPU estimate exceeds the configured
threshold. The action thread uses `SIGSTOP` on optional workloads in this
order: `ds_inject`, `ds_infotainment`, then `ds_task`. After five seconds of
healthy critical samples, it resumes one paused workload every two seconds.
These are prototype application policies, not hard real-time guarantees or OS
resource quotas.

CPU is estimated from application-thread CPU time over a recent release window;
throughput is completed timing samples per second. This build does not measure
OS-wide CPU utilization or per-process memory; memory is exported as `null`.
Detection latency is measured from the first triggering sample in the rolling
window. Intervention latency is measured to successful local signal
acceptance. These measured application values are not scheduler guarantees.

### QNX configuration and experiments

Build the QNX executables with the repository Makefile. The default output is
`D:/projects/deadlineshield/build/automotive-x86_64-debug`; the Momentics project exposes
that folder as `build/deadlineshield-x86_64-debug`.

```powershell
$env:QNX_HOST = 'C:\Users\jashw\qnx800\host\win64\x86_64'
$env:QNX_TARGET = 'C:\Users\jashw\qnx800\target\qnx'
$env:Path = "$env:QNX_HOST\usr\bin;$env:Path"
New-Item -ItemType Directory -Force -Path 'D:\projects\deadlineshield\build\automotive-x86_64-debug' | Out-Null
& "$env:QNX_HOST\usr\bin\make.exe" -C D:/projects/deadlineshield/src/qnx `
  all PLATFORM=x86_64 BUILD_PROFILE=debug
```

In the Momentics `ds_launcher` QNX Application Run Configuration, select
`qnx8_vm`, choose `build/deadlineshield-x86_64-debug/ds_launcher`, upload to
`/tmp/deadlineshield`, set that as the target working directory, and pass
`--bin-dir /tmp/deadlineshield`. Add the other eight executables in the Upload
tab with matching `/tmp/deadlineshield/<name>` remote paths; choosing the
launcher alone does not upload its child executables. Keep individual executable
Run Configurations for debugging.

The launcher supports supervisor mode/enable settings, miss/window/delay/CPU
thresholds, optional workload periods and work durations, run tags, and a
graceful experiment duration. For repeatable A/B/C runs, use the same scenario,
friction, duration, and workload parameters:

```sh
# A — normal baseline
./ds_launcher --bin-dir /tmp/deadlineshield --mode normal \
  --scenario MOVING_OBSTACLE --friction 0.65 \
  --supervisor-mode monitor --auto-supervision off \
  --duration-s 60 --experiment-id A-NORMAL

# B — same contention, monitoring only
./ds_launcher --bin-dir /tmp/deadlineshield --mode fault \
  --scenario MOVING_OBSTACLE --friction 0.65 \
  --supervisor-mode monitor --auto-supervision off \
  --infotainment-period-ms 20 --infotainment-work-ms 8 \
  --inject-period-ms 20 --inject-work-ms 10 \
  --duration-s 60 --experiment-id B-CONTENTION

# C — same contention with local intervention enabled
./ds_launcher --bin-dir /tmp/deadlineshield --mode fault \
  --scenario MOVING_OBSTACLE --friction 0.65 \
  --supervisor-mode intervention --auto-supervision on \
  --infotainment-period-ms 20 --infotainment-work-ms 8 \
  --inject-period-ms 20 --inject-work-ms 10 \
  --duration-s 60 --experiment-id C-PROTECTED
```

`normal` starts the core processes. `stress` adds `ds_task` and infotainment;
`fault` adds infotainment and `ds_inject`. The launcher console accepts `status`,
`start infotainment|inject [period_ms work_ms]`, `start task`,
`tune infotainment|inject period_ms work_ms`, `stop infotainment|inject|task`,
and `quit`. `tune` gracefully restarts the selected optional process. The
supervisor logs detection, policy choice, action result, and recovery on the
QNX console. Preserve those logs, `/tmp/deadlineshield_metrics_<pid>.csv`,
`/tmp/deadlineshield_guard.csv`, and `/tmp/deadlineshield_vehicle.csv` for each
run. A successful cross-build does not verify VM intervention or performance;
run these experiments on the QNX VM and compare the actual records.

### Windows dashboard

The dashboard is a separate React/TypeScript/Vite project. It receives actual
vehicle and workload packets only. The Node bridge listens for UDP telemetry on
port 5005, exposes read-only HTTP/SSE on `127.0.0.1:5174`, keeps 5,000 packets,
and counts sequence gaps and out-of-order packets. Vite serves the UI at
`127.0.0.1:5173` and proxies `/api` to that bridge. There is no command endpoint
in this build.

From `D:/projects/deadlineshield/dashboard`, install and build:

```powershell
npm install
npm run build
```

Then start the bridge in one Windows terminal:

```powershell
cd D:\projects\deadlineshield\dashboard
npm run bridge
```

Start the frontend in a second Windows terminal:

```powershell
cd D:\projects\deadlineshield\dashboard
npm run dev
```

Open `http://127.0.0.1:5173`. On QNX, set the Windows host IP on the VM network
(find it with `ipconfig`, not the QNX VM's own IP), then launch:

```sh
export DS_DASHBOARD_HOST=<windows-host-ip-on-vm-network>
export DS_TELEMETRY_PORT=5005
cd /tmp/deadlineshield
./ds_launcher --bin-dir /tmp/deadlineshield --mode normal \
  --scenario MOVING_OBSTACLE --duration-s 60 --experiment-id A-NORMAL
```

Allow inbound UDP port 5005 on the Windows VM-network interface. The HTTP
server remains bound to loopback. QNX UDP senders are non-blocking and
dashboard loss does not stop local telemetry collection or supervision.
Packets carry schema version, run ID, sequence, QNX monotonic time, source drop
counters and stale-data limits. Vehicle telemetry contains the state returned
by existing plant IPC. System telemetry contains each process PID, criticality,
scheduler policy/priority, CPU estimate, throughput, timing, deadline misses,
and drop counters; supervisor data includes status, cause, reason, and measured
detection/intervention/recovery latency. The bridge adds Windows receive time,
sender address, and UDP sequence-gap counters. The UI shows the vehicle and
brake state, workload table, timing distributions, supervisor timeline, and
CSV export. The dashboard defaults to receive-only. The opt-in ds_control service
uses a separate authenticated channel and the existing launcher. See [Demo setup](DEMO.md).

### Validation boundary

Run `make test` on the QNX VM for IPC and launcher integration coverage. Run
`make host-test HOST_CC=gcc` on the Windows development host for portable model
checks. The React build is verified separately with `npm run build`. Target
scheduling permissions, VM-to-Windows UDP reachability, and the three actual
experiments still require runtime testing on the QNX VM.
