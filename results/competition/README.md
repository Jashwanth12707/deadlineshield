# QNX experiment evidence

Captured on 2026-12-15 through the existing Node bridge and authenticated QNX control service. Nine trials used MOVING_OBSTACLE, friction 0.65 and 60 seconds. Orders were ABC, BCA and CAB. All nine returned a completed acknowledgement. All five core workloads produced timing records in each run. All three C runs reported injection and infotainment paused. A and B runs reported no paused workloads.

The control test separately verified start, injection enable/disable, HTTP rejection of an unsupported action, and acknowledged graceful stop. It did not test raw invalid-MAC packets on the VM.

| Task | Mode | Runs | Mean sampled P95 start delay, ms | Between-run standard deviation, ms | Largest received miss window |
|---|---|---:|---:|---:|---:|
| ds_brake | A | 3 | 4.232 | 0.881 | 0 |
| ds_brake | B | 3 | 5.384 | 0.851 | 0 |
| ds_brake | C | 3 | 3.396 | 0.602 | 0 |
| ds_plant | A | 3 | 3.832 | 0.294 | 10 |
| ds_plant | B | 3 | 6.916 | 2.388 | 11 |
| ds_plant | C | 3 | 3.933 | 0.120 | 15 |
| ds_stability | A | 3 | 3.755 | 0.343 | 0 |
| ds_stability | B | 3 | 3.660 | 0.718 | 0 |
| ds_stability | C | 3 | 3.865 | 0.487 | 0 |
| ds_guard | A | 3 | 4.147 | 0.829 | 0 |
| ds_guard | B | 3 | 6.691 | 0.508 | 0 |
| ds_guard | C | 3 | 2.848 | 0.810 | 1 |

The sampled brake delay was lower in C than B. Stability did not show a consistent improvement, and the plant had a worse maximum received miss window in C. These results support an observed association and successful workload intervention. They do not establish an across-the-board timing benefit or identify the kernel-level interference mechanism.

## Measurement limits

- Telemetry snapshots contain only the latest task sample. Values were deduplicated by workload PID and sample sequence. Unreceived cycles are absent.
- Miss counts are observed sliding-window values. They must not be summed or interpreted as complete experiment miss totals.
- The VM binary hashes and vCPU configuration could not be independently retrieved because direct SSH authentication was unavailable. The installed build may differ from the newest published source.
- Windows development and build activity overlapped part of the capture. Treat these runs as exploratory and repeat under a controlled host workload.
- No kernel trace was collected. Lower-priority CPU work alone does not establish the cause of critical-task delay.
- Complete per-cycle CSVs, precise throughput loss, and QNX-native detection/recovery episode verification remain pending.
- The local QNX build log shows compilation, while the trial archive contains runtime telemetry and authenticated completion acknowledgements. They are separate forms of evidence.

## Reproduce

A fresh clone of public commit 0b36f57 was checked on 2026-12-15. All ten applications and test_plant_ipc compiled with QNX SDP 8.0 qcc. A clean npm ci completed, the dashboard production build passed, and four local bridge/control tests passed. The separate VM-only Node test was skipped. The production build emits a JavaScript bundle-size advisory. Actual QNX control and workload tests for the installed VM build are retained separately in this evidence package.

With the existing configured bridge and an idle ds_control service, run node tools/capture_bridge_trials.mjs 3. With authenticated SSH and a verified deployment, use python -B tools/compare_qnx.py --repeats 3 for complete task CSV collection and throughput calculations. See DEMO.md.

Import sampled-summary.json into the dashboard Experiment comparison panel. qnx-trials.zip contains the raw NDJSON, commands, health snapshots, and acknowledgements. The zip SHA-256 is 2cfb0ba71821832ccb9e37c0c961083c5557d3095ec1312db378bc3b4897c647.

The source repository has an Apache 2.0 license. The passenger vehicle model has its own CC0 attribution. The demonstration video and competition form have not been submitted.
