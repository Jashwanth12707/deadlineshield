# DeadlineShield demo

## Repair or verify the QNX 8.0 x86_64 deployment

Use Windows PowerShell in the canonical repository with Python 3, Windows OpenSSH and the installed QNX 8 SDP. Stop experiments and ds_control first. Use one deployment at a time. Keep the current build for a repair. Rebuilding can change ELF hashes even if the source looks the same.

The previous transfer reported separate SFTP WRITE and FSETSTAT failures. A successful open with truncation followed by a failed write can leave zero bytes. FSETSTAT updates file metadata and cannot by itself establish why data was lost. The server's generic Failure does not identify errno. Check the target filesystem, available space, RAM and write access before retrying. A QNX image can map /tmp onto shared memory. That depends on the image. See [QNX RAM storage](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.user_guide/topic/fsystems_RAM.html) and [OpenSSH SFTP handlers](https://github.com/openssh/openssh-portable/blob/master/sftp-server.c).

### 1. Inspect without uploading

```powershell
Set-Location D:\projects\deadlineshield
$env:QNX_SDP='C:\Users\jashw\qnx800'
$target='root@192.168.56.104'
$opts=@('-o','StrictHostKeyChecking=yes','-o','MACs=hmac-sha2-256')
python tools/deploy_qnx.py local --crypto
python tools/deploy_qnx.py probe
```

The helper uses this fixed VM and strict known-host verification. Verify any new host key independently through the VM console before trusting it. Use your existing SSH credentials at the prompt. Separate SSH sessions can prompt repeatedly. Probe prints the loader report and common library paths. If login fails, resolve SSH access before deploying. No password or key goes into the script.

Check the following in a QNX shell if writes fail. The scratch check uses a new private directory and writes 19 KiB, slightly more than the test client. Keep any error text. Leave space for runtime CSV files too.

```sh
ls -ld /tmp /tmp/ds-demo /tmp/ds-demo/tests
df -k /tmp
pidin info
ls -l /tmp/ds-demo/test_plant_ipc /tmp/ds-demo/tests/test_launcher.sh
ldd /tmp/ds-demo/ds_control
(
  set -e
  umask 077
  dir=/tmp/ds-demo/.probe-$$
  mkdir "$dir"
  dd if=/dev/zero of="$dir/write.part" bs=1024 count=19
  wc -c < "$dir/write.part"
  chmod 700 "$dir/write.part"
  mv "$dir/write.part" "$dir/checked"
  rm "$dir/checked"
  rmdir "$dir"
)
```

Expected size is 19456. If this fails, inspect the first failed command. A full, read-only or restricted filesystem must be corrected on the VM. A successful scratch write narrows the problem to the original transfer path or destination. It cannot prove which SFTP operation is unsupported.

### 2. Deploy and verify

For an intentional upgrade from the previous build, stop ds_control and all experiments first. The repair tool refuses different nonempty files. In the **QNX shell** preserve the existing deployment as a separate directory before installing the new build. This leaves /tmp/deadlineshield alone. Record the printed backup path. If this fails, stop and inspect the error.

```sh
(
  set -e
  umask 077
  cd /tmp
  test -d ds-demo
  test ! -L ds-demo
  backup=ds-demo-before-$$
  mkdir "$backup"
  echo "/tmp/$backup/ds-demo"
  mv ds-demo "$backup/ds-demo"
)
```

Skip this move for an empty target or a retry of the same build. Keep the backup until acceptance. To roll back with all services stopped, move the failed installation into a separate unused directory using the same procedure, then move the original saved ds-demo directory back to /tmp/ds-demo. Re-establish the control key with the bridge after any switch.

Use the first pair if the VM loader resolves libcrypto.so.3. If missing, use the second pair instead.

```powershell
python tools/deploy_qnx.py deploy
if ($LASTEXITCODE -ne 0) { throw 'Deployment failed' }
python tools/deploy_qnx.py verify
if ($LASTEXITCODE -ne 0) { throw 'Verification failed' }
```

```powershell
python tools/deploy_qnx.py deploy --crypto
if ($LASTEXITCODE -ne 0) { throw 'Deployment failed' }
python tools/deploy_qnx.py verify --crypto
if ($LASTEXITCODE -ne 0) { throw 'Verification failed' }
```

Python passes raw bytes to ssh.exe -T and remote cat. No PowerShell text pipeline, SCP, SFTP or remote fsetstat is used. The tool reads back each file and checks exact length and SHA-256 on Windows. It stages only absent or zero-byte inputs in a unique private directory. Each staged file must pass readback before any rename. Local QNX chmod sets permissions on staged files only. Each rename is separate. A failed batch can contain a subset of fully verified files. Never launch until the complete verify command succeeds. After interruption, inspect any printed .incoming-* directory and rerun deploy. Leftover .part files are ignored.

Matching nonempty files are preserved. A differing nonempty file stops deployment. Compare hashes and establish which build is current before moving a conflicting file aside. The helper never selects an older version automatically. Existing matching executables need execute permission. If only permission is missing, check the hash first and use chmod 700 on the specific verified binary. The launcher script only needs read permission when run with sh.

The inspected build has a 18936-byte test_plant_ipc with SHA-256 `5686d5200fca7f0e171ebd5c39d23df097b184276afef8af247ec2c858c48db6` and a 12435-byte LF-only tests/test_launcher.sh. Future builds use their own measured hashes. The helper excludes Windows host tests.

### QNX library inventory

All eleven ELFs use /usr/lib/ldqnx-64.so.2, libc.so.6 and libgcc_s.so.1. Additional direct dependencies from the installed SDP readelf are grouped below.

| Files | Additional libraries |
|---|---|
| ds_launcher, ds_task, ds_inject, test_plant_ipc | None |
| ds_brake, ds_plant, ds_stability, ds_infotainment | libm.so.3 |
| ds_guard, ds_telemetry | libm.so.3, libsocket.so.4 |
| ds_control | libsocket.so.4, libcrypto.so.3 |

The --crypto option reads only `C:\Users\jashw\qnx800\target\qnx\x86_64\usr\lib\libcrypto.so.3` under the selected SDP. Its SONAME is libcrypto.so.3 and it needs libsocket.so.4 and libc.so.6. It adds 5288184 bytes in this SDP. The helper puts it in /tmp/ds-demo/lib, without replacing system libraries. ds_control has no direct libssl dependency. Use the QNX target build exclusively. Check the actual ldd paths on the VM.

### 3. Verify the VM and run integration tests

```powershell
ssh @opts $target
```

```sh
cd /tmp/ds-demo
wc -c test_plant_ipc tests/test_launcher.sh
for f in ds_brake ds_control ds_guard ds_infotainment ds_inject ds_launcher ds_plant ds_stability ds_task ds_telemetry test_plant_ipc
do
    echo "$f"
    if [ "$f" = ds_control ] && [ -s ./lib/libcrypto.so.3 ]; then
        LD_LIBRARY_PATH=/tmp/ds-demo/lib ldd "./$f"
    else
        ldd "./$f"
    fi
done
df -k /tmp
DS_BIN_DIR=/tmp/ds-demo sh tests/test_launcher.sh >/tmp/ds-check.log 2>&1
echo $?
grep -E 'TEST|SEND_|METRIC_|WORKLOAD|cleanup:|SIGKILL' /tmp/ds-check.log
```

Expect exit 0 and all launcher checks passed. The five-second check captures stdout and stderr separately and prints both to the test log. Each core PID must show SEND_OK, METRIC_RX_OK, a task CSV row and running health with positive samples. The first and tenth successful acknowledgements are logged. A name_open failure before guard attaches can be transient. An EBADF send or failed metric reply fails the test. During shutdown plant, brake and stability reporters close their supervisor connections and acknowledge through inherited pipes before guard exits. Look for DRAINED for all three. Their local CSVs continue until process shutdown. The VM must support pipe EOF notification via select. If the test fails, capture an independent run with all logs retained.

```sh
export DS_DASHBOARD_HOST=192.168.56.1 DS_TELEMETRY_PORT=5005
./ds_launcher --mode normal --scenario NORMAL --supervisor-mode monitor --auto-supervision off --duration-s 15 --experiment-id VERIFY >/tmp/ds-trace.log 2>&1
echo $?
grep -E 'METRICS|METRIC_|WORKLOAD|UDP_EXPORT|cleanup:|signal=|ERROR' /tmp/ds-trace.log
```

## Optional fresh build

Keep the original files for a zero-byte repair. For an intentional new build, run the following from the repository root. Compare the new local manifest with the installed release before changing any nonempty files.

```powershell
Set-Location D:\projects\deadlineshield
$env:QNX_HOST='C:\Users\jashw\qnx800\host\win64\x86_64'
$env:QNX_TARGET='C:\Users\jashw\qnx800\target\qnx'
$env:Path="$env:QNX_HOST\usr\bin;$env:Path"
make -C src/qnx -B all ../../build/automotive-x86_64-debug/test_plant_ipc
if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
python tools/deploy_qnx.py local --crypto
```

## Enable control

Use one private random key per demo. The Node bridge and QNX service take the same 64 lowercase hex characters. Keep the key out of Vite, version control and logs. From a separate Windows PowerShell in the repository, with the same target and opts as above, transfer the key over authenticated SSH. The command writes a private temporary key file on the VM. Run the optional VM test from this shell after starting ds_control and before npm run bridge. Clear DS_VM_TEST after testing.

```powershell
$target='root@192.168.56.104'
$opts=@('-o','StrictHostKeyChecking=yes','-o','MACs=hmac-sha2-256')
$env:DS_CONTROL_KEY=node -p "require('crypto').randomBytes(32).toString('hex')"
$env:DS_CONTROL_KEY | ssh @opts $target 'umask 077; tr -d "[:space:]" > /tmp/ds-demo/.control-key'
$env:DS_QNX_CONTROL_HOST='192.168.56.104'
Set-Location D:\projects\deadlineshield\dashboard
npm.cmd ci
npm.cmd run bridge
```

On QNX, with no other launcher or plant running, start the service from the trusted binary directory. Leave it running. Ctrl+C requests cleanup.

```sh
cd /tmp/ds-demo
export DS_DASHBOARD_HOST=192.168.56.1 DS_TELEMETRY_PORT=5005
if [ -s ./lib/libcrypto.so.3 ]; then
    LD_LIBRARY_PATH=/tmp/ds-demo/lib DS_CONTROL_KEY=$(cat .control-key) ./ds_control 192.168.56.104 192.168.56.1 >/tmp/ds-service.log 2>&1
else
    DS_CONTROL_KEY=$(cat .control-key) ./ds_control 192.168.56.104 192.168.56.1 >/tmp/ds-service.log 2>&1
fi
```

In another Windows terminal start the UI. Use http://127.0.0.1:5173/ exactly. Leave DS_QNX_CONTROL_HOST unset in the bridge terminal for receive-only operation. Start one bridge and one service. The service owns only its own launcher. Do not run a manual experiment alongside a controlled run.

```powershell
Set-Location D:\projects\deadlineshield\dashboard
npm.cmd run dev -- --strictPort
```

The browser posts JSON locally. The bridge uses signed UDP 5006 with a source IP check, random command IDs, a short lived single-use challenge and cached last mutation acknowledgement. Retries send identical bytes. A lost acknowledgement leaves the outcome unknown until a status refresh. The service passes fixed argv to ds_launcher. Running requires recent task records matched by name and child PID. Completed requires a successful launcher exit after cleanup. A finite ds_task may finish before the next display refresh. The control service depends on IPv4, Unix socket pairs and OpenSSL 3. UDP 5005 and SSE remain independent.

## Run and compare

The competition demonstration uses MOVING_OBSTACLE, friction 0.65 and 60 seconds for every run. Stop ds_control and other experiments before the console comparison. Run python -B tools/compare_qnx.py --repeats 3 from the repository root. It performs nine runs in rotated orders ABC, BCA and CAB, saves the VM baseline, and writes comparison.csv and variability.csv. Import comparison.csv into the dashboard Experiment comparison section. The tool uses the existing authenticated SSH deployment connection. Successful local parsing tests do not establish that protection improves timing. Preserve all CSVs and logs, including failed runs.

For causality, record VM vCPU count and host load. Lower-priority workers normally yield to ready higher-priority tasks. Inspect scheduling and blocking with QNX kernel tracing when the instrumented kernel and tracing utilities are available. Do not infer contention solely from a high background CPU estimate. Compare repeated B and C trials and their variation. Report recorded misses, producer drops, task throughput, and intervention/recovery evidence together. events.log retains the guard control and event records. Detection, intervention, and recovery latencies require matching measurements from the same episode. The application data alone does not identify kernel scheduling causes.

### Source and measurement guide

ds_plant integrates dynamics and applies scenario driver inputs. ds_brake sends brake commands. ds_stability monitors vehicle stability. ds_guard receives task records, detects repeated timing problems, and pauses or resumes noncritical workloads using its control thread. The scenario driver's steering actions are independent of guard workload interventions.

ds_metrics.h records wall execution duration, thread CPU time, release delay, deadline outcome, PID and sequence. Its reporter handles CSV and supervisor IPC outside the critical loop. ds_sched.h requests and reports actual thread policy and priority. ds_telemetry exports measured vehicle state over UDP. ds_launcher owns process startup and shutdown. ds_control authenticates fixed control operations. Windows bridge.mjs validates telemetry and delivers SSE to React. control.mjs signs commands and verifies acknowledgements.

The workload table CPU estimate uses sampled thread CPU time over the release window. Exec is cycle wall duration. Delay is release-to-start delay. Misses is a sliding-window count, not a lifetime total. Historical labels represent the most recent recorded state. An acknowledged completed or failed run is shown separately from missing telemetry. Episode latency values can persist and are displayed inside recorded episode details.

### Submission evidence and video

The public implementation is at https://github.com/Jashwanth12707/deadlineshield. The integrated source, dashboard, assets and instructions were published in commit bcb391a on 2026-12-15. The local tree can contain subsequent measurement reports. Verify the final commit before submission.

Suggested project description

DeadlineShield is a QNX 8.0 automotive computing demonstration that monitors periodic applications while a simulated vehicle approaches a slowing lead vehicle. Native QNX message passing connects the vehicle plant and controllers. A local supervisor evaluates repeated deadline and release-delay excursions and can suspend noncritical workloads, then restore them after recovery. A separate Windows dashboard receives measured telemetry, shows the vehicle and workload timing, and sends authenticated experiment commands. Repeated baseline, unprotected-load and protected-load trials expose both critical-task timing and the throughput cost of intervention. The project demonstrates application supervision on a VM and does not claim vehicle safety certification or hard real-time guarantees.

For bridge-only capture when SSH is unavailable, keep the configured Node bridge and ds_control running on an idle VM. Run node tools/capture_bridge_trials.mjs 3 from the repository root. It executes nine 60-second trials through the existing signed control channel and saves NDJSON packets, accepted command IDs and completion acknowledgements under build/bridge-trials-<timestamp>. sampled-summary.json describes received samples and the largest observed sliding-window miss count. It cannot provide complete cycle totals or verify deployed hashes. This output differs from the per-cycle comparison.csv produced over SSH. Preserve both forms of evidence with their measurement limitations.

The dashboard comparison importer accepts either per-cycle comparison.csv or bridge sampled-summary.json. It labels the two measurement sources differently. Snapshot summaries show the mean of each run's largest received miss window and leave throughput unavailable. They must not be read as complete experiment miss totals.

The target is QNX 8.0.0 x86_64 in the existing qnx8_vm virtual machine, built with QNX SDP 8.0 qcc using the gcc_ntox86_64 variant on Windows. Keep the top-level Apache 2.0 LICENSE and the model attribution under dashboard/public/models. Publish all required source, Makefiles, dashboard package-lock, model and documentation. Exclude control keys, credentials, node_modules, local backups and generated build directories. A qcc build log, matching deployed ELF hashes, QNX uname output and actual integration logs demonstrate QNX use.

Use a video below 180 seconds. Explain the computing problem in the first 20 seconds. Show the same obstacle scenario under A, B and C, then show the recorded comparison and workload throughput. Include QNX terminal output with actual process scheduling and clean shutdown. If no timing improvement occurs, state that measured result. Use the final seconds for the public source URL, reproducible commands and limitations. Keep third-party logos and music out of the recording unless authorized. Suggested category is Automotive and Mobility.

The repository must be independently checked for public visibility and complete published source. Local working-tree changes, successful builds and fixture tests do not establish published or VM runtime completion. This document does not attest to a submitted video, completed competition entry or QNX safety certification.

The steering demonstration scenarios use a local driver in ds_plant to follow bounded lateral targets. Lane Change targets 3.5 m, Slalom tracks a 1.25 m sinusoidal target, and Brake and Turn targets 1 m while retaining driver braking. Steering Disturbance and Pothole recover toward the road center after their impulse. Tire Blowout uses lane holding with reduced front tire health. Friction Drop targets 1.5 m with the reduced road grip. Obstacle Avoidance targets the adjacent lane and returns after longitudinal position 75 m. These driver actions are separate from ds_guard workload supervision and ds_stability monitoring. Host tests cover 60 simulated seconds for each steering scenario. Redeploy ds_plant to enable the changes on QNX. Obstacle gap remains longitudinal and does not establish lateral collision clearance.

Scenario display updates use an optional vehicle packet scenario field supplied by ds_launcher through DS_VEHICLE_SCENARIO. Existing packets without the field remain supported. Redeploy ds_launcher, ds_plant and ds_telemetry together for the updated scenarios, then restart the Node bridge and refresh React. The steering disturbance applies equal and opposite 150 ms steering-rate pulses at 4 s, returning the steering angle to center. SENSOR_FAILURE holds the last valid speed reading from 5 s and applies driver deceleration from 6 to 8 s, making its disagreement with position and measured deceleration observable. This driver input was added for the fault demonstration. The dashboard trace marks configured input times separately from measured values. Its road centerline represents obstacle lateral position schematically because the vehicle protocol provides only longitudinal gap.

For an automated console comparison, finish deployment verification and the launcher suite first. Stop ds_control, manual launchers and other tests. Keep the bridge and React open for viewing. Check free space on /tmp for three runs. From **Windows PowerShell** run

```powershell
Set-Location D:\projects\deadlineshield
python -B tools/compare_qnx.py
if ($LASTEXITCODE -ne 0) { throw 'Incomplete comparison' }
```

The tool verifies the installed programs and script against the local manifest before starting. It uses the same SSH helper as deployment and can prompt for each login. It runs the three commands below with unique run IDs, keeps previous fixed-name vehicle and guard CSVs in /tmp/ds-before-<run>, and writes commands, launcher logs, event and control lines, and per-PID CSVs to build/comparison-<tag> on Windows. Inspect comparison.csv for task counts, recorded misses, nearest-rank P95 release delay, average wall time, average thread CPU time and producer drops. The rows include startup and shutdown. Compare the same process across runs. Do not infer zero misses in dropped records. Check events.log for suspension, resume and recovery and compare timestamps with the task CSVs. This console path tests the launcher independently of HTTP control. Run the VM control test below separately.

Choose A, B and C in order with NORMAL and 60 seconds each. Repeat with MOVING_OBSTACLE to demonstrate braking. Keep scenario, friction, VM settings and duration identical and avoid manual workload changes during comparisons. Stop waits for ordered launcher cleanup. For the equivalent console runs, stop the control service first and run these from /tmp/ds-demo.

```sh
./ds_launcher --scenario NORMAL --friction 0.65 --mode normal --supervisor-mode monitor --auto-supervision off --duration-s 60 --experiment-id A-NORMAL
./ds_launcher --scenario NORMAL --friction 0.65 --mode fault --infotainment-period-ms 20 --infotainment-work-ms 8 --inject-period-ms 20 --inject-work-ms 10 --supervisor-mode monitor --auto-supervision off --duration-s 60 --experiment-id B-CONTENTION
./ds_launcher --scenario NORMAL --friction 0.65 --mode fault --infotainment-period-ms 20 --infotainment-work-ms 8 --inject-period-ms 20 --inject-work-ms 10 --supervisor-mode intervention --auto-supervision on --duration-s 60 --experiment-id C-PROTECTED
```

Export CSV after each run. Filter by run_id and deduplicate workload samples by PID and sample sequence. Miss counts overlap across windows. Use per-PID /tmp/deadlineshield_metrics_<pid>.csv task rows for complete recorded cycle counts. Charts use the latest 1200 distinct received samples per workload, nearest-rank P95 from 20 samples and P99 from 100. CPU estimates use measured thread CPU over release windows. Wall execution, delay and IPC RTT are separate. The ego-centred schematic moves lane markings with x_m and uses heading and gap, with enlarged icons and no inferred lateral obstacle position. The speed conversion uses 3.6 km/h per m/s.

Compare critical release delays and missed deadlines before and after intervention. Use the QNX service log for every event because system packets carry only the latest event. Signal acceptance, actual timing recovery, and restoration are distinct. Contention may not trigger intervention on a lightly loaded or multicore VM. Only report measured outcomes.

## Verification

Run the tests below from dashboard. The optional VM test starts a real experiment and optional load, then stops it. Run it on an idle service with the bridge key and host set in the test shell, before opening the UI. For end-to-end confirmation during each run check fresh PID and advancing sample_seq for all five core processes, matching run IDs, packet gaps, queue drops and the exported event times.

```powershell
node --test tests/bridge.test.mjs tests/control.test.mjs
npm.cmd run build
$env:DS_VM_TEST='1'
node --test tests/control.test.mjs
Remove-Item Env:DS_VM_TEST
Invoke-RestMethod http://127.0.0.1:5174/api/health
(Invoke-RestMethod http://127.0.0.1:5174/api/snapshot).latest.system.workloads | Format-Table name,pid,state,sample_seq,sample_age_ms,reporter_dropped
```
