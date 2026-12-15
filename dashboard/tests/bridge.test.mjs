import assert from 'node:assert/strict';
import dgram from 'node:dgram';
import { createServer } from 'node:net';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import test from 'node:test';

const dashboardDir = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const bridgePath = path.join(dashboardDir, 'bridge.mjs');

async function freePort() {
  const server = createServer();
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  const port = server.address().port;
  await new Promise((resolve, reject) => server.close((error) => error ? reject(error) : resolve()));
  return port;
}

async function freeUdpPort() {
  const socket = dgram.createSocket('udp4');
  socket.bind(0, '0.0.0.0');
  await once(socket, 'listening');
  const port = socket.address().port;
  await new Promise((resolve, reject) => socket.close((error) => error ? reject(error) : resolve()));
  return port;
}

function vehiclePacket(seq, monoNs) {
  return {
    version: 1, type: 'vehicle', source: 'qnx', run_id: 'test-run', seq, mono_ns: monoNs,
    elapsed_s: 1, dropped: 0, stale_after_ms: 750,
    state: {
      simulation_time_s: 1, x_m: 12, y_m: 0, speed_mps: 8, lateral_velocity_mps: 0,
      heading_rad: 0, yaw_rate_radps: 0, steering_angle_rad: 0, lateral_acceleration_mps2: 0,
      distance_to_obstacle_m: 20, closing_speed_mps: 2, lead_speed_mps: 6,
      lead_deceleration_mps2: 0, braking_deceleration_mps2: 0,
      requested_deceleration_mps2: 0, accepted_deceleration_mps2: 0,
      applied_deceleration_mps2: 0, measured_deceleration_mps2: 0,
      brake_active: false, command_status: 0, command_sequence: 1, accepted_command_sequence: 1,
    },
  };
}

function systemPacket(seq, monoNs) {
  const names = ['ds_plant', 'ds_brake', 'ds_stability', 'ds_guard', 'ds_telemetry',
    'ds_infotainment', 'ds_inject', 'ds_task'];
  return {
    version: 1, type: 'system', source: 'qnx', run_id: 'test-run', seq, mono_ns: monoNs,
    dropped: 0, queue_dropped: 0, stale_after_ms: 2000,
    supervisor: {
      enabled: true, mode: 'intervention', contention: 'clear', cause: 'clear',
      event_seq: 0, event: 'startup', reason: '', event_mono_ns: 0,
      detection_latency_ns: 0, intervention_latency_ns: 0, recovery_latency_ns: 0,
      miss_threshold: 3, window_size: 20, delay_threshold_ms: 5, cpu_threshold_pct: 8,
    },
    workloads: names.map((name, index) => ({
      name, pid: 100 + index, criticality: index < 4 ? 'critical' : 'noncritical',
      policy: 'RR', priority: 15, state: 'running', health: 'healthy', cpu_util_pct: 1.25,
      throughput_hz: 10, exec_ns: 100000, scheduling_delay_ns: 1000, ipc_rtt_ns: 5000,
      deadline_misses_window: 0, sample_seq: seq, sample_age_ms: 0, source_dropped: 0,
      reporter_dropped: 0, memory_mb: null,
    })),
  };
}

async function waitFor(predicate, description, timeoutMs = 3000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const value = await predicate();
    if (value) return value;
    await delay(25);
  }
  throw new Error('Timed out waiting for ' + description);
}

test('bridge forwards both QNX packet types, logs rejects, and recovers from VM reboot', async (t) => {
  const udpPort = await freeUdpPort();
  const httpPort = await freePort();
  const child = spawn(process.execPath, [bridgePath], {
    cwd: dashboardDir,
    env: { ...process.env, DS_QNX_CONTROL_HOST: '', DS_DASHBOARD_UDP_PORT: String(udpPort), DS_DASHBOARD_HTTP_PORT: String(httpPort) },
    stdio: ['ignore', 'pipe', 'pipe'],
  });
  let logs = '';
  child.stdout.setEncoding('utf8');
  child.stderr.setEncoding('utf8');
  child.stdout.on('data', (chunk) => { logs += chunk; });
  child.stderr.on('data', (chunk) => { logs += chunk; });
  t.after(async () => {
    if (child.exitCode === null) child.kill('SIGTERM');
    await Promise.race([once(child, 'exit'), delay(2000)]);
  });

  await waitFor(() => logs.includes('[bridge][HTTP_READY]') && logs.includes('[bridge][UDP_READY]'), 'bridge ready').catch((error) => { throw new Error(error.message + '; child output: ' + logs); });
  const abort = new AbortController();
  t.after(() => abort.abort());
  const response = await fetch('http://127.0.0.1:' + httpPort + '/api/events', { signal: abort.signal });
  assert.equal(response.status, 200);
  const reader = response.body.getReader();
  const decoder = new TextDecoder();
  let buffered = '';
  while (!buffered.includes(': connected')) {
    const part = await reader.read();
    if (part.done) throw new Error('SSE stream closed before connection');
    buffered += decoder.decode(part.value, { stream: true });
  }
  const nextFrame = async () => {
    for (;;) {
      const boundary = buffered.indexOf('\n\n');
      if (boundary >= 0) {
        const frame = buffered.slice(0, boundary);
        buffered = buffered.slice(boundary + 2);
        const data = frame.split('\n').find((line) => line.startsWith('data: '));
        if (data) return JSON.parse(data.slice(6));
        continue;
      }
      const part = await reader.read();
      if (part.done) throw new Error('SSE stream closed unexpectedly');
      buffered += decoder.decode(part.value, { stream: true });
    }
  };

  const socket = dgram.createSocket('udp4');
  t.after(() => socket.close());
  const send = (packet) => new Promise((resolve, reject) => {
    const bytes = Buffer.from(typeof packet === 'string' ? packet : JSON.stringify(packet));
    socket.send(bytes, udpPort, '127.0.0.1', (error) => error ? reject(error) : resolve());
  });

  await send({ ...vehiclePacket(1, 1000000000), scenario: 'MOVING_OBSTACLE' });
  const vehicle = await Promise.race([
    nextFrame(),
    delay(3000).then(() => { throw new Error('vehicle SSE timeout'); }),
  ]);
  assert.equal(vehicle.type, 'vehicle');
  assert.equal(vehicle.scenario, 'MOVING_OBSTACLE');
  assert.equal(vehicle.state.speed_mps, 8);
  assert.equal(vehicle.qnx_sender, '127.0.0.1');

  await send(systemPacket(1, 1000000000));
  const system = await Promise.race([
    nextFrame(),
    delay(3000).then(() => { throw new Error('system SSE timeout'); }),
  ]);
  assert.equal(system.type, 'system');
  assert.equal(system.workloads.length, 8);
  assert.equal(system.workloads[0].name, 'ds_plant');

  await send('{ malformed json');
  await send({ ...vehiclePacket(2, 1000000100), type: 'other' });
  const missingField = vehiclePacket(2, 1000000100);
  delete missingField.state.speed_mps;
  await send(missingField);
  const invalidRunId = vehiclePacket(2, 1000000100);
  invalidRunId.run_id = 'bad id' + String.fromCharCode(10) + '"tag"';
  await send(invalidRunId);
  const longRunId = vehiclePacket(2, 1000000100);
  longRunId.run_id = 'x'.repeat(33);
  await send(longRunId);
  const duplicate = systemPacket(2, 1000000100);
  duplicate.workloads[1].name = duplicate.workloads[0].name;
  await send(duplicate);
  const noPid = systemPacket(2, 1000000100);
  noPid.workloads[0].pid = 0;
  await send(noPid);
  await send({ ...vehiclePacket(2, 1000000100), scenario: 'bad name' });
  const health = await waitFor(async () => {
    const value = await fetch('http://127.0.0.1:' + httpPort + '/api/health').then((r) => r.json());
    return value.received === 2 && value.malformed === 8 ? value : null;
  }, 'accepted and malformed counts');
  assert.equal(health.accepted.vehicle, 1);
  assert.equal(health.accepted.system, 1);
  assert.equal((await fetch('http://127.0.0.1:' + httpPort + '/api/control', { method: 'POST' })).status, 404);
  assert.match(logs, /\[bridge\]\[RECEIVED\] type=vehicle/);
  assert.match(logs, /\[bridge\]\[RECEIVED\] type=system/);
  assert.match(logs, /\[bridge\]\[MALFORMED_JSON\]/);
  assert.match(logs, /\[bridge\]\[SCHEMA_REJECTED\].*type must be vehicle or system/);
  assert.match(logs, /\[bridge\]\[SCHEMA_REJECTED\].*state.speed_mps must be a finite number/);
  assert.ok(logs.includes('run_id=' + JSON.stringify(invalidRunId.run_id)), 'rejected run ID is logged JSON-escaped');
  assert.ok(logs.includes('run_id=' + JSON.stringify(longRunId.run_id)), 'overlength run ID is included in diagnostics');

  // A QNX VM reboot may keep the experiment label but resets sequence and monotonic time.
  await send(vehiclePacket(1, 10));
  const restarted = await waitFor(async () => {
    const value = await fetch('http://127.0.0.1:' + httpPort + '/api/health').then((r) => r.json());
    return value.streams.vehicle.restarts === 1 ? value : null;
  }, 'VM reboot sequence reset');
  assert.equal(restarted.streams.vehicle.lastSeq, 1);
  const partial=systemPacket(2,2000000000);
  for(const w of partial.workloads.slice(0,3))
    Object.assign(w,{pid:0,sample_seq:0,state:'unknown',health:'unknown'});
  await send(partial);
  assert.equal((await nextFrame()).type,'vehicle');
  assert.deepEqual((await nextFrame()).workloads,partial.workloads);
  const complete=systemPacket(3,3000000000);
  await send(complete);
  assert.deepEqual((await nextFrame()).workloads,complete.workloads);
});
