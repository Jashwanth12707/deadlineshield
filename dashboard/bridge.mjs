import dgram from 'node:dgram';
import http from 'node:http';
import { control } from './control.mjs';

const udpPort = Number(process.env.DS_DASHBOARD_UDP_PORT ?? 5005);
const httpPort = Number(process.env.DS_DASHBOARD_HTTP_PORT ?? 5174);
const historyLimit = 5000;
const history = [];
const clients = new Set();
const latest = { vehicle: null, system: null };
const streams = {
  vehicle: { runId: null, lastSeq: null, lastMonoNs: null, sequenceGaps: 0, outOfOrder: 0, restarts: 0 },
  system: { runId: null, lastSeq: null, sequenceGaps: 0, outOfOrder: 0, restarts: 0 },
};
let received = 0;
let malformed = 0;
const accepted = { vehicle: 0, system: 0 };
let lastPacketAt = null;

const numericFields = (value, names) => value && typeof value === 'object' &&
  names.every((name) => typeof value[name] === 'number' && Number.isFinite(value[name]));

function validPacket(packet) {
  const objectValue = (value) => value !== null && typeof value === 'object' && !Array.isArray(value);
  const numbersError = (value, names, prefix) => {
    if (!objectValue(value)) return prefix + ' must be an object';
    for (const name of names) {
      if (typeof value[name] !== 'number' || !Number.isFinite(value[name]))
        return prefix + '.' + name + ' must be a finite number';
    }
    return null;
  };
  if (!objectValue(packet)) return 'packet must be an object';
  if (packet.version !== 1) return 'version must equal 1';
  if (packet.type !== 'vehicle' && packet.type !== 'system') return 'type must be vehicle or system';
  if (!Number.isSafeInteger(packet.seq) || packet.seq < 1) return 'seq must be a positive safe integer';
  if (typeof packet.mono_ns !== 'number' || !Number.isFinite(packet.mono_ns) || packet.mono_ns < 0)
    return 'mono_ns must be a non-negative finite number';
  if (typeof packet.run_id !== 'string' || !/^[a-zA-Z0-9._-]{1,32}$/.test(packet.run_id))
    return 'run_id must contain 1..32 letters, digits, dot, underscore, or hyphen';

  if (packet.type === 'vehicle') {
    if (packet.scenario !== undefined &&
        (typeof packet.scenario !== 'string' || !/^[A-Z_]{1,32}$/.test(packet.scenario)))
      return 'scenario must be an uppercase identifier';
    const topError = numbersError(packet, ['dropped', 'stale_after_ms'], 'packet');
    if (topError) return topError;
    if (packet.dropped < 0 || packet.stale_after_ms <= 0)
      return 'packet drop count must be non-negative and stale_after_ms positive';
    if (!objectValue(packet.state)) return 'state must be an object';
    if (typeof packet.state.brake_active !== 'boolean') return 'state.brake_active must be boolean';
    return numbersError(packet.state, [
      'simulation_time_s', 'x_m', 'y_m', 'speed_mps', 'lateral_velocity_mps',
      'heading_rad', 'yaw_rate_radps', 'steering_angle_rad', 'lateral_acceleration_mps2',
      'distance_to_obstacle_m', 'closing_speed_mps', 'lead_speed_mps', 'lead_deceleration_mps2',
      'braking_deceleration_mps2', 'requested_deceleration_mps2', 'accepted_deceleration_mps2',
      'applied_deceleration_mps2', 'measured_deceleration_mps2', 'command_status',
      'command_sequence', 'accepted_command_sequence',
    ], 'state');
  }

  const topError = numbersError(packet, ['dropped', 'queue_dropped', 'stale_after_ms'], 'packet');
  if (topError) return topError;
  if (packet.dropped < 0 || packet.queue_dropped < 0 || packet.stale_after_ms <= 0)
    return 'packet drop counters must be non-negative and stale_after_ms positive';
  const supervisor = packet.supervisor;
  if (!objectValue(supervisor)) return 'supervisor must be an object';
  if (typeof supervisor.enabled !== 'boolean') return 'supervisor.enabled must be boolean';
  if (!['monitor', 'intervention'].includes(supervisor.mode)) return 'supervisor.mode is invalid';
  if (!['clear', 'watch', 'high'].includes(supervisor.contention)) return 'supervisor.contention is invalid';
  if (typeof supervisor.cause !== 'string') return 'supervisor.cause must be a string';
  if (typeof supervisor.event !== 'string') return 'supervisor.event must be a string';
  if (typeof supervisor.reason !== 'string') return 'supervisor.reason must be a string';
  const supervisorError = numbersError(supervisor, [
    'event_seq', 'event_mono_ns', 'detection_latency_ns', 'intervention_latency_ns',
    'recovery_latency_ns', 'miss_threshold', 'window_size', 'delay_threshold_ms', 'cpu_threshold_pct',
  ], 'supervisor');
  if (supervisorError) return supervisorError;
  if (!Array.isArray(packet.workloads)) return 'workloads must be an array';
  const workloadFields = [
    'pid', 'priority', 'cpu_util_pct', 'throughput_hz', 'exec_ns', 'scheduling_delay_ns',
    'ipc_rtt_ns', 'deadline_misses_window', 'sample_seq', 'sample_age_ms', 'source_dropped',
    'reporter_dropped',
  ];
  const names = new Set();
  for (let i = 0; i < packet.workloads.length; i += 1) {
    const workload = packet.workloads[i];
    const prefix = 'workloads[' + i + ']';
    if (!objectValue(workload)) return prefix + ' must be an object';
    if (typeof workload.name !== 'string' || !/^ds_[a-z0-9_]{1,28}$/.test(workload.name) ||
        names.has(workload.name)) return prefix + '.name must be a unique workload identifier';
    names.add(workload.name);
    if (!['critical', 'noncritical'].includes(workload.criticality)) return prefix + '.criticality is invalid';
    if (!['FIFO', 'RR', 'OTHER', 'unknown'].includes(workload.policy)) return prefix + '.policy is invalid';
    if (!['unknown', 'stopped', 'paused', 'stale', 'running'].includes(workload.state)) return prefix + '.state is invalid';
    if (!['unknown', 'stopped', 'paused', 'degraded', 'healthy'].includes(workload.health)) return prefix + '.health is invalid';
    const workloadError = numbersError(workload, workloadFields, prefix);
    if (workloadError) return workloadError;
    if (!Number.isSafeInteger(workload.pid) || workload.pid < 0 ||
        (workload.state === 'running' && !workload.pid) ||
        !Number.isSafeInteger(workload.sample_seq) || workload.sample_seq < 0)
      return prefix + ' invalid PID or sample sequence';
    if (workload.memory_mb !== null &&
        (typeof workload.memory_mb !== 'number' || !Number.isFinite(workload.memory_mb)))
      return prefix + '.memory_mb must be null or a finite number';
  }
  return null;
}

if (!Number.isInteger(udpPort) || udpPort < 1 || udpPort > 65535 ||
    !Number.isInteger(httpPort) || httpPort < 1 || httpPort > 65535) {
  throw new Error('DS_DASHBOARD_UDP_PORT and DS_DASHBOARD_HTTP_PORT must be valid ports');
}

const udp = dgram.createSocket('udp4');
udp.on('error', (error) => console.error('[bridge] UDP error:', error.message));
udp.on('message', (buffer, remote) => {
  let packet;
  try {
    packet = JSON.parse(buffer.toString('utf8'));
  } catch (error) {
    malformed += 1;
    if (malformed <= 10 || malformed % 100 === 0) {
      console.warn('[bridge][MALFORMED_JSON] bytes=' + buffer.length + ' sender=' +
        remote.address + ':' + remote.port + ' reason=' + error.message + ' total=' + malformed);
    }
    return;
  }
  const validationError = validPacket(packet);
  if (validationError) {
    malformed += 1;
    if (malformed <= 10 || malformed % 100 === 0) {
      let rejectedRunId = '<missing>';
      if (packet && Object.prototype.hasOwnProperty.call(packet, 'run_id')) {
        try {
          rejectedRunId = JSON.stringify(packet.run_id);
        } catch {
          rejectedRunId = '<unprintable>';
        }
      }
      if (rejectedRunId.length > 140) rejectedRunId = rejectedRunId.slice(0, 137) + '...';
      console.warn('[bridge][SCHEMA_REJECTED] type=' + (packet && packet.type || 'unknown') +
        ' bytes=' + buffer.length + ' sender=' + remote.address + ':' + remote.port +
        ' run_id=' + rejectedRunId + ' reason=' + validationError + ' total=' + malformed);
    }
    return;
  }
  const stream = streams[packet.type];
  const sequence = Number(packet.seq);
  const monoNs = Number(packet.mono_ns);
  if (stream.runId !== packet.run_id) {
    if (stream.runId !== null) stream.restarts += 1;
    stream.runId = packet.run_id;
    stream.lastSeq = null;
    stream.lastMonoNs = null;
    stream.sequenceGaps = 0;
    stream.outOfOrder = 0;
    console.info('[bridge][STREAM_RESET] type=' + packet.type + ' run_id=' + packet.run_id);
  }
  if (stream.lastSeq !== null && sequence <= stream.lastSeq) {
    if (stream.lastMonoNs !== null &&
        (monoNs > stream.lastMonoNs || (sequence === 1 && monoNs < stream.lastMonoNs))) {
      // Process restart increases monotonic time; a QNX VM reboot resets it.
      stream.lastSeq = null;
      stream.lastMonoNs = null;
      stream.sequenceGaps = 0;
      stream.outOfOrder = 0;
      stream.restarts += 1;
      console.info('[bridge][STREAM_RESET] type=' + packet.type + ' run_id=' +
        packet.run_id + ' seq=' + sequence + ' mono_ns=' + monoNs);
    } else {
      stream.outOfOrder += 1;
      if (stream.outOfOrder <= 5 || stream.outOfOrder % 100 === 0) {
        console.warn('[bridge][OUT_OF_ORDER] type=' + packet.type + ' seq=' + sequence +
          ' last_seq=' + stream.lastSeq + ' run_id=' + packet.run_id +
          ' sender=' + remote.address + ':' + remote.port + ' count=' + stream.outOfOrder);
      }
      return;
    }
  }
  if (stream.lastSeq !== null && sequence > stream.lastSeq + 1) {
    stream.sequenceGaps += sequence - stream.lastSeq - 1;
  }
  stream.lastSeq = sequence;
  stream.lastMonoNs = monoNs;
  const envelope = {
    ...packet,
    received_at_unix_ms: Date.now(),
    qnx_sender: remote.address,
    sequence_gaps: stream.sequenceGaps,
    out_of_order_packets: stream.outOfOrder,
  };
  latest[packet.type] = envelope;
  history.push(envelope);
  if (history.length > historyLimit) history.splice(0, history.length - historyLimit);
  received += 1;
  accepted[packet.type] += 1;
  lastPacketAt = envelope.received_at_unix_ms;
  if (accepted[packet.type] <= 3 || accepted[packet.type] % 100 === 0) {
    console.info('[bridge][RECEIVED] type=' + packet.type + ' seq=' + sequence +
      ' run_id=' + packet.run_id + ' bytes=' + buffer.length + ' sender=' +
      remote.address + ':' + remote.port + ' total=' + accepted[packet.type]);
  }
  const frame = `data: ${JSON.stringify(envelope)}\n\n`;
  for (const client of clients) {
    if (!client.write(frame)) {
      clients.delete(client);
      client.end();
      console.warn('[bridge][SSE_CLIENT] disconnected a backpressured client');
    }
  }
});
udp.bind(udpPort, '0.0.0.0', () => {
  console.log('[bridge][UDP_READY] receive-only listener=0.0.0.0:' + udpPort);
});

const server = http.createServer((request, response) => {
  if (request.url === '/api/control' && process.env.DS_QNX_CONTROL_HOST && udpPort !== 5006)
    return control(request,response);
  const url = new URL(request.url ?? '/', `http://${request.headers.host ?? '127.0.0.1'}`);
  if (request.method === 'GET' && url.pathname === '/api/events') {
    response.writeHead(200, {
      'Content-Type': 'text/event-stream',
      'Cache-Control': 'no-cache, no-transform',
      Connection: 'keep-alive',
      'X-Accel-Buffering': 'no',
    });
    response.write(': connected\n\n');
    clients.add(response);
    response.on('close', () => clients.delete(response));
    // Replay latest vehicle and system packets to dashboards opened mid-run.
    for (const packet of Object.values(latest).filter(Boolean).sort((a, b) =>
      a.received_at_unix_ms - b.received_at_unix_ms)) {
      if (!response.write('data: ' + JSON.stringify(packet) + '\n\n')) {
        clients.delete(response);
        response.end();
        break;
      }
    }
    return;
  }
  if (request.method === 'GET' && url.pathname === '/api/snapshot') {
    response.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
    response.end(JSON.stringify({ latest, history, received, malformed, lastPacketAt, streams }));
    return;
  }
  if (request.method === 'GET' && url.pathname === '/api/health') {
    response.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' });
    response.end(JSON.stringify({ ok: true, receiveOnly: !process.env.DS_QNX_CONTROL_HOST || udpPort === 5006, udpPort, received, malformed,
      lastPacketAt, streams, accepted, clients: clients.size }));
    return;
  }
  response.writeHead(404, { 'Content-Type': 'application/json' });
  response.end(JSON.stringify({ error: 'not found' }));
});

server.listen(httpPort, '127.0.0.1', () => {
  console.log('[bridge][HTTP_READY] receive-only SSE endpoint=http://127.0.0.1:' + httpPort + '/api/events');
});
server.on('clientError', (_error, socket) => socket.end('HTTP/1.1 400 Bad Request\r\n\r\n'));

function close() {
  for (const client of clients) client.end();
  server.close();
  udp.close();
}
process.on('SIGINT', close);
process.on('SIGTERM', close);
