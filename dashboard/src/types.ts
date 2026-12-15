export type VehiclePacket = {
  version: 1;
  type: 'vehicle';
  scenario?: string;
  run_id: string;
  seq: number;
  mono_ns: number;
  received_at_unix_ms: number;
  sequence_gaps?: number;
  out_of_order_packets?: number;
  stale_after_ms: number;
  dropped: number;
  state: {
    simulation_time_s: number;
    x_m: number;
    y_m: number;
    speed_mps: number;
    lateral_velocity_mps: number;
    heading_rad: number;
    yaw_rate_radps: number;
    steering_angle_rad: number;
    lateral_acceleration_mps2: number;
    distance_to_obstacle_m: number;
    closing_speed_mps: number;
    lead_speed_mps: number;
    lead_deceleration_mps2: number;
    braking_deceleration_mps2: number;
    requested_deceleration_mps2: number;
    accepted_deceleration_mps2: number;
    applied_deceleration_mps2: number;
    measured_deceleration_mps2: number;
    brake_active: boolean;
    command_status: number;
    command_sequence: number;
    accepted_command_sequence: number;
  };
};

export type Workload = {
  name: string;
  pid: number;
  criticality: 'critical' | 'noncritical';
  policy: 'FIFO' | 'RR' | 'OTHER' | 'unknown';
  priority: number;
  state: 'unknown' | 'stopped' | 'paused' | 'stale' | 'running';
  health: 'unknown' | 'stopped' | 'paused' | 'degraded' | 'healthy';
  cpu_util_pct: number;
  throughput_hz: number;
  exec_ns: number;
  scheduling_delay_ns: number;
  ipc_rtt_ns: number;
  deadline_misses_window: number;
  sample_seq: number;
  sample_age_ms: number;
  source_dropped: number;
  reporter_dropped: number;
  memory_mb: number | null;
};

export type SystemPacket = {
  version: 1;
  type: 'system';
  run_id: string;
  seq: number;
  mono_ns: number;
  received_at_unix_ms: number;
  sequence_gaps?: number;
  out_of_order_packets?: number;
  dropped: number;
  queue_dropped: number;
  stale_after_ms: number;
  supervisor: {
    enabled: boolean;
    mode: 'monitor' | 'intervention';
    contention: 'clear' | 'watch' | 'high';
    cause: 'clear' | 'observed' | 'execution' | 'scheduling' | 'mixed' | string;
    event_seq: number;
    event: string;
    reason: string;
    event_mono_ns: number;
    detection_latency_ns: number;
    intervention_latency_ns: number;
    recovery_latency_ns: number;
    miss_threshold: number;
    window_size: number;
    delay_threshold_ms: number;
    cpu_threshold_pct: number;
  };
  workloads: Workload[];
};

export type TelemetryPacket = VehiclePacket | SystemPacket;

export type ReceivedPacket = TelemetryPacket & {
  received_at_unix_ms: number;
  qnx_sender?: string;
  sequence_gaps: number;
  out_of_order_packets: number;
};

export type MetricPoint = {
  received_at_unix_ms: number;
  sample_seq: number;
  cpu: number;
  exec_ms: number;
  delay_ms: number;
  ipc_ms: number;
  misses: number;
};
