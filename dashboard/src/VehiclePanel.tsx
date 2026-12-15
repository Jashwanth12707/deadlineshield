import type { VehiclePacket } from './types';
import RoadScene from './RoadScene';

const scenarioDetails: Record<string, {title:string; focus:string; cue:string}> = {
  NORMAL: {title:'Straight-line baseline', focus:'Ground speed', cue:'Watch the distance markers pass the ego car at steady speed.'},
  LANE_CHANGE: {title:'Lane change', focus:'Lateral position', cue:'Watch the car move across the lane markings as steering changes.'},
  SLALOM: {title:'Slalom', focus:'Steering angle', cue:'The scenario driver follows a repeating lateral target within 1.25 m of the lane center.'},
  EMERGENCY_BRAKE: {title:'Emergency braking', focus:'Measured deceleration', cue:'The plant applies driver deceleration from 2 s. The controller brake indicator has its own telemetry.'},
  BRAKE_AND_TURN: {title:'Brake and turn', focus:'Yaw rate', cue:'Driver braking begins at 2 s with a gentle steering maneuver toward a 1 m lateral target.'},
  MOVING_OBSTACLE: {title:'Moving lead vehicle', focus:'Closing speed', cue:'The lead car begins slowing after 5 s. Watch the gap and brake status.'},
  STEERING_DISTURBANCE: {title:'Steering disturbance', focus:'Steering angle', cue:'A brief steering input occurs near 4 s. The scenario driver then recovers toward the lane center.'},
  TIRE_BLOWOUT: {title:'Tire blowout', focus:'Yaw rate', cue:'Front tire health drops at 3 s. The local scenario driver attempts to hold the lane with reduced grip.'},
  POTHOLE: {title:'Pothole', focus:'Lateral velocity', cue:'A lateral and yaw impulse occurs near 4 s. The scenario driver then steers back toward the lane center.'},
  SENSOR_NOISE: {title:'Sensor noise', focus:'Heading reading', cue:'The road shows published position and heading, which include simulated sensor noise.'},
  SENSOR_FAILURE: {title:'Speed sensor failure', focus:'Measured deceleration', cue:'Speed sensor holds its last reading at 5 s. Driver braking from 6–8 s changes motion while the displayed sensor speed holds.'},
  FRICTION_DROP: {title:'Friction drop', focus:'Available braking', cue:'The plant caps road friction at 0.30 after 4 s. Watch the available braking estimate fall as grip is reduced.'},
  OBSTACLE_AVOIDANCE: {title:'Stationary obstacle', focus:'Obstacle clearance', cue:'The gap is measured along the road. The obstacle’s lateral location is schematic.'},
};

const noObstacle = 1e9;
const scenarioTriggers: Record<string, [number,string]> = {
  LANE_CHANGE: [2,'steering input'],
  SLALOM: [2,'first steering input'],
  EMERGENCY_BRAKE: [2,'driver braking'],
  BRAKE_AND_TURN: [2,'driver braking and steering'],
  MOVING_OBSTACLE: [5,'lead deceleration'],
  STEERING_DISTURBANCE: [4,'disturbance input'],
  TIRE_BLOWOUT: [3,'tire fault'],
  POTHOLE: [4,'lateral impulse'],
  SENSOR_FAILURE: [6,'driver braking after sensor freezes'],
  FRICTION_DROP: [4,'friction change'],
  OBSTACLE_AVOIDANCE: [3,'evasive steering'],
};
const number = (value:number|undefined, unit:string, precision=1) =>
  value === undefined ? '—' : value.toFixed(precision) + ' ' + unit;


function ScenarioTrace({samples,focus,gapAvailable,scenario}:{
  samples:VehiclePacket[];focus:string;gapAvailable:boolean;scenario?:string;
}) {
  const signal: Record<string,[(state:VehiclePacket['state'])=>number,string]> = {
    'Ground speed': [s=>s.speed_mps,'m/s'],
    'Lateral position': [s=>s.y_m,'m'],
    'Steering angle': [s=>s.steering_angle_rad*180/Math.PI,'°'],
    'Measured deceleration': [s=>s.measured_deceleration_mps2,'m/s²'],
    'Yaw rate': [s=>s.yaw_rate_radps,'rad/s'],
    'Closing speed': [s=>s.closing_speed_mps,'m/s'],
    'Lateral velocity': [s=>s.lateral_velocity_mps,'m/s'],
    'Heading reading': [s=>s.heading_rad*180/Math.PI,'°'],
    'Available braking': [s=>s.braking_deceleration_mps2,'m/s²'],
    'Obstacle clearance': [s=>s.distance_to_obstacle_m,'m'],
  };
  const source = signal[focus];
  if (!source || (focus==='Obstacle clearance' && !gapAvailable)) return null;
  const [value,unit] = source;
  const end = samples.at(-1)?.state.simulation_time_s ?? 0;
  const points = samples.filter(p=>p.state.simulation_time_s >= end-12 &&
    (focus!=='Obstacle clearance' || p.state.distance_to_obstacle_m < noObstacle));
  if (points.length < 2) return <small className="trace-empty">Waiting for a second sample of {focus.toLowerCase()}.</small>;
  const start = points[0].state.simulation_time_s;
  const values = points.map(p=>value(p.state));
  const low = Math.min(...values), high = Math.max(...values);
  const trigger = scenario ? scenarioTriggers[scenario] : undefined;
  const marker = trigger && trigger[0]>=start && trigger[0]<=end
    ? 8 + (trigger[0]-start)/Math.max(.001,end-start)*384 : undefined;
  const coords = points.map((p,i)=>
    `${8 + (p.state.simulation_time_s-start)/Math.max(.001,end-start)*384},${high===low?26:46-(values[i]-low)/(high-low)*40}`).join(' ');
  return <figure className="scenario-trace">
    <figcaption><strong>{focus}</strong><span>{number(low,unit,3)} to {number(high,unit,3)}</span></figcaption>
    <svg viewBox="0 0 400 52" preserveAspectRatio="none" role="img" aria-label={focus+' over the latest simulation samples'}>
      <path d="M8 6H392 M8 46H392" className="trace-grid"/>
      {marker !== undefined && <path d={`M${marker} 2V50`} className="trace-trigger"/>}
      <polyline points={coords} className="trace-line"/>
    </svg>
    <div className="trace-range"><span>{number(start,'s')}</span><span>{number(end,'s')}</span></div>
    {marker !== undefined && trigger && <small>Configured input at {number(trigger[0],'s')} · {trigger[1]}</small>}
  </figure>;
}

export default function VehiclePanel({packet,now,preview,scenarios,samples}:{
  packet:VehiclePacket|null; now:number; preview:string; scenarios:Record<string,string>;
  samples:VehiclePacket[];
}) {
  const s = packet?.state;
  const selected = packet ? (packet.scenario && scenarioDetails[packet.scenario] ? packet.scenario : scenarios[packet.run_id]) : preview;
  const detail = selected ? scenarioDetails[selected] : undefined;
  const next = scenarioDetails[preview];
  const stale = !packet || now - packet.received_at_unix_ms > packet.stale_after_ms;
  const availableGap = s && s.distance_to_obstacle_m < noObstacle ? s.distance_to_obstacle_m : undefined;
  const gapText = !s ? '—' : availableGap === undefined ? 'No obstacle detected' : number(availableGap,'m');
  const focusValues: Record<string,string> = {
    'Ground speed': number(s?.speed_mps,'m/s'),
    'Lateral position': number(s?.y_m,'m',2),
    'Steering angle': number(s && s.steering_angle_rad*180/Math.PI,'°',2),
    'Measured deceleration': number(s?.measured_deceleration_mps2,'m/s²',2),
    'Yaw rate': number(s?.yaw_rate_radps,'rad/s',3),
    'Closing speed': number(s?.closing_speed_mps,'m/s',2),
    'Lateral velocity': number(s?.lateral_velocity_mps,'m/s',2),
    'Heading reading': number(s && s.heading_rad*180/Math.PI,'°',2),
    'Available braking': number(s?.braking_deceleration_mps2,'m/s²',2),
    'Obstacle clearance': gapText,
  };
  return <section className="vehicle">
    <h2>Vehicle simulation <small className={packet && !stale?'state-live':''}>{!packet?'Awaiting telemetry':stale?'Last received frame':'Live telemetry'}</small></h2>
    <div className="scenario-caption">
      <strong>{detail?.title ?? (stale ? 'Recorded run' : 'Current run')}</strong>
      <span>{!packet?'Scenario preview':packet.run_id + (detail?'':' · Scenario unavailable')}</span>
      {detail && <p>{detail.cue}</p>}
      {packet && selected !== preview && next &&
        <p><b>Next start · {next.title}</b>{!detail && <>. {next.cue}</>}</p>}
    </div>
    <div className="scene">
      <RoadScene state={s} stale={stale}/>
      <div className="vehicle-readings">
        <div className="speed-reading"><label>{selected==='SENSOR_FAILURE'?'Speed sensor':'Speed'}</label><div className="speed">{s?(s.speed_mps*3.6).toFixed(1):'—'} <small>km/h</small></div></div>
        <dl>
          <div><dt>Obstacle gap</dt><dd>{gapText}</dd></div>
          <div><dt>Controller brake</dt><dd className={s?.brake_active?'red':''}>{s?s.brake_active?'Active':'Released':'—'}</dd></div>
          <div><dt>Road position</dt><dd>{number(s?.x_m,'m')}</dd></div>
          <div><dt>Simulation time</dt><dd>{number(s?.simulation_time_s,'s')}</dd></div>
          {detail && detail.focus!=='Ground speed' && detail.focus!=='Obstacle clearance' &&
            <div><dt>{detail.focus}</dt><dd>{focusValues[detail.focus]}</dd></div>}
        </dl>
      </div>
    </div>
    {detail && packet && <ScenarioTrace samples={samples} focus={detail.focus} gapAvailable={availableGap!==undefined} scenario={selected}/>}
    <small>Road markers follow reported position. Obstacle lateral position is shown on the road centerline because lateral coordinates are unavailable. Brake lights indicate controller braking or measured deceleration above 0.5 m/s².</small>
  </section>;
}
