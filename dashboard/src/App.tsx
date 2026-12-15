import Control from './Control';
import Comparison from './Comparison';
import VehiclePanel from './VehiclePanel';
import { useEffect, useMemo, useRef, useState } from 'react';
import {
  CartesianGrid, Line, LineChart, ResponsiveContainer, Tooltip, XAxis, YAxis,
} from 'recharts';
import type { MetricPoint, ReceivedPacket, SystemPacket, VehiclePacket, Workload } from './types';

const metricNames = ['CPU use', 'Execution', 'Scheduling delay', 'IPC round trip', 'Deadline misses'] as const;
type MetricName = typeof metricNames[number];
const colors: Record<string, string> = {
  ds_plant: '#45b7ff', ds_brake: '#36d399', ds_stability: '#f6bd60', ds_guard: '#b49aff',
  ds_telemetry: '#62d5d0', ds_infotainment: '#9badc0', ds_inject: '#ff8878', ds_task: '#d5a2ef',
};
const critical = ['ds_plant', 'ds_brake', 'ds_stability', 'ds_guard'];

function useTelemetry() {
  const [vehicle, setVehicle] = useState<VehiclePacket | null>(null);
  const [system, setSystem] = useState<SystemPacket | null>(null);
  const [series, setSeries] = useState<Record<string, MetricPoint[]>>({});
  const [events, setEvents] = useState<Array<{ id: string; time: number; title: string; detail: string; tone: string }>>([]);
  const buffer=useRef<ReceivedPacket[]>([]);
  const previousStates = useRef<Record<string, string>>({});
  const previousBrake = useRef<boolean | null>(null);
  const lastSample = useRef<Record<string, number>>({});
  const lastPid = useRef<Record<string, number>>({});
  const lastEvent = useRef<number>(0);
  const [connected, setConnected] = useState(false);

  useEffect(() => {
    let previous:SystemPacket|undefined;
    let vehicleRun='';
    let retry: number | undefined;
    let source: EventSource | undefined;
    const connect = () => {
      source = new EventSource('/api/events');
      source.onopen = () => setConnected(true);
      source.onerror = () => { setConnected(false); source?.close(); retry = window.setTimeout(connect, 1500); };
      source.onmessage = (message) => {
        let packet: ReceivedPacket;
        try { packet = JSON.parse(message.data) as ReceivedPacket; }
        catch { return; }
        if(buffer.current.length>=5000)buffer.current.splice(0,250);
        buffer.current.push(packet);
        if (packet.type === 'vehicle') {
          if(vehicleRun!==packet.run_id)previousBrake.current=null;
          vehicleRun=packet.run_id;
          setVehicle(packet);
          if (previousBrake.current !== null && previousBrake.current !== packet.state.brake_active) {
            setEvents((list) => [{ id: `brake-${packet.seq}`, time: packet.received_at_unix_ms,
              title: packet.state.brake_active ? 'braking activated' : 'brake released',
              detail: `Plant telemetry reports ${packet.state.brake_active ? 'brake active' : 'brake released'} at ${packet.state.speed_mps.toFixed(2)} m/s.`,
              tone: packet.state.brake_active ? 'red' : 'blue' }, ...list].slice(0, 80));
          }
          previousBrake.current = packet.state.brake_active;
          return;
        }
        const current = packet as SystemPacket;
        if(previous && previous.run_id===current.run_id && previous.seq===current.seq && previous.mono_ns===current.mono_ns)return;
        if(previous && (current.run_id!==previous.run_id || current.seq<=previous.seq)){
          setSeries({});setEvents([]);lastSample.current={};lastPid.current={};lastEvent.current=0;previousStates.current={};
        }
        previous=current;
        setSystem(current);
        const nextEvents: Array<{ id: string; time: number; title: string; detail: string; tone: string }> = [];
        for (const workload of current.workloads) {
          if (workload.pid && lastPid.current[workload.name] !== workload.pid) {
            lastPid.current[workload.name] = workload.pid;
            delete lastSample.current[workload.name];
            setSeries(old => ({...old, [workload.name]: []}));
          }
          if (workload.state==='running' && workload.sample_seq !== 0 && lastSample.current[workload.name] !== workload.sample_seq) {
            lastSample.current[workload.name] = workload.sample_seq;
            const point: MetricPoint = {
              received_at_unix_ms: current.received_at_unix_ms,
              sample_seq: workload.sample_seq,
              cpu: workload.throughput_hz?workload.cpu_util_pct:NaN,
              exec_ms: workload.exec_ns / 1e6,
              delay_ms: workload.scheduling_delay_ns / 1e6,
              ipc_ms: workload.ipc_rtt_ns?workload.ipc_rtt_ns / 1e6:NaN,
              misses: workload.deadline_misses_window,
            };
            setSeries((old) => ({ ...old,
              [workload.name]: [...(old[workload.name] ?? []), point].slice(-1200) }));
          }
          const previous = previousStates.current[workload.name];
          if (!previous && workload.state === 'running') {
            nextEvents.push({ id: `${current.seq}-${workload.name}-observed`,
              time: current.received_at_unix_ms, title: `${workload.name} observed running`,
              detail: `QNX telemetry first reported PID ${workload.pid} in the running state.`, tone: 'green' });
          } else if (previous && previous !== workload.state &&
              (workload.state === 'paused' || workload.state === 'stopped' || workload.state === 'running')) {
            nextEvents.push({ id: `${current.seq}-${workload.name}-${workload.state}`,
              time: current.received_at_unix_ms, title: `${workload.name} ${workload.state}`,
              detail: `QNX workload telemetry reports state changed from ${previous} to ${workload.state}.`,
              tone: workload.state === 'paused' ? 'amber' : workload.state === 'stopped' ? 'muted' : 'green' });
          }
          previousStates.current[workload.name] = workload.state;
        }
        if (nextEvents.length) setEvents((list) => [...nextEvents.reverse(), ...list].slice(0, 80));
        if (current.supervisor.event_seq > 0 && current.supervisor.event_seq !== lastEvent.current) {
          lastEvent.current = current.supervisor.event_seq;
          setEvents((list) => [{ id: `sup-${current.supervisor.event_seq}`,
            time: current.received_at_unix_ms, title: current.supervisor.event.replaceAll('_', ' '),
            detail: current.supervisor.reason || `Supervisor level: ${current.supervisor.contention}.`,
            tone: current.supervisor.contention === 'high' ? 'red' : current.supervisor.contention === 'watch' ? 'amber' : 'blue' }, ...list].slice(0, 80));
        }
      };
    };
    connect();
    return () => { source?.close(); if (retry) window.clearTimeout(retry); };
  }, []);
  return { vehicle, system, series, events, packets:buffer.current, connected };
}

function formatAgo(timestamp: number | undefined, now: number) {
  if (!timestamp) return 'no packet';
  const age = Math.max(0, now - timestamp);
  if (age < 1000) return `${Math.round(age)} ms ago`;
  return `${(age / 1000).toFixed(1)} s ago`;
}

function percentile(values: number[], p: number) {
  if (values.length < (p===0.99?100:20)) return null;
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.ceil(p * sorted.length) - 1] ?? sorted[sorted.length - 1];
}

function StatusDot({ tone }: { tone: string }) { return <span className={`dot ${tone}`} />; }

function WorkloadTable({workloads,stale}:{workloads:Workload[];stale:boolean}){
  return <section className="work"><h2>Workloads <small>{!workloads.length?'Awaiting telemetry':stale?'Historical':'Thread CPU · wall time in ms'}</small></h2>
    {!workloads.length?<p>Waiting for supervisor records</p>:<div className="scroll"><table>
      <thead><tr>{['Process','State','Policy','CPU','Exec','Delay','Misses'].map(t=><th key={t}>{t}</th>)}</tr></thead>
      {(['critical','noncritical'] as const).map(c=><tbody key={c}><tr><th colSpan={7}>{c}</th></tr>
        {workloads.filter(w=>w.criticality===c).map(w=>{
          const sampled=w.sample_seq>0&&w.state==='running';
          return <tr key={w.name} title={'PID '+(w.pid||'—')+' · sample '+w.sample_seq+' · drops '+(w.source_dropped+w.reporter_dropped)}>
            <td>{w.name}</td><td className={stale?'':w.health==='degraded'?'red':w.state==='running'?'green':w.state==='paused'?'amber':''}>{stale?'Last · '+w.state:w.state}</td>
            <td>{w.pid&&w.policy!=='unknown'?w.policy+' '+w.priority:'—'}</td>
            <td>{sampled&&w.throughput_hz?w.cpu_util_pct.toFixed(1)+'%':'—'}</td>
            <td>{sampled?(w.exec_ns/1e6).toFixed(3):'—'}</td>
            <td>{sampled?(w.scheduling_delay_ns/1e6).toFixed(3):'—'}</td>
            <td className={sampled&&w.deadline_misses_window?'amber':''}>{sampled?w.deadline_misses_window:'—'}</td>
          </tr>})}</tbody>)}
    </table></div>}
  </section>
}
function Supervisor({p,stale,events}:{p:SystemPacket|null;stale:boolean;events:ReturnType<typeof useTelemetry>['events']}){
  const s=p?.supervisor, core=p?.workloads.filter(w=>w.criticality==='critical')??[];
  const current=core.filter(w=>w.state==='running'&&w.sample_seq);
  const paused=p?.workloads.filter(w=>w.state==='paused').map(w=>w.name);
  const ms=(n?:number)=>n?(n/1e6).toFixed(1)+' ms':'—';
  const last=events.find(e=>e.title.includes('intervention')||e.title.includes('restored'));
  const delayed=core.find(w=>w.state==='running' && w.scheduling_delay_ns >= (s?.delay_threshold_ms??Infinity)*1e6);
  const status=!p?'Waiting for QNX':stale?'Historical measurements':
    paused?.length?'Background work paused':
    s?.event==='recovery_detected'?'Timing recovered':
    delayed?delayed.name+' started late':
    s?.contention==='high'?'Repeated timing degradation':
    s?.contention==='watch'?'Timing excursion observed':'Monitoring normally';
  return <section className="super"><h2>Supervisor <small>{!p?'Awaiting telemetry':stale?'Last sample':s?.enabled&&s.mode==='intervention'?'Protection on':'Monitor only'}</small></h2>
    <strong className={stale?'':s?.contention==='high'?'red':s?.contention==='watch'?'amber':'green'}>{status}</strong>
    <p>{s?.reason||'No event received'}</p>
    <dl>{Object.entries({
      'Critical health':core.length?current.filter(w=>w.health==='healthy').length+' / '+core.length+' healthy':'—',
      'Missing samples':core.length?core.length-current.length:'—',
      'Cause':s?.cause,'Paused':paused?.join(', ')||'—',
      'Trip threshold':s?s.miss_threshold+' events / '+s.window_size+' samples':'—',
      'Late-start threshold':s?s.delay_threshold_ms+' ms':'—'
    }).map(([k,v])=><div key={k}><dt>{k}</dt><dd>{v??'—'}</dd></div>)}</dl>
    <small>{last?last.title+' · '+new Date(last.time).toLocaleTimeString():'No intervention observed'}</small>
    {s && s.event_seq>0 && <details><summary>Recorded episode · event {s.event_seq}</summary>
      <p>Detection {ms(s.detection_latency_ns)} · Intervention {ms(s.intervention_latency_ns)} · Recovery {ms(s.recovery_latency_ns)}. Episode measurements can persist after recovery.</p>
    </details>}
  </section>
}
function PerformancePanel({ workloads, series }: { workloads: Workload[]; series: Record<string, MetricPoint[]> }) {
  const [selected, setSelected] = useState('ds_plant');
  const [metric, setMetric] = useState<MetricName>('Execution');
  const history = series[selected] ?? [];
  const key = metric === 'CPU use' ? 'cpu' : metric === 'Execution' ? 'exec_ms' : metric === 'Scheduling delay' ? 'delay_ms' : metric === 'IPC round trip' ? 'ipc_ms' : 'misses';
  const points=history.filter(p=>Number.isFinite(p[key]));
  const values = points.map((p) => p[key as keyof MetricPoint] as number);
  const avg = values.length ? values.reduce((a, b) => a + b, 0) / values.length : null;
  const stats = [avg, percentile(values, 0.95), percentile(values, 0.99), values.length ? Math.max(...values) : null];
  const titleUnit = metric === 'CPU use' ? '%' : metric === 'Deadline misses' ? 'count / window' : 'ms';
  return <section className="panel performance-panel">
    <div className="section-head"><div><span className="eyebrow">APPLICATION-LEVEL TIMING</span><h2>Performance history</h2></div>
      <div className="chart-selects"><select value={selected} onChange={(e) => setSelected(e.target.value)} aria-label="Select workload">{workloads.map((w) => <option key={w.name} value={w.name}>{w.name}</option>)}</select>
        <select value={metric} onChange={(e) => setMetric(e.target.value as MetricName)} aria-label="Select metric">{metricNames.map((n) => <option key={n}>{n}</option>)}</select></div>
    </div>
    {points.length?<><div className="stats-row">{['Average', 'P95', 'P99', 'Maximum'].map((name, i) => <div className="stat" key={name}><span>{name}</span><b>{stats[i] === null ? '—' : `${(stats[i] as number).toFixed(3)} ${titleUnit}`}</b></div>)}</div>
    <div className="chart"><ResponsiveContainer width="100%" height="100%"><LineChart data={points} margin={{ top: 12, right: 18, left: -12, bottom: 2 }}>
      <CartesianGrid stroke="#25313b" strokeDasharray="3 4" vertical={false} />
      <XAxis dataKey="received_at_unix_ms" tickFormatter={(v) => new Date(v).toLocaleTimeString()} minTickGap={36} tick={{ fill: '#8493a0', fontSize: 10 }} axisLine={false} tickLine={false} />
      <YAxis tick={{ fill: '#8493a0', fontSize: 10 }} axisLine={false} tickLine={false} />
      <Tooltip labelFormatter={(v) => new Date(Number(v)).toLocaleTimeString()} contentStyle={{ background: '#111a23', border: '1px solid #2a3946', borderRadius: 8 }} />
      <Line type="linear" dataKey={key} stroke={colors[selected] ?? '#45b7ff'} strokeWidth={2} dot={false} isAnimationActive={false} connectNulls />
    </LineChart></ResponsiveContainer></div>
    </>:<p>No measured samples for this selection.</p>}
    <div className="chart-caption">Values come from QNX application timing records. Thread CPU time, wall execution, release-to-start delay, and IPC round-trip time are separate measurements.</div>
  </section>;
}

function EventPanel({ events }: { events: ReturnType<typeof useTelemetry>['events'] }) {
  return <section className="panel event-panel"><div className="section-head"><div><span className="eyebrow">OBSERVED SYSTEM EVENTS</span><h2>Timeline</h2></div><span className="small-note">Bridge receipt time</span></div>
    <div className="timeline">{events.length === 0 ? <div className="empty">No supervisor or workload-state events received.</div> : events.map((event) => <div className="timeline-item" key={event.id}><StatusDot tone={event.tone} /><div><strong>{event.title}</strong><p>{event.detail}</p></div><time>{new Date(event.time).toLocaleTimeString()}</time></div>)}</div>
  </section>;
}

function App() {
  const { vehicle, system, series, events, packets, connected } = useTelemetry();
  const [scenarioPreview, setScenarioPreview] = useState('MOVING_OBSTACLE');
  const [controlStatus,setControlStatus] = useState<{run:string;state:string}>();
  const [runScenario, setRunScenario] = useState<Record<string,string>>(() => {
    try {
      return JSON.parse(localStorage.getItem('deadlineshield.run-scenarios') ?? '{}') ?? {};
    } catch {
      return {};
    }
  });
  useEffect(() => {
    try {
      localStorage.setItem('deadlineshield.run-scenarios', JSON.stringify(runScenario));
    } catch {
      // Run labels still work for the current page if storage is unavailable.
    }
  }, [runScenario]);
  const [now, setNow] = useState(Date.now());
  useEffect(() => { const id = window.setInterval(() => setNow(Date.now()), 250); return () => window.clearInterval(id); }, []);
  const vehicleStale = !vehicle || now - vehicle.received_at_unix_ms > (vehicle?.stale_after_ms ?? 750);
  const systemStale = !system || now - system.received_at_unix_ms > (system?.stale_after_ms ?? 2000);
  const runEnded=Boolean(controlStatus && ['completed','failed'].includes(controlStatus.state) &&
    (controlStatus.run===vehicle?.run_id || controlStatus.run===system?.run_id));
  const workloads = useMemo(() => system?.workloads ?? [], [system]);
  const capture = () => {
    const rows: unknown[][] = [['received_at_iso','record_type','run_id','seq','process','pid','criticality','state','speed_mps','obstacle_gap_m','brake_active','cpu_util_pct','throughput_hz','exec_ms','release_delay_ms','ipc_rtt_ms','deadline_misses','policy','priority','event','event_reason','source_drops','reporter_or_queue_drops','sequence_gaps','event_seq','event_mono_ns','detection_ns','intervention_ns','recovery_ns']];
    for (const packet of packets) {
      const at = new Date(packet.received_at_unix_ms).toISOString();
      if (packet.type === 'vehicle') {
        rows.push([at,'vehicle',packet.run_id,packet.seq,'ds_plant','','critical','',
          packet.state.speed_mps,packet.state.distance_to_obstacle_m,packet.state.brake_active,
          '', '', '', '', '', '', '', '', '', '', packet.dropped, '', packet.sequence_gaps]);
      } else {
        const sup = packet.supervisor;
        rows.push([at,'supervisor',packet.run_id,packet.seq,'ds_guard','','critical',sup.contention,
          '', '', '', '', '', '', '', '', '', `${sup.mode}/${sup.enabled ? 'auto' : 'monitor'}`,
          '', sup.event, sup.reason, packet.dropped, packet.queue_dropped, packet.sequence_gaps,
          sup.event_seq, sup.event_mono_ns, sup.detection_latency_ns, sup.intervention_latency_ns, sup.recovery_latency_ns]);
        for (const w of packet.workloads) rows.push([at,'workload',packet.run_id,w.sample_seq,w.name,w.pid,
          w.criticality,w.state,'','','',w.throughput_hz?w.cpu_util_pct:'',w.throughput_hz||'',w.sample_seq?w.exec_ns/1e6:'',
          w.sample_seq?w.scheduling_delay_ns/1e6:'',w.ipc_rtt_ns?w.ipc_rtt_ns/1e6:'',w.sample_seq?w.deadline_misses_window:'',
          w.policy,w.priority,'','',w.source_dropped,w.reporter_dropped,packet.sequence_gaps]);
      }
    }
    for (const event of events) {
      const row: unknown[] = new Array(29).fill('');
      row[0] = new Date(event.time).toISOString(); row[1] = 'event';
      row[19] = event.title; row[20] = event.detail; rows.push(row);
    }
    const csv = rows.map(row => rows[0].map((_, i) => `"${String(row[i] ?? '').replaceAll('"', '""')}"`).join(',')).join('\r\n');
    const url = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));
    const link = document.createElement('a'); link.href = url; link.download = `deadlineshield-${new Date().toISOString().replaceAll(':','-')}.csv`; link.click(); URL.revokeObjectURL(url);
  };
  return <main className="app-shell">
    <header className="topbar"><div className="brand"><div className="brand-mark">DS</div><div><div className="brand-name">DEADLINESHIELD</div><div className="brand-sub">AUTOMOTIVE COMPUTE SUPERVISION</div></div></div>
      <div className="top-status"><span className={`connection ${connected ? 'up' : ''}`}><StatusDot tone={connected ? 'green' : 'muted'} />{connected ? 'BRIDGE CONNECTED' : 'BRIDGE DISCONNECTED'}</span><span className={vehicleStale ? 'state-stale' : 'state-live'}><StatusDot tone={vehicleStale ? 'amber' : 'green'} />VEHICLE {!vehicle ? 'AWAITING DATA' : vehicleStale ? 'STALE' : 'LIVE'}</span><span className={systemStale ? 'state-stale' : 'state-live'}><StatusDot tone={systemStale ? 'amber' : 'green'} />SYSTEM {!system ? 'AWAITING DATA' : systemStale ? 'STALE' : 'LIVE'}</span><button className="export-button" onClick={capture} disabled={!packets.length}>Export received data</button></div>
    </header>
    <Control onScenario={setScenarioPreview} onStatus={setControlStatus} onRun={(run,scenario) => setRunScenario(old =>
      Object.fromEntries([...Object.entries(old), [run,scenario]].slice(-32)))}/>
    <div className="run-summary" role="status">
      <strong>{runEnded ? (controlStatus?.state==='completed'?'Run ended cleanly':'Run failed') :
        vehicleStale && systemStale?'Waiting for fresh QNX measurements':'Experiment measurements arriving'}</strong>
      <span>{runEnded?'The scene and tables show the last recorded measurements.':
        'Compare the same Moving Obstacle scenario in A, B and C. Background pressure is identical in B and C.'}</span>
    </div>
    <div className="dashboard-grid">
      <VehiclePanel packet={vehicle} now={now} preview={scenarioPreview} scenarios={runScenario}
        samples={packets.slice(-450).filter((p):p is Extract<ReceivedPacket,{type:'vehicle'}> =>
          p.type==='vehicle' && p.run_id===vehicle?.run_id)}/>
      <Supervisor p={system} stale={systemStale||runEnded} events={events}/>
      <WorkloadTable workloads={workloads} stale={systemStale||runEnded}/>
      <Comparison/>
      <PerformancePanel workloads={workloads} series={series}/>
      <EventPanel events={events}/>
    </div>
    <footer>System {system?.run_id??'—'} · {formatAgo(system?.received_at_unix_ms,now)} · queue drops {system?.queue_dropped??'—'} · UDP gaps {system?.sequence_gaps??'—'} · exporter drops {system?.dropped??'—'} {vehicle&&system&&vehicle.run_id!==system.run_id?' · Different vehicle and system runs':''}</footer>
  </main>;
}
export default App;
