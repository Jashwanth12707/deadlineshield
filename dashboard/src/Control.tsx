import { useEffect, useRef, useState } from 'react';

const scenarios='NORMAL LANE_CHANGE SLALOM EMERGENCY_BRAKE BRAKE_AND_TURN MOVING_OBSTACLE STEERING_DISTURBANCE TIRE_BLOWOUT POTHOLE SENSOR_NOISE SENSOR_FAILURE FRICTION_DROP OBSTACLE_AVOIDANCE'.split(' ');
type Ack={state:string;run:string;id:string;result:string};
export default function Control({onScenario,onRun,onStatus}:{
  onScenario:(scenario:string)=>void;
  onRun:(run:string,scenario:string)=>void;
  onStatus:(status:{run:string;state:string}|undefined)=>void;
}){
  const [mode,setMode]=useState('A'), [scenario,setScenario]=useState('MOVING_OBSTACLE');
  const [duration,setDuration]=useState(60), [work,setWork]=useState('inject');
  const [ack,setAck]=useState<Ack>(), [note,setNote]=useState(''), [pending,setPending]=useState('');
  const [error,setError]=useState('');
  const lock=useRef(false);
  async function request(action:string){
    if(lock.current){if(action!=='status')setNote('Status check pending · retry');return;}
    lock.current=true;
    const poll=action==='status';
    if(!poll){setPending(action);setNote('');}
    const data=action==='start'?{action,mode,scenario,duration}:poll||action==='stop'?{action}:{action,workload:work};
    try{
      const res=await fetch('/api/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data),signal:AbortSignal.timeout(51000)});
      const a=await res.json();
      if(!a.id)throw new Error(res.status===404?'Receive only':a.error||'No acknowledgement');
      setError('');setAck(a);
      onStatus({run:a.run,state:a.state});
      if(action==='start' && res.ok && a.result==='ok' && a.run!=='-') onRun(a.run,scenario);
      if(!poll)setNote(action+' · '+a.result+' · '+a.id.slice(-6));
    }catch(e){
      setAck(undefined);setError(e instanceof Error?e.message:'Unavailable');
      onStatus(undefined);
      if(!poll)setNote(action+' · unconfirmed');
    }finally{lock.current=false;setPending('');}
  }
  useEffect(()=>{void request('status');const id=setInterval(()=>void request('status'),3000);return()=>clearInterval(id)},[]);
  const active=ack?.state==='running';
  const disabled=!!pending||!ack;
  return <section className="controls">
    <div><label>Experiment</label><select aria-label="Experiment" value={mode} onChange={e=>setMode(e.target.value)}>
      <option value="A">A · Baseline</option><option value="B">B · Contention</option><option value="C">C · Protected</option></select></div>
    <div><label>Scenario</label><select aria-label="Scenario" value={scenario} onChange={e=>{setScenario(e.target.value);onScenario(e.target.value)}}>
      {scenarios.map(s=><option value={s} key={s}>{s.replaceAll('_',' ').toLowerCase()}</option>)}</select></div>
    <div><label>Seconds</label><input aria-label="Seconds" type="number" min="1" max="3600" value={duration||''} onChange={e=>setDuration(+e.target.value)}/></div>
    <button className="start" disabled={disabled||active||ack?.state==='stopping'||duration<1||duration>3600||!Number.isInteger(duration)} onClick={()=>request('start')}>Start</button>
    <button disabled={disabled||!active} onClick={()=>request('stop')}>Stop</button>
    <div><label>Optional load</label><select aria-label="Optional workload" value={work} onChange={e=>setWork(e.target.value)}>{['inject','infotainment','task'].map(w=><option key={w}>{w}</option>)}</select></div>
    <button disabled={disabled||!active} onClick={()=>request('enable')}>Enable</button>
    <button disabled={disabled||!active} onClick={()=>request('disable')}>Stop load</button>
    <output aria-live="polite">{pending?'Requested · '+pending:error||('QNX · '+(ack?.state??'checking'))}<small>{ack?.run!=='-'&&ack?.run} {note}</small></output>
  </section>
}
