// Captures real telemetry through the existing local bridge. Run on an idle service.
import {mkdir,writeFile,open} from 'node:fs/promises';
import {join} from 'node:path';
import {setTimeout as delay} from 'node:timers/promises';

const base='http://127.0.0.1:5174';
const repeats=Number(process.argv[2]??3);
if(!Number.isInteger(repeats)||repeats<1||repeats>20)throw new Error('Repeat count must be 1..20');
const output=join('build','bridge-trials-'+new Date().toISOString().replaceAll(':','-'));
await mkdir(output,{recursive:true});
console.log(output);
async function control(command){
  const response=await fetch(base+'/api/control',{method:'POST',
    headers:{Origin:base,'Content-Type':'application/json'},body:JSON.stringify(command),
    signal:AbortSignal.timeout(51000)});
  const ack=await response.json();
  if(!response.ok||ack.result!=='ok')throw new Error(JSON.stringify(ack));
  return ack;
}
const initial=await control({action:'status'});
if(!['idle','completed','failed'].includes(initial.state))throw new Error('An experiment is already active');
await writeFile(join(output,'configuration.json'),JSON.stringify({
  scenario:'MOVING_OBSTACLE',friction:.65,duration_s:60,repeats,
  installedBuildHashes:'unverified: SSH authentication unavailable',
  measurement:'Received UDP snapshots. Sampled misses are sliding-window counts. Not complete cycle counts.',
  initial
},null,2));
const abort=new AbortController();
const stream=await fetch(base+'/api/events',{signal:abort.signal});
if(!stream.ok||!stream.body)throw new Error('SSE unavailable');
let current,packets=[];
const received=(async()=>{
  const reader=stream.body.getReader();
  const decoder=new TextDecoder();
  let pending='';
  try{
    while(true){
      const {value,done}=await reader.read();
      if(done)break;
      pending+=decoder.decode(value,{stream:true});
      let index;
      while((index=pending.indexOf('\n\n'))>=0){
        const frame=pending.slice(0,index);pending=pending.slice(index+2);
        if(!frame.startsWith('data: '))continue;
        const packet=JSON.parse(frame.slice(6));
        if(current&&packet.run_id===current)packets.push(packet);
      }
    }
  }catch(error){if(!abort.signal.aborted)throw error}
})();
const summaries=[];
let ownedRun;
try{
  for(let repeat=0;repeat<repeats;repeat++){
    const modes='ABC'.slice(repeat%3)+'ABC'.slice(0,repeat%3);
    for(const mode of modes){
      const before=await fetch(base+'/api/health').then(r=>r.json());
      packets=[];
      const command={action:'start',mode,scenario:'MOVING_OBSTACLE',duration:60};
      const ack=await control(command);
      ownedRun=ack.run;current=ack.run;
      const folder=join(output,ack.run);await mkdir(folder);
      await writeFile(join(folder,'command.json'),JSON.stringify({command,ack,before},null,2));
      console.log('START',repeat+1,mode,ack.run);
      let status=ack;
      const end=Date.now()+80000;
      while(status.state==='running'&&Date.now()<end){
        await delay(1000);status=await control({action:'status'});
        if(status.run!==ack.run)throw new Error('Run ownership changed');
      }
      const after=await fetch(base+'/api/health').then(r=>r.json());
      await writeFile(join(folder,'telemetry.ndjson'),packets.map(p=>JSON.stringify(p)).join('\n')+'\n');
      await writeFile(join(folder,'completion.json'),JSON.stringify({status,after},null,2));
      if(status.state!=='completed')throw new Error('Run did not complete cleanly: '+JSON.stringify(status));
      const systems=packets.filter(p=>p.type==='system');
      const vehicles=packets.filter(p=>p.type==='vehicle');
      for(const name of ['ds_plant','ds_brake','ds_stability','ds_guard','ds_telemetry','ds_inject','ds_infotainment']){
        const seen=new Set();
        const samples=systems.flatMap(p=>p.workloads.filter(w=>w.name===name&&w.sample_seq>0)
          .filter(w=>{const key=w.pid+'/'+w.sample_seq;if(seen.has(key))return false;seen.add(key);return true}));
        if(!samples.length)continue;
        const delays=samples.map(w=>w.scheduling_delay_ns/1e6).sort((a,b)=>a-b);
        summaries.push({mode,run:ack.run,workload:name,received_samples:samples.length,
          sampled_p95_delay_ms:delays[Math.ceil(.95*delays.length)-1],
          largest_received_miss_window:Math.max(...samples.map(w=>w.deadline_misses_window)),
          source_dropped:Math.max(...samples.map(w=>w.source_dropped)),
          reporter_dropped:Math.max(...samples.map(w=>w.reporter_dropped))});
      }
      const core=['ds_plant','ds_brake','ds_stability','ds_guard','ds_telemetry'];
      if(core.some(name=>!summaries.some(r=>r.run===ack.run&&r.workload===name)))
        throw new Error('Missing measured core workload');
      if(!vehicles.length)throw new Error('No vehicle packets');
      await writeFile(join(output,'sampled-summary.json'),JSON.stringify(summaries,null,2));
      console.log('COMPLETE',ack.run,'vehicle',vehicles.length,'system',systems.length,
        'paused workloads', [...new Set(systems.flatMap(p=>p.workloads.filter(w=>w.state==='paused').map(w=>w.name)))].join(',')||'none');
      current=undefined;ownedRun=undefined;
    }
  }
}finally{
  if(ownedRun){
    const status=await control({action:'status'}).catch(()=>undefined);
    if(status?.run===ownedRun&&status.state==='running')await control({action:'stop'}).catch(()=>{});
  }
  abort.abort();await received;
}
console.log('FINISHED',output);
