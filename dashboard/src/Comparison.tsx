import {useState} from 'react';

type Row={run:string;workload:string;p95:number;misses:number;throughput:number;drops:number};
export default function Comparison(){
  const [rows,setRows]=useState<Row[]>([]);
  const [error,setError]=useState('');
  const [task,setTask]=useState('ds_brake');
  async function load(file:File|undefined){
    if(!file)return;
    try{
      if(file.size>2e6)throw new Error('Choose comparison.csv under 2 MB.');
      const lines=(await file.text()).trim().split(/\r?\n/);
      const headers=lines.shift()?.split(',')??[];
      const fields=['run','workload','p95_delay_ns','misses','task_throughput_hz','dropped'];
      const indices=fields.map(name=>headers.indexOf(name));
      if(indices.includes(-1))throw new Error('Choose comparison.csv produced by tools/compare_qnx.py.');
      const seen=new Set<string>();
      const parsed=lines.map(line=>{
        const cells=line.split(',');
        const [run,workload,...values]=indices.map(i=>cells[i]);
        const numbers=values.map(Number);
        const identity=run+'/'+workload;
        if(!/^[ABC]-[a-zA-Z0-9._-]+$/.test(run)||!/^ds_[a-z_]+$/.test(workload)||
          values.some(v=>v===undefined||v==='')||numbers.some(n=>!Number.isFinite(n)||n<0)||seen.has(identity))
          throw new Error('Invalid or duplicate experiment row.');
        seen.add(identity);
        return {run,workload,p95:numbers[0]/1e6,misses:numbers[1],throughput:numbers[2],drops:numbers[3]};
      });
      if(!parsed.length)throw new Error('The comparison has no recorded rows.');
      setRows(parsed);setError('');
    }catch(e){setRows([]);setError(e instanceof Error?e.message:'Could not read comparison.');}
  }
  const mean=(values:number[])=>values.reduce((a,b)=>a+b,0)/values.length;
  return <section className="comparison-panel">
    <h2>Experiment comparison <small>Recorded QNX cycle data</small></h2>
    <div className="comparison-actions">
      <label>Import comparison.csv<input type="file" accept=".csv" onChange={e=>void load(e.target.files?.[0])}/></label>
      <label>Critical task<select value={task} onChange={e=>setTask(e.target.value)}>
        {['ds_brake','ds_plant','ds_stability','ds_guard'].map(name=><option key={name}>{name}</option>)}
      </select></label>
    </div>
    {error?<p role="alert" className="red">{error}</p>:!rows.length?
      <p>Run tools/compare_qnx.py on the verified VM, then import its comparison.csv to compare recorded A/B/C results.</p>:
      <div className="scroll"><table><thead><tr><th>Experiment</th><th>Runs</th><th>Mean P95 delay · ms</th><th>Misses / run</th><th>Load cycles / s</th><th>Drops</th></tr></thead>
        <tbody>{(['A','B','C'] as const).map(mode=>{
          const group=rows.filter(r=>r.run.startsWith(mode+'-')&&r.workload===task);
          const load=rows.filter(r=>r.run.startsWith(mode+'-')&&r.workload==='ds_inject');
          return <tr key={mode}><td>{mode==='A'?'A · Baseline':mode==='B'?'B · Unprotected load':'C · Protected load'}</td>
            <td>{group.length}</td><td>{group.length?mean(group.map(r=>r.p95)).toFixed(3):'—'}</td>
            <td>{group.length?mean(group.map(r=>r.misses)).toFixed(1):'—'}</td>
            <td>{load.length?mean(load.map(r=>r.throughput)).toFixed(1):'—'}</td>
            <td>{group.length?group.reduce((n,r)=>n+r.drops,0):'—'}</td></tr>;
        })}</tbody></table></div>}
    <small>P95 is computed per run from recorded task cycles, then averaged here. Misses exclude dropped records. Workload throughput exposes the cost of intervention. Compare variability.csv before drawing a conclusion.</small>
  </section>;
}
