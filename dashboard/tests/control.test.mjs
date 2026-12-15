import test from 'node:test';
import assert from 'node:assert/strict';
import dgram from 'node:dgram';
import { once } from 'node:events';
import { createHmac } from 'node:crypto';
import { control, encode, exchange } from '../control.mjs';
import http from 'node:http';

test('HTTP rejects foreign origins and invalid actions, forwards signed status and start',async t=>{
  const peer=dgram.createSocket('udp4');
  const key='c'.repeat(64),nonce='1'.repeat(32);
  const sign=s=>createHmac('sha256',key).update(s).digest('hex');
  const calls=[];
  peer.bind(5006,'127.0.0.1');
  await once(peer,'listening');
  t.after(()=>peer.close());
  const env={...process.env};
  t.after(()=>{process.env=env;});
  process.env.DS_QNX_CONTROL_HOST='127.0.0.1';
  process.env.DS_CONTROL_KEY=key;
  peer.on('message',(buf,from)=>{
    const [mac,id,...args]=buf.toString().split(' ');
    assert.equal(sign(buf.subarray(65)),mac);
    calls.push(args.join(' '));
    const body='ack '+id+' ok '+(args[0]==='status'?'idle -':'running B-'+id)+' '+nonce;
    peer.send(sign(body)+' '+body,from.port,from.address);
  });
  const server=http.createServer(control);
  server.listen(0,'127.0.0.1');
  await once(server,'listening');
  t.after(()=>server.close());
  const post=(body,origin='http://127.0.0.1:5173')=>new Promise((resolve,reject)=>{
    const req=http.request({host:'127.0.0.1',port:server.address().port,method:'POST',path:'/api/control',
      headers:{host:'127.0.0.1:5173',origin,'content-type':'application/json'}},res=>{
      let raw='';
      res.on('data',b=>raw+=b);
      res.on('end',()=>resolve({code:res.statusCode,...JSON.parse(raw)}));
    });
    req.on('error',reject);
    req.end(JSON.stringify(body));
  });
  assert.equal((await post({action:'stop'},'https://example.org')).code,403);
  assert.equal((await post({action:'disable',workload:'brake'})).code,400);
  assert.deepEqual(calls,[]);
  const ack=await post({action:'start',mode:'B',scenario:'NORMAL',duration:60});
  assert.equal(ack.state,'running');
  assert.equal(ack.nonce,undefined);
  assert.deepEqual(calls,['status',nonce+' start B NORMAL 60']);
});

test('strict presets, duration bounds and optional-only actions',()=>{
  for(const mode of ['A','B','C']) {
    const c={action:'start',mode,scenario:'NORMAL',duration:60};
    assert.equal(encode(c),'start '+mode+' NORMAL 60');
    for(const patch of [{mode:'D'},{duration:0},{duration:3601},{duration:2.5},
      {scenario:'NORMAL --inject'},{cmd:'anything'}]) assert.equal(encode({...c,...patch}),null);
  }
  assert.equal(encode({action:'disable',workload:'plant'}),null);
  assert.equal(encode({action:'enable',workload:'inject'}),'work 0');
  assert.equal(encode({action:'disable',workload:'task'}),'work 5');
});

test('invalid MAC and ID ignored, lost ACK retries identical packet, timeout stays unknown',async t=>{
  const peer=dgram.createSocket('udp4'),key='a'.repeat(64);
  peer.bind(0,'127.0.0.1');
  await once(peer,'listening');
  t.after(()=>peer.close());
  const sign=body=>createHmac('sha256',key).update(body).digest('hex');
  const seen=[];
  peer.on('message',(buf,remote)=>{
    const [mac,id,action]=buf.toString().split(' ');
    assert.equal(mac,sign(buf.subarray(65)));
    if(action!=='status')return;
    seen.push(buf.toString());
    const reply='ack '+id+' ok idle - '+'b'.repeat(32);
    const wrong=reply.replace(id,'invalid');
    const send=s=>peer.send(s,remote.port,remote.address);
    if(seen.length===1){send(sign(wrong)+' '+wrong);send('0'.repeat(64)+' '+reply);}
    else send(sign(reply)+' '+reply);
  });
  const call=(msg,ms)=>exchange('127.0.0.1',key,msg,peer.address().port,ms);
  assert.equal((await call('status',2500)).state,'idle');
  assert.equal(seen.length,2);
  assert.equal(seen[0],seen[1]);
  await assert.rejects(call('stop',200),/unknown/);
});

test('VM only: reject invalid operation, replay one START, check all samples and stop',
 {skip:process.env.DS_VM_TEST!=='1'},async()=>{
  const host=process.env.DS_QNX_CONTROL_HOST,key=process.env.DS_CONTROL_KEY;
  const call=cmd=>exchange(host,key,cmd,5006,47000);
  const status=await call('status');
  assert.ok(['idle','completed','failed'].includes(status.state));
  const bad=await call(status.nonce+' work 7');
  assert.equal(bad.result,'invalid');
  const cmd=bad.nonce+' start A NORMAL 60';
  const started=await call(cmd);
  assert.equal(started.state,'running');
  try {
    const replay=await call(cmd);
    assert.equal(replay.result,'expired');
    assert.equal(replay.run,started.run);
    const enable=await call(started.nonce+' work 0');
    assert.equal(enable.result,'ok');
    assert.equal((await call(enable.nonce+' work 3')).result,'ok');
  } finally {
    const current=await call('status');
    if(current.run===started.run) assert.equal((await call(current.nonce+' stop')).state,'completed');
  }
});
