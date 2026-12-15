import dgram from 'node:dgram';
import { createHmac, randomBytes, timingSafeEqual } from 'node:crypto';
import { isIPv4 } from 'node:net';

const scenarios = 'NORMAL LANE_CHANGE SLALOM EMERGENCY_BRAKE BRAKE_AND_TURN MOVING_OBSTACLE STEERING_DISTURBANCE TIRE_BLOWOUT POTHOLE SENSOR_NOISE SENSOR_FAILURE FRICTION_DROP OBSTACLE_AVOIDANCE'.split(' ');
export function encode(c) {
  if (!c || typeof c !== 'object') return null;
  const fields = Object.keys(c).sort().join(',');
  if (fields === 'action' && ['status','stop'].includes(c.action)) return c.action;
  if (fields === 'action,duration,mode,scenario' && c.action==='start' &&
      ['A','B','C'].includes(c.mode) && scenarios.includes(c.scenario) &&
      Number.isInteger(c.duration) && c.duration>=1 && c.duration<=3600)
    return ['start',c.mode,c.scenario,c.duration].join(' ');
  if (fields === 'action,workload' && ['enable','disable'].includes(c.action)) {
    const i = ['inject','infotainment','task'].indexOf(c.workload);
    if (i>=0) return 'work '+(i+(c.action==='disable'?3:0));
  }
  return null;
}

export function exchange(host,key,cmd,port=5006,timeout=3000) {
  const id = randomBytes(8).toString('hex');
  const sign = s => createHmac('sha256',key).update(s).digest('hex');
  const body = id+' '+cmd;
  const packet = sign(body)+' '+body;
  return new Promise((resolve,reject)=>{
    const socket = dgram.createSocket('udp4');
    let retry, done=false;
    function finish(value) {
      if(done) return;
      done=true;
      clearInterval(retry);
      clearTimeout(timer);
      socket.close();
      if(value) resolve(value);
      else reject(new Error('No verified QNX acknowledgement. Outcome unknown.'));
    }
    const timer=setTimeout(()=>finish(),timeout);
    socket.on('error',()=>finish());
    socket.on('message',buf=>{
      const [mac,tag,reply,result,state,run,nonce,...extra]=buf.toString().split(' ');
      if(extra.length || tag!=='ack' || reply!==id || !/^[0-9a-f]{64}$/.test(mac) ||
        !timingSafeEqual(Buffer.from(mac),Buffer.from(sign(buf.subarray(65)))) ||
        !/^[a-z_]+$/.test(result) || !['idle','running','completed','failed','stopping'].includes(state) ||
        !/^[A-Za-z0-9._-]{1,32}$/.test(run) || !/^[a-f0-9]{32}$/.test(nonce)) return;
      finish({id,result,state,run,nonce});
    });
    socket.connect(port,host,()=>{
      if(done) return;
      socket.send(packet);
      retry=setInterval(()=>socket.send(packet),800);
    });
  });
}
let busy=false;
export async function control(req,res) {
  function send(code,data) {
    res.writeHead(code,{'Content-Type':'application/json','Cache-Control':'no-store'});
    res.end(JSON.stringify(data));
  }
  const host=process.env.DS_QNX_CONTROL_HOST, key=process.env.DS_CONTROL_KEY;
  if(!isIPv4(host) || !/^[a-f0-9]{64}$/.test(key??'')) return send(503,{error:'Control configuration missing'});
  if(req.method!=='POST' || !/^127\.0\.0\.1:(5173|5174|4173)$/.test(req.headers.host) ||
     req.headers.origin!=='http://'+req.headers.host || req.headers['content-type']!=='application/json')
    return send(403,{error:'Local dashboard only'});
  let cmd;
  try {
    let raw='';
    for await(const chunk of req) {
      raw+=chunk;
      if(raw.length>512) return send(413,{error:'Request too large'});
    }
    cmd=encode(JSON.parse(raw));
  } catch {}
  if(!cmd) return send(400,{error:'Invalid operation'});
  if(busy) return send(409,{error:'Operation pending'});
  busy=true;
  try {
    let ack=await exchange(host,key,'status');
    if(cmd!=='status') ack=await exchange(host,key,ack.nonce+' '+cmd,5006,46000);
    const {nonce,...publicAck}=ack;
    send(ack.result==='ok'?200:409,publicAck);
  } catch(e) { send(504,{error:e.message}); }
  finally {busy=false;}
}
