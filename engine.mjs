/* AVR8js ATmega328P subset + external LABSI model. See README for limits. */
import {CPU,avrInstruction,AVRIOPort,portBConfig,portCConfig,portDConfig,AVRTimer,timer0Config,timer1Config,timer2Config,AVRUSART,usart0Config} from './avr8js.mjs';
const HZ=16000000, STEP=80000, MM_EDGE=Math.PI*60/40;
function readHex(hex){const p=new Uint16Array(0x4000);p.fill(0xffff);const b=new Uint8Array(p.buffer);let upper=0,end=false;for(const line of hex.trim().split(/\r?\n/)){if(!line.startsWith(':'))throw Error('HEX inválido');const bytes=line.slice(1).match(/../g)?.map(x=>parseInt(x,16));if(!bytes||bytes.some(Number.isNaN)||bytes.length!==bytes[0]+5||bytes.reduce((a,c)=>a+c,0)%256)throw Error('HEX inválido ou checksum incorreto');const n=bytes[0],addr=(bytes[1]<<8)|bytes[2],type=bytes[3];if(type===0){if(upper+addr+n>b.length)throw Error('HEX excede 32 KB');b.set(bytes.slice(4,4+n),upper+addr)}else if(type===1)end=true;else if(type===4)upper=((bytes[4]<<8)|bytes[5])*65536;else if(type===2)upper=((bytes[4]<<8)|bytes[5])*16;}if(!end)throw Error('HEX sem fim');return p}
function ray(x,y,dx,dy,walls){let best=Infinity;for(const [x1,y1,x2,y2] of walls){let ex=x2-x1,ey=y2-y1,den=dx*ey-dy*ex;if(Math.abs(den)<1e-9)continue;let t=((x1-x)*ey-(y1-y)*ex)/den,u=((x1-x)*dy-(y1-y)*dx)/den;if(t>=0&&u>=0&&u<=1)best=Math.min(best,t)}return best}
const distancePointSegment=(x,y,[x1,y1,x2,y2])=>{let dx=x2-x1,dy=y2-y1,t=Math.max(0,Math.min(1,((x-x1)*dx+(y-y1)*dy)/(dx*dx+dy*dy)));return Math.hypot(x-x1-t*dx,y-y1-t*dy)};
function crossing(a,b,c,d){let cross=(p,q,r)=>(q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0]),on=(p,q,r)=>q[0]>=Math.min(p[0],r[0])-1e-9&&q[0]<=Math.max(p[0],r[0])+1e-9&&q[1]>=Math.min(p[1],r[1])-1e-9&&q[1]<=Math.max(p[1],r[1])+1e-9;let x=cross(a,b,c),y=cross(a,b,d),z=cross(c,d,a),w=cross(c,d,b);return (x*y<0&&z*w<0)||(!x&&on(a,c,b))||(!y&&on(a,d,b))||(!z&&on(c,a,d))||(!w&&on(c,b,d))}
function clearance(corners,walls){let min=Infinity,hit=false;for(const s of walls){for(let i=0;i<4;i++){const a=corners[i],b=corners[(i+1)%4];if(crossing(a,b,[s[0],s[1]],[s[2],s[3]]))hit=true;min=Math.min(min,distancePointSegment(a[0],a[1],s),distancePointSegment(s[0],s[1],[...a,...b]),distancePointSegment(s[2],s[3],[...a,...b]));}}return hit?0:min}
export class Model{
 constructor(hex,opts={}){this.opts=opts;this.cpu=new CPU(readHex(hex));this.b=new AVRIOPort(this.cpu,portBConfig);this.c=new AVRIOPort(this.cpu,portCConfig);this.d=new AVRIOPort(this.cpu,portDConfig);this.timers=[new AVRTimer(this.cpu,timer0Config),new AVRTimer(this.cpu,timer1Config),new AVRTimer(this.cpu,timer2Config)];this.serial='';let us=new AVRUSART(this.cpu,usart0Config,HZ);us.UDRE.constant=true;us.onByteTransmit=v=>{this.serial=(this.serial+String.fromCharCode(v)).slice(-4000)};this.us=us;this.walls=[[0,0,2400,0],[0,700,2400,700]];if(opts.obstacle!==false)this.walls.push([Number(opts.obstacleX)||1400,0,Number(opts.obstacleX)||1400,700]);this.x=220;this.y=Number(opts.startY)||190;this.a=0;this.v=[0,0];this.encoder=[0,0];this.encoderPos=[0,0];this.level=[true,true];this.b.setPin(2,true);this.d.setPin(2,true);this.cy=0;this.pwmArea=[0,0];this.lastOutCycle=0;this.outputC=0;this.outputD=0;this.trigger=false;this.measures=[0,0,0];this.min=Infinity;this.collided=false;this.trail=[];this.b.addListener((v)=>{let on=!!(v&1);if(on&&!this.trigger)this.ping();this.trigger=on});this.c.addListener(v=>{this.integrateOut();this.outputC=v});this.d.addListener(v=>{this.integrateOut();this.outputD=v});this.trail.push([this.x,this.y]);}
 integrateOut(){let dt=this.cpu.cycles-this.lastOutCycle;if(this.outputD&8){this.pwmArea[0]+=dt*((this.outputC&1?1:0)-(this.outputC&2?1:0));this.pwmArea[1]+=dt*((this.outputC&4?1:0)-(this.outputC&8?1:0))}this.lastOutCycle=this.cpu.cycles}
 ping(){const ca=Math.cos(this.a),sa=Math.sin(this.a),loc=[[180,0,0],[140,-70,-Math.PI/2],[140,70,Math.PI/2]];loc.forEach(([lx,ly,ang],i)=>{let x=this.x+lx*ca-ly*sa,y=this.y+lx*sa+ly*ca;let dist=ray(x,y,Math.cos(this.a+ang),Math.sin(this.a+ang),this.walls);this.measures[i]=Number.isFinite(dist)?dist:null;if(this.opts.failFront&&i===0){this.measures[i]='falha';return;}let dur=Number.isFinite(dist)&&dist<=4000?Math.max(20,dist)*2/343000:0.030;let pin=[3,1,5][i];this.cpu.addClockEvent(()=>this.b.setPin(pin,true),1600);this.cpu.addClockEvent(()=>this.b.setPin(pin,false),1600+Math.round(dur*HZ));});}
 corners(){let c=Math.cos(this.a),s=Math.sin(this.a);return [[180,-80],[180,80],[-60,80],[-60,-80]].map(([x,y])=>[this.x+x*c-y*s,this.y+x*s+y*c])}
 advance(){if(this.collided)return;const end=this.cpu.cycles+STEP;while(this.cpu.cycles<end){avrInstruction(this.cpu);this.cpu.tick()}this.integrateOut();const dt=(this.cpu.cycles-this.cy)/HZ;this.cy=this.cpu.cycles;let pwm=this.pwmArea.map(v=>v/(dt*HZ));this.pwmArea=[0,0];this.pwm=pwm;for(let i=0;i<2;i++){let p=pwm[i],target=Math.sign(p)*Math.max(0,Math.abs(p)-.18)*600*(i?0.98:1);this.v[i]+=(target-this.v[i])*(1-Math.exp(-dt/.10));let travel=this.v[i]*dt;this.encoderPos[i]+=Math.abs(travel);while(this.encoderPos[i]>=MM_EDGE){this.encoderPos[i]-=MM_EDGE;this.level[i]=!this.level[i];(i?this.b:this.d).setPin(2,this.level[i]);this.encoder[i]++}}let v=(this.v[0]+this.v[1])/2,omega=(this.v[0]-this.v[1])/130;this.a+=omega*dt;this.x+=v*Math.cos(this.a)*dt;this.y+=v*Math.sin(this.a)*dt;let gap=clearance(this.corners(),this.walls);this.min=Math.min(this.min,gap);if(gap<=.01)this.collided=true;if(!this.trail.length||Math.hypot(this.x-this.trail.at(-1)[0],this.y-this.trail.at(-1)[1])>5){this.trail.push([this.x,this.y]);if(this.trail.length>600)this.trail.shift()}}
 state(){return {time:this.cpu.cycles/HZ,x:this.x,y:this.y,a:this.a,v:this.v,pwm:this.pwm||[0,0],encoder:this.encoder,measures:this.measures,min:Number.isFinite(this.min)?this.min:null,collided:this.collided,serial:this.serial,walls:this.walls,trail:this.trail,outputs:this.outputD,cycles:this.cpu.cycles}}
}
if(typeof self!=='undefined'&&typeof self.postMessage==='function'){
 let model=null,running=false,speed=.5,lastWall=0,target=0,lastDisplay=0,timer=null;
 const publish=()=>{lastDisplay=performance.now();self.postMessage({type:'state',state:model.state()})};
 function loop(){
  timer=null;if(!running||!model)return;
  const now=performance.now(),elapsed=Math.min((now-lastWall)/1000,.1);lastWall=now;
  // Pace existing fixed-cycle model steps against real time; never change HZ or STEP.
  target=Math.min(target+elapsed*speed,model.cpu.cycles/HZ+.2);
  const deadline=performance.now()+35;
  while(model.cpu.cycles/HZ<target&&!model.collided&&performance.now()<deadline)model.advance();
  if(model.collided){running=false;publish();return}
  if(now-lastDisplay>=250)publish();
  timer=setTimeout(loop,5);
 }
 function begin(){lastWall=performance.now();target=model.cpu.cycles/HZ;running=true;if(timer!==null)clearTimeout(timer);loop()}
 self.onmessage=e=>{try{const m=e.data;
  if(m.type==='start'){if(timer!==null)clearTimeout(timer);model=new Model(m.hex,m.opts);speed=m.speed===1?1:.5;publish();begin()}
  else if(m.type==='pause'&&running){running=false;if(timer!==null)clearTimeout(timer);timer=null;publish()}
  else if(m.type==='resume'&&!running&&model&&!model.collided)begin();
  else if(m.type==='speed'){speed=m.speed===1?1:.5;if(model){target=model.cpu.cycles/HZ;lastWall=performance.now()}}
  else if(m.type==='step'&&model&&!running){for(let i=0;i<20&&!model.collided;i++)model.advance();publish()}
 }catch(err){running=false;if(timer!==null)clearTimeout(timer);timer=null;self.postMessage({type:'error',error:String(err.stack||err)})}};
}
