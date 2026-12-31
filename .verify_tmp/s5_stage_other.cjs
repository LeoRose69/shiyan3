// 仅供以 -DS5_LOCAL_DEMO 编译的本机演示版；不接收外部服务器地址。
const assert = require('node:assert/strict');
const base = 'http://127.0.0.1:18237';
const sleep = ms => new Promise(resolve=>setTimeout(resolve, ms));
async function state() {
  const s = await (await fetch(base+'/status',{redirect:'error'})).json();
  assert.equal(s.demo,true);
  return s;
}
async function post(path, body, ok=true) {
  await state();
  const result = await (await fetch(base+path,{method:'POST',redirect:'error',
    headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})).json();
  assert.equal(result.ok,ok,JSON.stringify(result));
  return result;
}
async function waitFor(f,ms=30000) {
  const deadline = Date.now()+ms;
  while (Date.now()<deadline) {
    const s = await state();
    if (f(s)) return s;
    await sleep(60);
  }
  throw Error('timeout '+JSON.stringify(await state()));
}
async function move(path, body) {
  await post(path,body);
  await sleep(150);
  const s = await waitFor(s=>!s.busy&&!s.moving);
  assert(!s.last_error,s.last_error);
  console.log(path, s.joints, s.tool_xyz, s.tool_rpy);
  return s;
}
function near(a,b,tol=0.003) {
  assert(Math.abs(a-b)<tol, a+' vs '+b);
}
(async()=>{
  const home=[0,0,90,0,-90,0];
  const first=await state();
  assert.equal(first.ethercat,null);
  assert.equal(first.actual_inc,null);
  assert(!first.busy&&!first.moving);
  const {pose}=await post('/fk',{joints:home});
  console.log('home FK',pose);
  near(pose[0],0.494,0.00001);
  near(pose[2],0.2585,0.00001);
  await post('/ik',{pose:[20,0,0,0,0,0]},false);
  await post('/movej',{joints:[0,0,0,0,null,0]},false);
  await post('/movej',{joints:[...home,2]},false);
  await post('/movel',{x:1,y:1,z:1,yaw:0},false);
  await post('/jog',{joint:0,delta:1},false);
  await post('/jog',{joint:7,delta:1},false);
  await post('/jog',{joint:1,delta:11},false);
  await post('/cartjog',{axis:'x',delta:101},false);
  await post('/cartjog',{axis:'yaw',delta:31},false);
  assert.equal((await state()).powered,first.powered);
  console.log('preview and validation passed');
  await move('/movej',{joints:home,speed:30});
  const goal=[2,0,90,0,-90,0];
  const target=(await post('/fk',{joints:goal})).pose;
  const back=await post('/ik',{pose:target});
  goal.forEach((v,i)=>near(back.joints[i],v));
  let s=await move('/movel',{joints:goal,speed:20});
  near(s.joints[0],2);
  s=await move('/movej',{pose,speed:20});
  near(s.joints[0],0);
  s=await move('/cartjog',{axis:'x',delta:5,speed:20});
  near(s.tool_xyz[0],0.499,0.0002);
  const pitch=s.tool_rpy[1];
  s=await move('/cartjog',{axis:'pitch',delta:1,speed:20});
  near(s.tool_rpy[1]-pitch,Math.PI/180,0.0002);
  const q=s.joints.slice();
  s=await move('/jog',{joint:6,delta:0.5,speed:20});
  near(s.joints[5]-q[5],0.5);
  await post('/movej',{pose:[4,0,0,0,0,0],speed:20});
  await waitFor(s=>s.last_error.includes('逆解')&&!s.moving);
  assert.deepEqual((await state()).joints,s.joints);
  await post('/movej',{joints:[50,0,90,0,-90,0],speed:10});
  await waitFor(s=>s.moving && s.joints[0]>1);
  await post('/jog',{joint:2,delta:5});
  await post('/stop',{});
  const stopped=await waitFor(s=>!s.moving&&!s.busy,1500);
  assert(stopped.joints[0]<49);
  await sleep(350);
  assert.deepEqual((await state()).joints,stopped.joints);
  console.log('stop passed', stopped.joints);
  await move('/movej',{joints:home,speed:20});
  await post('/power',{on:false});
  await waitFor(s=>!s.powered);
  console.log('PASS');
})().catch(e=>{console.error(e);process.exitCode=1});

