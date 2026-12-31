// 仅供以 -DS5_LOCAL_DEMO 编译的本机演示版；不接收外部服务器地址。
const assert = require('node:assert/strict');
const base = 'http://127.0.0.1:18237';
const sleep = ms => new Promise(resolve=>setTimeout(resolve, ms));
async function state() {
  const s = await (await fetch(base+'/status',{redirect:'error'})).json();
  assert.equal(s.demo,true); assert.equal(s.draw_trace_version,2); assert.equal(s.ethercat,null);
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

function body(s){
  return {source:"demo", revision:s.check_revision, preview_us:s.check_sample_us, start_joints:s.joints,start_xyz:s.tool_xyz};
}
(async()=>{
  const path="/draw/check/y-5";
  const first=await state();
  assert.equal(first.powered,false);
  await post(path,body(first),false);
  // 绘图区附近读到的关节快照，只在本机模拟桩里回放。
  const q0=[59.996,0.332,82.706,6.961,-89.999,0.002];
  let s=await move('/movej',{joints:q0,speed:40});
  q0.forEach((q,i)=>near(s.joints[i],q));
  const v=body(s);
  for (const sub of ['short-y','short-x','y-return','check/y-10','check/y-80']) await post('/draw/'+sub,v,false);
  for (const bad of [{source:"ethercat"},{revision:"0"},{preview_us:s.check_sample_us-61e6},{start_joints:[0,0,0,0,0,0]}])
    await post(path,{...v,...bad},false);
  await post(path,v);
  await waitFor(s=>s.moving && s.busy);
  await post('/jog',{joint:6,delta:1},false);
  await post(path,v,false);
  await post('/stop',{});
  const stop=await waitFor(s=>!s.moving&&!s.busy);
  await sleep(300);
  assert.deepEqual(stop.joints,(await state()).joints);
  assert.equal(stop.check_max_y_mm,5);
  await post(path,v,false);
  console.log('PASS unpowered, legacy, source, preview, skip, stale, busy, STOP, no restart');
  await move('/movej',{joints:q0,speed:40});
  for(const mm of [5,10,20,40,80]){
    s=await state();
    assert.equal(s.check_max_y_mm,mm);
    if(mm<80) await post('/draw/check/y-'+mm*2,body(s),false);
    await post('/draw/check/y-'+mm,body(s));
    await waitFor(s=>s.busy && s.moving,5000);
    await post('/draw/check/y-5',body(s),false);
    let end=await waitFor(s=>!s.moving&&!s.busy,mm*2600+15000);
    console.log(mm, end.draw_text, end.last_error);
    assert(!end.last_error && end.draw_text.includes('往返诊断完成'));
    assert.equal(end.check_max_y_mm,Math.min(80,mm*2));
    const raw=await (await fetch(base+'/draw/trace.csv',{redirect:'error'})).text();
    const rows=raw.trim().split('\n').slice(1).map(line=>line.split(','));
    console.log("samples",rows.length, "first",rows[0].slice(0,5),"last",rows.at(-1).slice(0,5)); assert(rows.length>95*mm && rows.length<20000);
    assert(rows.every((r,i)=>r.length===31 && r[0]==='Y' && r[30]==='demo' && (!i || +r[1]> +rows[i-1][1])));
    assert(+rows[0][3]<=40 && rows[0][4]==='move' && rows.at(-1)[4]==='hold');
    for(const n of [1,2]){
      const hold=rows.filter(r=>+r[2]===n && r[4]==='hold');
      assert(hold.length>20 && hold.at(-1)[1]-hold[0][1]>440);
      near(+hold.at(-1)[6]-rows[0][6],n===1?mm:0,.002);
    }
    const peak=Math.max(...rows.map(r=>Math.abs(+r[11])));
    assert(peak<.015 && rows.every(r=>Math.abs(+r[7]-rows[0][7])<.001));
    console.log('PASS',mm,'mm rows',rows.length,'time',rows.at(-1)[1],'peak',peak);
    await post(path,body(s),false);
  }
  await post('/stop',{});
  await sleep(100);
  assert.equal((await state()).check_max_y_mm,5);
  await post('/power',{on:false});
  await waitFor(s=>!s.powered);
  console.log('PASS ALL STAGES');
})().catch(e=>{console.error(e);process.exitCode=1});


