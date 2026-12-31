// Node VM 模拟网页状态，捕获所有提交，不发网络请求。
const fs = require('node:fs'), vm = require('node:vm'), assert = require('node:assert/strict');
const distances=[5,10,20,40,80];
const elements={axisSpeed:{value:'1'},axisDistance:{value:'5',options:distances.map(value=>({value:String(value)}))},
  axisGroup:{value:'A',options:[{},{}]},previewX:{},axisGroupHint:{},axisCheckStage:{},axisCheckPlan:{},runAxisCheck:{}};
const html=fs.readFileSync('experiments/y_comp_v16/web/index.html','utf8');
const select=html.match(/<select id="axisDistance"[\s\S]*?<\/select>/)[0];
assert.deepEqual([...select.matchAll(/<option value="(\d+)">/g)].map(m=>+m[1]),distances);
assert(html.includes('app.js?v=16'));
const submitted=[];
const context=vm.createContext({window:{location:{protocol:'http:',host:'localhost'}},
  document:{addEventListener(){},getElementById(id){return elements[id]}},
  confirm:()=>true, alert:()=>{}, console, Date, submitted});
const run=s=>vm.runInContext(s,context);
run(fs.readFileSync('experiments/y_comp_v16/web/app.js','utf8'));
run(`liveState={draw_trace_version:5,powered:true,check_revision:'abc',check_sample_us:123456789,check_max_y_mm:80,
demo:true,tool_xyz:[.0816,.5233,.2985],joints:[60,0.34,82.70,7,-90,0],busy:false,moving:false};
connected=true;lastUpdate=Date.now();
safePost=async (endpoint,data)=>submitted.push({endpoint,data});pollStatus=async()=>true;
updateAxisCheck(liveState);previewAxisCheck("Y");`);
(async()=>{
  assert(elements.axisCheckPlan.textContent.includes('528.3'));
  assert(!elements.axisDistance.disabled);
  assert.equal(submitted.length,0);
  context.confirm=()=>false;
  await run('runAxisCheck()');
  assert.equal(submitted.length,0);
  context.confirm=()=>true;
  run('previewAxisCheck("Y");liveState.check_revision="new";');
  await run('runAxisCheck()');
  assert.equal(submitted.length,0);
  run('liveState.check_max_y_mm=80;updateAxisCheck(liveState);');
  assert.equal(elements.axisDistance.value,'5');
  const speedSelect=html.match(/<select id="axisSpeed"[\s\S]*?<\/select>/)[0];
  assert.deepEqual([...speedSelect.matchAll(/<option value="([0-9.]+)"/g)].map(m=>+m[1]),[1,1.25,1.5,2]);
  for(const speed of [1,1.25,1.5,2]) for (const mm of [80,20,5,40,10]){
    elements.axisSpeed.value=String(speed);
    run('updateAxisCheck(liveState)');
    elements.axisDistance.value=String(mm);
    run('previewAxisCheck("Y")');
    assert(!elements.runAxisCheck.disabled);
    assert(elements.runAxisCheck.textContent.includes(speed+' mm/s'));
    assert(elements.axisCheckPlan.textContent.includes(Math.ceil(2*mm/speed+1.35)+' 秒'));
    await run('runAxisCheck()');
    const last=submitted.at(-1);
    assert.equal(last.endpoint,'/draw/check/v16/A/y-'+mm);
    assert.equal(last.data.start_xyz[2],.2985);
    assert.equal(last.data.source,'demo');
    assert.equal(last.data.preview_axis,'Y');
    assert.equal(last.data.preview_mm,mm);
    assert.equal(last.data.preview_speed_mm_s,speed);
    assert(elements.runAxisCheck.disabled);
    assert.equal(run('axisCheckPlan'),null);
  }
  await run('previewAxisCheck("X");runAxisCheck()');
  assert.equal(submitted.at(-1).endpoint,'/draw/check/v16/A/x-5');
  assert.equal(submitted.at(-1).data.preview_axis,'X');
  assert.equal(submitted.at(-1).data.preview_speed_mm_s,2);
  run('previewAxisCheck("Y")'); elements.axisSpeed.value='1.5'; await run('runAxisCheck()');
  assert.equal(submitted.length,21);
  elements.axisSpeed.value='5'; run('previewAxisCheck("X")'); assert(elements.runAxisCheck.disabled);
  elements.axisSpeed.value='1.25';
  elements.axisDistance.value='10';
  await run('updateAxisCheck(liveState);previewAxisCheck("Y");runAxisCheck()');
  assert.equal(submitted.at(-1).endpoint,'/draw/check/v16/A/y-10');
  run('previewAxisCheck("Y")'); elements.axisDistance.value='40'; await run('runAxisCheck()');
  run('previewAxisCheck("Y");updateAxisCheck(null)');
  assert(elements.runAxisCheck.disabled);
  run('liveState.draw_trace_version=3;updateAxisCheck(liveState);previewAxisCheck("Y")');
  assert(elements.runAxisCheck.disabled);
  run('liveState.draw_trace_version=5;previewAxisCheck("Y");pollStatus=async()=>{liveState.check_sample_us+=61000000;return true}');
  await run('runAxisCheck()');
  assert.equal(submitted.length,22);
  run('pollStatus=async()=>true;lastUpdate=Date.now();updateAxisCheck(liveState)');
  elements.axisDistance.value='10';
  elements.axisGroup.value='B';
  run('updateAxisCheck(liveState);previewAxisCheck("Y")');
  assert(elements.previewX.disabled);
  assert(elements.axisCheckPlan.textContent.includes("0.06 mm"));
  assert(elements.runAxisCheck.textContent.includes("B 两轴"));
  elements.axisGroup.value='A';
  await run('runAxisCheck()');
  assert.equal(submitted.length,22);
  elements.axisGroup.value='B';
  await run('previewAxisCheck("X");runAxisCheck()');
  assert.equal(submitted.length,22);
  for (let speed of [1,1.25,1.5,2]){
    elements.axisSpeed.value=String(speed);
    elements.axisGroup.value='B';
    await run('updateAxisCheck(liveState);previewAxisCheck("Y");runAxisCheck()');
    assert.equal(submitted.at(-1).endpoint,'/draw/check/v16/B/y-10');
    assert.equal(submitted.at(-1).data.preview_group,'B');
    assert.equal(elements.axisGroup.value,'A');
    assert.equal(run('axisCheckPlan'),null);
  }
  assert.equal(submitted.length,26);
  elements.axisGroup.value='B';
  run('liveState.joints[0]=20;updateAxisCheck(liveState)');
  assert.equal(elements.axisGroup.value,'A');
  assert(elements.axisGroup.options[1].disabled);
  run('liveState.draw_trace_version=4;updateAxisCheck(liveState);previewAxisCheck("Y")');
  assert(elements.runAxisCheck.disabled);
  console.log('PASS B scope, mixed version, mode change, one-shot reversion, four speeds');
  console.log('PASS preview, cancellation, source/revision, 20 Y combinations, speed mismatch, X, disconnect, old backend and expired confirmation');
})().catch(e=>{console.error(e);process.exitCode=1});
