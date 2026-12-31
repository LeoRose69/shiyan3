// Node VM 模拟网页状态，捕获所有提交，不发网络请求。
const fs = require('node:fs'), vm = require('node:vm'), assert = require('node:assert/strict');
const distances=[5,10,20,40,80];
const elements={axisDistance:{value:'5',options:distances.map(value=>({value:String(value)}))},
  axisCheckStage:{},axisCheckPlan:{},runAxisCheck:{}};
const html=fs.readFileSync('web/index.html','utf8');
const select=html.match(/<select id="axisDistance"[\s\S]*?<\/select>/)[0];
assert.deepEqual([...select.matchAll(/<option value="(\d+)">/g)].map(m=>+m[1]),distances);
assert(html.includes('app.js?v=14'));
const submitted=[];
const context=vm.createContext({window:{location:{protocol:'http:',host:'localhost'}},
  document:{addEventListener(){},getElementById(id){return elements[id]}},
  confirm:()=>true, alert:()=>{}, console, Date, submitted});
const run=s=>vm.runInContext(s,context);
run(fs.readFileSync('web/app.js','utf8'));
run(`liveState={draw_trace_version:3,powered:true,check_revision:'abc',check_sample_us:123456789,check_max_y_mm:80,
demo:true,tool_xyz:[.0816,.5233,.2985],joints:[60,0,82,7,-90,0],busy:false,moving:false};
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
  for (const mm of [80,20,5,40,10]){
    run('updateAxisCheck(liveState)');
    elements.axisDistance.value=String(mm);
    run('previewAxisCheck("Y")');
    assert(!elements.runAxisCheck.disabled);
    await run('runAxisCheck()');
    const last=submitted.at(-1);
    assert.equal(last.endpoint,'/draw/check/y-'+mm);
    assert.equal(last.data.start_xyz[2],.2985);
    assert.equal(last.data.source,'demo');
    assert.equal(last.data.preview_axis,'Y');
    assert.equal(last.data.preview_mm,mm);
    assert(elements.runAxisCheck.disabled);
    assert.equal(run('axisCheckPlan'),null);
  }
  await run('previewAxisCheck("X");runAxisCheck()');
  assert.equal(submitted.at(-1).endpoint,'/draw/check/x-5');
  assert.equal(submitted.at(-1).data.preview_axis,'X');
  elements.axisDistance.value='10';
  await run('updateAxisCheck(liveState);previewAxisCheck("Y");runAxisCheck()');
  assert.equal(submitted.at(-1).endpoint,'/draw/check/y-10');
  run('previewAxisCheck("Y")'); elements.axisDistance.value='40'; await run('runAxisCheck()');
  run('previewAxisCheck("Y");updateAxisCheck(null)');
  assert(elements.runAxisCheck.disabled);
  run('liveState.draw_trace_version=2;updateAxisCheck(liveState);previewAxisCheck("Y")');
  assert(elements.runAxisCheck.disabled);
  run('liveState.draw_trace_version=3;previewAxisCheck("Y");pollStatus=async()=>{liveState.check_sample_us+=61000000;return true}');
  await run('runAxisCheck()');
  assert.equal(submitted.length,7);
  console.log('PASS preview, cancellation, source/revision, 5 routes, X, disconnect, old backend and expired confirmation');
})().catch(e=>{console.error(e);process.exitCode=1});
