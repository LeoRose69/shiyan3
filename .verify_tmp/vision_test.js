// 视觉链路专项 (演示假检测): 仅识别 -> XY对中 -> 吸盘抓取并放回示教放置点
const BASE = 'http://localhost:8080';
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function status() { return (await fetch(BASE + '/status')).json(); }
async function post(p, b) {
    const r = await fetch(BASE + p, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(b || {}) });
    return r.json().catch(() => ({}));
}
// 等待谓词成立且连续3次轮询空闲才返回（避开下发后还没取命令的假空闲）
async function waitForStatus(label, pred, timeoutMs = 120000) {
    const t0 = Date.now();
    let idleCount = 0;
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        if (pred(s) && !s.busy && !s.moving) {
            if (++idleCount >= 3) return s;
        } else idleCount = 0;
        await sleep(200);
    }
    throw new Error('等待超时: ' + label);
}
const approx = (a, b, tol) => Math.abs(a - b) <= tol;
const START_POSE = [0, 10, -30, 0, 60, 0];
(async () => {
    await post('/power', { on: true });
    await post('/teach/clear', {});
    await post('/movej', { joints: START_POSE, speed: 30 });
    let s = await waitForStatus('goto-start', x => x.joints.every((v, i) => approx(v, START_POSE[i], 1.5)));
    console.log('起始位姿:', s.joints.join(','), 'xyz=', s.tool_xyz.join(','));

    // 记录放置点（当前悬停位），下标应为0
    let r = await post('/teach/record', { name: 'place_demo', kind: 'movej', speed: 30 });
    console.log('record place:', JSON.stringify(r));

    // 1) 仅识别
    const before = (await status()).tool_xyz.slice();
    r = await post('/vision/detect', { shape: 'any' });
    console.log('POST /vision/detect:', JSON.stringify(r));
    s = await waitForStatus('detect', x => x.vision_ok === true);
    const detectOk = s.vision_ready === true && s.vision_calibrated === true && s.vision_shape === 1
        && approx(s.vision_pu, 430, 1) && approx(s.vision_pv, 318, 1) && !s.last_error;
    console.log('识别状态: shape=', s.vision_shape, 'pu=', s.vision_pu, 'pv=', s.vision_pv,
        'dx(mm)=', (s.vision_dx * 1000).toFixed(1), 'dy(mm)=', (s.vision_dy * 1000).toFixed(1),
        'text=', JSON.stringify(s.vision_text));
    console.log(detectOk ? 'VISION_DETECT_OK' : 'VISION_DETECT_FAILED');

    // 2) XY对中（演示偏移 dx=+3.42mm, dy=-5.7mm）
    r = await post('/vision/center', { shape: 'any', speed: 30 });
    console.log('POST /vision/center:', JSON.stringify(r));
    s = await waitForStatus('center', x => {
        const dx = x.tool_xyz[0] - before[0], dy = x.tool_xyz[1] - before[1];
        return approx(dx, 0.00342, 0.003) && approx(dy, -0.0057, 0.003);
    });
    const centerDx = s.tool_xyz[0] - before[0], centerDy = s.tool_xyz[1] - before[1];
    console.log('对中后位移(mm):', (centerDx * 1000).toFixed(1), (centerDy * 1000).toFixed(1), 'err=', JSON.stringify(s.last_error));
    console.log(!s.last_error ? 'VISION_CENTER_OK' : 'VISION_CENTER_FAILED');

    // 3) 吸盘抓取并放回放置点（下探10mm演示）
    r = await post('/vision/pick', { shape: 'any', speed: 30, descend_mm: 10, place_index: 0 });
    console.log('POST /vision/pick:', JSON.stringify(r));
    s = await waitForStatus('pick', x => x.msc_out === 0 && x.joints.every((v, i) => approx(v, START_POSE[i], 2.5)), 180000);
    console.log('抓放后关节:', s.joints.join(','), 'msc_out=', s.msc_out, 'err=', JSON.stringify(s.last_error));
    console.log(!s.last_error && s.msc_out === 0 ? 'VISION_PICK_OK' : 'VISION_PICK_FAILED');

    await post('/io', { action: 'clear' });
    await post('/teach/clear', {});
    console.log('VISION_TEST_DONE');
})().catch(e => { console.error('ERR', e); process.exit(2); });
