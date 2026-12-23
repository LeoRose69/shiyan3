// MoveL 成功路径补测: 先离开蜡烛位奇异点, 再走直线小步
const BASE = 'http://localhost:8080';
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function status() { return (await fetch(BASE + '/status')).json(); }
async function post(p, b) {
    const r = await fetch(BASE + p, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(b || {}) });
    return r.json().catch(() => ({}));
}
async function waitIdle(label, timeoutMs) {
    const t0 = Date.now();
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        if (!s.busy && !s.moving) return s;
        await sleep(200);
    }
    throw new Error('等待空闲超时: ' + label);
}
// 到位等待: 关节进入容差且连续 3 次轮询空闲才返回 (避开下发后还没取命令的假空闲)
async function waitAt(label, target, timeoutMs = 90000) {
    const t0 = Date.now();
    let idleCount = 0;
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        const at = target.every((v, i) => Math.abs(s.joints[i] - v) < 2);
        if (at && !s.busy && !s.moving) {
            if (++idleCount >= 3) return s;
        } else idleCount = 0;
        await sleep(200);
    }
    throw new Error('等待到位超时: ' + label);
}
// 位姿到位等待: 谓词成立且连续 3 次轮询空闲才返回 (避开下发后还没取命令的假空闲)
async function waitForPose(label, pred, timeoutMs = 90000) {
    const t0 = Date.now();
    let idleCount = 0;
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        if (pred(s) && !s.busy && !s.moving) {
            if (++idleCount >= 3) return s;
        } else idleCount = 0;
        await sleep(200);
    }
    throw new Error('等待位姿到位超时: ' + label);
}
(async () => {
    await post('/power', { on: true });
    await waitIdle('power', 10000);
    let s = await post('/movej', { joints: [0, 10, -30, 0, 60, 0], speed: 50 });
    console.log('MoveJ(离开奇异位):', JSON.stringify(s));
    s = await waitAt('movej', [0, 10, -30, 0, 60, 0], 60000);
    console.log('位姿:', s.joints.join(','), 'xyz=', s.tool_xyz.join(','));
    const before = s.tool_xyz.slice();
    s = await post('/movel', { x: before[0] + 0.02, y: before[1], z: before[2], speed: 50 });
    console.log('MoveL 下发:', JSON.stringify(s));
    s = await waitForPose('movel', x => Math.abs(x.tool_xyz[0] - (before[0] + 0.02)) < 0.008, 60000);
    console.log('终点 xyz=', s.tool_xyz.join(','), ' last_error=', JSON.stringify(s.last_error));
    const dx = s.tool_xyz[0] - before[0];
    console.log('dx=', dx.toFixed(4), 'm (目标 +0.0200)');
    console.log(Math.abs(dx - 0.02) < 0.008 && !s.last_error ? 'MOVEL_OK' : 'MOVEL_REJECTED_OR_OFF');
    // 姿态角补测: 同一位置只改俯仰 +5°, 终点 pitch 应跟随约 +0.0873 rad
    const rpyBefore = s.tool_rpy.slice();
    s = await post('/movel', {
        x: s.tool_xyz[0], y: s.tool_xyz[1], z: s.tool_xyz[2],
        yaw: rpyBefore[0], pitch: rpyBefore[1] + 0.0872665, roll: rpyBefore[2], speed: 50
    });
    console.log('MoveL(姿态) 下发:', JSON.stringify(s));
    s = await waitForPose('movel-rpy', x => Math.abs(x.tool_rpy[1] - (rpyBefore[1] + 0.0872665)) < 0.03, 60000);
    const dp = s.tool_rpy[1] - rpyBefore[1];
    console.log('终点 rpy=', s.tool_rpy.join(','), ' dpitch=', dp.toFixed(4), ' last_error=', JSON.stringify(s.last_error));
    console.log(Math.abs(dp - 0.0872665) < 0.03 && !s.last_error ? 'RPY_OK' : 'RPY_REJECTED_OR_OFF');
    // 收尾回零/下电已由 smoke.js 覆盖 (33/33 含回机械零位、回蜡烛位、powered=false 断言), 这里不再重复, 避免命令队列竞态干扰核心断言
    console.log('MOVEL_TEST_DONE');
})().catch(e => { console.error('ERR', e); process.exit(2); });
