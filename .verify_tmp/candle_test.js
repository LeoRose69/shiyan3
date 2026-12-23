// 蜡烛位专项: 从机械零位以速度30回蜡烛位 (用户反馈失败的场景), 再从任意位姿以速度30回一次
const BASE = 'http://localhost:8080';
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function status() { return (await fetch(BASE + '/status')).json(); }
async function post(p, b) {
    const r = await fetch(BASE + p, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(b || {}) });
    return r.json().catch(() => ({}));
}
async function waitAt(label, target, timeoutMs = 90000) {
    const t0 = Date.now();
    let idleCount = 0;
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        const at = target.every((v, i) => Math.abs(s.joints[i] - v) < 1.5);
        if (at && !s.busy && !s.moving) {
            if (++idleCount >= 3) return s;
        } else idleCount = 0;
        await sleep(200);
    }
    throw new Error('等待到位超时: ' + label);
}
const HOME = [0, 0, 90, 0, -90, 0];
const CANDLE = [0, 0, 0, 0, 0, 0];
(async () => {
    await post('/power', { on: true });
    await waitAt('power-on-at-current', (await status()).joints, 15000);
    // 1) 先到机械零位 (用户当时所在的位置)
    await post('/movej', { joints: HOME, speed: 30 });
    let s = await waitAt('goto-home', HOME);
    console.log('已到机械零位:', s.joints.join(','));
    // 2) 速度30回蜡烛位
    const r1 = await post('/candle', { speed: 30 });
    console.log('POST /candle(speed30):', JSON.stringify(r1));
    s = await waitAt('candle-from-home', CANDLE);
    console.log('回蜡烛位后:', s.joints.join(','), 'last_error=', JSON.stringify(s.last_error));
    console.log(s.joints.every(v => Math.abs(v) < 1.5) && !s.last_error ? 'CANDLE_FROM_HOME_OK' : 'CANDLE_FROM_HOME_FAILED');
    // 3) 从任意示教位姿再以速度30回蜡烛位
    const POSE = [20, 25, -50, 10, 70, -10];
    await post('/movej', { joints: POSE, speed: 30 });
    s = await waitAt('goto-pose', POSE);
    const r2 = await post('/candle', { speed: 30 });
    console.log('POST /candle(speed30,任意位):', JSON.stringify(r2));
    s = await waitAt('candle-from-pose', CANDLE);
    console.log('回蜡烛位后:', s.joints.join(','), 'last_error=', JSON.stringify(s.last_error));
    console.log(s.joints.every(v => Math.abs(v) < 1.5) && !s.last_error ? 'CANDLE_FROM_POSE_OK' : 'CANDLE_FROM_POSE_FAILED');
    console.log('CANDLE_TEST_DONE');
})().catch(e => { console.error('ERR', e); process.exit(2); });
