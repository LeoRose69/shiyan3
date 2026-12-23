// 示教多点回放复现: 记录3个MoveJ点后回放, 100ms采样关节, 看是否中途回零/哪段过快
const BASE = 'http://localhost:8080';
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function status() { return (await fetch(BASE + '/status')).json(); }
async function post(p, b) {
    const r = await fetch(BASE + p, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(b || {}) });
    return r.json().catch(() => ({}));
}
async function waitIdle(label, timeoutMs = 90000) {
    const t0 = Date.now();
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        if (!s.busy && !s.moving) return s;
        await sleep(150);
    }
    throw new Error('等待空闲超时: ' + label);
}
// 到位等待: 关节进入容差且连续 3 次轮询空闲才返回 (避开下发后规划线程还没取命令的假空闲)
async function waitAt(label, target, timeoutMs = 90000) {
    const t0 = Date.now();
    let idleCount = 0;
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        const at = target.every((v, i) => Math.abs(s.joints[i] - v) < 2);
        if (at && !s.busy && !s.moving) {
            if (++idleCount >= 3) return s;
        } else idleCount = 0;
        await sleep(150);
    }
    throw new Error('等待到位超时: ' + label);
}
const distJ = (a, b) => Math.max(...a.map((v, i) => Math.abs(v - b[i])));
(async () => {
    await post('/power', { on: true });
    await waitIdle('power', 10000);
    await post('/teach/clear', {});
    const P = [
        [0, 10, -30, 0, 60, 0],
        [20, 25, -50, 10, 70, -10],
        [-15, 5, -10, -20, 40, 20]
    ];
    for (let i = 0; i < P.length; i++) {
        await post('/movej', { joints: P[i], speed: 30 });
        await waitAt('goto' + i, P[i]);
        const r = await post('/teach/record', { name: 'T' + (i + 1), kind: 'movej', speed: 30 });
        console.log('record T' + (i + 1), JSON.stringify(r));
    }
    const list = await (await fetch(BASE + '/teach')).json();
    console.log('points=', JSON.stringify(list.points ? list.points.map(p => p.pose) : list));
    await post('/movej', { joints: [0, 0, 90, 0, -90, 0], speed: 30 });
    await waitAt('start', [0, 0, 90, 0, -90, 0]);
    const playRes = await post('/teach/play', {});
    console.log('play=', JSON.stringify(playRes));
    const t0 = Date.now();
    let prev = null, prevT = 0, lastCmd = '';
    const reached = P.map(() => null);
    let zeroSeenAt = null, maxVel = { v: 0, t: 0, cmd: '' };
    let guard = 0;
    while (guard++ < 1200) {
        const s = await status();
        const now = Date.now() - t0;
        if (s.current_cmd !== lastCmd) {
            console.log(`[t=${(now / 1000).toFixed(1)}s] cmd -> ${JSON.stringify(s.current_cmd)} joints=${s.joints.map(v => v.toFixed(1)).join(',')}`);
            lastCmd = s.current_cmd;
        }
        P.forEach((p, i) => {
            if (reached[i] === null && distJ(s.joints, p) < 3) {
                reached[i] = now;
                console.log(`[t=${(now / 1000).toFixed(1)}s] reached P${i + 1}`);
            }
        });
        if (zeroSeenAt === null && s.joints.every(v => Math.abs(v) < 5)) zeroSeenAt = now;
        if (prev) {
            const dt = (now - prevT) / 1000;
            if (dt > 0.02) {
                const v = Math.max(...s.joints.map((val, i) => Math.abs(val - prev[i]))) / dt;
                if (v > maxVel.v) maxVel = { v, t: now, cmd: s.current_cmd };
            }
        }
        prev = s.joints.slice(); prevT = now;
        if (!s.busy && !s.moving && now > 1000) break;
        await sleep(50);
    }
    const end = await status();
    console.log('end joints=', end.joints.join(','), 'last_error=', JSON.stringify(end.last_error));
    console.log('reached(ms)=', JSON.stringify(reached), 'zeroSeenAt=', zeroSeenAt,
        'maxObsVel(deg/s)=', maxVel.v.toFixed(1), 'at t=', (maxVel.t / 1000).toFixed(1), 's cmd=', JSON.stringify(maxVel.cmd));
    await post('/teach/clear', {});
    await post('/power', { on: false });
    await waitIdle('off', 10000);
})().catch(e => { console.error('ERR', e); process.exit(2); });
