// 超速拉伸专项 v3: 沿工作半径切线方向移动 0.21m (关节变化预计 <60°, 仍走 >0.2m 分支),
// 验证峰值单步 >0.05°/ms 时被拉伸并成功执行。切线方向由当前 xyz 在脚本里算出。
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
function tangentDirs(xyz) {
    const [x, y, z] = xyz;
    const rh = Math.hypot(x, y), r = Math.hypot(x, y, z);
    if (rh < 1e-6 || r < 1e-6) return [];
    const hx = x / rh, hy = y / rh;          // 水平径向单位
    const cr = rh / r, cz = z / r;           // 径向在 (水平, Z) 平面的分量
    const tp = [-cz * hx, -cz * hy, cr];     // 切线单位 (径向逆时针 90°)
    return [tp, tp.map(v => -v)];            // 正反两个切线方向
}
(async () => {
    await post('/power', { on: true });
    await waitIdle('power', 60000);
    await post('/movej', { joints: [0, 10, -30, 0, 60, 0], speed: 50 });
    let s = await waitAt('movej', [0, 10, -30, 0, 60, 0], 60000);
    const dirs = tangentDirs(s.tool_xyz);
    dirs.push([1, 0, 0]); // 兜底: 纯 X 0.205m
    const dists = [0.21, 0.21, 0.205];
    let done = false;
    for (let i = 0; i < dirs.length && !done; i++) {
        const d = dirs[i], L = dists[i];
        const before = (await status()).tool_xyz.slice();
        const tgt = [before[0] + d[0] * L, before[1] + d[1] * L, before[2] + d[2] * L];
        const t0 = Date.now();
        await post('/movel', { x: tgt[0], y: tgt[1], z: tgt[2], speed: 100 });
        s = await waitIdle('tan' + i, 120000);
        const moved = [0, 1, 2].map(k => s.tool_xyz[k] - before[k]);
        const errTxt = s.last_error || '';
        const ok = !errTxt && moved.every((v, k) => Math.abs(v - d[k] * L) < 0.01);
        console.log(`候选${i} dir=[${d.map(v => v.toFixed(3)).join(',')}] L=${L} moved=[${moved.map(v => v.toFixed(4)).join(',')}] 耗时=${((Date.now() - t0) / 1000).toFixed(1)}s err=${JSON.stringify(errTxt)} -> ${ok ? 'EXECUTED' : 'REJECTED'}`);
        if (ok) done = true;
    }
    console.log(done ? 'STRETCH_PATH_OK' : 'ALL_CANDIDATES_REJECTED');
    await post('/home', { speed: 50 });
    await waitIdle('home', 60000);
    await post('/power', { on: false });
    await waitIdle('off', 10000);
})().catch(e => { console.error('ERR', e); process.exit(2); });
