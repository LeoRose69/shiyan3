// 接口冒烟测试 (打本机演示版 8080)
const BASE = 'http://localhost:8080';
let pass = 0, fail = 0;
function check(name, ok, extra) {
    console.log((ok ? 'PASS' : 'FAIL') + ' | ' + name + (extra ? ' | ' + extra : ''));
    if (ok) pass++; else fail++;
}
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function status() { return (await fetch(BASE + '/status')).json(); }
async function post(path, body) {
    const r = await fetch(BASE + path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    return r.json().catch(() => ({}));
}
async function waitFor(name, pred, timeoutMs) {
    const t0 = Date.now();
    while (Date.now() - t0 < timeoutMs) {
        const s = await status();
        if (pred(s)) return s;
        await sleep(200);
    }
    throw new Error('等待超时: ' + name);
}
const approx = (a, b, tol) => Math.abs(a - b) <= tol;

(async () => {
    // 1. 静态文件
    const idx = await (await fetch(BASE + '/')).text();
    check('GET / 返回页面', idx.includes('机器人控制面板'));
    const js = await (await fetch(BASE + '/app.js')).text();
    check('GET /app.js', js.includes('/teach/record]') === false && js.includes('teach/record'));

    // 2. 上电
    let s = await post('/power', { on: true });
    check('POST /power on', s.ok === true, JSON.stringify(s));
    s = await waitFor('powered', x => x.powered === true, 10000);
    check('状态 powered=true', s.powered === true && s.demo === true);

    // 3. MoveJ 关节1 +10
    s = await post('/movej', { joints: [10, 0, 0, 0, 0, 0], speed: 60 });
    check('POST /movej', s.ok === true, JSON.stringify(s));
    s = await waitFor('movej done', x => !x.busy && !x.moving && approx(x.joints[0], 10, 0.6), 30000);
    check('MoveJ 后关节1≈10°', approx(s.joints[0], 10, 0.6), 'joint0=' + s.joints[0]);

    // 4. Jog 关节1 -5
    s = await post('/jog', { joint: 1, delta: -5, speed: 60 });
    check('POST /jog', s.ok === true, JSON.stringify(s));
    s = await waitFor('jog done', x => !x.busy && approx(x.joints[0], 5, 0.6), 30000);
    check('Jog 后关节1≈5°', approx(s.joints[0], 5, 0.6), 'joint0=' + s.joints[0]);

    // 5. MoveL 小步 (+2cm X)
    const cur = await status();
    const tx = cur.tool_xyz[0] + 0.02;
    s = await post('/movel', { x: tx, y: cur.tool_xyz[1], z: cur.tool_xyz[2], speed: 50 });
    check('POST /movel', s.ok === true, JSON.stringify(s));
    try {
        s = await waitFor('movel done', x => !x.busy && !x.moving, 30000);
        const moved = !approx(s.tool_xyz[0], cur.tool_xyz[0], 0.008);
        check('MoveL 执行或明确拒绝(二选一有证据)', moved || s.last_error.length > 0,
            'x: ' + cur.tool_xyz[0].toFixed(4) + '->' + s.tool_xyz[0].toFixed(4) + ' err=' + JSON.stringify(s.last_error));
    } catch (e) {
        const s2 = await status();
        check('MoveL 结束', false, e.message + ' last_error=' + s2.last_error);
    }

    // 6. 回机械零位 (示教器实测零位姿态, 本站关节角 [0,0,90,0,-90,0])
    const HOME = [0, 0, 90, 0, -90, 0];
    s = await post('/home', { speed: 60 });
    check('POST /home', s.ok === true, JSON.stringify(s));
    s = await waitFor('home done', x => !x.busy && x.joints.every((v, i) => approx(v, HOME[i], 0.6)), 30000);
    check('回机械零位后关节≈[0,0,90,0,-90,0]', s.joints.every((v, i) => approx(v, HOME[i], 0.6)), s.joints.join(','));

    // 6b. 回蜡烛位 (六关节全 0°)
    s = await post('/candle', { speed: 60 });
    check('POST /candle', s.ok === true, JSON.stringify(s));
    s = await waitFor('candle done', x => !x.busy && x.joints.every(v => approx(v, 0, 0.6)), 30000);
    check('回蜡烛位后六关节≈0', s.joints.every(v => approx(v, 0, 0.6)), s.joints.join(','));

    // 6c. 笛卡尔步进: 离开奇异位 -> X +5mm -> Yaw +5° -> 回机械零位复位 (供下面示教段沿用)
    s = await post('/movej', { joints: [0, 10, -30, 0, 60, 0], speed: 60 });
    check('POST /movej(笛卡尔步进准备)', s.ok === true, JSON.stringify(s));
    s = await waitFor('cart prep', x => !x.busy && approx(x.joints[1], 10, 1) && approx(x.joints[4], 60, 1), 30000);
    const beforeCart = s.tool_xyz.slice();
    s = await post('/cartjog', { axis: 'x', delta: 5, speed: 50 });
    check('POST /cartjog X+5mm', s.ok === true, JSON.stringify(s));
    s = await waitFor('cart x done', x => !x.busy && !x.moving && approx(x.tool_xyz[0] - beforeCart[0], 0.005, 0.003), 30000);
    const dxCart = s.tool_xyz[0] - beforeCart[0];
    check('笛卡尔 X +5mm 到位', approx(dxCart, 0.005, 0.003) && !s.last_error,
        'dx=' + dxCart.toFixed(4) + ' err=' + JSON.stringify(s.last_error));
    const yawBefore = s.tool_rpy[0];
    s = await post('/cartjog', { axis: 'yaw', delta: 5, speed: 50 });
    check('POST /cartjog Yaw+5°', s.ok === true, JSON.stringify(s));
    s = await waitFor('cart yaw done', x => {
        if (x.busy || x.moving) return false;
        let d = x.tool_rpy[0] - yawBefore;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return approx(d, 0.0872665, 0.03);
    }, 30000);
    let dyaw = s.tool_rpy[0] - yawBefore;
    while (dyaw > Math.PI) dyaw -= 2 * Math.PI;
    while (dyaw < -Math.PI) dyaw += 2 * Math.PI;
    check('笛卡尔 Yaw +5° 到位', approx(dyaw, 0.0872665, 0.03) && !s.last_error,
        'dyaw=' + dyaw.toFixed(4) + ' err=' + JSON.stringify(s.last_error));
    s = await post('/home', { speed: 60 });
    s = await waitFor('home again', x => !x.busy && x.joints.every((v, i) => approx(v, HOME[i], 0.6)), 30000);
    check('笛卡尔测试后回机械零位', s.joints.every((v, i) => approx(v, HOME[i], 0.6)), s.joints.join(','));

    // 7. 示教: 记录 -> 移动走 -> 回放 -> 删除
    s = await post('/teach/record', { name: '冒烟点A', kind: 'movej', speed: 60 });
    check('POST /teach/record', s.ok === true, JSON.stringify(s));
    const list = await (await fetch(BASE + '/teach')).json();
    check('GET /teach 含记录点', list.points && list.points.length === 1 && list.points[0].name === '冒烟点A', JSON.stringify(list).slice(0, 150));
    s = await post('/jog', { joint: 2, delta: 15, speed: 60 });
    s = await waitFor('jog2 done', x => !x.busy && approx(x.joints[1], 15, 0.6), 30000);
    s = await post('/teach/play', {});
    check('POST /teach/play', s.ok === true, JSON.stringify(s));
    s = await waitFor('play done', x => !x.busy && approx(x.joints[1], 0, 0.6), 30000);
    check('回放后关节2回到记录值≈0', approx(s.joints[1], 0, 0.6), 'joint1=' + s.joints[1]);
    s = await post('/teach/delete', { index: 0 });
    check('POST /teach/delete', s.ok === true, JSON.stringify(s));

    // 8. IO
    s = await post('/io', { action: 'suction_on' });
    check('POST /io suction_on', s.ok === true, JSON.stringify(s));
    s = await waitFor('msc=4', x => x.msc_out === 4, 5000);
    check('状态 msc_out=4', s.msc_out === 4);
    s = await post('/io', { action: 'clear' });
    s = await waitFor('msc=0', x => x.msc_out === 0, 5000);
    check('IO 清零 msc_out=0', s.msc_out === 0);
    s = await post('/io', { action: 'install_tool' });
    check('POST /io 脉冲', s.ok === true, JSON.stringify(s));
    s = await waitFor('pulse on', x => x.msc_out === 1, 8000);
    s = await waitFor('pulse done', x => x.msc_out === 0, 8000);
    check('脉冲 1 秒后自动清零', s.msc_out === 0);

    // 9. 停止 (空闲时调用应正常返回)
    s = await post('/stop', {});
    check('POST /stop', s.ok === true, JSON.stringify(s));

    // 10. 下电
    s = await post('/power', { on: false });
    check('POST /power off', s.ok === true, JSON.stringify(s));
    s = await waitFor('powered off', x => x.powered === false, 10000);
    check('状态 powered=false', s.powered === false);

    console.log(`\n结果: PASS=${pass} FAIL=${fail}`);
    process.exit(fail ? 1 : 0);
})().catch(e => { console.error('SMOKE_ERROR', e); process.exit(2); });
