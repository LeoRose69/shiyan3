// 方向测试线执行验证: 生成7笔测试线并实际画完(演示模式)
const BASE = 'http://localhost:8080';
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function getStatus() {
    const r = await fetch(BASE + '/status');
    if (!r.ok) throw new Error('status HTTP ' + r.status);
    return r.json();
}
async function postJSON(path, body) {
    const r = await fetch(BASE + path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    const data = await r.json().catch(() => ({}));
    if (!data.ok) throw new Error(path + ' failed: ' + (data.error || r.status));
    return data;
}
async function waitStatus(pred, timeoutMs, label) {
    const t0 = Date.now(); let last = null;
    while (Date.now() - t0 < timeoutMs) {
        last = await getStatus();
        if (pred(last)) return last;
        await sleep(500);
    }
    throw new Error('timeout ' + label + ' last=' + JSON.stringify({ busy: last && last.busy, draw_ready: last && last.draw_ready, draw_strokes: last && last.draw_strokes, draw_text: last && last.draw_text, last_error: last && last.last_error }));
}
(async () => {
    let s = await getStatus();
    if (!s.demo) throw new Error('expected demo');
    await postJSON('/power', { on: true });
    await waitStatus(x => x.powered, 15000, 'power');
    await postJSON('/home', { speed: 30 });
    s = await waitStatus(x => !x.busy && Math.abs(x.joints[2] - 90) < 2, 60000, 'home');
    const cx = s.tool_xyz[0] * 1000, cy = s.tool_xyz[1] * 1000, cz = s.tool_xyz[2] * 1000;
    console.log('HOME', cx.toFixed(1), cy.toFixed(1), cz.toFixed(1));
    await postJSON('/draw/testpattern', { center_x_mm: cx, center_y_mm: cy });
    s = await waitStatus(x => x.draw_ready && x.draw_strokes === 7 && x.draw_points === 40, 15000, 'testpattern ready');
    console.log('TESTPATTERN strokes=' + s.draw_strokes + ' points=' + s.draw_points + ' text=' + s.draw_text);
    if (!s.draw_ready || s.draw_strokes !== 7) throw new Error('testpattern not ready: ' + JSON.stringify(s));
    const t0 = Date.now();
    await postJSON('/draw/start', { pen_down_z_mm: cz - 20, lift_mm: 15, speed: 30, press_mm: 1.2 });
    s = await waitStatus(x => (!x.busy && /绘画完成/.test(x.draw_text || '')) || x.last_error, 300000, 'testpattern draw');
    const elapsed = ((Date.now() - t0) / 1000).toFixed(1);
    if (!/绘画完成/.test(s.draw_text || '') || s.last_error) throw new Error('testpattern incomplete: ' + s.draw_text + ' err=' + s.last_error);
    console.log('TESTPATTERN_DRAW_OK elapsed_s=' + elapsed);
    console.log('TESTPATTERN_TEST_OK');
})().catch(e => { console.error('TESTPATTERN_TEST_ERROR', e.message); process.exit(1); });
