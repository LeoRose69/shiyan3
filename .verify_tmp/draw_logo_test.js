// 绘画修复验证: logo生成(13个逻辑笔画组) + 小屋多笔画连续执行计时
const fs = require('fs');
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
    throw new Error('timeout ' + label + ' last=' + JSON.stringify({ busy: last && last.busy, draw_ready: last && last.draw_ready, draw_strokes: last && last.draw_strokes, draw_points: last && last.draw_points, draw_text: last && last.draw_text, last_error: last && last.last_error }));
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

    // logo 生成断言
    let before = await getStatus();
    const logo = fs.readFileSync('.verify_tmp/draw_test/logo.ppm');
    await postJSON('/draw/generate', { image_base64: logo.toString('base64'), filename: 'logo.ppm', width_mm: 220, height_mm: 220, center_x_mm: cx, center_y_mm: cy });
    s = await waitStatus(x => x.draw_ready && x.draw_gen_id > before.draw_gen_id, 120000, 'logo generate');
    console.log('LOGO_OK strokes=' + s.draw_strokes + ' points=' + s.draw_points + ' text=' + s.draw_text);
    if (s.draw_strokes !== 13) throw new Error('logo logical strokes expected 13 got ' + s.draw_strokes);

    // 小屋多笔画连续执行 (速度50), 计时
    before = await getStatus();
    const house = fs.readFileSync('.verify_tmp/draw_test/input.ppm');
    await postJSON('/draw/generate', { image_base64: house.toString('base64'), filename: 'input.ppm', width_mm: 220, height_mm: 160, center_x_mm: cx, center_y_mm: cy });
    s = await waitStatus(x => x.draw_ready && x.draw_gen_id > before.draw_gen_id, 120000, 'house generate');
    console.log('HOUSE_OK strokes=' + s.draw_strokes + ' points=' + s.draw_points);
    if (s.draw_strokes !== 4) throw new Error('house logical strokes expected 4 got ' + s.draw_strokes);
    const t0 = Date.now();
    await postJSON('/draw/start', { pen_down_z_mm: cz - 20, lift_mm: 15, speed: 50, press_mm: 0.7 });
    s = await waitStatus(x => (!x.busy && /绘画完成/.test(x.draw_text || '')) || x.last_error, 300000, 'house draw');
    const elapsed = ((Date.now() - t0) / 1000).toFixed(1);
    if (!/绘画完成/.test(s.draw_text || '') || s.last_error) throw new Error('house draw incomplete: ' + s.draw_text + ' err=' + s.last_error);
    console.log('HOUSE_DRAW_OK elapsed_s=' + elapsed + ' text=' + s.draw_text);
    console.log('DRAW_FIX_TEST_OK');
})().catch(e => { console.error('DRAW_FIX_TEST_ERROR', e.message); process.exit(1); });
