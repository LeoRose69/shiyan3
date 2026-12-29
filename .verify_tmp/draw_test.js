// 绘画功能 HTTP 集成测试: 上传生成 -> 预览 -> 小图形演示绘画
const fs = require('fs');
const BASE = 'http://localhost:8080';
const sleep = (ms) => new Promise(r => setTimeout(r, ms));

async function getStatus() {
    const r = await fetch(BASE + '/status');
    if (!r.ok) throw new Error('status HTTP ' + r.status);
    return r.json();
}
async function postJSON(path, body) {
    const r = await fetch(BASE + path, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body || {})
    });
    const data = await r.json().catch(() => ({}));
    if (!data.ok) throw new Error(path + ' failed: ' + (data.error || r.status));
    return data;
}
async function waitStatus(pred, timeoutMs, label) {
    const t0 = Date.now();
    let last = null;
    while (Date.now() - t0 < timeoutMs) {
        last = await getStatus();
        if (pred(last)) return last;
        await sleep(500);
    }
    throw new Error('timeout waiting ' + label + '; last=' + JSON.stringify({
        busy: last && last.busy, draw_ready: last && last.draw_ready,
        draw_strokes: last && last.draw_strokes, draw_points: last && last.draw_points,
        draw_gen_id: last && last.draw_gen_id, draw_text: last && last.draw_text,
        last_error: last && last.last_error, current_cmd: last && last.current_cmd
    }));
}

(async () => {
    const s0 = await getStatus();
    if (!s0.demo) throw new Error('expected demo mode');
    let cx = s0.tool_xyz[0] * 1000;
    let cy = s0.tool_xyz[1] * 1000;
    let cz = s0.tool_xyz[2] * 1000;
    console.log('initial tool_xyz mm', cx.toFixed(1), cy.toFixed(1), cz.toFixed(1));

    // 1) 小屋线稿生成 + 预览
    const house = fs.readFileSync('.verify_tmp/draw_test/input.ppm');
    let before = await getStatus();
    await postJSON('/draw/generate', {
        image_base64: house.toString('base64'), filename: 'input.ppm',
        width_mm: 220, height_mm: 160, center_x_mm: cx, center_y_mm: cy
    });
    let s = await waitStatus(x => x.draw_ready && x.draw_gen_id > before.draw_gen_id && x.draw_points > 0, 60000, 'house generate');
    console.log('HOUSE_OK gen=' + s.draw_gen_id + ' strokes=' + s.draw_strokes + ' points=' + s.draw_points);
    console.log('HOUSE_TEXT ' + s.draw_text);
    const prev = await fetch(BASE + '/draw/preview.png');
    const prevBuf = Buffer.from(await prev.arrayBuffer());
    if (!prev.ok || prevBuf.length < 1000 || prevBuf[0] !== 0x89 || prevBuf[1] !== 0x50) {
        throw new Error('preview bad: http=' + prev.status + ' bytes=' + prevBuf.length);
    }
    console.log('PREVIEW_OK bytes=' + prevBuf.length);

    // 演示执行需从非奇异俯姿开始（真实绘图也是在纸面上方俯姿启动），先回机械零位再重取 TCP
    await postJSON('/power', { on: true });
    await waitStatus(x => x.powered, 15000, 'demo power');
    await postJSON('/home', { speed: 30 });
    s = await waitStatus(x => !x.busy && Math.abs(x.joints[2] - 90) < 2 && Math.abs(x.joints[4] + 90) < 2, 60000, 'demo home');
    cx = s.tool_xyz[0] * 1000;
    cy = s.tool_xyz[1] * 1000;
    cz = s.tool_xyz[2] * 1000;
    console.log('HOME_OK tool_xyz mm', cx.toFixed(1), cy.toFixed(1), cz.toFixed(1), 'rpy', s.tool_rpy.map(v => v.toFixed(3)).join(','));

    // 2) 小横线生成
    const line = fs.readFileSync('.verify_tmp/draw_test/line.ppm');
    before = await getStatus();
    await postJSON('/draw/generate', {
        image_base64: line.toString('base64'), filename: 'line.ppm',
        width_mm: 50, height_mm: 30, center_x_mm: cx, center_y_mm: cy
    });
    s = await waitStatus(x => x.draw_ready && x.draw_gen_id > before.draw_gen_id, 60000, 'line generate');
    console.log('LINE_OK gen=' + s.draw_gen_id + ' strokes=' + s.draw_strokes + ' points=' + s.draw_points);
    if (s.draw_strokes !== 1 || s.draw_points !== 21) throw new Error('unexpected line path counts: ' + JSON.stringify(s));

    // 3) 演示绘画执行到完成
    const penZ = cz - 20;
    await postJSON('/draw/start', { pen_down_z_mm: penZ, lift_mm: 15, speed: 15 });
    console.log('DRAW_START penZmm=' + penZ.toFixed(1));
    s = await waitStatus(x => (!x.busy && /绘画完成/.test(x.draw_text || '')) || x.last_error, 240000, 'draw finish');
    if (!/绘画完成/.test(s.draw_text || '') || s.last_error) {
        throw new Error('draw did not complete cleanly: ' + JSON.stringify({
            draw_text: s.draw_text, last_error: s.last_error, current_cmd: s.current_cmd, tool_xyz: s.tool_xyz
        }));
    }
    console.log('DRAW_PICK_OK text=' + s.draw_text);
    console.log('DRAW_TEST_OK');
})().catch(e => { console.error('DRAW_TEST_ERROR', e.message); process.exit(1); });
