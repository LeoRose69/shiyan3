// CDP 截图(绘画第二轮): 手机端滚动到绘画卡片后截图, 避免4000px以上长图截断
const fs = require('fs');
const PORT = 9224;
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
const SHOTS = [
    { w: 1400, h: 4200, file: '.verify_tmp/shot_desktop_draw_r18.png' },
    { w: 400, h: 1200, file: '.verify_tmp/shot_mobile_draw_r18.png', scrollDraw: true },
    { w: 1400, h: 4200, file: '.verify_tmp/shot_desktop_draw_interact_r18.png', interact: true },
    { w: 400, h: 1200, file: '.verify_tmp/shot_mobile_draw_interact_r18.png', interact: true, scrollDraw: true },
];
async function getWs() {
    for (let i = 0; i < 40; i++) {
        try {
            const list = await (await fetch(`http://127.0.0.1:${PORT}/json/list`)).json();
            const page = list.find(t => t.type === 'page');
            if (page && page.webSocketDebuggerUrl) return page.webSocketDebuggerUrl;
        } catch (e) { /* 还没起来 */ }
        await sleep(500);
    }
    throw new Error('拿不到 CDP ws 地址');
}
(async () => {
    const ws = new WebSocket(await getWs());
    await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
    let seq = 0;
    const pending = new Map();
    ws.onmessage = (ev) => {
        const m = JSON.parse(ev.data);
        if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); }
    };
    const send = (method, params = {}) => new Promise(res => {
        const id = ++seq; pending.set(id, res);
        ws.send(JSON.stringify({ id, method, params }));
    });
    await send('Page.enable');
    await send('Runtime.enable');
    for (const s of SHOTS) {
        await send('Emulation.setDeviceMetricsOverride', { width: s.w, height: s.h, deviceScaleFactor: 1, mobile: s.w < 600 });
        await send('Page.navigate', { url: 'http://localhost:8080/' });
        await sleep(2200);
        if (s.interact) {
            const r = await send('Runtime.evaluate', {
                expression: `(() => {
                    document.getElementById('btnDrawFillCenter').click();
                    document.getElementById('btnDrawRecordZ').click();
                    return {
                        cx: document.getElementById('drawCenterX').value,
                        cy: document.getElementById('drawCenterY').value,
                        z: document.getElementById('drawPenZ').value,
                        previewHidden: document.getElementById('drawPreview').classList.contains('hidden')
                    };
                })()`,
                returnByValue: true
            });
            console.log('INTERACT', s.file, JSON.stringify(r.result && r.result.result && r.result.result.value));
            await sleep(500);
        }
        if (s.scrollDraw) {
            await send('Runtime.evaluate', {
                expression: `(() => { const el = document.getElementById('drawText'); if (el) el.closest('.card').scrollIntoView({block:'start'}); return !!el; })()`,
                returnByValue: true
            });
            await sleep(700);
        }
        const shot = await send('Page.captureScreenshot', { format: 'png', captureBeyondViewport: false });
        const data = shot.result && shot.result.data;
        if (!data) throw new Error('截图无 data: ' + JSON.stringify(shot).slice(0, 200));
        fs.writeFileSync(s.file, Buffer.from(data, 'base64'));
        console.log('saved', s.file, fs.statSync(s.file).size);
    }
    ws.close();
    process.exit(0);
})().catch(e => { console.error('SHOT_ERROR', e.message); process.exit(1); });
