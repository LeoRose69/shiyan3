// 浏览器交互实测: Jog方式切换断言 + 点击蜡烛位按钮验证 (桩 confirm=true)
// 复现用户故障: 选笛卡尔后仍显示关节面板、蜡烛位无响应
const BASE = 'http://localhost:8080';
const PORT = 9223;
const sleep = (ms) => new Promise(r => setTimeout(r, ms));
async function status() { return (await fetch(BASE + '/status')).json(); }
async function post(p, b) {
    const r = await fetch(BASE + p, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(b || {}) });
    return r.json().catch(() => ({}));
}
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
    // 先把模拟臂放到机械零位 (用户当时位置), 再测页面按钮
    await post('/power', { on: true });
    await post('/movej', { joints: [0, 0, 90, 0, -90, 0], speed: 30 });
    const t0m = Date.now();
    while (Date.now() - t0m < 90000) {
        const s = await status();
        if (!s.busy && !s.moving && s.joints.every((v, i) => Math.abs(v - [0, 0, 90, 0, -90, 0][i]) < 1.5)) break;
        await sleep(300);
    }
    console.log('起点(机械零位):', (await status()).joints.join(','));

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
    const ev = async (expr) => {
        const r = await send('Runtime.evaluate', { expression: expr, returnByValue: true });
        return r.result && r.result.result && r.result.result.value;
    };

    await send('Page.enable');
    await send('Runtime.enable');
    await send('Emulation.setDeviceMetricsOverride', { width: 1400, height: 900, deviceScaleFactor: 1, mobile: false });
    await send('Page.navigate', { url: BASE + '/' });
    await sleep(2500);

    // 1) 切到笛卡尔步进: 断言面板互斥、速度标签/值变化、按钮行生成
    const afterCart = await ev(`(() => {
        const el = document.getElementById('jogMode');
        el.value = 'cart';
        el.dispatchEvent(new Event('change'));
        return {
            jointHidden: document.getElementById('jointJogPanel').classList.contains('hidden'),
            cartHidden: document.getElementById('cartJogPanel').classList.contains('hidden'),
            speedLabel: document.getElementById('jogSpeedLabel').textContent,
            jogSpeed: document.getElementById('jogSpeed').value,
            cartRows: document.getElementById('cartJogRows').children.length,
            scriptSrc: (document.querySelector('script[src*="app.js"]')||{}).src || ''
        };
    })()`);
    console.log('切到笛卡尔后:', JSON.stringify(afterCart));
    const cartOk = afterCart && afterCart.jointHidden === true && afterCart.cartHidden === false
        && afterCart.cartRows === 6 && String(afterCart.jogSpeed) === '50';
    console.log(cartOk ? 'CART_SWITCH_OK' : 'CART_SWITCH_FAILED');

    // 2) 切回关节步进: 断言复原
    const afterJoint = await ev(`(() => {
        const el = document.getElementById('jogMode');
        el.value = 'joint';
        el.dispatchEvent(new Event('change'));
        return {
            jointHidden: document.getElementById('jointJogPanel').classList.contains('hidden'),
            cartHidden: document.getElementById('cartJogPanel').classList.contains('hidden')
        };
    })()`);
    console.log('切回关节后:', JSON.stringify(afterJoint));
    console.log(afterJoint && afterJoint.jointHidden === false && afterJoint.cartHidden === true ? 'JOINT_SWITCH_OK' : 'JOINT_SWITCH_FAILED');

    // 3) 点击蜡烛位按钮 (桩 confirm): 验证真的发命令并到达全零
    await ev(`window.confirm = () => true; document.getElementById('btnCandle').click(); 'clicked'`);
    const t0 = Date.now();
    let reached = false, lastErr = '';
    while (Date.now() - t0 < 90000) {
        const s = await status();
        lastErr = s.last_error || '';
        if (!s.busy && !s.moving && s.joints.every(v => Math.abs(v) < 1.5)) { reached = true; break; }
        await sleep(300);
    }
    console.log('点击蜡烛位后到达全零:', reached, (await status()).joints.join(','), 'err=', JSON.stringify(lastErr));
    console.log(reached && !lastErr ? 'CANDLE_BTN_OK' : 'CANDLE_BTN_FAILED');

    ws.close();
    process.exit(0);
})().catch(e => { console.error('INTERACT_ERROR', e.message); process.exit(1); });
