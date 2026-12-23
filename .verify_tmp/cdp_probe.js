// CDP 探针: 量出手机宽度下哪些元素的右边缘超出视口 (找横向溢出元凶)
const PORT = 9223;
const sleep = (ms) => new Promise(r => setTimeout(r, ms));

async function getWs() {
    for (let i = 0; i < 30; i++) {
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
    await send('Emulation.setDeviceMetricsOverride', { width: 400, height: 900, deviceScaleFactor: 1, mobile: true });
    await send('Page.navigate', { url: 'http://localhost:8080/' });
    await sleep(2500);

    const expr = `(() => {
        const iw = window.innerWidth;
        const bad = [];
        document.querySelectorAll('*').forEach(el => {
            const r = el.getBoundingClientRect();
            if (r.width > 0 && r.right > iw + 1) {
                bad.push({
                    tag: el.tagName, cls: (el.className && el.className.toString().slice(0, 40)) || '',
                    id: el.id || '', right: Math.round(r.right), w: Math.round(r.width)
                });
            }
        });
        return {
            innerWidth: iw,
            docScrollWidth: document.documentElement.scrollWidth,
            bodyScrollWidth: document.body.scrollWidth,
            badCount: bad.length,
            bad: bad.slice(0, 25)
        };
    })()`;
    const res = await send('Runtime.evaluate', { expression: expr, returnByValue: true });
    console.log(JSON.stringify(res.result && res.result.result && res.result.result.value, null, 2));
    ws.close();
    process.exit(0);
})().catch(e => { console.error('PROBE_ERROR', e.message); process.exit(1); });
