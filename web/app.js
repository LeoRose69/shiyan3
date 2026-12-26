// 机器人控制面板前端逻辑 (v0.2: 可动版)
// 功能: 轮询 /status 显示状态; 发送 上电/回零/停止/MoveJ/MoveL/Jog/示教/IO 指令

// ==================== 配置 ====================
// 后端地址自动跟随页面地址: 本机开 localhost 就用 localhost, 外部开 IP 就用该 IP
const API_BASE = `${window.location.protocol}//${window.location.host}`;
const UPDATE_INTERVAL = 100;  // 100ms 轮询一次状态

// ==================== 全局状态 ====================
let isConnected = false;
let updateTimer = null;
let lastStatus = null;        // 最近一次 /status 的数据 (填入当前位姿、示教等要用)

// ==================== DOM 引用 ====================
const elements = {};

window.addEventListener('DOMContentLoaded', () => {
    const $ = (id) => document.getElementById(id);
    elements.ledPower = $('ledPower');
    elements.ledMoving = $('ledMoving');
    elements.ledBusy = $('ledBusy');
    elements.ledDemo = $('ledDemo');
    elements.connStatus = $('connStatus');
    elements.currentCmd = $('currentCmd');
    elements.lastError = $('lastError');
    elements.mscOut = $('mscOut');
    elements.joints = [];
    for (let i = 0; i < 6; i++) elements.joints[i] = $('joint' + i);
    elements.toolX = $('toolX'); elements.toolY = $('toolY'); elements.toolZ = $('toolZ');
    elements.toolYaw = $('toolYaw'); elements.toolPitch = $('toolPitch'); elements.toolRoll = $('toolRoll');
    elements.visionText = $('visionText');

    // 生成 MoveJ 的 6 个关节输入框 (容器不存在=旧页面缓存混用时跳过, 不能连环报错中断后面的绑定)
    const ji = $('jointsInputs');
    elements.jointInputs = [];
    if (ji) {
        for (let i = 0; i < 6; i++) {
            const div = document.createElement('div');
            div.className = 'field';
            div.innerHTML = `<label>关节${i + 1} (度)</label><input type="number" step="0.1">`;
            ji.appendChild(div);
            elements.jointInputs.push(div.querySelector('input'));
        }
    }

    // 生成 Jog 的 6 行按钮
    const jr = $('jogRows');
    if (jr) {
        for (let j = 0; j < 6; j++) {
            const row = document.createElement('div');
            row.className = 'jog-row';
            row.innerHTML =
                `<span class="jog-name">关节${j + 1}</span>` +
                `<button class="btn-io btn-small" data-joint="${j + 1}" data-dir="-1">− 负向</button>` +
                `<button class="btn-io btn-small" data-joint="${j + 1}" data-dir="1">+ 正向</button>`;
            jr.appendChild(row);
        }
        jr.addEventListener('click', onJogClick);
    }

    // 生成笛卡尔 Jog 的 6 行按钮 (基坐标系 X/Y/Z/Yaw/Pitch/Roll)
    const cartDefs = [
        { axis: 'x', name: 'X轴' }, { axis: 'y', name: 'Y轴' }, { axis: 'z', name: 'Z轴' },
        { axis: 'yaw', name: 'Yaw' }, { axis: 'pitch', name: 'Pitch' }, { axis: 'roll', name: 'Roll' }
    ];
    const cjr = $('cartJogRows');
    if (cjr) {
        cartDefs.forEach(d => {
            const row = document.createElement('div');
            row.className = 'jog-row';
            row.innerHTML =
                `<span class="jog-name">${d.name}</span>` +
                `<button class="btn-io btn-small" data-cart-axis="${d.axis}" data-dir="-1">− 负向</button>` +
                `<button class="btn-io btn-small" data-cart-axis="${d.axis}" data-dir="1">+ 正向</button>`;
            cjr.appendChild(row);
        });
        cjr.addEventListener('click', onCartJogClick);
    }

    // IO 按钮 (事件委托)
    document.querySelectorAll('[data-io]').forEach(btn => {
        btn.addEventListener('click', () => onIoAction(btn.dataset.io));
    });

    // 按钮绑定 (安全助手: 元素缺失=旧页面缓存时只警告跳过, 不能因为一个按钮缺失就中断后面全部绑定 —— 这正是旧版混用时蜡烛位/Jog切换同时失效的原因)
    const on = (id, ev, fn) => {
        const el = $(id);
        if (el && typeof fn === 'function') el.addEventListener(ev, fn);
        else console.warn('绑定跳过: 元素或函数不存在', id, typeof fn);
    };
    on('btnPowerOn', 'click', () => sendPower(true));
    on('btnPowerOff', 'click', () => sendPower(false));
    on('btnHome', 'click', onHome);
    on('btnCandle', 'click', onCandle);
    on('btnStop', 'click', onStop);
    on('btnMove', 'click', onMove);
    on('btnFillCurrent', 'click', fillCurrentPose);
    on('moveMode', 'change', onMoveModeChange);
    on('jogMode', 'change', onJogModeChange);
    on('btnTeachRecord', 'click', onTeachRecord);
    on('btnTeachPlay', 'click', onTeachPlay);
    on('btnTeachClear', 'click', onTeachClear);
    on('teachList', 'click', onTeachListClick);
    on('btnVisionDetect', 'click', onVisionDetect);
    on('btnVisionCenter', 'click', onVisionCenter);
    on('btnVisionPick', 'click', onVisionPick);

    onMoveModeChange();
    onJogModeChange();
    refreshTeachList();
    startUpdate();
});

// ==================== 工具: 发 POST JSON 并检查返回 ====================
async function postJSON(path, bodyObj) {
    const resp = await fetch(`${API_BASE}${path}`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(bodyObj || {})
    });
    const data = await resp.json().catch(() => ({}));
    if (!data.ok) throw new Error(data.error || ('HTTP ' + resp.status));
    return data;
}
function numVal(id, def) {
    const v = parseFloat(document.getElementById(id).value);
    return isNaN(v) ? def : v;
}
function showResult(data) {
    if (data && data.status) console.log(data.status);
}
async function safePost(path, bodyObj, okMsg) {
    try {
        const data = await postJSON(path, bodyObj);
        console.log(okMsg || data.status);
        return data;
    } catch (e) {
        alert('指令被拒绝/失败: ' + e.message);
        console.error(path, e);
        return null;
    }
}

// ==================== 状态轮询 ====================
async function fetchStatus() {
    try {
        const resp = await fetch(`${API_BASE}/status`);
        if (!resp.ok) throw new Error('HTTP ' + resp.status);
        const data = await resp.json();
        lastStatus = data;
        if (!isConnected) { isConnected = true; updateConnectionStatus(true); }
        updateUI(data);
    } catch (e) {
        if (isConnected) { isConnected = false; updateConnectionStatus(false); }
        console.error('获取状态失败:', e);
    }
}

function setLed(el, on) {
    if (!el) return;
    el.classList.toggle('on', !!on);
    el.classList.toggle('off', !on);
}

function updateUI(data) {
    if (!elements.ledPower) return;  // 旧页面混用时元素可能缺失, 直接跳过本帧渲染而不是报错刷屏
    setLed(elements.ledPower, data.powered);
    setLed(elements.ledMoving, data.moving);
    setLed(elements.ledBusy, data.busy);
    setLed(elements.ledDemo, data.demo);
    if (data.demo) elements.ledDemo.classList.add('on');

    const joints = data.joints || [];
    for (let i = 0; i < 6; i++) {
        if (elements.joints[i] && joints[i] !== undefined)
            elements.joints[i].textContent = Number(joints[i]).toFixed(3);
    }
    const xyz = data.tool_xyz || [];
    if (xyz[0] !== undefined) elements.toolX.textContent = Number(xyz[0]).toFixed(4);
    if (xyz[1] !== undefined) elements.toolY.textContent = Number(xyz[1]).toFixed(4);
    if (xyz[2] !== undefined) elements.toolZ.textContent = Number(xyz[2]).toFixed(4);
    // tool_rpy 顺序为 [yaw(Z), pitch(Y), roll(X)] 弧度, 页面显示度
    const rpy = data.tool_rpy || [];
    const rad2deg = 180 / Math.PI;
    if (rpy[0] !== undefined && elements.toolYaw) elements.toolYaw.textContent = (Number(rpy[0]) * rad2deg).toFixed(1);
    if (rpy[1] !== undefined && elements.toolPitch) elements.toolPitch.textContent = (Number(rpy[1]) * rad2deg).toFixed(1);
    if (rpy[2] !== undefined && elements.toolRoll) elements.toolRoll.textContent = (Number(rpy[2]) * rad2deg).toFixed(1);
    if (elements.visionText) {
        if (data.vision_text) elements.visionText.textContent = data.vision_text;
        else if (!data.vision_ready) elements.visionText.textContent = '相机未就绪。演示模式会自动使用假检测；真机请检查 MVS/OpenCV 编译与相机连接。';
        else if (!data.vision_calibrated) elements.visionText.textContent = '相机已就绪但未标定：只能识别像素，不能自动对中。';
        else elements.visionText.textContent = '相机已就绪，尚未识别。先把机器人移到固定拍照位，再点“仅识别”。';
    }

    elements.currentCmd.textContent = data.current_cmd ? ('当前命令: ' + data.current_cmd) : '';
    elements.lastError.textContent = data.last_error ? ('⚠ ' + data.last_error) : '';
    elements.mscOut.textContent = '0x' + (Number(data.msc_out || 0) & 0xFF).toString(16).padStart(2, '0').toUpperCase();
}

function updateConnectionStatus(connected) {
    elements.connStatus.textContent = connected ? '● 已连接' : '● 连接断开';
    elements.connStatus.style.background = connected ? 'rgba(16, 185, 129, 0.9)' : 'rgba(239, 68, 68, 0.9)';
}

// ==================== 上电/下电 ====================
async function sendPower(on) {
    if (!on && !confirm('确定要下电吗？运动中的机器人会立即停止。')) return;
    await safePost('/power', { on: on }, on ? '上电请求已发送' : '下电请求已发送');
}

// ==================== 末端运动 ====================
async function onHome() {
    if (!confirm('回到机械零位 (关节角 0,0,90,0,-90,0)? 请确认周围无障碍物。')) return;
    await safePost('/home', { speed: numVal('moveSpeed', 30) }, '回机械零位命令已下发');
}

async function onCandle() {
    if (!confirm('回到蜡烛位 (六关节全 0°)? 请确认周围无障碍物。')) return;
    await safePost('/candle', { speed: numVal('moveSpeed', 30) }, '回蜡烛位命令已下发');
}

async function onStop() {
    await safePost('/stop', {}, '停止命令已下发');
}

function onMoveModeChange() {
    const modeEl = document.getElementById('moveMode');
    if (!modeEl || !document.getElementById('jointsInputs')) { console.warn('移动方式元素缺失, 跳过 (请 Ctrl+F5 强刷页面)'); return; }
    const mode = modeEl.value;
    document.getElementById('jointsInputs').classList.toggle('hidden', mode !== 'movej');
    document.getElementById('xyzInputs').classList.toggle('hidden', mode !== 'movel');
    document.getElementById('rpyInputs').classList.toggle('hidden', mode !== 'movel');
    document.getElementById('movelHint').classList.toggle('hidden', mode !== 'movel');
    document.getElementById('speedLabel').textContent =
        mode === 'movej' ? '速度 % (MoveJ: 1~100)' : '直线速度参数 (实验值 50)';
    const sp = document.getElementById('moveSpeed');
    if (mode === 'movel' && Number(sp.value) <= 100) sp.value = 50;
}

function fillCurrentPose() {
    if (!lastStatus) return;
    const mode = document.getElementById('moveMode').value;
    if (mode === 'movej') {
        (lastStatus.joints || []).forEach((v, i) => {
            if (elements.jointInputs[i]) elements.jointInputs[i].value = Number(v).toFixed(2);
        });
    } else {
        const xyz = lastStatus.tool_xyz || [];
        document.getElementById('inX').value = xyz[0] !== undefined ? (xyz[0] * 1000).toFixed(1) : '';
        document.getElementById('inY').value = xyz[1] !== undefined ? (xyz[1] * 1000).toFixed(1) : '';
        document.getElementById('inZ').value = xyz[2] !== undefined ? (xyz[2] * 1000).toFixed(1) : '';
        // tool_rpy 弧度 -> 度, 顺序 [yaw, pitch, roll]
        const rpy = lastStatus.tool_rpy || [];
        const rad2deg = 180 / Math.PI;
        document.getElementById('inYaw').value = rpy[0] !== undefined ? (rpy[0] * rad2deg).toFixed(1) : '';
        document.getElementById('inPitch').value = rpy[1] !== undefined ? (rpy[1] * rad2deg).toFixed(1) : '';
        document.getElementById('inRoll').value = rpy[2] !== undefined ? (rpy[2] * rad2deg).toFixed(1) : '';
    }
}

async function onMove() {
    const mode = document.getElementById('moveMode').value;
    const speed = numVal('moveSpeed', mode === 'movej' ? 30 : 50);
    if (mode === 'movej') {
        const joints = elements.jointInputs.map(inp => {
            const v = parseFloat(inp.value);
            return isNaN(v) ? 0 : v;
        });
        await safePost('/movej', { joints: joints, speed: speed }, 'MoveJ 命令已下发');
    } else {
        // 前端输入 mm / 度, 接口用米 / 弧度; 姿态角三个都填才发, 全空 = 保持当前姿态
        const body = {
            x: numVal('inX', 0) / 1000,
            y: numVal('inY', 0) / 1000,
            z: numVal('inZ', 0) / 1000,
            speed: speed
        };
        const degVals = ['inYaw', 'inPitch', 'inRoll'].map(id => parseFloat(document.getElementById(id).value));
        const filled = degVals.filter(v => !isNaN(v)).length;
        if (filled > 0 && filled < 3) { alert('姿态角要么三个都填 (Yaw/Pitch/Roll), 要么全空 (保持当前姿态)。'); return; }
        if (filled === 3) {
            const rad = Math.PI / 180;
            body.yaw = degVals[0] * rad;
            body.pitch = degVals[1] * rad;
            body.roll = degVals[2] * rad;
        }
        await safePost('/movel', body, 'MoveL 命令已下发');
    }
}

// ==================== Jog ====================
function onJogModeChange() {
    const jogModeEl = document.getElementById('jogMode');
    const jointPanel = document.getElementById('jointJogPanel');
    const cartPanel = document.getElementById('cartJogPanel');
    if (!jogModeEl || !jointPanel || !cartPanel) { console.warn('Jog面板元素缺失, 跳过模式切换 (页面或app.js可能为旧缓存, 请 Ctrl+F5 强刷)'); return; }
    const mode = jogModeEl.value;
    jointPanel.classList.toggle('hidden', mode !== 'joint');
    cartPanel.classList.toggle('hidden', mode !== 'cart');
    document.getElementById('jogSpeedLabel').textContent = mode === 'joint' ? '速度 %' : '速度参数 (实验值 50)';
    document.getElementById('jogHint').textContent = mode === 'joint'
        ? '每点一次按钮 = 该关节往对应方向走一个步长 (其他关节不动)。大步长请先小步试。'
        : '每点一次按钮 = 末端沿基坐标系该轴走一个步长 (平移 mm / 旋转 °), 其余轴保持; 走 MoveL 安全检查, 靠近奇异位时会被拒绝。';
    const sp = document.getElementById('jogSpeed');
    if (mode === 'cart' && Number(sp.value) <= 100) sp.value = 50;
}

async function onJogClick(e) {
    const btn = e.target.closest('button[data-joint]');
    if (!btn) return;
    const joint = Number(btn.dataset.joint);
    const dir = Number(btn.dataset.dir);
    const step = numVal('jogStep', 1);
    await safePost('/jog', { joint: joint, delta: dir * step, speed: numVal('jogSpeed', 20) },
        `Jog 已下发: 关节${joint} ${dir > 0 ? '+' : '-'}${step}°`);
}

async function onCartJogClick(e) {
    const btn = e.target.closest('button[data-cart-axis]');
    if (!btn) return;
    const axis = btn.dataset.cartAxis;
    const dir = Number(btn.dataset.dir);
    const isRot = (axis === 'yaw' || axis === 'pitch' || axis === 'roll');
    const step = isRot ? numVal('cartStepDeg', 5) : numVal('cartStepMm', 5);
    await safePost('/cartjog', { axis: axis, delta: dir * step, speed: numVal('jogSpeed', 50) },
        `笛卡尔步进已下发: ${axis} ${dir > 0 ? '+' : '-'}${step}${isRot ? '°' : 'mm'}`);
}

// ==================== 示教 ====================
async function refreshTeachList() {
    try {
        const resp = await fetch(`${API_BASE}/teach`);
        const data = await resp.json();
        const pts = data.points || [];
        const ol = document.getElementById('teachList');
        ol.innerHTML = '';
        pts.forEach((p, idx) => {
            const li = document.createElement('li');
            const kindName = p.kind === 1 ? 'MoveL' : 'MoveJ';
            const poseStr = (p.pose || []).map(v => Number(v).toFixed(2)).join(', ');
            li.innerHTML = `<b>${escapeHtml(p.name)}</b> (${kindName}, 速度 ${p.speed}) [${poseStr}]` +
                `<button data-del="${idx}">删除</button>`;
            ol.appendChild(li);
        });
        if (pts.length === 0) ol.innerHTML = '<li>还没有示教点: 先把机器人移到目标位置, 点上方记录按钮</li>';
        const placeSel = document.getElementById('visionPlaceSelect');
        if (placeSel) {
            const prev = placeSel.value;
            placeSel.innerHTML = '<option value="-1">只拾取，不放置</option>';
            pts.forEach((p, idx) => {
                const opt = document.createElement('option');
                opt.value = String(idx);
                opt.textContent = `${idx + 1}. ${p.name}`;
                placeSel.appendChild(opt);
            });
            placeSel.value = Array.prototype.some.call(placeSel.options, o => o.value === prev) ? prev : '-1';
        }
    } catch (e) {
        console.error('获取示教列表失败:', e);
    }
}
function escapeHtml(s) {
    return String(s).replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}

async function onTeachRecord() {
    const body = {
        name: document.getElementById('teachName').value.trim(),
        kind: document.getElementById('teachKind').value,
        speed: numVal('teachSpeed', 30)
    };
    if (await safePost('/teach/record', body, '示教点已记录')) refreshTeachList();
}

async function onTeachListClick(e) {
    const btn = e.target.closest('button[data-del]');
    if (!btn) return;
    if (await safePost('/teach/delete', { index: Number(btn.dataset.del) }, '已删除示教点'))
        refreshTeachList();
}

async function onTeachPlay() {
    if (!confirm('按记录顺序依次执行全部示教点? 路径上请无障碍物。')) return;
    await safePost('/teach/play', {}, '示教回放已开始');
}

async function onTeachClear() {
    if (!confirm('确定清空全部示教点吗?')) return;
    if (await safePost('/teach/clear', {}, '已清空')) refreshTeachList();
}

// ==================== 末端相机 ====================
function visionBody(includePlace) {
    const body = {
        shape: document.getElementById('visionShape') ? document.getElementById('visionShape').value : 'any',
        speed: numVal('visionSpeed', 30)
    };
    if (includePlace) {
        body.descend_mm = numVal('visionDescend', 65);
        const sel = document.getElementById('visionPlaceSelect');
        body.place_index = sel ? (Number(sel.value) || 0) : -1;
        if (sel && sel.value === '-1') body.place_index = -1;
    }
    return body;
}

async function onVisionDetect() {
    await safePost('/vision/detect', visionBody(false), '相机识别命令已下发，结果看相机状态');
}

async function onVisionCenter() {
    if (!confirm('按识别结果自动XY对中（不下探）? 请确认机器人已在固定拍照位且周围无障碍。')) return;
    await safePost('/vision/center', visionBody(false), '视觉对中命令已下发');
}

async function onVisionPick() {
    const sel = document.getElementById('visionPlaceSelect');
    const placeText = sel && sel.value !== '-1' ? sel.options[sel.selectedIndex].textContent : '只拾取，不放置';
    const descend = numVal('visionDescend', 65);
    if (!confirm(`执行吸盘抓取? 下探 ${descend}mm，放置点: ${placeText}。请确认物料位置和吸盘高度，急停在手边。`)) return;
    await safePost('/vision/pick', visionBody(true), '视觉抓取命令已下发');
}

// ==================== IO ====================
async function onIoAction(action) {
    await safePost('/io', { action: action }, 'IO 命令已下发: ' + action);
}

// ==================== 定时器 ====================
function startUpdate() {
    if (updateTimer) clearInterval(updateTimer);
    fetchStatus();
    updateTimer = setInterval(fetchStatus, UPDATE_INTERVAL);
}
function stopUpdate() {
    if (updateTimer) { clearInterval(updateTimer); updateTimer = null; }
}
window.addEventListener('beforeunload', stopUpdate);
