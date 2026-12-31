// ESTUN 6轴机械臂示教与运动控制台
// 参考 demo_presented_by_teacher/Kingtrol_for_Codroid_S5 的布局设计

const API_BASE = `${window.location.protocol}//${window.location.host}`;

// ==================== 全局状态 ====================
let liveState = null;
let initializedInputs = false;
let jointStep = 5.0;
let posStep = 10;  // /cartjog 平移用毫米，旋转用度
let connected = false, lastUpdate = 0;
const cartKeys = ['x', 'y', 'z', 'rz', 'ry', 'rx'];
const jointKeys = ['j1','j2','j3','j4','j5','j6'];
let rotStep = 5.0;

// Three.js 对象
let scene, camera, renderer, controls;
let robotParts = [];
let gridHelper, axesHelper;
let showGhost = true, showTrail = true, showAxes = true;
let ghostRoot, ghostParts = [], trailLine;
const trailPoints = [];
const baseHeight = 0.18; // 运动库基坐标原点相对 URDF 底座的高度，米

// ==================== 页面初始化 ====================
document.addEventListener('DOMContentLoaded', () => {
  initDOM();
  pollStatus();
  try {
    init3D();
  } catch (err) {
    // 浏览器不支持 WebGL 时，状态栏仍能独立工作。
    console.error('3D 初始化失败', err);
    document.getElementById('urdfModelTag').textContent = '3D 初始化失败';
    document.getElementById('viewerWrap').textContent = typeof THREE === 'undefined'
      ? '未找到 Three.js，请检查 web/libs 目录。'
      : '无法启动 3D 画面，请检查浏览器的 WebGL 支持和硬件加速设置。';
  }
});

// ==================== DOM 初始化 ====================
function initDOM() {
  // 当前关节读数卡片
  const cjGrid = document.getElementById('curJointsGrid');
  let cjHtml = '';
  for (let i = 1; i <= 6; i++) {
    cjHtml += `
      <div class="readout-item">
        <div class="readout-label"><span>关节 J${i}</span><span>deg</span></div>
        <div class="readout-val" id="cur_j${i}">--</div>
        <div class="readout-sub" id="cur_inc${i}">Inc: --</div>
      </div>`;
  }
  cjGrid.innerHTML = cjHtml;

  // 当前笛卡尔读数卡片
  const ccGrid = document.getElementById('curCartGrid');
  const cartLabels = [
    { key: 'x', label: 'X 位置', unit: 'm' },
    { key: 'y', label: 'Y 位置', unit: 'm' },
    { key: 'z', label: 'Z 位置', unit: 'm' },
    { key: 'rz', label: 'Rz (Yaw)', unit: '° 绕Z' },
    { key: 'ry', label: 'Ry (Pitch)', unit: '° 绕Y' },
    { key: 'rx', label: 'Rx (Roll)', unit: '° 绕X' }
  ];
  let ccHtml = '';
  for (let i = 0; i < 6; i++) {
    ccHtml += `
      <div class="readout-item">
        <div class="readout-label"><span>${cartLabels[i].label}</span><span>${cartLabels[i].unit}</span></div>
        <div class="readout-val" id="cur_${cartLabels[i].key}">--</div>
      </div>`;
  }
  ccGrid.innerHTML = ccHtml;

  // 目标关节角输入行
  const tjRows = document.getElementById('targetJointRows');
  let tjHtml = '';
  for (let i = 1; i <= 6; i++) {
    tjHtml += `
      <div class="input-row">
        <div class="axis-name">关节 J${i} <small>°</small></div>
        <button class="nudge-btn" title="J${i} 负向点动" onclick="jogJoint(${i}, -1)">−</button>
        <input type="number" id="target_j${i}" value="0" step="0.01" oninput="updateJointDelta(${i})" />
        <button class="nudge-btn" title="J${i} 正向点动" onclick="jogJoint(${i}, 1)">+</button>
        <div class="delta-tag" id="delta_j${i}">Δ 0.00°</div>
      </div>`;
  }
  tjRows.innerHTML = tjHtml;

  // 目标笛卡尔位姿输入行
  const tcRows = document.getElementById('targetCartRows');
  const cartInputs = [
    { key: 'x', label: 'X 位置', unit: 'm', step: 0.001 },
    { key: 'y', label: 'Y 位置', unit: 'm', step: 0.001 },
    { key: 'z', label: 'Z 位置', unit: 'm', step: 0.001 },
    { key: 'rz', label: 'Rz (Yaw)', unit: '° 绕Z', step: 0.1 },
    { key: 'ry', label: 'Ry (Pitch)', unit: '° 绕Y', step: 0.1 },
    { key: 'rx', label: 'Rx (Roll)', unit: '° 绕X', step: 0.1 }
  ];
  let tcHtml = '';
  for (let i = 0; i < 6; i++) {
    tcHtml += `
      <div class="input-row">
        <div class="axis-name">${cartInputs[i].label} <small>${cartInputs[i].unit}</small></div>
        <button class="nudge-btn" title="${cartInputs[i].label} 负向点动" onclick="jogCart(${i}, -1)">−</button>
        <input type="number" id="target_${cartInputs[i].key}" value="0" step="${cartInputs[i].step}" oninput="updateCartDelta('${cartInputs[i].key}')" />
        <button class="nudge-btn" title="${cartInputs[i].label} 正向点动" onclick="jogCart(${i}, 1)">+</button>
        <div class="delta-tag" id="delta_${cartInputs[i].key}">Δ 0</div>
      </div>`;
  }
  tcRows.innerHTML = tcHtml;

  tjRows.addEventListener('input', updateGhost);
  initializedInputs = true;
}

// ==================== 3D 可视化 ====================
function init3D() {
  const canvas = document.getElementById('robotCanvas');

  // 场景
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0a0e16);

  // 相机
  camera = new THREE.PerspectiveCamera(50, 1, 0.01, 100);

  // 渲染器
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  onWindowResize();

  // 轨道控制
  if (typeof THREE.OrbitControls !== 'undefined') {
    controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.05;
  }
  setCamPreset('iso');

  // 灯光
  const ambientLight = new THREE.HemisphereLight(0xf5f8ff, 0x8796b0, 0.52);
  scene.add(ambientLight);
  const directionalLight = new THREE.DirectionalLight(0xffffff, 0.62);
  directionalLight.position.set(6, 8, 3);
  scene.add(directionalLight);
  const directionalLight2 = new THREE.DirectionalLight(0xcadfff, 0.46);
  directionalLight2.position.set(-6, 4, -4);
  scene.add(directionalLight2);

  // 网格地面
  gridHelper = new THREE.GridHelper(4, 20, 0x334155, 0x1e293b);
  gridHelper.position.y = 0;
  scene.add(gridHelper);

  // 坐标轴
  axesHelper = new THREE.AxesHelper(0.5);
  axesHelper.rotation.x = -Math.PI / 2;  // 与 URDF 基坐标系一起转到 Y 朝上的场景
  axesHelper.position.y = 0.01;
  scene.add(axesHelper);

  // 加载真实 URDF 模型
  loadURDFModel();

  // 栏宽或高度改变时也要同步相机和绘图缓冲区
  if (window.ResizeObserver) new ResizeObserver(onWindowResize).observe(canvas);
  else window.addEventListener('resize', onWindowResize);

  // 动画循环
  animate();
}

function createRobotModel() {
  // 改进的机器人模型：白色/浅灰色圆柱体，类似 demo 风格
  const whiteMat = new THREE.MeshPhongMaterial({
    color: 0xe2e8f0,
    specular: 0x666666,
    shininess: 30
  });
  const grayMat = new THREE.MeshPhongMaterial({
    color: 0x94a3b8,
    specular: 0x444444,
    shininess: 20
  });

  // 基座（固定）
  const baseGeo = new THREE.CylinderGeometry(0.12, 0.15, 0.08, 32);
  const base = new THREE.Mesh(baseGeo, whiteMat);
  base.position.y = 0.04;
  scene.add(base);

  // 关节1（绕Y轴旋转，基座旋转）
  const j1Group = new THREE.Group();
  j1Group.position.y = 0.08;
  scene.add(j1Group);

  // 立柱（J1到J2）
  const link1Geo = new THREE.CylinderGeometry(0.07, 0.07, 0.4, 16);
  const link1 = new THREE.Mesh(link1Geo, whiteMat);
  link1.position.y = 0.2;
  j1Group.add(link1);

  // 关节2（绕Z轴旋转，大臂俯仰）
  const j2Group = new THREE.Group();
  j2Group.position.set(0, 0.4, 0);
  j1Group.add(j2Group);

  // 大臂连杆
  const link2Geo = new THREE.CylinderGeometry(0.05, 0.05, 0.5, 16);
  const link2 = new THREE.Mesh(link2Geo, grayMat);
  link2.rotation.z = Math.PI / 2;
  link2.position.x = 0.25;
  j2Group.add(link2);

  // 关节3（绕Z轴旋转，小臂俯仰）
  const j3Group = new THREE.Group();
  j3Group.position.set(0.5, 0, 0);
  j2Group.add(j3Group);

  // 小臂连杆
  const link3Geo = new THREE.CylinderGeometry(0.04, 0.04, 0.4, 16);
  const link3 = new THREE.Mesh(link3Geo, whiteMat);
  link3.rotation.z = Math.PI / 2;
  link3.position.x = 0.2;
  j3Group.add(link3);

  // 关节4（绕X轴旋转，腕部旋转）
  const j4Group = new THREE.Group();
  j4Group.position.set(0.4, 0, 0);
  j3Group.add(j4Group);

  // 腕部1
  const link4Geo = new THREE.CylinderGeometry(0.03, 0.03, 0.15, 12);
  const link4 = new THREE.Mesh(link4Geo, grayMat);
  link4.rotation.z = Math.PI / 2;
  link4.position.x = 0.075;
  j4Group.add(link4);

  // 关节5（绕Z轴旋转，腕部俯仰）
  const j5Group = new THREE.Group();
  j5Group.position.set(0.15, 0, 0);
  j4Group.add(j5Group);

  // 腕部2
  const link5Geo = new THREE.CylinderGeometry(0.025, 0.025, 0.08, 12);
  const link5 = new THREE.Mesh(link5Geo, whiteMat);
  link5.rotation.z = Math.PI / 2;
  link5.position.x = 0.04;
  j5Group.add(link5);

  // 关节6（绕X轴旋转，法兰旋转）
  const j6Group = new THREE.Group();
  j6Group.position.set(0.08, 0, 0);
  j5Group.add(j6Group);

  // 末端法兰
  const endGeo = new THREE.CylinderGeometry(0.03, 0.025, 0.04, 16);
  const endEffector = new THREE.Mesh(endGeo, grayMat);
  endEffector.rotation.z = Math.PI / 2;
  endEffector.position.x = 0.02;
  j6Group.add(endEffector);

  // TCP 指示点
  const tcpGeo = new THREE.SphereGeometry(0.015, 16, 16);
  const tcpMat = new THREE.MeshBasicMaterial({ color: 0x10b981 });
  const tcpPoint = new THREE.Mesh(tcpGeo, tcpMat);
  tcpPoint.position.x = 0.05;
  j6Group.add(tcpPoint);

  // 保存各关节组以便更新
  robotParts = [j1Group, j2Group, j3Group, j4Group, j5Group, j6Group];
}

async function loadURDFModel() {
  document.getElementById('urdfModelTag').textContent = '正在加载 URDF 模型...';

  try {
    // 检查 STLLoader 是否可用
    if (typeof THREE.STLLoader === 'undefined') {
      throw new Error('STLLoader 未加载');
    }

    // 1. 读取 URDF 文件
    const urdfPath = 'S5-90 Eco/S5-90 Eco 2024.10.11.urdf';
    console.log('尝试加载 URDF:', urdfPath);
    const urdfRes = await fetch(urdfPath);
    if (!urdfRes.ok) {
      throw new Error(`URDF 文件读取失败: ${urdfRes.status} ${urdfRes.statusText}`);
    }
    const urdfText = await urdfRes.text();
    console.log('URDF 文件读取成功，长度:', urdfText.length);

    // 2. 解析 XML
    const parser = new DOMParser();
    const xmlDoc = parser.parseFromString(urdfText, 'text/xml');

    // 检查解析错误
    if (xmlDoc.querySelector('parsererror')) {
      throw new Error('URDF XML 解析失败');
    }

    // 3. 提取 links
    const links = {};
    const linkElements = xmlDoc.querySelectorAll('link');
    linkElements.forEach(linkEl => {
      const name = linkEl.getAttribute('name');
      const visualEl = linkEl.querySelector('visual geometry mesh');
      if (visualEl) {
        const filename = visualEl.getAttribute('filename');
        const meshPath = filename.replace('package://', '');
        links[name] = { meshPath, name };
      }
    });

    // 4. 提取 joints
    const joints = [];
    const jointElements = xmlDoc.querySelectorAll('joint');
    jointElements.forEach(jointEl => {
      const name = jointEl.getAttribute('name');
      const type = jointEl.getAttribute('type');
      if (type !== 'revolute' && type !== 'continuous') return;

      const parent = jointEl.querySelector('parent').getAttribute('link');
      const child = jointEl.querySelector('child').getAttribute('link');
      const originEl = jointEl.querySelector('origin');
      const axisEl = jointEl.querySelector('axis');

      const origin = {
        xyz: originEl ? originEl.getAttribute('xyz').split(' ').map(Number) : [0, 0, 0],
        rpy: originEl ? originEl.getAttribute('rpy').split(' ').map(Number) : [0, 0, 0]
      };
      const axis = axisEl ? axisEl.getAttribute('xyz').split(' ').map(Number) : [0, 0, 1];

      joints.push({ name, type, parent, child, origin, axis });
    });

    console.log('提取到的 links:', Object.keys(links));
    console.log('提取到的 joints:', joints.map(j => j.name));
    document.getElementById('urdfModelTag').textContent = `正在加载 ${Object.keys(links).length} 个 STL 文件...`;

    // 5. 加载所有 STL 文件
    const stlLoader = new THREE.STLLoader();
    const loadPromises = Object.entries(links).map(([name, info]) => {
      return new Promise((resolve, reject) => {
        console.log(`开始加载 STL: ${name} -> ${info.meshPath}`);
        stlLoader.load(
          info.meshPath,
          (geometry) => {
            info.geometry = geometry;
            console.log(`✓ 已加载: ${name}`);
            resolve();
          },
          undefined,
          (error) => {
            console.error(`✗ STL 加载失败: ${name} (路径: ${info.meshPath})`, error);
            reject(new Error(`无法读取 ${info.meshPath}`));
          }
        );
      });
    });

    await Promise.all(loadPromises);

    // 6. 参考老师的配色，用深灰区分底座、腕部和法兰。
    const whiteMat = new THREE.MeshPhongMaterial({
      color: 0xe1e7ef,
      specular: 0x303642,
      shininess: 28
    });
    const grayMat = whiteMat.clone();
    grayMat.color.setHex(0x617088);

    // 7. 这套 S5 的 STL 和 URDF 均以米为单位，visual 原点均为零。
    // 保留 STL 的装配坐标，单独居中或缩放零件会让它们与关节错位。
    const linkGroups = {};
    for (const [name, info] of Object.entries(links)) {
      linkGroups[name] = new THREE.Group();
      linkGroups[name].userData.linkName = name;
      const material = ['base_link', 'Link4', 'Link6'].includes(name) ? grayMat : whiteMat;
      linkGroups[name].add(new THREE.Mesh(info.geometry, material));
    }

    // 8. 根据 joint 建立父子关系。与老师 webui.cpp 一致，J4/J5 仅在显示时反向。
    const jointGroups = [];
    for (const joint of joints) {
      const parentGroup = linkGroups[joint.parent];
      const childGroup = linkGroups[joint.child];

      if (parentGroup && childGroup) {
        // 外层：jointGroup（固定的 position 和 origin.rpy）
        const jointGroup = new THREE.Group();
        jointGroup.position.set(...joint.origin.xyz);

        if (joint.origin.rpy[0] !== 0 || joint.origin.rpy[1] !== 0 || joint.origin.rpy[2] !== 0) {
          jointGroup.rotation.set(joint.origin.rpy[0], joint.origin.rpy[1], joint.origin.rpy[2], 'ZYX');
        }

        // 内层：rotationGroup（关节角度旋转）
        const rotationGroup = new THREE.Group();
        rotationGroup.userData = {
          axis: new THREE.Vector3(...joint.axis).normalize(),
          sign: joint.name === 'Joint4' || joint.name === 'Joint5' ? -1 : 1,
          name: joint.name,
          type: joint.type
        };

        // 将子链接添加到旋转组
        rotationGroup.add(childGroup);

        // 将旋转组添加到关节组
        jointGroup.add(rotationGroup);

        // 将关节组添加到父链接
        parentGroup.add(jointGroup);

        // 保存旋转组（用于后续更新关节角度）
        jointGroups.push(rotationGroup);
      }
    }

    if (!linkGroups.base_link || jointGroups.length !== 6) {
      throw new Error('S5 模型缺少底座或关节');
    }
    // URDF 的 Z 轴向上，Three.js 地面法向是 +Y。只转整个模型一次。
    linkGroups.base_link.rotation.x = -Math.PI / 2;
    scene.add(linkGroups.base_link);
    robotParts = jointGroups;
    initPreview(linkGroups.base_link);
    if (liveState) updateRobotPose(liveState.joints);

    document.getElementById('urdfModelTag').textContent = `${Object.keys(links).length} 个部件 · ${jointGroups.length} 关节`;
    console.log('✓ URDF 模型加载完成！');
    console.log(`  - 关节数量: ${jointGroups.length}`);
    console.log(`  - robotParts.length: ${robotParts.length}`);
    console.log(`  - 场景对象数: ${scene.children.length}`);

  } catch (err) {
    console.error('✗ URDF 加载失败:', err);
    console.error('  错误类型:', err.name);
    console.error('  错误消息:', err.message);
    console.error('  正在使用简化模型作为fallback...');
    document.getElementById('urdfModelTag').textContent = `${err.message}，显示简化模型`;
    createRobotModel();
    console.log('✓ 简化模型已创建，robotParts.length:', robotParts.length);
  }
}

function initPreview(root) {
  // 共用 STL 几何体，复制关节树和材质。clone 后轴向量须从原树读取。
  ghostRoot = root.clone(true);
  const blue = new THREE.MeshPhongMaterial({
    color: 0x38bdf8, transparent: true, opacity: 0.32, depthWrite: false
  });
  ghostRoot.traverse(part => {
    if (part.isMesh) part.material = blue;
    if (part.userData.axis) ghostParts.push(part);
  });
  scene.add(ghostRoot);
  trailLine = new THREE.Line(new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ color: 0x10e7a0, depthTest: false, transparent: true }));
  trailLine.renderOrder = 2;
  trailLine.visible = false;
  scene.add(trailLine);
  updateGhost();
}

function setJointRotations(parts, joints) {
  parts.forEach((part, i) => {
    const { axis, sign } = robotParts[i].userData;
    part.quaternion.setFromAxisAngle(axis, sign * joints[i] * Math.PI / 180);
  });
}

function updateGhost() {
  if (!ghostRoot) return;
  const target = readTarget(jointKeys);
  const current = liveState ? liveState.joints : [0,0,0,0,0,0];
  ghostRoot.visible = !!(showGhost && target && target.some((v,i) => Math.abs(v - current[i]) > 0.01));
  if (ghostRoot.visible) setJointRotations(ghostParts, target);
}

function recordTrail(xyz) {
  if (!trailLine || !Array.isArray(xyz) || xyz.length !== 3 || !xyz.every(Number.isFinite)) return;
  const p = new THREE.Vector3(xyz[0], xyz[2] + baseHeight, -xyz[1]);
  const last = trailPoints[trailPoints.length - 1];
  if (last && last.distanceTo(p) < 0.0002) return;
  trailPoints.push(p);
  if (trailPoints.length > 800) trailPoints.shift();
  trailLine.geometry.dispose();
  trailLine.geometry = new THREE.BufferGeometry().setFromPoints(trailPoints);
  trailLine.visible = showTrail && trailPoints.length > 1;
}

function updateRobotPose(joints) {
  if (!robotParts.length || !Array.isArray(joints) || joints.length !== 6 || !joints.every(Number.isFinite)) return;

  // 检查是否是 URDF 模型（有 userData.axis）
  const isURDF = robotParts[0] && robotParts[0].userData && robotParts[0].userData.axis;

  if (isURDF) {
    setJointRotations(robotParts, joints);
    updateGhost();
  } else {
    // 简化模型：直接设置旋转
    if (robotParts.length === 6) {
      robotParts[0].rotation.y = joints[0] * Math.PI / 180;  // J1 绕 Y
      robotParts[1].rotation.z = joints[1] * Math.PI / 180;  // J2 绕 Z
      robotParts[2].rotation.z = joints[2] * Math.PI / 180;  // J3 绕 Z
      robotParts[3].rotation.x = joints[3] * Math.PI / 180;  // J4 绕 X
      robotParts[4].rotation.z = joints[4] * Math.PI / 180;  // J5 绕 Z
      robotParts[5].rotation.x = joints[5] * Math.PI / 180;  // J6 绕 X
    }
  }
}

function animate() {
  requestAnimationFrame(animate);
  if (controls) controls.update();
  renderer.render(scene, camera);
}

function onWindowResize() {
  const canvas = document.getElementById('robotCanvas');
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  camera.aspect = width / height;
  camera.zoom = Math.min(1, camera.aspect / 0.82);
  camera.updateProjectionMatrix();
  renderer.setSize(width, height, false);  // CSS 决定显示尺寸，避免锁死为首次加载时的宽高
}

function setCamPreset(preset) {
  switch(preset) {
    case 'iso':
      camera.position.set(1.25, 1.22, 1.35);
      break;
    case 'drawing':
      camera.position.set(0, 0.55, 1.95);
      break;
    case 'side':
      camera.position.set(1.95, 0.55, 0);
      break;
    case 'top':
      camera.position.set(0, 2.5, 0);
      break;
  }
  camera.lookAt(0, 0.55, 0);
  if (controls) {
    controls.target.set(0, 0.55, 0);
    controls.update();
  }
}

function toggleViewerOpt(opt, btn) {
  switch(opt) {
    case 'ghost':
      showGhost = !showGhost;
      updateGhost();
      break;
    case 'trail':
      showTrail = !showTrail;
      if (trailLine) trailLine.visible = showTrail && trailPoints.length > 1;
      break;
    case 'axes':
      showAxes = !showAxes;
      if (axesHelper) axesHelper.visible = showAxes;
      break;
  }
  btn.classList.toggle('active');
}

function clearTcpTrail() {
  trailPoints.length = 0;
  if (trailLine) {
    trailLine.visible = false;
    trailLine.geometry.dispose();
    trailLine.geometry = new THREE.BufferGeometry();
  }
}

// ==================== 状态轮询 ====================
async function pollStatus(once = false) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), 2000);
  try {
    const res = await fetch(`${API_BASE}/status`, {signal: controller.signal, cache: 'no-store'});
    // Live Server 只提供静态文件。首次请求就没有接口时，保留全零模型，避免每秒刷 10 个 404。
    if (res.status === 404 && !liveState) {
      updateConnectionStatus(false, '静态预览 · 未连接后端');
      return;
    }
    if (!res.ok) throw new Error('网络错误');
    const data = await res.json();
    if (!validVector(data.joints,6) || !validVector(data.tool_xyz,3) || !validVector(data.tool_rpy,3))
      throw new Error('状态数据不完整');
    if (!connected || liveState.demo !== data.demo) clearTcpTrail();
    lastUpdate = Date.now();
    liveState = data;
    updateStatus(data);
    updateRobotPose(data.joints);
    recordTrail(data.tool_xyz);
    if (once) return true;
  } catch (err) {
    updateConnectionStatus(false, err.message);
  } finally {
    clearTimeout(timer);
  }
  if (!once) setTimeout(pollStatus, 100);
}

function showBus(data) {
  const bus = data && !data.demo && data.ethercat;
  const strip = document.getElementById('slaveStrip');
  const dot = document.getElementById('ecDot');
  const label = document.getElementById('ecText');
  if (!bus || !Number.isInteger(bus.online_mask) || !Number.isInteger(bus.op_mask)) {
    dot.className = 'dot';
    label.textContent = data?.demo ? '从站 · 演示' : '从站 · 未知';
    strip.textContent = data?.demo ? '无硬件数据' : '暂无数据';
    return;
  }
  const names = ['MSC', 'J1', 'J2', 'J3', 'J4', 'J5', 'J6', '夹爪'];
  let op = 0;
  strip.replaceChildren();
  names.forEach((name,i) => {
    const online = bus.link_up && (bus.online_mask & (1 << i));
    const ready = online && (bus.op_mask & (1 << i));
    if (ready) op++;
    const item = document.createElement('span');
    item.textContent = name + (ready ? ' OP' : online ? ' 非OP' : ' 离线');
    item.style.color = ready ? '#34d399' : online ? '#fbbf24' : '#fca5a5';
    strip.appendChild(item);
  });
  dot.className = !bus.link_up ? 'dot err' : op === bus.expected && bus.responding === bus.expected ? 'dot ok' : 'dot warn';
  label.textContent = bus.link_up ? `应答 ${bus.responding}/${bus.expected} · OP ${op}` : 'EtherCAT 断链';
}

function updateStatus(data) {
  // 连接状态
  updateConnectionStatus(true, data.demo ? '已连接 · 演示' : '已连接 · 真机');
  showBus(data);
  const notice = document.getElementById('motionNotice');
  notice.textContent = data.last_error || data.current_cmd || '';
  notice.hidden = !notice.textContent;

  // 使能状态
  const pwrDot = document.getElementById('pwrDot');
  const pwrText = document.getElementById('pwrText');
  if (data.powered) {
    pwrDot.className = 'dot ok';
    pwrText.textContent = '使能: 已上电';
  } else {
    pwrDot.className = 'dot';
    pwrText.textContent = '使能: 未上电';
  }

  // 运动状态
  const motDot = document.getElementById('motDot');
  const motText = document.getElementById('motText');
  if (data.moving || data.busy) {
    motDot.className = 'dot warn';
    motText.textContent = '状态: 运动中';
  } else if (data.powered) {
    motDot.className = 'dot ok';
    motText.textContent = '状态: 就绪';
  } else {
    motDot.className = 'dot';
    motText.textContent = '状态: 待机';
  }

  // 当前关节角
  for (let i = 1; i <= 6; i++) {
    const el = document.getElementById(`cur_j${i}`);
    if (el) el.textContent = data.joints[i - 1].toFixed(2) + '°';
    const incEl = document.getElementById(`cur_inc${i}`);
    if (incEl) incEl.textContent = 'Inc: ' + (data.actual_inc?.[i - 1] ?? '--');
  }

  // 当前笛卡尔位姿
  document.getElementById('cur_x').textContent = data.tool_xyz[0].toFixed(6);
  document.getElementById('cur_y').textContent = data.tool_xyz[1].toFixed(6);
  document.getElementById('cur_z').textContent = data.tool_xyz[2].toFixed(6);
  updateZWatch(data);
  updateAxisCheck(data);
  document.getElementById('cur_rz').textContent = (data.tool_rpy[0] * 180 / Math.PI).toFixed(4) + '°';
  document.getElementById('cur_ry').textContent = (data.tool_rpy[1] * 180 / Math.PI).toFixed(4) + '°';
  document.getElementById('cur_rx').textContent = (data.tool_rpy[2] * 180 / Math.PI).toFixed(4) + '°';

  // IO 状态
  const ioOut = document.getElementById('ioOutput');
  if (ioOut) ioOut.textContent = `0x${data.msc_out.toString(16).padStart(2,'0').toUpperCase()}`;

  // 示教点数
  const teachCnt = document.getElementById('teachCount');
  if (teachCnt) teachCnt.textContent = data.teach_count || 0;

  // 相机状态
  if (data.vision_ok !== undefined) {
    const vStatus = document.getElementById('visionStatus');
    const vResult = document.getElementById('visionResult');
    if (vStatus) vStatus.textContent = data.vision_ok ? '识别成功' : '未识别';
    if (vResult) vResult.textContent = data.vision_shape || '--';
  }

  // 绘画状态
  if (data.draw_ready !== undefined) {
    const dStatus = document.getElementById('drawStatus');
    const dStrokes = document.getElementById('drawStrokes');
    const dPoints = document.getElementById('drawPoints');
    if (dStatus) dStatus.textContent = data.draw_text || '就绪';
    if (dStrokes) dStrokes.textContent = data.draw_strokes || '--';
    if (dPoints) dPoints.textContent = data.draw_points || '--';
  }

  // 更新所有增量显示
  if (initializedInputs) {
    for (let i = 1; i <= 6; i++) {
      updateJointDelta(i);
    }
    ['x', 'y', 'z', 'rz', 'ry', 'rx'].forEach(key => updateCartDelta(key));
  }
}

function updateConnectionStatus(ok, msg) {
  if (!ok) {
    freezeZWatch('连接中断');
    updateAxisCheck(null);
    const label = document.getElementById('zWatchNow');
    if (label) label.textContent = '当前 Z 不可用';
  }
  connected = ok;
  const dot = document.getElementById('connDot');
  const text = document.getElementById('connText');
  const source = document.getElementById('poseSource');
  if (source && liveState) {
    source.textContent = connected ? (liveState.demo ? '演示姿态' : '实时关节姿态') : '连接中断，保留上次姿态';
  }
  if (connected) {
    dot.className = 'dot ok';
    text.textContent = msg;
  } else {
    dot.className = 'dot err';
    text.textContent = msg;
    showBus(null);
    document.getElementById('pwrDot').className = document.getElementById('motDot').className = 'dot';
    document.getElementById('pwrText').textContent = '使能: 未知';
    document.getElementById('motText').textContent = '状态: 未知';
    document.getElementById('motionNotice').hidden = true;
  }
}

// ==================== 增量显示 ====================
function updateJointDelta(i) {
  const input = document.getElementById(`target_j${i}`);
  const delta = document.getElementById(`delta_j${i}`);
  if (!input || !delta || !liveState) return;

  const val = parseFloat(input.value) || 0;
  const cur = liveState.joints[i - 1];
  const diff = val - cur;
  delta.textContent = `Δ ${diff.toFixed(2)}°`;
  delta.className = Math.abs(diff) > 0.01 ? 'delta-tag changed' : 'delta-tag';
}

function updateCartDelta(key) {
  const input = document.getElementById(`target_${key}`);
  const delta = document.getElementById(`delta_${key}`);
  if (!input || !delta || !liveState) return;

  const val = parseFloat(input.value) || 0;
  let cur, unit;
  if (key === 'x') {
    cur = liveState.tool_xyz[0];
    unit = 'm';
  } else if (key === 'y') {
    cur = liveState.tool_xyz[1];
    unit = 'm';
  } else if (key === 'z') {
    cur = liveState.tool_xyz[2];
    unit = 'm';
  } else if (key === 'rz') {
    cur = liveState.tool_rpy[0] * 180 / Math.PI;
    unit = '°';
  } else if (key === 'ry') {
    cur = liveState.tool_rpy[1] * 180 / Math.PI;
    unit = '°';
  } else if (key === 'rx') {
    cur = liveState.tool_rpy[2] * 180 / Math.PI;
    unit = '°';
  }
  const diff = val - cur;
  delta.textContent = `Δ ${diff.toFixed(unit === 'm' ? 6 : 4)}${unit}`;
  delta.className = Math.abs(diff) > (unit === 'm' ? 0.0001 : 0.01) ? 'delta-tag changed' : 'delta-tag';
}

// ==================== 标签页切换 ====================
function switchPanelTab(index) {
  const tabs = document.querySelectorAll('.panel-tab');
  const panes = document.querySelectorAll('.tab-pane');

  tabs.forEach((tab, i) => {
    tab.classList.toggle('active', i === index);
  });

  panes.forEach((pane, i) => {
    pane.classList.toggle('active', i === index);
  });
}

// ==================== 步长选择 ====================
function setJointStep(step, btn) {
  jointStep = step;
  document.querySelectorAll('#panelTab0 .step-bar .step-chip').forEach((chip, idx) => {
    if (idx < 4) {  // 只处理关节步长按钮
      chip.classList.toggle('active', chip === btn);
    }
  });
}

function setPosStep(step, btn) {
  posStep = step;
  btn.parentElement.querySelectorAll('.step-chip').forEach(chip => {
    if (chip.textContent.includes('mm')) {
      chip.classList.toggle('active', chip === btn);
    }
  });
}

function setRotStep(step, btn) {
  rotStep = step;
  btn.parentElement.querySelectorAll('.step-chip').forEach(chip => {
    if (chip.textContent.includes('°') && !chip.textContent.includes('mm')) {
      chip.classList.toggle('active', chip === btn);
    }
  });
}

// 目标框的姿态使用度，只有绝对位姿接口使用弧度。
function validVector(values, n) {
  return Array.isArray(values) && values.length === n && values.every(Number.isFinite);
}

function readTarget(keys) {
  const values = keys.map(key => document.getElementById('target_' + key).valueAsNumber);
  return validVector(values, 6) ? values : null;
}

function readPose() {
  return readTarget(cartKeys)?.map((v, i) => i < 3 ? v : v * Math.PI / 180);
}

function fillJointPreset(values) {
  if (!validVector(values, 6)) return;
  jointKeys.forEach((key, i) => {
    document.getElementById('target_' + key).value = +values[i].toFixed(6);
    updateJointDelta(i + 1);
  });
  updateGhost();
}

function fillPose(pose) {
  cartKeys.forEach((key, i) => {
    const value = i < 3 ? pose[i] : pose[i] * 180 / Math.PI;
    document.getElementById('target_' + key).value = +value.toFixed(i < 3 ? 8 : 6);
    updateCartDelta(key);
  });
}

function freshStatus() {
  return connected && Date.now() - lastUpdate < 2000;
}

function fillJointsFromCurrent() {
  if (freshStatus()) fillJointPreset(liveState.joints);
}

function fillCartFromCurrent() {
  if (freshStatus()) fillPose([...liveState.tool_xyz, ...liveState.tool_rpy]);
}

function syncAllFromCurrent() {
  fillJointsFromCurrent();
  fillCartFromCurrent();
}

async function previewTarget(fk) {
  if (!freshStatus()) return alert('正逆解需要 C++ 后端，可使用 --demo 演示模式。');
  const input = fk ? readTarget(jointKeys) : readPose();
  if (!input) return alert('请先完整填写六个目标值。');
  const result = await safePost(fk ? '/fk' : '/ik', fk ? { joints: input } : { pose: input });
  if (!result) return;
  const now = fk ? readTarget(jointKeys) : readPose();
  if (!now || now.some((v,i) => v !== input[i])) return;
  const output = fk ? result.pose : result.joints;
  if (!validVector(output, 6)) return alert('预览返回值无效，请检查后端版本。');
  if (fk) fillPose(output);
  else fillJointPreset(output);
}

function previewFK() { return previewTarget(true); }
function previewIK() { return previewTarget(false); }

let sendingMotion = false;
async function sendMotion(endpoint, body) {
  if (!freshStatus()) return alert('未连接后端或状态过期，未发送运动。');
  if (sendingMotion || liveState.moving || liveState.busy) return alert('正在执行指令，请等停止后再操作。');
  if (liveState.demo !== true) {
    const bus = liveState.ethercat;
    if (!bus?.link_up || bus.expected !== 8 || bus.responding !== 8 ||
        bus.online_mask !== 255 || bus.op_mask !== 255) return alert('从站未全部就绪，未发送运动。');
    if (!liveState.powered) return alert('请先核对安全条件并手动使能伺服。');
  }
  sendingMotion = true;
  try {
    await safePost(endpoint, body);
  } finally {
    sendingMotion = false;
  }
}

// 点动接口与绝对位姿的单位不同。/cartjog 直接接收 mm 和 °。
function jogJoint(joint, dir) {
  return sendMotion('/jog', { joint, delta: jointStep * dir, speed: 20 });
}

function jogCart(axis, dir) {
  const axisNames = ['x', 'y', 'z', 'yaw', 'pitch', 'roll'];
  const delta = (axis < 3 ? posStep : rotStep) * dir;
  return sendMotion('/cartjog', { axis: axisNames[axis], delta, speed: 20 });
}

// 插补类型决定接口与速度，目标类型决定传值。坐标转换和轨迹检查在规划线程内完成。
function submitTarget(linear, useJoints) {
  const target = useJoints ? readTarget(jointKeys) : readPose();
  if (!target) return alert('请完整填写六个目标值，未发送运动。');
  const speed = document.getElementById(linear ? 'lMaxVel' : 'jVelPerc').valueAsNumber;
  if (!Number.isFinite(speed) || speed < 1 || speed > (linear ? 3000 : 100))
    return alert('运动速度无效，请检查速度范围。');
  if (useJoints) return sendMotion(linear ? '/movel' : '/movej', { joints: target, speed });
  if (!linear) return sendMotion('/movej', { pose: target, speed });
  const [x, y, z, yaw, pitch, roll] = target;
  return sendMotion('/movel', { x, y, z, yaw, pitch, roll, speed });
}

function execMoveJoint() { return submitTarget(false, true); }
function execMoveLine() { return submitTarget(true, false); }
function execMoveLineFromJoints() { return submitTarget(true, true); }
function execMoveJointFromCart() { return submitTarget(false, false); }

// ==================== 电源控制 ====================
async function requestPowerOn() {
  await safePost('/power', { on: true });
}

async function stopMotion() {
  await safePost('/stop', {});
}

// ==================== 示教功能 ====================
async function teachRecord() {
  await safePost('/teach/record', {});
}

async function teachDelete() {
  await safePost('/teach/delete', {});
}

async function teachClear() {
  if (!confirm('确定清空所有示教点？')) return;
  await safePost('/teach/clear', {});
}

async function teachPlay() {
  await safePost('/teach/play', {});
}

// ==================== IO 控制 ====================
async function ioInstall() {
  await safePost('/io', { byte: 0x01 });
}

async function ioUnload() {
  await safePost('/io', { byte: 0x02 });
}

async function ioSuctionOn() {
  await safePost('/io', { byte: 0x04 });
}

async function ioSuctionOff() {
  await safePost('/io', { byte: 0x08 });
}

async function ioClear() {
  await safePost('/io', { byte: 0x00 });
}

// ==================== 末端相机 ====================
async function visionDetect() {
  const shape = document.getElementById('visionShape').value;
  await safePost('/vision/detect', { shape });
}

async function visionCenter() {
  const shape = document.getElementById('visionShape').value;
  const speed = parseFloat(document.getElementById('visionSpeed').value) || 20;
  await safePost('/vision/center', { shape, speed });
}

async function visionPick() {
  const shape = document.getElementById('visionShape').value;
  const speed = parseFloat(document.getElementById('visionSpeed').value) || 20;
  const descend_mm = parseFloat(document.getElementById('visionDescend').value) || 10;
  const place_index = parseInt(document.getElementById('visionPlaceIndex').value) || -1;
  await safePost('/vision/pick', { shape, speed, descend_mm, place_index });
}

// ==================== 图片绘画 ====================
async function uploadDrawImage() {
  const fileInput = document.getElementById('drawImageFile');
  if (!fileInput.files || !fileInput.files[0]) {
    alert('请先选择图片');
    return;
  }

  const file = fileInput.files[0];
  const reader = new FileReader();
  reader.onload = async (e) => {
    const base64 = e.target.result.split(',')[1];
    const width_mm = parseFloat(document.getElementById('drawWidth').value) || 220;
    const height_mm = parseFloat(document.getElementById('drawHeight').value) || 160;
    const center_x_mm = document.getElementById('drawCenterX').valueAsNumber;
    const center_y_mm = document.getElementById('drawCenterY').valueAsNumber;
    if (![center_x_mm,center_y_mm].every(Number.isFinite)) return alert('请填写纸面中心坐标。');

    await safePost('/draw/generate', {
      image_base64: base64,
      filename: file.name,
      width_mm,
      height_mm,
      center_x_mm,
      center_y_mm
    });
  };
  reader.readAsDataURL(file);
}

async function drawTestPattern() {
  const center_x_mm = document.getElementById('drawCenterX').valueAsNumber;
  const center_y_mm = document.getElementById('drawCenterY').valueAsNumber;
  if (![center_x_mm,center_y_mm].every(Number.isFinite)) return alert('请填写测试线中心坐标。');
  await safePost('/draw/testpattern', { center_x_mm, center_y_mm });
}

function drawPreview() {
  window.open(`${API_BASE}/draw/preview.png`, '_blank');
}

// 浏览器的 confirm 会暂停轮询。确认后重读一次，避免使用确认前的旧状态。
async function confirmDrawAction(message) {
  if (!freshStatus()) return alert('请先连接后端并检查状态。');
  const previous = liveState;
  if (!confirm(message)) return false;
  if (!await pollStatus(true) || previous.demo !== liveState.demo ||
      previous.draw_gen_id !== liveState.draw_gen_id || previous.powered !== liveState.powered ||
      previous.joints.some((q,i) => Math.abs(q-liveState.joints[i]) > 0.05)) {
    alert('连接、路径或起点发生变化，请重新核对。');
    return false;
  }
  return true;
}

// 只读观察用的是 /status 已有的法兰坐标，不发送控制命令。
// 记录相对起点的位移，不能把它和后端“反馈减目标”的跟随偏差混用。
let zWatch = null;
function zFeedbackAvailable(data) {
  const bus = data.ethercat;
  return data.demo === true || (data.demo === false && bus?.link_up &&
    bus.responding === 8 && bus.online_mask === 255 && bus.op_mask === 255);
}

function startZWatch() {
  if (!freshStatus() || !zFeedbackAvailable(liveState))
    return alert('位置反馈不可用，请检查连接和从站状态。');
  if (liveState.busy || liveState.moving) return alert('请在静止时设定基准。');
  // 后端 /status 坐标单位为米，保留到 0.0001 m。转成十分之一毫米，避免负零。
  zWatch = { demo: liveState.demo, base: Math.round(liveState.tool_xyz[2] * 10000), low: 0, high: 0 };
  document.getElementById('freezeZWatch').disabled = false;
  document.getElementById('zWatchState').textContent = '观察中 · 停机后继续采样。约 0.1 秒一次，可能漏峰，不能测笔尖间隙。';
  updateZWatch(liveState);
}

function freezeZWatch(reason = '已冻结') {
  if (!zWatch) return;
  zWatch = null;
  document.getElementById('freezeZWatch').disabled = true;
  document.getElementById('zWatchState').textContent = reason + ' · 保留上次结果。重新设定基准可开始新记录。';
}

function updateZWatch(data) {
  const label = document.getElementById('zWatchNow');
  if (!label) return;
  if (!zFeedbackAvailable(data)) {
    label.textContent = '当前 Z 不可用';
    freezeZWatch('从站反馈不可用');
    return;
  }
  const source = data.demo ? '演示' : '真机';
  const z = Math.round(data.tool_xyz[2] * 10000);
  const mm = n => (n / 10).toFixed(1);
  label.textContent = `${source} · 当前 Z ${mm(z)} mm`;
  if (!zWatch) return;
  if (data.demo !== zWatch.demo) return freezeZWatch('数据来源已切换');
  const change = z - zWatch.base;
  zWatch.low = Math.min(zWatch.low, change);
  zWatch.high = Math.max(zWatch.high, change);
  document.getElementById('zWatchRange').textContent =
    `${source}基准 ${mm(zWatch.base)} mm，末次变化 ${change > 0 ? '+' : ''}${mm(change)} mm，最多上升 ${mm(zWatch.high)} mm，最多下降 ${mm(-zWatch.low)} mm`;
}

const yCheckDistances = [5,10,20,40,80];
const axisCheckSpeeds = [1,1.25,1.5,2];
let axisCheckPlan = null;
function clearAxisCheck(reason = '预览不会运动。执行前请核对方向及起点。') {
  axisCheckPlan = null;
  const run = document.getElementById('runAxisCheck');
  if (!run) return;
  run.disabled = true;
  run.textContent = '执行悬空往返';
  document.getElementById('axisCheckPlan').textContent = reason;
}

function axisCheckReady(s) {
  return s?.draw_trace_version === 5 && s.check_max_y_mm === 80 &&
    typeof s.check_revision === 'string' && Number.isSafeInteger(s.check_sample_us) &&
    s.powered && !s.moving && !s.busy && zFeedbackAvailable(s);
}

function yExperimentPose(s) {
  return s.joints?.length === 6 && s.tool_xyz?.length === 3 &&
    [59.98,0.34,82.70,6.96,-89.99,0.015].every((q,i) => Math.abs(s.joints[i]-q) <= 1) &&
    [81.77,523.39,298.43].every((mm,i) => Math.abs(s.tool_xyz[i]*1000-mm) <= 5);
}

function axisCheckMatches(plan, s) {
  return plan && axisCheckReady(s) && plan.demo === s.demo && plan.revision === s.check_revision &&
    s.check_sample_us >= plan.stamp && s.check_sample_us-plan.stamp < 60000000 &&
    plan.group === document.getElementById('axisGroup').value &&
    (plan.group === 'A' || (plan.group === 'B' && plan.axis === 'Y' && plan.distance === 10 && yExperimentPose(s))) &&
    plan.speed === Number(document.getElementById('axisSpeed').value) &&
    (plan.axis === 'X' ? plan.distance === 5 :
      plan.axis === 'Y' && plan.distance === Number(document.getElementById('axisDistance').value)) &&
    plan.joints.every((q,i) => Math.abs(q-s.joints[i]) <= 0.05) &&
    plan.xyz.every((v,i) => Math.abs(v-s.tool_xyz[i]) <= 0.0001);
}

function updateAxisCheck(s) {
  const select = document.getElementById('axisDistance');
  const speed = document.getElementById('axisSpeed');
  const group = document.getElementById('axisGroup');
  if (!select || !speed || !group) return;
  const ready = axisCheckReady(s);
  select.disabled = !ready;
  speed.disabled = !ready;
  const inRange = ready && yExperimentPose(s);
  if (!ready) group.value = 'A';
  group.disabled = !ready;
  group.options[1].disabled = !inRange || select.value !== '10';
  if (group.options[1].disabled) group.value = 'A';
  document.getElementById('previewX').disabled = !ready || group.value === 'B';
  document.getElementById('axisGroupHint').textContent = !ready ? '本次组别默认 A，未连接或运动时不能选择。'
    : !inRange ? '当前起点超出 B 组历史姿态范围，只可用 A。'
    : select.value !== '10' ? '选中 Y 单程 10 mm 后可选 B 组。'
    : group.value === 'B' ? 'B 组会改变指令高度和姿态，仅限悬空。无接触力保护。'
    : 'A 组未补偿。每次确认后回到 A，请分别保存 CSV。';
  const label = document.getElementById('axisCheckStage');
  label.textContent = !s ? '未连接' : s.draw_trace_version !== 5 ? '诊断需要配套的 v16 后端，请勿混用版本。'
    : !ready ? '请核对使能、从站和静止状态。'
    : 'X 对照固定 5 mm。悬空速度独立于普通绘画，建议先低速，每次只执行一次往返。';
  if (axisCheckPlan && !axisCheckMatches(axisCheckPlan, s))
    clearAxisCheck('预览失效，请重新核对起点、距离和速度。');
}

function previewAxisCheck(axis) {
  clearAxisCheck();
  if (!['X','Y'].includes(axis) || !freshStatus() || !axisCheckReady(liveState))
    return alert('请检查配套版本、连接、使能和静止状态。');
  const group = document.getElementById('axisGroup').value;
  const distance = axis === 'X' ? 5 : Number(document.getElementById('axisDistance').value);
  const speed = Number(document.getElementById('axisSpeed').value);
  if (!axisCheckSpeeds.includes(speed)) return alert('请重新选择悬空速度。');
  if (!yCheckDistances.includes(distance)) return alert('请重新选择单程距离。');
  if (!['A','B'].includes(group) ||
      (group === 'B' && (axis !== 'Y' || distance !== 10 || !yExperimentPose(liveState))))
    return alert('B 组只允许在已有姿态附近做 Y 单程 10 mm 悬空往返。');
  const tag = group === 'B' ? 'B 两轴分担' : 'A 原始指令';
  const [x,y,z] = liveState.tool_xyz.map(v => v * 1000);
  const start = axis === 'X' ? x : y;
  const seconds = Math.ceil(2*distance/speed + 1.35);
  const plan = `${tag} · ${liveState.demo ? '演示' : '真机'} · 起点 (X, Y, Z) = (${x.toFixed(1)}, ${y.toFixed(1)}, ${z.toFixed(1)}) mm，${axis} ${start.toFixed(1)} → ${(start+distance).toFixed(1)} → ${start.toFixed(1)} mm。单程 ${distance} mm，${speed} mm/s，约 ${seconds} 秒。${group === 'B' ? '指令 Z 相对原路径最多改变 0.06 mm，姿态也有微调' : '保持当前 Z'}，不会先抬笔。`;
  axisCheckPlan = { group, axis, distance, speed, plan, joints: liveState.joints.slice(), xyz: liveState.tool_xyz.slice(),
    demo: liveState.demo, revision: liveState.check_revision, stamp: liveState.check_sample_us };
  document.getElementById('axisCheckPlan').textContent = plan;
  const run = document.getElementById('runAxisCheck');
  run.textContent = `${tag} · 执行一次 +${axis} ${distance} mm 往返 · ${speed} mm/s`;
  run.disabled = false;
}

async function runAxisCheck() {
  const preview = axisCheckPlan;
  clearAxisCheck('本次预览已用完。下次执行请重新预览。');
  if (!freshStatus() || !axisCheckMatches(preview, liveState))
    return alert('起点或连接已变，请重新生成预览。');
  if (!await confirmDrawAction(`${preview.plan}\n请确认工具悬空、示教器和硬件急停可用、周围无人、全程及停止距离有足够净空。只执行本次 +${preview.axis} 单程 ${preview.distance} mm 往返？`)) return;
  if (!axisCheckMatches(preview, liveState)) return alert('预览已失效，本次不运行。');
  document.getElementById('axisGroup').value = 'A';
  updateAxisCheck(liveState);
  await sendMotion(`/draw/check/v16/${preview.group}/${preview.axis.toLowerCase()}-${preview.distance}`, {
    preview_group: preview.group, preview_axis: preview.axis, preview_mm: preview.distance, preview_speed_mm_s: preview.speed,
    start_joints: preview.joints, start_xyz: preview.xyz, source: preview.demo ? 'demo' : 'ethercat',
    revision: preview.revision, preview_us: preview.stamp
  });
}

async function drawStart() {
  const ids = ['drawPenDownZ','drawLift','drawSpeed','drawPress'];
  const fields = ids.map(id => document.getElementById(id));
  if (fields.some(e => !Number.isFinite(e.valueAsNumber) || e.validity.rangeUnderflow || e.validity.rangeOverflow))
    return alert('请完整填写有效的高度、抬笔距离、速度和压笔深度。');
  const [pen_down_z_mm, lift_mm, speed, press_mm] = fields.map(e => e.valueAsNumber);
  if (!await confirmDrawAction(`实际绘画目标 Z 为 ${(pen_down_z_mm-press_mm).toFixed(2)} mm（压笔 ${press_mm} mm）。请核对高度、路径及急停，确认开始？`)) return;
  await sendMotion('/draw/start', { pen_down_z_mm, lift_mm, speed, press_mm });
}

// ==================== 工具函数 ====================
async function safePost(endpoint, data) {
  try {
    const res = await fetch(`${API_BASE}${endpoint}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(data)
    });

    const result = await res.json();

    if (!res.ok || !result.ok) {
      alert(`操作失败: ${result.error || '未知错误'}`);
      return false;
    }

    return result;
  } catch (err) {
    alert(`请求失败: ${err.message}`);
    return false;
  }
}
