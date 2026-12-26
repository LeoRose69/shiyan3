# AGENTS.md — 六轴机器人实验与网页控制项目总览

> 本文件是本项目跨会话的“项目记忆”。后续每次完成重要工作（标定验证、网络打通、EtherCAT 接入、新增接口、修复关键错误等）都要实时更新本文件：改状态、补命令与结果、记录日期，不要只改代码不改文档。
>
> 最后更新：2026-12-23

---

## 0. 给后续助手的工作约定

- 默认用中文交流。用户编程基础较弱、希望代码结构简单易懂：讲解优先于堆代码；给命令时一次给少量、写清预期输出和下一步；代码改动要说明“为什么改、改了哪几行”。
- 区分三类信息：**已验证**（真机跑过）、**代码中已写入但未验证**、**待决定/待测**。不要把推测写成事实。
- 复制命令时避免混入 HTML 等杂质（历史上出现过 `<br/>` 被粘进终端导致命令失败）。
- 保留用户已改文件，不擅自覆盖、回滚、删文件；提交/commit 只在用户明确要求时做。
- 机器人是真机：涉及上电、运动、IO 的改动先讲安全前提（蜡烛位、示教器、急停、周围无人/无障碍），再给步骤。

---

## 1. 项目与硬件背景

- 对象：6 轴埃斯顿（Estun）工业机械臂，经 EtherCAT 与工控机通信，CSP（循环同步位置）模式，1 kHz 实时周期。
- 软件栈：Linux 实时内核 + IgH EtherCAT Master 1.6.0 + C++ 运动库（`axis` / `general_6s` / `roscomm`）+ Eigen。
- 实验室经历了两次设备迁移：
  1. 最初工位的一台工控机 + 机械臂（下称“旧臂/旧工控机”）；
  2. 因原工位被占用，换到另一工位：**不同的工控机 + 不同的机械臂，但型号相同**（下称“新臂/新工控机”）。
- 结论：新臂的零点标定不能沿用旧臂数值；方向标定用户已实测，见第 4 节。

当前工控机环境（新工控机上实测过）：

- 内核：`5.15.129-rt67-intel-ese-standard-lts-rt`
- 已装 EtherCAT 内核模块：`ec_igb`、`ec_igc`、`ec_master`、`ec_dwmac_intel`；`ec_generic` **不存在**（曾尝试 `DEVICE_MODULES="generic"`，报错 `Module ec_generic not found`）。
- 用户名/主机：`seuauto@yq2-pc`，项目目录在工控机上为 `~/桌面/shiyan3/`。

---

## 2. 仓库文件地图（PC 端 `shiyan3/`）

| 路径 | 说明 |
|---|---|
| `main.cpp` | 实验主程序（4 空格缩进风格）。新臂零点已填入（约 1212–1217 行）。 |
| `main_new.cpp` | 实验主程序新版（Tab 缩进；编辑时匹配字符串要避开行首空白）。新臂零点已填入（约 1469–1474 行），其后有一段被 `/* ... */` 注释掉的清零代码，**不要取消注释**。该路线 IO 控制已被用户实测不可靠，实验三不要用它（见第 5 节）。 |
| `archive/legacy-backups/main_111.cpp`、`archive/legacy-backups/general_6s_111.cpp` | 历史备份版本（2026-12-19 归档；`general_6s_111.cpp` 与根目录 `general_6s.cpp` 内容完全相同），非当前主线，勿误编。 |
| `general_6s.h / general_6s.cpp / general_6s_new.cpp` | 六轴运动学/插补库。`general_6s_new.cpp:16` 定义全局 `g_general_6s = nullptr`。 |
| `axis.h / axis.cpp` | 单轴参数与角度↔编码器换算（`set_param`、`angleToInc`、`incToAngle`、`getActPositionAngle`）。 |
| `roscomm.h / roscomm.cpp` | 既有通信/显示辅助代码。 |
| `ecrt.h`、`eigen/` | EtherCAT 头文件、Eigen 库。 |
| `correct_example_of_exp3/` | **实验三权威框架**（老师框架，已实测 IO 正确）：`main_io.cpp` = 实验三基础任务正确版，`main_pick.cpp` = 实验三扩展任务正确版；内含 `plan_line_move` 四重安全检查、`pick_place_demo` 取放示例及本地库文件。旧变体 `main3.cpp` 已归档至 `archive/legacy-backups/correct_main3.cpp`。 |
| `archive/exp3_partial_backup/`（原 `实验三-部分/`） | 实验三过程副本整夹（9.1M，自带 eigen、`test.out` 与锁文件），与 `correct_example_of_exp3/` 大面积重复，2026-12-19 已归档；其中 `main_ep3.cpp` 与 `main_io.cpp` 哈希不同，仅作参考，不要当正确版用。 |
| `requirements_1.md` / `requirements_2.md` / `requirements_3.md` | 三次实验的要求文档。 |
| `实验报告_实验一_*.md`、`实验报告_实验二_*.md`、`实验报告_实验三_*.md` | 已完成的实验报告（叙述+关键代码+真实调试问题，见第 5 节）。 |
| `manual/` | 3 个 PDF，未读完（此前环境缺 `pdftoppm/poppler-utils`）：`埃斯顿酷卓机器人初级培训.pdf`、`_埃斯顿酷卓_S系列用户手册CN20250213.pdf`、`媒介法兰使用说明_5_.pdf`。 |
| `httplib.h` | cpp-httplib 单头文件 HTTP 库（约 954 KB，已下载）。 |
| `http_test.cpp` | 最小 HTTP 连通性测试程序（不碰机械臂/EtherCAT）。 |
| `web_control.cpp` | 网页控制后端（v0.2「可动版」+ 相机抓取扩展）：三线程（HTTP / 运动规划 / 实时 1 kHz），EtherCAT 代码已从 `correct_example_of_exp3/main_pick.cpp` 移植植入但**未在真机验证**；演示模式已在 PC 本机验证（接口冒烟 33/33、桌面+手机渲染截图 OK），见第 7 节。 |
| `vision_detect.h` / `vision_detect.cpp` | 末端相机识别独立模块：`-DHAVE_VISION=1` 时走海康 MVS 取图 + OpenCV 识别（圆→矩形→梯形，800×600，单应性换算基坐标 XY），无宏时为演示桩（固定返回圆形与像素偏移），保证无相机也能编译运行。 |
| `calibrate_vision.py` | 相机标定脚本：由 `pu,pv,x,y` 对应点（≥4 个，实测建议 9 个）拟合归一化单应性，生成 `vision_calib.txt`；已用合成 9 点验证拟合误差 0.000 mm，真实点位待上机采集。 |
| `vision_calib.example.txt` | `vision_calib.txt` 模板（`valid=0` 占位，**不可用**）；上机标定后生成正式 `vision_calib.txt` 放在运行目录，未标定（valid=0）时真机模式拒绝 XY 对中运动。 |
| `VISION_DEPLOY.md` | 相机功能部署与上机调试清单：依赖检查、演示/真机编译命令、分阶段上机顺序（仅识别→标定检查→仅对中→小步下探→吸盘抓取→示教放置）、故障排查。 |
| `web/index.html`、`web/app.js` | 网页前端（系统状态、关节角、末端坐标、回零/目标移动 MoveJ·MoveL、手动 Jog、示教与回放、数字 IO；100 ms 轮询 `/status`；窄屏 ≤520px 适配已截图验证）。 |
| `部署清单.md` | 网页版部署清单；其中个别步骤（如运行需不需要 `sudo`）已与当前演示模式不完全一致，以本文件第 7、8 节为准。 |
| `archive/scratch/cmd.txt`、`assets/screenshots/image*.png` | 命令草稿（已归档）、实验要求截图；`requirements_1/2/3.md` 的引用路径已同步改为 `assets/screenshots/`。 |

Git 快照（2026-12-19 核对）：分支 `main`；最近提交 `ab106bf 第三次实验结束`、`8fb359d 第二次实验结束`；`main.cpp`、`main_new.cpp` 有未提交修改（新臂标定）；`archive/scratch/cmd.txt`、`httplib.h`、`http_test.cpp`、`manual/`、`web/`、`web_control.cpp`、`部署清单.md`、`AGENTS.md` 未跟踪；2026-12-19 工作区整理的归档移动已用 `git mv` 登记为重命名、待提交（见第 11 节日志）。

---

## 3. 核心概念：三个“位置”别混淆

标定输出为什么叫 `pos_offset_inc` 而不是当前位置？因为三者层次不同：

| 量 | 含义 | 说明 |
|---|---|---|
| 绝对编码器读数（原始 inc） | 电机编码器物理上报的脉冲数 | 最底层，不依赖任何标定结果 |
| `pos_offset_inc` / `singleTurnEncoder` | 零点偏置常数：“哪个编码器读数对应机械 0°” | 标定要测出并存入配置；单位是编码器脉冲增量（inc） |
| `current_pos` | 当前关节角度（度） | 用零点偏置从原始读数换算出的**结果** |

特殊的坑：如果偏置还没填对，`current_pos` 本身就是错的，所以标定时不能看它。标定程序反过来算：“手臂在蜡烛位（真实角=0°）时，偏置该填多少”，输出 `pos_offset_inc`，抄进配置后下次开机 `current_pos` 才在蜡烛位归零。

换算公式（`axis.cpp:76-84`，编码器分辨率 19 位 → `2^19 = 524288` 脉冲/圈，减速比当前全为 1）：

```text
inc   = (angle × direction × reducRatio + singleTurnEncoder + deviation) × 2^19 / 360
angle = (inc × 360 / 2^19 − singleTurnEncoder) / reducRatio / direction
```

注：现行 `incToAngle` 没有减 `deviation`；当前模板里 `deviation[i] = 0`，所以无影响，但改 deviation 时要留意。

---

## 4. 标定状态（新臂）

### 4.1 顺序铁律

**先方向，后零点。** 方向 `direction[i]` 在换算分母里，方向改了，已填的零点会被换算“污染”。每次换新臂都要按这个顺序重标：方向 → 蜡烛位零点。

### 4.2 方向（已验证）

- 新臂经用户实测，方向与旧臂相同：`direction = [-1, -1, 1, -1, -1, -1]`。
- 当前 `main.cpp:1219-1224` 与 `main_new.cpp:1485-1490` 均为此值。

### 4.3 零点（代码已写入，**尚未验证归零**）

新臂蜡烛位标定输出：`pos_offset_inc 39.702530 142.877884 70.585785 -5.778122 -29.757156 18.001099`

已填入（两主文件一致）：

| 关节 | 新臂 `singleTurnEncoder` | 旧臂旧值（仅留档，勿用） |
|---|---|---|
| 0 | 39.702530 | -229.130859 |
| 1 | 142.877884 | -48.622742 |
| 2 | 70.585785 | -47.213745 |
| 3 | -5.778122 | -124.280777 |
| 4 | -29.757156 | 27.108078 |
| 5 | 18.001099 | -111.982956 |

共同参数：`encoderResolution = 19`、`reducRatio = 1`、`deviation = 0`。

**待办（验证）**：用标定/打印当前位姿的那条运行路径复核——手臂在示教器确认的蜡烛位时，`current_pos` 六值应接近 0（经验判据：误差 < 0.1°）。若不归零，先查：① 编译的到底是哪个主文件；② 方向是否真的没错。验证结果出来后立刻更新本节并记入第 11 节日志。

### 4.4 机械零位（示教器实测，2026-12-22）

注意与蜡烛位区分：蜡烛位 = 六关节全 0°（标定参考位，不是机械零位）；**机械零位 = 示教器 home 点位**。用户在示教器上实测（截图 P1/P2，读数含浮点噪声，约 0.001° 级）：

| | 关节1 | 关节2 | 关节3 | 关节4 | 关节5 | 关节6 |
|---|---|---|---|---|---|---|
| 机械零位关节角 (°) | 0 | 0 | 90 | 0 | -90 | 0 |

示教器笛卡尔读数（含工具法兰偏移）：X=539.1mm、Y=207.0mm、Z=230.8mm、a(rx)=-180°、b(ry)=0°、c(rz)=-90°。

本站运动库 FK（`general_6s_new.cpp` 的 `internal_trans_matrix` 写法）对照验证：关节角 `[0,0,90,0,-90,0]` 的姿态角与示教器读数**完全一致**（yaw=-90°、pitch=0°、roll=-180°，对应 a/b/c 顺序）；法兰坐标约 X=494、Y=191、Z=258.5mm，与示教器差约 55mm，属模型不含工具法兰偏移，预期内。对照候选 `[0,0,0,0,0,0]` 姿态差 887mm、`[0,0,90,0,90,0]` 差 364mm，均排除。网页 `/home` 已改用该关节角（MoveJ）。

---

## 5. 实验一/二/三：已完成知识与报告

三份报告均已定稿，写作风格为“少而精的关键代码 + 大量原理叙述 + 真实调试问题”，不含编造的统计数字。报告文件见第 2 节表。

### 实验一：EtherCAT 通讯与单/多轴运动控制

- 主线：EtherCAT 主站初始化 → PDO 映射 → 1 kHz `cyclic_task` 收发 → 角度/编码器换算 → 单轴与多轴同步运动（主轴比值同步插补）。
- 真实坑：① 旧进程未退导致 master 请求失败；② slaves=0 属硬件层问题；③ 标定顺序错（先零点后方向）；④ 队列为空时运动抖动。

### 实验二：直角坐标空间运动控制

- DH 参数（单位：米/弧度；每行 α, a, d, θ 偏移），以代码为准——早期报告曾出现错误参数（如 0.176、0.163），已被纠正，不要再用：

| 关节 | α | a | d | θ 偏移 |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | 0 |
| 2 | -π/2 | 0 | 0 | -π/2 |
| 3 | 0 | 0.425 | 0 | 0 |
| 4 | 0 | 0.330 | 0.191 | π/2 |
| 5 | π/2 | 0 | 0.164 | 0 |
| 6 | -π/2 | 0 | 0.1665 | 0 |

- 正解：DH 矩阵连乘。逆解：解析两遍解 + 分支选择（`JUMP_LIMIT = π/2`，选总关节变化最小者，兜底保持上次位置）。直线插补：位置直线 + 姿态 SLERP，速度用五次（5-1-5）多项式规划。
- 真实坑：① 米/毫米单位混用；② 逆解分支跳变；③ 正反解往返测试通过但真实运动仍出问题；④ θ5≈0 奇异位形。

### 实验三：数字 IO 控制与取放物料

- 权威版本（用户 2026-12-19 实测确认）：`correct_example_of_exp3/main_io.cpp` 为实验三基础任务正确版，`main_pick.cpp` 为实验三扩展任务正确版（在老师框架下重写即可正确控制 IO）。`main_new.cpp` 路线一直无法正确控制 IO 口，实验三不要再用它，后续移植也以老师框架为准。
- MSC 模块数字输出经 SDO 使能寄存器 `0x2000:0x01`，需约 1 Hz 周期写 `0xFFFF` 刷新——这是“使能位”与“输出值”两回事。
- 位映射（已核对）：`0x01` 安装工具、`0x02` 卸载工具、`0x04` 吸盘吸合（保持）、`0x08` 吸盘松开（脉冲）。
- 核心调试事件“18V 问题”六段链：PDO 映射 → 接线 → 伺服未上电无 24V 功率电 → 对照老师代码 → 发现 SDO 周期刷新缺失 → 验证。另有：真空建立需等待（`sleep 3`）、轨迹检查通过但插补超调撞限位。
- 参考实现 `plan_line_move` 的四重安全检查（老师示例）：最大跳变 > 1.0°、单步 > 0.05°/ms、总偏差 > 60°、位姿误差 > 0.002 m 时拒绝执行。后续网页运动接口应复用同类校验。

---

## 6. EtherCAT 工控机故障史（已解决，留档）

新旧两台工控机都出现过 `sudo ethercat master` 卡死，根因链排查如下，最终由用户定位为 **sysconfig/ethercat 配置问题**并解决（具体改了哪一行未留存；下次复现先查该配置与 `MASTER0_DEVICE` 是否指向插控制柜的网口）：

1. 进程卡在 D 状态（不可中断睡眠），Ctrl+C、`kill -9` 无效，只能重启（含长按电源键）。
2. 卡死期间连 `ip link` 都挂起——EtherCAT 模块把网卡拖入坏状态。
3. 网口全 DOWN、指示灯不亮：物理层/网线问题，用户处理后灯亮。
4. `dmesg` 出现内核 oops：`RIP: napi_enable+0x43/0x50`，位于 `ec_igb(O)` 模块——专用驱动接管 Intel I210 时崩溃；且一度 `ec_igb` 与标准 `igb` 同时加载、refcount 均为 0，状态混乱。
5. 无 `ec_generic` 模块，不要再尝试 `DEVICE_MODULES="generic"`。

旧工控机上插控制柜的网口曾判断为 `enp3s0`（POE_LAN3）；新工控机一次 `ip -br addr` 快照中 `enp3s0` 不在列表（疑被 EtherCAT 占用），动手前重新核查，不要凭旧记录改网口。

---

## 7. 网页控制软件（当前主线）

### 7.1 目标与架构

做一个类似示教器网页的控制界面：浏览器开一个 IP 地址即可监控/操作机械臂，不要求工控机能访问互联网。链路：

```text
PC/工控机浏览器 → HTTP(8080) → C++ 后端（cpp-httplib）
                                  ├─ HTTP 线程：全部接口 + 静态文件（不碰运动库）
                                  ├─ 运动规划线程：唯一计算轨迹（命令队列）
                                  └─ 实时线程：EtherCAT 1 kHz cyclic_task（代码已移植，未真机验证）
                                               ↕ 共享状态 + mutex
                                     EtherCAT → 控制柜/机械臂
```

控制柜自带主站还是工控机作主站、客户端连控制柜 IP 还是工控机 IP，曾讨论过两案；当前实际落地按“工控机跑后端并提供网页（方案 C）”推进，且后端监听 `0.0.0.0:8080`，本机与外部访问共用一套代码，只是改连接参数。

### 7.2 已实现（已验证：本机 HTTP 通）

- `http_test.cpp`：`/hello`、`/status`（假数据）、`/`（自带页面、1 秒刷新）。工控机本机 `curl http://localhost:8080/hello` 已通过。
- `web_control.cpp` 后端 v0.2「可动版」三线程（约 1150 行）：HTTP 线程不碰运动库，规划线程唯一计算轨迹，实时线程 1 kHz 消费轨迹；跨线程轨迹交接用 mutex 保护的 pending 队列中转（直接对 lib 的 deque 跨线程 push/pop 会丢元素/错位，已踩坑并修复）。接口：
  - `GET /status` → JSON：`joints[6]`、`tool_xyz[3]`、`tool_rpy[3]`、`powered`、`moving`、`busy`、`demo`、`msc_out`、`teach_count`、`current_cmd`、`last_error`；
  - `POST /power {on}`、`POST /home {speed}` 回到机械零位（示教器实测 home 点位，本站关节角 `[0,0,90,0,-90,0]`，MoveJ；注意不是六关节全 0 的蜡烛位）、`POST /movej {joints[6], speed}`、`POST /movel {x,y,z(米)[,yaw,pitch,roll(弧度，兼容旧 rx/ry/rz)],speed}`（姿态顺序 [yaw(Z),pitch(Y),roll(X)] 与运动库 `tr_2_rpy` 一致；安全检查沿用老师四项思路，但单步超速改为时间拉伸：峰值 >0.05°/ms 按比例插入中间点拉伸、>0.40°/ms 才判逆解跳变拒绝）、`POST /jog {joint, delta, speed}` 单关节步进、`POST /candle {speed}` 回蜡烛位（六关节全 0，MoveJ）、`POST /cartjog {axis, delta, speed}` 笛卡尔步进（基坐标系单轴小步：X/Y/Z 平移 mm、Yaw/Pitch/Roll 旋转 °，服务端限幅平移 ≤100mm / 旋转 ≤30°，走 MoveL 全部安全检查）、`POST /stop`；示教回放点间不回零、直接依次到点，回放速度上限 30 且 MoveJ 峰值拉伸 ≤0.05°/ms、未到达上一点（偏差 ≥2° 等 3 秒）即停并报错；实时节拍落后只对齐跳过不追赶（防突发吃轨迹点猛冲），轨迹完成判定用 `waitQueueDone` 先等计数>0 再等排空（防旧计数 0 误判完成导致下段起点快照错误）；
  - 示教：`GET /teach`、`POST /teach/record|delete|clear|play`，点位存运行目录 `teach_points.txt`，重启不丢；
  - IO：`POST /io {byte}` 或 `{action}`（install_tool/unload_tool/suction_on/suction_off/clear），脉冲自动 1 秒清零；
  - 相机抓取（2026-12-23 写入，演示已验证、**真机未验证**）：`POST /vision/detect {shape}` 仅识别、`POST /vision/center {shape, speed}` 识别并 XY 对中、`POST /vision/pick {shape, speed, descend_mm, place_index}` 对中→下探→吸盘吸合（MSC `0x04` 保持、等 3 秒）→抬升→（`place_index≥0` 时）去示教放置点→下探→释放（`0x08` 脉冲）→抬升；`shape` 取 `any/circle/rect/trapezoid`，速度上限 30；全部在运动规划线程串行执行。`/status` 新增 `vision_ready`、`vision_calibrated`、`vision_ok`、`vision_shape`、`vision_pu/pv`、`vision_dx/dy`、`vision_radius`、`vision_text`；未标定（`valid=0`）时真机模式拒绝一切对中/抓取运动。前端新增「末端相机与吸盘抓取」卡（形状/速度/下探深度/放置点选择 + 仅识别、对中、抓取并放置三按钮）。
  - EtherCAT 代码已从 `correct_example_of_exp3/main_pick.cpp` 移植（PDO 映射、DC、`cyclic_task`、上电状态机 0x0080→0x0006→0x0007→0x000F、MSC SDO 周期刷新），`set_param` 同步新臂零点/方向/DH；
  - 静态文件：挂载 `./web/`，`GET /` 跳转 `/index.html`（运行目录必须是项目根目录）；跨域头（`set_post_routing_handler`）。
- 前端 `web/index.html` + `web/app.js`：紫色渐变布局；系统状态（伺服/运动中 LED、上/下电按钮，界面保留下电二次确认）、六关节角表、末端位姿（XYZ + 偏航/俯仰/横滚角显示；MoveL 姿态角输入三个框，三个都填才生效）；每 100 ms 轮询 `/status`；后端地址用 `window.location` 自动识别（本机/IP 访问都可）。工控机本机浏览器已能打开（演示模式数据全 0 属正常）。
- 演示守卫 + 启动回退：`--demo` 或 EtherCAT 初始化失败/无 master 时实时线程只做假数据动画（上电/运动跟随），不碰硬件；真机模式需 `sudo`。PC 本机演示验证（2026-12-19）：接口冒烟测试 25/25 PASS（上电、MoveJ、Jog、MoveL 被拒有明确错误、回零、示教记录/回放/删除、IO 脉冲、停止、下电）；Edge 无头截图桌面 1400px + 手机 400px 渲染正常——期间修复 CSS 层叠顺序 bug（`.connection-status` 基础样式原在窄屏媒体查询之后，手机上 `top`+`bottom` 同时生效把徽标拉成满屏高竖条盖住右侧内容）。2026-12-22 增量验证（演示模式）：MoveL 只改姿态（俯仰 +5°）时终点 pitch 精确跟随（+0.0873 rad）；大步 MoveL 超速拉伸实测触发并成功完成（日志：原始峰值 0.147°/ms → 拉伸 3 倍 → 有效约 0.049°/ms）；手册核对（pypdf 抽取原文）——S 系列用户手册 p62 轴最大速度 150°/s（1~3 轴）/180°/s（4~6 轴），故拉伸目标 50°/s 约为轴最高速的 1/3，属保守值；p113「回到零位」= 回机器人 home 点位、机械零点靠「零点标定」，手册**未给**零位笛卡尔坐标数值表，本项目零位坐标按运动库 FK 计算（六关节全 0 时法兰约 X=0、Y=357.5、Z=919.0 mm，roll=-90°）。**以上仅为演示模式验证；EtherCAT 真机编译与运动/IO 均未验证。**

### 7.3 骨架阶段修过的编译错误（勿重犯）

1. `#include <sys/mlock.h>` 不存在 → 改 `<sys/mman.h>`。
2. C++11 不支持泛型 lambda 参数 `auto` → 写全 `const httplib::Request&` / `httplib::Response&`（第 124 行）。
3. `multiple definition of 'g_general_6s'` → 实体在 `general_6s_new.cpp:16`，`web_control.cpp:36` 改为 `extern` 声明。
4. 演示模式下不需要 `sudo` 运行（不碰 EtherCAT）；真正接通 EtherCAT 后需 root/实时权限。

### 7.4 未实现 / 未验证（v0.2 之后）

1. **真机验证 EtherCAT（下一步优先）**：在工控机按第 9 节编译 `web_robot.out`，`sudo ./web_robot.out` 启动（失败自动回退演示并打印原因）。安全前提同第 0 节（蜡烛位、示教器、急停、周围无人/无障碍）。顺序：先看 `/status` 关节角是否与示教器一致 → 小步 Jog（1°）→ 回到机械零位 → 小步 MoveL（姿态角先试 5°、大步观察超速拉伸后的实际速度）→ 目标移动；IO 空载验证在伺服上电后（未上电输出级无 24V）。
2. **新臂零点验证归零**：手臂在示教器确认的蜡烛位时看 `/status` 六值是否 <0.1°（第 4.3 节待办，与第 1 项同一次上机完成）。
3. 运动功能调试通过后，再接 IO 真机验证（位映射见第 5 节）。
4. PC 跨网段访问工控机 8080 仍待定（第 8 节）；本机访问不阻塞开发。
5. **末端相机识别与吸盘抓取（已接入第一版，真机未验证）**：已按“独立模块 + 条件编译 + 规划线程串行执行”落地：`vision_detect.h/.cpp`（`HAVE_VISION=1` 走海康 MVS + OpenCV：800×600、圆→矩形→梯形优先级、单应性换像素→基坐标 XY；无宏为演示桩）、`web_control.cpp` 三个 `/vision/*` 接口（仅识别 / XY 对中 / 吸盘抓取并放置，放置点复用示教点）、`calibrate_vision.py` 标定拟合、`VISION_DEPLOY.md` 上机清单。第一版**只开放吸盘、不开放夹爪自动抓取**（夹爪字节语义须先实测）。2026-12-23 PC 演示验证：识别/对中/抓放动画链路跑通（圆形 `(430,318)`、相对 XY `(+3.4,-5.7)mm`、放回示教起始位、松开后 `msc_out=0`）、冒烟回归 33/33、标定脚本合成 9 点拟合误差 0.000mm、桌面+手机两轮截图干净。**上机仍待做**：确认相机型号与 MVS/OpenCV 依赖 → `-DHAVE_VISION=1` 编译 → 固定拍照位采集对应点生成 `vision_calib.txt`（复测误差 ≤2~3mm）→ 仅识别 → 仅对中 → 小步下探（先 5mm）→ 吸盘抓取 → 示教放置点。旧 `final_good_zhb` 的单应性、拍照 TCP、下探量、分拣关节位禁止照搬。
6. `/power` 解析仍用字符串搜索 `"on":true`（前端 `JSON.stringify` 输出可匹配）；后续可换正式 JSON 解析。

---

## 8. 网络现状与决定（PC 访问工控机）

后端已监听 `0.0.0.0:8080`，代码侧无障碍；卡点在物理网络。实测快照（新工控机 `ip -br addr`）：

- `enp1s0/enp2s0/enp4s0/enp5s0/enp6s0`：DOWN，无 IP；
- `usb0`：`192.168.42.46/24`（工控机 USB 连手机上网）；
- `Mihomo`：`198.18.0.1/30`（代理虚拟网卡，不要用它当访问地址）；
- `docker0`：`172.17.0.1/16`，DOWN。

当前实测结论：PC 连手机 Wi-Fi 热点、工控机走 USB 连同一手机，但**不在同一网段且被隔离**，PC `ping 192.168.42.46` 100% 超时。用户已表态：实在不行就在工控机本机访问，不纠结 PC 端。

可选路径（待用户定，非阻塞本机开发）：

1. **本机访问（当前默认）**：工控机浏览器 `http://localhost:8080/`，开发、调试、阶段演示足够。
2. 工控机改连同一 Wi-Fi 热点（需确认无线网卡：`nmcli device wifi list`；当前快照未见 `wlan` 网卡）——拿到与 PC 同网段 IP 后直接用。
3. 网线直连 PC↔工控机空闲网口：工控机 `192.168.100.1/24`、PC `192.168.100.2/24`（避开控制柜网段），静态配置后互 ping。

---

## 9. 常用命令速查

```bash
# 实验主程序（main_new 组合；编译哪个主文件就先核对它的配对源文件）
g++ -std=c++11 -O2 -pthread -I. main_new.cpp general_6s_new.cpp axis.cpp roscomm.cpp \
    -o test.out -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1

# 实验三正确版：在 correct_example_of_exp3/ 目录内用该目录本地库编译
# （main_io=基础任务，main_pick=扩展任务），具体命令见该目录 编译指令.txt

# 网页后端（真机模式需 sudo；EtherCAT 初始化失败自动回退演示并打印原因；
# 从本次起需带上 vision_detect.cpp，无相机依赖时自动走演示桩）
g++ -std=c++11 -O2 -pthread -I. web_control.cpp vision_detect.cpp general_6s_new.cpp axis.cpp roscomm.cpp \
    -o web_robot.out -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1
sudo ./web_robot.out          # 真机；加 --demo 强制演示模式，本机调试用；启动自动读运行目录 vision_calib.txt
curl http://localhost:8080/status

# 相机真机版（需先确认 /opt/MVS 与 opencv4 齐全，详见 VISION_DEPLOY.md 第 2、3 节）
g++ -std=c++11 -O2 -pthread -DHAVE_VISION=1 -I. -I/opt/MVS/include web_control.cpp vision_detect.cpp \
    general_6s_new.cpp axis.cpp roscomm.cpp -o web_robot.out \
    -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1 \
    -L/opt/MVS/lib/64 -Wl,-rpath,/opt/MVS/lib/64 -lMvCameraControl \
    $(pkg-config --cflags --libs opencv4)

# 相机标定（在固定拍照位采集 ≥6 个 pu,pv,x,y 对应点后；x/y 单位米）
python3 calibrate_vision.py points.csv --capture-x <拍照位X> --capture-y <拍照位Y> --capture-z <拍照位Z>
# 生成 vision_calib.txt 放运行目录并重启后端，网页应显示“标定已启用”

# 最小 HTTP 测试（无需 sudo）
g++ -std=c++11 -O2 -pthread -I. http_test.cpp -o http_test.out
./http_test.out
curl http://localhost:8080/hello

# 查 IP / EtherCAT 状态
ip -br addr
hostname -I
sudo ethercat master
```

---

## 10. 故障排查手册（按真实踩坑顺序）

| 现象 | 先查什么 | 处理 |
|---|---|---|
| `ethercat master` 卡死无输出、Ctrl+C 无效 | 进程是否 D 状态；`dmesg` 有无 `napi_enable` oops | 结束幻想中的软杀：重启恢复；再查 sysconfig/ethercat 配置与 `MASTER0_DEVICE`、网口指示灯 |
| `ip link` 也卡死 | EtherCAT 模块占用网卡 | 重启；不要在卡死状态反复试网卡命令 |
| 网口 DOWN、灯不亮 | 网线、交换机/控制柜电源、对端网口 | 先修物理层，灯亮再谈 IP |
| `Module ec_generic not found` | 模块清单 | 本机只有 `ec_igb/ec_igc/ec_master/ec_dwmac_intel`，走 `igb` 路线 |
| `current_pos` 蜡烛位不归零 | 编译的主文件是否为刚填零点那个；方向是否先标 | 按第 4 节复核；勿把别人旧零点抄进来 |
| 编译 `multiple definition of g_general_6s` | 实体与 `extern` 声明 | 只保留 `general_6s_new.cpp` 一处实体 |
| 程序一跑就段错误（网页骨架） | `master/g_general_6s` 是否为空；是否已 `set_param` | 演示守卫 + 接 EtherCAT 前先设参数 |
| 浏览器连不上 8080，但本机 curl 通 | PC 与工控机是否同网段；防火墙 | 先 `ping`；外部访问方案见第 8 节；服务必须监听 `0.0.0.0` |
| 页面 404 | 运行目录是否在项目根、`./web` 是否存在 | 在 `~/桌面/shiyan3` 下运行后端 |

---

## 11. 更新日志

- 2026-12-19：创建本文件，汇总实验一/二/三、DH 参数、IO 位映射、EtherCAT 卡死故障史、新臂方向（已验证相同）与零点（已写入两主文件、待验证归零）、网页骨架进度（本机 HTTP 已通、PC 跨网段待定）、网络快照与排查手册。
- 2026-12-19：工作区整理（均为可逆移动，未删除任何文件）：确认实验三权威版为 `correct_example_of_exp3/main_io.cpp`（基础任务）与 `main_pick.cpp`（扩展任务），`main_new.cpp` 路线 IO 实测不可靠，第 5、7.4 节已据此更正；整夹副本 `实验三-部分/` 移至 `archive/exp3_partial_backup/`，备份 `main_111.cpp`、`general_6s_111.cpp`、老师旧变体 `main3.cpp` 移至 `archive/legacy-backups/`，`cmd.txt` 移至 `archive/scratch/`，16 张截图移至 `assets/screenshots/` 并更新 `requirements_1/2/3.md` 引用路径。
- 2026-12-19：`web_control.cpp` 升级 v0.2 可动版（三线程：HTTP/运动规划/实时 1 kHz）：回零、MoveJ/MoveL 目标移动（MoveL 复用四重安全检查）、单关节 Jog、示教记录/回放（`teach_points.txt` 持久化）、MSC 数字 IO（含 1 秒脉冲、SDO 周期刷新状态机）、停止；EtherCAT 移植源改为 `correct_example_of_exp3/main_pick.cpp`（`main_new.cpp` 路线弃用）。PC 本机演示模式验证通过：接口冒烟 25/25 PASS，桌面 1400px + 手机 400px 截图渲染正常（修复 `.connection-status` CSS 层叠顺序竖条 bug、`min-width:0` 收缩溢出）。跨线程轨迹 deque 竞态改用 mutex pending 队列中转。**真机 EtherCAT 编译/上电/运动/IO 尚未验证**，下次上机优先做（见第 7.4 节）。
- 2026-12-22：手册核对（pypdf 抽取三本手册原文）+ MoveL 三项改进：①回零按钮与命令统一命名「回到机械零位」（功能原有 `/home`；手册 p113 定义回到零位 = 回 home 点位、机械零点靠零点标定，手册无零位坐标数值表，零位法兰坐标按 FK 计算并已显示在网页提示中）；②MoveL 单步限速由「整条拒绝」改为超速时间拉伸（>0.05°/ms 拉伸、>0.40°/ms 判逆解跳变拒绝；依据手册 p62 轴最大速度 150/180°/s），拒绝信息带实际数值；③MoveL 前端新增偏航/俯仰/横滚角输入与状态卡显示，后端参数 `yaw/pitch/roll`（顺序与运动库一致，兼容旧 `rx/ry/rz`），「填入当前位姿」一并填姿态角。PC 演示验证：冒烟 25/25、MoveL 位置到位、姿态 pitch +5° 精确跟随、大步拉伸后成功完成、桌面 1400px + 手机 400px 两轮截图复验（第 9 轮干净）。**真机仍未验证。**
- 2026-12-22：机械零位由示教器实测确定为关节角 `[0,0,90,0,-90,0]`（用户确认关节5为 -90°），`web_control.cpp` 的 `/home` 目标由六关节全 0 改为该值；FK 对照验证姿态与示教器读数（a=-180°、b=0°、c=-90°）完全一致，法兰坐标差约 55mm（模型不含工具法兰偏移）。演示冒烟 25/25 与 MoveL 位置/姿态测试复跑通过。**真机回零动作仍未验证。**
- 2026-12-22（续）：新增「回到蜡烛位」按钮/接口 `POST /candle`（与机械零位并存）；Jog 增加笛卡尔步进模式（`POST /cartjog`，X/Y/Z/Yaw/Pitch/Roll 单轴小步、MoveL 检查、服务端限幅）。示教回放真机反馈异常（到第一个点后高速冲回零位再去第二点）已定位根因并修复：回放循环本身不回零，根因是轨迹完成判定竞态（`waitIdle` 在轨迹入队后读到旧计数 0 误判完成，下一段用途中位置规划）加实时循环绝对时间追赶突发（落后后一帧吃掉几十个轨迹点）；修复：`waitQueueDone`、节拍落后只对齐不追赶、回放连续性保护（未到位即停）、回放限速（≤30 且 MoveJ 峰值 ≤0.05°/ms 拉伸）、MoveJ 通用峰值限速 0.15°/ms 并输出轨迹日志。PC 演示验证：多点回放按序到位不回零（T1 8.3s/T2 11.7s/T3 16.0s）、冒烟 33/33、MoveL/姿态/拉伸专项通过、桌面+手机两轮截图复验干净（第 11 轮）。**真机回放与笛卡尔步进仍未验证，上机先小步确认。**
- 2026-12-22（续2）：真机反馈两故障已修复：①笛卡尔步进切换无效、蜡烛位按钮无反应——根因为浏览器混跑旧版缓存 `app.js`（新页面 + 旧脚本时初始化在缺失元素处中断，后续绑定全失效；用户截图证实下拉已选笛卡尔但速度标签/面板未变）。修复：前端绑定改安全助手（元素缺失只警告跳过、生成区空元素保护、轮询渲染空元素跳过）、`app.js?v=3` 版本号、服务端全部响应加 `Cache-Control: no-store` 禁缓存头。②MoveJ 插补偶发空轨迹——`move_joint_interp` 内部重试收敛失败直接返回空，`executeMoveJ` 改为降速重试最多 3 次再拒绝。PC 演示验证：蜡烛位专项（速度 30、从机械零位出发及任意位姿）两项 OK；浏览器交互实测（CDP 真实点击）笛卡尔切换/切回/蜡烛位按钮三断言全过；冒烟 33/33；桌面+手机两轮截图复验（第 13 轮干净，期间删除一版损坏的页面禁缓存 第三方——标签名损坏会以可见文本显示，服务端响应头已足够）。**真机蜡烛位与笛卡尔步进仍待上机验证；更新工控机时务必整文件覆盖 `web/index.html`、`web/app.js`、`web_control.cpp` 并重新编译，浏览器首次打开请 Ctrl+F5 强刷。**
- 2026-12-23：静态核查 `demo_presented_by_teacher/final_good_zhb/` 末端相机抓取候选代码（未上机运行、未接入 `web_control.cpp`）。确认其技术栈为海康 MVS + OpenCV，图像统一缩放 800×600，识别顺序为圆形（Hough）→ 矩形 → 梯形，像素中心经单应性矩阵换算为物料世界 XY 与相对位移；`main.cpp` 中 `CIRCLE/SQUARE/LADDER` 序列只完成 XY 对中、Z 下探/抬升和按形状的硬编码关节位搬运，**未包含吸盘吸合/释放或夹爪闭合动作**。旧单应性、固定拍照 TCP `(-0.0375,-0.4555,0.3094)`、下探量和分拣关节位均与旧机标定绑定，禁止直接照搬。后续按第 7.4 节第 5 项分阶段接入：先独立验证相机取图与识别，再在本机固定拍照姿态重标定像素→基坐标映射和工具中心偏移，只开放 XY 对中，合格后再接吸盘抓取与放置。
- 2026-12-23（续）：末端相机识别与吸盘抓取第一版接入完成（代码已写，演示已验证，**真机未验证**）。新增独立模块 `vision_detect.h/.cpp`（`-DHAVE_VISION=1` 走海康 MVS + OpenCV 识别圆/矩形/梯形并经单应性换算基坐标 XY；无宏编译为演示桩，与机器人其他功能解耦）、`web_control.cpp` 三个接口（`/vision/detect` 仅识别、`/vision/center` XY 对中、`/vision/pick` 对中→下探→吸盘吸合等待 3 秒→抬升→可选示教放置点→下探释放→抬升，均在运动规划线程串行执行、速度上限 30、复用 MoveJ/MoveL 安全检查；`vision_calib.txt` 未标定/无效时真机拒绝运动）、前端「末端相机与吸盘抓取」卡、`calibrate_vision.py` 标定拟合脚本、`vision_calib.example.txt` 模板与 `VISION_DEPLOY.md` 上机清单。第一版只开放吸盘、**不开放夹爪自动抓取**。PC 演示验证：视觉专项链路跑通（识别 CIRCLE、像素 `(430,318)`、相对 XY `(+3.4,-5.7)mm`，对中位移 `(+3.5,-5.8)mm`，抓放回到示教起始关节位且 `msc_out=0` 无报错）、全量冒烟回归 33/33、标定脚本合成 9 点拟合平均/最大误差 0.000mm、桌面 1400px + 手机 400px 两轮截图复验干净（顺带修复一处陈旧上电请求在显式下电后“复活”演示电源的竞态并清掉显式下电时未消费的上电请求）。**Linux 真机编译（`HAVE_VISION=1`）、相机枚举/取图/识别阈值、本机单应性标定、吸盘真空与下探深度、放置落点均待上机**；拷贝到工控机时 `web_control.cpp`、`vision_detect.*`、`web/index.html`、`web/app.js`、`calibrate_vision.py`、`vision_calib.example.txt`、`VISION_DEPLOY.md` 须整套覆盖，旧 `final_good_zhb/build/run_robot` 禁止直接运行。
- 待记：新臂蜡烛位 `current_pos` 验证结果；PC↔工控机网络最终方案；真机验证 `web_robot.out` 的日期与结果（含回到机械零位的实际落点、MoveL 拉伸在真机上的实际速度）；相机真机验证结果（MVS 枚举、识别稳定性、标定复测误差 mm、吸盘抓取成功率）；每次新增后端接口同步记入第 7 节。
