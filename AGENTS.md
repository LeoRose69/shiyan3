# AGENTS.md — 六轴机器人实验与网页控制项目总览

> 本文件是本项目跨会话的“项目记忆”。后续每次完成重要工作（标定验证、网络打通、EtherCAT 接入、新增接口、修复关键错误等）都要实时更新本文件：改状态、补命令与结果、记录日期，不要只改代码不改文档。
>
> 最后更新：2026-12-31

---

## 0. 给后续助手的工作约定

- 默认用中文交流。用户编程基础较弱、希望代码结构简单易懂：讲解优先于堆代码；给命令时一次给少量、写清预期输出和下一步；代码改动要说明“为什么改、改了哪几行”。
- 区分三类信息：**已验证**（真机跑过）、**代码中已写入但未验证**、**待决定/待测**。不要把推测写成事实。
- 复制命令时避免混入 HTML 等杂质（历史上出现过 `<br/>` 被粘进终端导致命令失败）。
- 保留用户已改文件，不擅自覆盖、回滚、删文件；提交/commit 只在用户明确要求时做。
- 机器人是真机：涉及上电、运动、IO 的改动先讲安全前提（蜡烛位、示教器、急停、周围无人/无障碍），再给步骤。
- 运动保护提醒（用户 2026-12-28 明确要求）：后续新增/修改运动相关代码时，助手要主动提醒补运动保护措施，并说明哪些已实现、哪些待做，例如碰撞/接触后急停或停机、跟随偏差超阈值停机、关节限位与工作区限制、速度/加速度上限、急停读取与恢复流程、停止指令优先级；不要等真机出错后才补。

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
| `web_control.cpp` | 网页控制后端（v0.2「可动版」+ 相机抓取/图片绘画扩展）：三线程（HTTP / 运动规划 / 实时 1 kHz），EtherCAT 代码已从 `correct_example_of_exp3/main_pick.cpp` 移植植入但**未在真机验证**；演示模式已在 PC 本机验证（接口冒烟 33/33、桌面+手机渲染截图 OK），见第 7 节。 |
| `vision_detect.h` / `vision_detect.cpp` | 末端相机识别独立模块：`-DHAVE_VISION=1` 时走海康 MVS 取图 + OpenCV 识别（圆→矩形→梯形，800×600，单应性换算基坐标 XY），无宏时为演示桩（固定返回圆形与像素偏移），保证无相机也能编译运行。 |
| `calibrate_vision.py` | 相机标定脚本：由 `pu,pv,x,y` 对应点（≥4 个，实测建议 9 个）拟合归一化单应性，生成 `vision_calib.txt`；已用合成 9 点验证拟合误差 0.000 mm，真实点位待上机采集。 |
| `vision_calib.example.txt` | `vision_calib.txt` 模板（`valid=0` 占位，**不可用**）；上机标定后生成正式 `vision_calib.txt` 放在运行目录，未标定（valid=0）时真机模式拒绝 XY 对中运动。 |
| `VISION_DEPLOY.md` | 相机功能部署与上机调试清单：依赖检查、演示/真机编译命令、分阶段上机顺序（仅识别→标定检查→仅对中→小步下探→吸盘抓取→示教放置）、故障排查。 |
| `image_to_path.py` | 图片绘画离线轨迹生成器：读取黑白线稿（OpenCV/Pillow，兼 PPM/PGM），Otsu 二值化、Zhang-Suen 细化、像素链追踪（含走廊标记与贴主线碎笔剪枝）、RDP 简化、尖角拆 `join` 子笔与重采样，输出 `draw_path.csv` 与红线叠加预览图；只生成中心线轨迹，不做填充/彩色。 |
| `DRAWING_DEPLOY.md` | 图片绘画部署与上机说明：文件清单、Python 依赖检查、装笔与固定纸、填纸面中心/落笔高度、悬空试跑后真落笔的顺序和故障排查。 |
| `web/index.html`、`web/app.js` | 新版深色网页示教器，含 S5 三维显示、状态轮询和控制面板。3D 显示已通过 PC 静态与模拟数据测试，新版控制按钮未做真机验证，见第 7.4 节。 |
| `web/S5-90 Eco/`、`web/libs/three-0.140.2/` | 与老师示例一致的 URDF 和 7 个 STL，以及本地 Three.js、OrbitControls、STLLoader 和 MIT 许可。部署要一起复制，保留目录名、空格和扩展名大小写。 |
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

**2026-12-31 19:30:45 采集更新已同步至工控机。** 以此条和续 42 为准。两端根目录普通绘画每轮最多 250,000 条笔内快照，悬空 20,000 条。新增 `draw_trace.h`，配套网页展示 `/status` 的 `draw_trace_limit` 和 `draw_trace_status`。有采样的完整或中止轮次在结束后由普通优先级线程单独归档到运行目录 `draw_traces/`。网页只下载最近一轮。工控机已验证归档和下载，真机网页已读到新容量。下文旧版 0.5 mm 停止说明仅适用于当时的版本。更新前后两端主线持续运动判断均没有该项，不要依据常量或网页版本判断。本轮只改记录和导出。独立 v16 未改。

**整图真机已完成（2026-12-31 设备本地 19:36 和 19:48，续43）。** 两次同图、同高度 283.5 mm。用户确认此笔在 283.5 mm 附近效果好，±1 mm 为画质目标，285 mm 已完全离纸。按实测参考将本次上浮风险线更新为 +1.5 mm。30 mm/s 有 38.54% 的笔内法兰采样点在目标带内，25.49% 达到或超过 285 mm。10 mm/s 全部采样点在目标带内，最接近边界仅余 0.041 mm。数值均为关节正解，不能推算笔头形变、受力或实际断线率。先以 10 mm/s 作已测对照，其他姿态和工具需重新验证。用户确认两轮间仅清洁板面，慢速成品底部仍缺线。法兰达标不代表笔尖着墨。普通绘画未启用补偿。见 [成品与反馈图](assets/diagnostics/20261231/drawing-comparison.png)。

- `http_test.cpp`：`/hello`、`/status`（假数据）、`/`（自带页面、1 秒刷新）。工控机本机 `curl http://localhost:8080/hello` 已通过。
- `web_control.cpp` 后端 v0.2「可动版」三线程（约 1150 行）：HTTP 线程不碰运动库，规划线程唯一计算轨迹，实时线程 1 kHz 消费轨迹；跨线程轨迹交接用 mutex 保护的 pending 队列中转（直接对 lib 的 deque 跨线程 push/pop 会丢元素/错位，已踩坑并修复）。接口：
  - `GET /status` → JSON：`joints[6]`、`tool_xyz[3]`、`tool_rpy[3]`、`powered`、`moving`、`busy`、`demo`、`msc_out`、`teach_count`、`current_cmd`、`last_error`；
  - `POST /power {on}`、`POST /home {speed}` 回到机械零位（示教器实测 home 点位，本站关节角 `[0,0,90,0,-90,0]`，MoveJ；注意不是六关节全 0 的蜡烛位）、`POST /movej {joints[6], speed}`、`POST /movel {x,y,z(米)[,yaw,pitch,roll(弧度，兼容旧 rx/ry/rz)],speed}`（姿态顺序 [yaw(Z),pitch(Y),roll(X)] 与运动库 `tr_2_rpy` 一致；安全检查沿用老师四项思路，但单步超速改为时间拉伸：峰值 >0.05°/ms 按比例插入中间点拉伸、>0.40°/ms 才判逆解跳变拒绝）、`POST /jog {joint, delta, speed}` 单关节步进、`POST /candle {speed}` 回蜡烛位（六关节全 0，MoveJ）、`POST /cartjog {axis, delta, speed}` 笛卡尔步进（基坐标系单轴小步：X/Y/Z 平移 mm、Yaw/Pitch/Roll 旋转 °，服务端限幅平移 ≤100mm / 旋转 ≤30°，走 MoveL 全部安全检查）、`POST /stop`；示教回放点间不回零、直接依次到点，回放速度上限 30 且 MoveJ 峰值拉伸 ≤0.05°/ms、未到达上一点（偏差 ≥2° 等 3 秒）即停并报错；实时节拍落后只对齐跳过不追赶（防突发吃轨迹点猛冲），轨迹完成判定用 `waitQueueDone` 先等计数>0 再等排空（防旧计数 0 误判完成导致下段起点快照错误）；
  - 示教：`GET /teach`、`POST /teach/record|delete|clear|play`，点位存运行目录 `teach_points.txt`，重启不丢；
  - IO：`POST /io {byte}` 或 `{action}`（install_tool/unload_tool/suction_on/suction_off/clear），脉冲自动 1 秒清零；
  - 相机抓取（2026-12-23 写入，演示已验证、**真机未验证**）：`POST /vision/detect {shape}` 仅识别、`POST /vision/center {shape, speed}` 识别并 XY 对中、`POST /vision/pick {shape, speed, descend_mm, place_index}` 对中→下探→吸盘吸合（MSC `0x04` 保持、等 3 秒）→抬升→（`place_index≥0` 时）去示教放置点→下探→释放（`0x08` 脉冲）→抬升；`shape` 取 `any/circle/rect/trapezoid`，速度上限 30；全部在运动规划线程串行执行。`/status` 新增 `vision_ready`、`vision_calibrated`、`vision_ok`、`vision_shape`、`vision_pu/pv`、`vision_dx/dy`、`vision_radius`、`vision_text`；未标定（`valid=0`）时真机模式拒绝一切对中/抓取运动。前端新增「末端相机与吸盘抓取」卡（形状/速度/下探深度/放置点选择 + 仅识别、对中、抓取并放置三按钮）。
  - 图片绘画（2026-12-31 更新，真机已完成 X/Y 悬空及两档整图）：`POST /draw/generate` 传图，`GET /draw/preview.png` 看预览，`POST /draw/testpattern` 生成七笔方向测试。图片向右为 +X，向上为 +Y。仅黑白中心线。网页 v12、v13 的 `POST /draw/start` 发送 pen_down_z_mm、lift_mm、speed、press_mm。新版网页使用固定 Z，压笔默认 0 mm，提交 0 不再回退 1.2。后端仍支持可选 plane_a/b/c 和 height_points，须以实际运行日志为准。绘画用 ≤0.5mm 密点全图 IK 预检，正解回算误差 ≤0.1mm、姿态 ≤0.001rad、相邻步进 ≤8°。速度上限 50mm/s，平滑梯形轮廓、峰值关节步进 ≤0.05°/ms、100ms 分块、尖角 join 不抬笔停 60ms。移到起点、落笔和抬笔用 MoveL。已取消分块反馈残差回加，禁止重新种子化。按同步计数和快照回算 Z，笔内轴偏差 >2° 或执行进度超时 500ms 等异常请求停止并清队列。当前主线连续运动未使用 0.5 mm Z 停止条件，禁止保护触发后自动抬笔。软件监测无法感知笔尖接触力。
  - **当前为 2026-12-31 v15 悬空速度对照，16:50:09 已部署。现场已完成 Y 10 mm 四档悬空，1 到 2 mm/s 中段平均偏差近翻倍，最大峰值 0.285 mm。后续两档整图实测见续43。** `app.js?v=15` 配套 `draw_trace_version=4`。保留 v14 的 X/Y 路由、距离和预览校验（当前停止条件见上条）。悬空速度独立于普通绘画，可选 1（默认）、1.25、1.5、2 mm/s，X 和 Y 共用。请求必须携带数值 `preview_speed_mm_s`，预览后改速度即失效。诊断 CSV 在 `source` 后新增 `requested_speed_mm_s,check_distance_mm`，共 33 列，文件名含方向、距离和速度。普通绘画保持原有 31 列。网页只提供最近一轮，19:30 更新后另按轮次落盘。无接触力保护，禁止用悬空偏差估算压笔力。见 [对照方法](Y向漂移_实验室排查.md)。
  - **独立实验版 v16 已在 PC 和工控机完成模拟，未切换真机。** [实验源码和测试](experiments/y_comp_v16/README.md) 使用单独的网页和接口，默认 A，B 组仅限已记录姿态附近的 Y 10 mm 悬空，普通绘画无补偿。指令 Z 调整 ≤0.06 mm，原路径与下发指令分别检查跟随偏差。工控机根目录仍为 v15，v16 仅在独立目录，见续36。勿将模拟效果视为真机效果。
  - **2026-12-31 v15 补偿只做 PC 离线研究。** 按反馈 Y 区间配对，四档共 16 组中位偏差均为去程正、回程负。J2、J3 的等效时差可解释低速中段偏差。模型未能证明跟随偏差下降，不能据此放宽保护或启动接触绘画。见 [试算与局限](assets/diagnostics/20261231/compensation-v15/README.md)。
  - **用户已确认落笔基准。** 只轻压水彩笔软笔头，较硬的防撞弹簧尚未因落笔而压缩。向上可用的回弹余量主要来自软笔头，实际余量与接触力未知。[安装照片标注](assets/diagnostics/20261231/pen-inspection-v15.jpg) 与[刚性笔杆试算](assets/diagnostics/20261231/pen-rigid-v15.csv)见续32，接触条件见续33。低速记录中的姿态误差不足以单独解释目测幅度。
  - **历史版 2026-12-31 v14 悬空往返。真机已核对 X 5 及 Y 10、20、40 mm，80 mm 缺 CSV。** `app.js?v=14` 配套 `draw_trace_version=3`，原 `/draw/check` 固定路由和 31 列 CSV 不变。Y 5、10、20、40、80 mm 可直接选，X 固定 5 mm。删除跨次解锁和 10 分钟计时，`check_max_y_mm=80` 仅表示菜单上限。每次需单独预览和确认。请求体增加 `preview_axis`（X 或 Y）和 `preview_mm`，与路由匹配才接受。预览 60 秒且单次有效，停止、使能变化、其他运动或反馈过期使旧预览失效。保留 1 mm/s、起点、姿态、轨迹、总线、停止、Z 0.5 mm、关节 2°、两端收敛检查。无自动使能、升降或连跑。未实现完整碰撞、接触力、绝对限位、工作区限制或独立急停联锁，不能以可选距离判断实际安全行程。
  - 历史版 2026-12-31 v13 分档诊断（现场真机已完成绘图区附近 5 mm 低速 X、Y 往返，长档待测）。网页 `app.js?v=13` 配套 `GET /status` 的 `draw_trace_version=2`、`check_revision`、`check_sample_us`、`check_max_y_mm`。独立 `POST /draw/check/x-5` 及 `/draw/check/y-5`、`y-10`、`y-20`、`y-40`、`y-80`。提交预览的 start_joints、start_xyz（米）、revision、preview_us、source。旧短程与 20 mm 快速入口拒绝。1 mm/s、恒定当前法兰 Z，无抬笔、不自动使能、一次只跑一档，不替换图稿。下一档仅同起点完成前档并通过两端观察后可手动选取，10 分钟有效，预览 60 秒，停止、换起点、其他运动、反馈中断或使能变化后重新从 5 mm 开始。两段轨迹预先生成，腕部接近奇异或密点跳变 >1° 拒绝，保留原始 0.5 mm、2° 与端点收敛保护。悬空记录 20,000 条，普通绘画 2,000 条，仍只保留最近一轮。该功能不验证实际净空或笔尖接触力，禁止无人值守或直接进入接触绘画。
  - v13 首轮实测记录核对（2026-12-31，设备本地时间）。绘图区 1 mm/s、单程 5 mm，已取得两次 Y 和一次 X。工控机下载 `draw_trace (2).csv` 是第二次 Y（+0.145 / −0.161 mm），`draw_trace (3).csv` 是 X（+0.053 / −0.069 mm）。网页只提供最近一条，不能按下载编号推断方向。分析旧数据无需重新运动。X 对照会重置 Y 档位，超过 10 分钟也会失效，详见 [记录核对](Y向漂移_实验室排查.md)。
  - v12 增加只读“法兰 Z 观察”。静止设基准，记录网页 Z 相对起点的上升、下降和末次变化，约 100 ms 轮询、显示分辨率 0.1 mm，不能测真实笔尖间隙，不能替代跟随保护。冻结不发停止指令。沿用 v11 后端。
  - 2026-12-31 13:28 工控机主站缓存快照显示 J2/J3 为 Cobot ServoDrive，均 OP、状态字 0x0237、模式显示 8。仅代表抓取当时。程序 powered 为状态机内部标志。前次悬空 ±Y 时两轴中段绝对角误差均约 0.04°，J2 停车后较晚收敛。尚未读到实际滤波、增益及负载参数，不能据等效落后直接归因或调参。详见 [排查表](Y向漂移_实验室排查.md)。
  - 2026-12-31 13:35–13:40 另做只读标准 SDO 复查。J2/J3 均 HW3.0、软件 `Ver 003C/`，静态 0x603F 两次都为 0，未读到额定值、内部误差、滤波或增益，不能判定过载。真机 CSV 的 +Y / −Y 中段各 310 个指令点，J2 均比 J3 晚达到对应角度，中位差约 70 / 80 ms。两向 X 也约 70 ms，但该姿态沿 X 的关节角跨度小得多。−Y 稳速平均下偏主要来自 J2，最低帧额外下偏与 J3 抵消减弱有关。离线模型低估峰值，严禁用等效落后直接调参。优先核对匹配固件的厂家参数导出、负载与机械安装，外部高度待测。详见 [驱动器读数](assets/diagnostics/20261231/j2-j3-sdo.txt) 和 [过点复核](assets/diagnostics/20261231/response-crossings.csv)。
  - 历史 v13，2026-12-31 PC 新增绘画过渡检查，已随 v13 更新到工控机，真机绘画待验证。普通绘画须已使能、静止且反馈有效，绘画本身不再请求上电。每个独立笔画先保持较高的 Z 或竖直抬高，再等高移到起点，确认到位后才竖直下降。分步 MoveL 到位检查要求 XY 合成与 Z 各 ≤0.1 mm，静止新快照持续 ≥50 ms，等待上限 1 s。失败不补发升降，可能停留在纸面。当时保留 0.5 mm 笔内保护，现行版本不再使用该条件。MoveL 过渡未实现全程同等保护。驱动参数和补偿未改变。
  - 此前部署的 v12 配套诊断后端（2026-12-31 12:29，工控机本地）。`GET /status` 中 `draw_trace_version=1` 标识后端具备短程往返及 CSV，页面版本号本身不足以确认。新参数 `--demo-local` 强制模拟，只监听 127.0.0.1:18089，`--demo` 仍供原局域网演示。只在已知支持该参数的版本使用 `--demo-local`，旧版本不识别时可能默认尝试真机，演示命令同时写上 `--demo`。
  - 历史 v11 至 v12 使用 `POST /draw/short-x` 或 `/draw/short-y`，请求均为 `{start_joints:[6个度数]}`。预览与执行分开，不自动使能、不抬落笔、不覆盖图稿。人工确认悬空、已使能静止、从站和起点符合后，沿指定正向单程 5 mm、1 mm/s 往返。两端均观察 500 ms，终点每轴误差 ≤0.05°、XY 合成和 Z 绝对误差分别 ≤0.1 mm 才通过。旧 `/draw/y-return` 兼容 20 mm、5 mm/s，当前排查不用。笔内检查新鲜快照及总线就绪，跟随越限先清队列，再只读观察至多 1 秒，手动停止直接取消。网页报带符号 Z 偏差峰值和末次值。结束后 `GET /draw/trace.csv` 下载最近一轮最多 2000 条快照，含来源、相对时间、阶段、XYZ、六轴标称和反馈角、各轴单独替换时模型 Z 的变化。下一轮会覆盖，重启不保留。详见 [实验室排查表](Y向漂移_实验室排查.md)。
  - EtherCAT 代码已从 `correct_example_of_exp3/main_pick.cpp` 移植（PDO 映射、DC、`cyclic_task`、上电状态机 0x0080→0x0006→0x0007→0x000F、MSC SDO 周期刷新），`set_param` 同步新臂零点/方向/DH；
  - 静态文件：挂载 `./web/`，`GET /` 跳转 `/index.html`（运行目录必须是项目根目录）；跨域头（`set_post_routing_handler`）。
- 2026-12-30 新版前端使用深色布局。浏览器通过相对路径加载本地 Three.js 和 S5 模型。VS Code Live Server 打开 `web/index.html` 时，首次 `GET /status` 返回 404 即显示「静态预览 · 未连接后端」，停止轮询，模型保持六关节全零。使用 C++ 后端时从其页面地址打开，按 `/status.joints`（度）更新姿态，每次请求完成后间隔 100 ms 再查。旧版页面的控件、验证与部署记录只适用于当时版本。
- S5 模型的 STL 顶点和 URDF 关节平移均以米为单位，所有 visual 原点均为零。保留网格原始坐标和比例，禁止对各零件单独 `center()`。底座整体绕 X 转 −90°，将 URDF 的 +Z 映射到 Three.js 的 +Y。参照老师 `ESTUN_control/webui.cpp`，仅渲染时将 J4、J5 取反，不修改编码器方向、关节读数或运动命令。
- 演示守卫 + 启动回退：`--demo` 或 EtherCAT 初始化失败/无 master 时实时线程只做假数据动画（上电/运动跟随），不碰硬件；真机模式需 `sudo`。PC 本机演示验证（2026-12-19）：接口冒烟测试 25/25 PASS（上电、MoveJ、Jog、MoveL 被拒有明确错误、回零、示教记录/回放/删除、IO 脉冲、停止、下电）；Edge 无头截图桌面 1400px + 手机 400px 渲染正常——期间修复 CSS 层叠顺序 bug（`.connection-status` 基础样式原在窄屏媒体查询之后，手机上 `top`+`bottom` 同时生效把徽标拉成满屏高竖条盖住右侧内容）。2026-12-22 增量验证（演示模式）：MoveL 只改姿态（俯仰 +5°）时终点 pitch 精确跟随（+0.0873 rad）；大步 MoveL 超速拉伸实测触发并成功完成（日志：原始峰值 0.147°/ms → 拉伸 3 倍 → 有效约 0.049°/ms）；手册核对（pypdf 抽取原文）——S 系列用户手册 p62 轴最大速度 150°/s（1~3 轴）/180°/s（4~6 轴），故拉伸目标 50°/s 约为轴最高速的 1/3，属保守值；p113「回到零位」= 回机器人 home 点位、机械零点靠「零点标定」，手册**未给**零位笛卡尔坐标数值表，本项目零位坐标按运动库 FK 计算（六关节全 0 时法兰约 X=0、Y=357.5、Z=919.0 mm，roll=-90°）。**以上仅为演示模式验证；EtherCAT 真机编译与运动/IO 均未验证。**

- 2026-12-31 新前端 `app.js?v=12` 与 `web_control.cpp` 配套。只读 `POST /fk {joints}` → `pose`，`POST /ik {pose}` → `joints`。关节单位度，pose 为 [X,Y,Z,yaw,pitch,roll] 米/弧度。规划线程计算，预览不使能、不运动。逆解以当前关节为参考，正解回算复核位置和姿态。沿用原有 /movej、/movel，另支持 `/movej {pose,speed}` 和 `/movel {joints,speed}`。MoveL 终点姿态误差上限 0.5°，给关节目标时还要匹配关节分支（逐轴 0.5°）。关节点动编号 1~6，单步限 10°。笛卡尔点动按 mm、度发给 /cartjog。/stop 优先取消排队指令并通知实时线程清轨迹。
- `GET /status` 新增 `ethercat`（link_up、responding、expected、online_mask、op_mask，位 0~7 对应 MSC、J1~J6、夹爪）与 `actual_inc` 真实原始编码器，100ms 采样，演示或尚未采到数据时返回 null。蓝色虚影随目标关节变化，目标与当前重合时隐藏。绿色轨迹使用 /status.tool_xyz（最近 800 个采样点，基座高度补偿 0.18m），支持隐藏、清空。静态模式可改关节看虚影，实时轨迹与正逆解需后端。

### 7.3 骨架阶段修过的编译错误（勿重犯）

1. `#include <sys/mlock.h>` 不存在 → 改 `<sys/mman.h>`。
2. C++11 不支持泛型 lambda 参数 `auto` → 写全 `const httplib::Request&` / `httplib::Response&`（第 124 行）。
3. `multiple definition of 'g_general_6s'` → 实体在 `general_6s_new.cpp:16`，`web_control.cpp:36` 改为 `extern` 声明。
4. 演示模式下不需要 `sudo` 运行（不碰 EtherCAT）；真正接通 EtherCAT 后需 root/实时权限。

### 7.4 未实现 / 未验证（v0.2 之后）

**2026-12-31 书写示例与历史软件复核。** `demo_presented_by_teacher/wtx-demo-robot-arm-control-system-main` 当前副本只支持离线仿真，书写 XYZ 输入被 MotionPlanner.js 第 315–320 行拒绝。可参考笔画生成，不可作真机对照。Git 05c22a3 的反馈残差回加会使目标高度持续漂移，已用原始循环离线复现。12:29 部署版已无回加，与 v13 一样只下发预检轨迹。早期目测厘米级异常的实际版本未证实，后来的 −0.567 mm 停机不能归因于已删除的回加。详见 [新旧代码对照](Y向漂移_实验室排查.md)。

**2026-12-31 驱动器配置待确认。** 现场是外部 IgH 主站直控，六轴输出映射为控制字、目标位置、工作模式。S 系列手册的 LsScale 和 LsThresh 是原厂平台逐轴低速抖动全局变量，其生效层级、当前数值、转速参照轴及与本次偏差的关系均未知。手册第 130–131 页的配置管理可分别导出参数设置和全局变量，勿只取工程。原厂平台与自编网页不是同一系统，不启动第二主站。详见 [只读核查步骤](Y向漂移_实验室排查.md) 及 [给厂家的两页材料](output/pdf/S5_直线运动与驱动器核查.pdf)。

**2026-12-31 新版上机前注意**：前端基本控制的点动与四个插补按钮在真机模式检查状态时效、8 站应答及 OP、使能、空闲。此检查仅限网页基本控制，后端原有自动上电路径仍在。PC 仅验证演示及模拟从站数据，真机状态、轨迹与停机响应均待测。上机前还需核查完整关节限位、工作区、碰撞与跟随误差保护、急停读取及恢复。网页 STOP 不替代硬件急停。

1. **真机验证 EtherCAT（下一步优先）**：在工控机按第 9 节编译 `web_robot.out`，`sudo ./web_robot.out` 启动（失败自动回退演示并打印原因）。安全前提同第 0 节（蜡烛位、示教器、急停、周围无人/无障碍）。顺序：先看 `/status` 关节角是否与示教器一致 → 小步 Jog（1°）→ 回到机械零位 → 小步 MoveL（姿态角先试 5°、大步观察超速拉伸后的实际速度）→ 目标移动；IO 空载验证在伺服上电后（未上电输出级无 24V）。
2. **新臂零点验证归零**：手臂在示教器确认的蜡烛位时看 `/status` 六值是否 <0.1°（第 4.3 节待办，与第 1 项同一次上机完成）。
3. 运动功能调试通过后，再接 IO 真机验证（位映射见第 5 节）。
4. 2026-12-31 PC 已通过网线向工控机共享网络，工控机绕过代理直连百度 HTTPS 返回 200（第 8 节）。工控机关闭桌面手动代理后的浏览器访问、PC 经该链路访问 8080 均待验证。
5. **末端相机识别与吸盘抓取（已接入第一版，真机未验证）**：已按“独立模块 + 条件编译 + 规划线程串行执行”落地：`vision_detect.h/.cpp`（`HAVE_VISION=1` 走海康 MVS + OpenCV：800×600、圆→矩形→梯形优先级、单应性换像素→基坐标 XY；无宏为演示桩）、`web_control.cpp` 三个 `/vision/*` 接口（仅识别 / XY 对中 / 吸盘抓取并放置，放置点复用示教点）、`calibrate_vision.py` 标定拟合、`VISION_DEPLOY.md` 上机清单。第一版**只开放吸盘、不开放夹爪自动抓取**（夹爪字节语义须先实测）。2026-12-23 PC 演示验证：识别/对中/抓放动画链路跑通（圆形 `(430,318)`、相对 XY `(+3.4,-5.7)mm`、放回示教起始位、松开后 `msc_out=0`）、冒烟回归 33/33、标定脚本合成 9 点拟合误差 0.000mm、桌面+手机两轮截图干净。**上机仍待做**：确认相机型号与 MVS/OpenCV 依赖 → `-DHAVE_VISION=1` 编译 → 固定拍照位采集对应点生成 `vision_calib.txt`（复测误差 ≤2~3mm）→ 仅识别 → 仅对中 → 小步下探（先 5mm）→ 吸盘抓取 → 示教放置点。旧 `final_good_zhb` 的单应性、拍照 TCP、下探量、分拣关节位禁止照搬。2026-12-26 真机联调进展：相机已确认为海康 `MV-CS060-10GC`（序列号 DA5169223），网线直连工控机 `enp5s0` 后在 MVS GUI 中改为静态 IP `192.168.1.100`，工控机同网口配 `192.168.1.99/24` 后可 ping 通；独立 C++ 测试程序可枚举、打开并取到 3072×2048 原图，Python 绑定 `MV_CC_CreateHandle` 失败为绑定问题。网页真机模式初始化显示相机就绪，但 `MV_CC_GetImageForBGR` 仍报 `0x80000000`（句柄无效），已把取图超时由 1500ms 改为 5000ms 并增加分步错误码打印，**网页真机取图仍未通过、标定与对中仍待做**。
6. `/power` 解析仍用字符串搜索 `"on":true`（前端 `JSON.stringify` 输出可匹配）；后续可换正式 JSON 解析。
7. **绘画两档整图已验证，补偿仍待验证**。同一图稿降速后方向性偏差明显减小。后续优先离线比较分方向限速与轴间响应匹配，查负载、驱动参数和工具姿态，不直接用等效滞后改驱动器。历史目测 5–10 mm 未经独立测量。无笔尖接触力检测，不能依赖旧版 0.5 mm 判断或用网页 STOP 替代硬件急停。详见 [实验室排查表](Y向漂移_实验室排查.md)。

---

## 8. 工控机借 PC 上网与 PC 访问工控机

**2026-12-31 SSH 只读登录已验证，单次会话已结束。** PC 以太网 `192.168.137.1/24`，`yq2-pc.local` 解析为 `192.168.137.27`。用户在工控机本地核验 ED25519 主机公钥，指纹与 PC 观测一致。PC 单独临时主机记录 `%TEMP%\s5-yq2-20261231-ed25519.known_hosts`，不修改全局信任配置。用户在 PC 的独立 OpenSSH 窗口本人认证，每次查询后自动断开。不要在聊天发送密码或私钥，无需上电或启动控制程序。

**工控机缓存已清理（工控机当地 2026-12-31 12:21）。** 用户授权清理 VS Code C/C++ 与 pip 下载缓存。仅清空 `~/.cache/vscode-cpptools`、`~/.cache/pip/http-v2` 的缓存内容（旧 `pip/http` 不存在），目录保留，逐项验证无剩余条目。根分区普通用户可用空间 5.12 → 12.81 GiB，净增 7.69 GiB，使用率 96% → 89%。用户缓存剩约 2.29 GiB。未清理 JetBrains、Anaconda、APT 或系统日志，未改工控机项目、内核及机器人。磁盘空间改善不代表 DKMS 异常或绘画漂移已修复。用户已在工控机配置 Codex，本次未调用。

**工控机缓存复查（工控机当地 2026-12-31 12:18）。** 用户自行删除文件后，SSH 只读检查 `df -B1 /` 显示 /dev/sda2 可用 5,498,314,752 字节（5.12 GiB），已用 96%，inode 17%。回收站 16 KiB。`du -kx --max-depth=1 ~/.cache` 合计 9.98 GiB，其中 vscode-cpptools 3.99 GiB、pip 3.70 GiB（几乎全在 http-v2）、JetBrains 1.99 GiB。另有 anaconda3/pkgs 7.28 GiB，可能与环境硬链接共享，不能当作可全量回收的空间。普通用户可见 498 个 APT .deb 共约 590 MiB，journal 2.6G，部分系统目录受权限限制。仅核查，未删除文件。若需清理先确认范围，优先考虑可重建的 C/C++ 缓存和 pip 下载缓存，保留项目、日志和运行环境。

**此前的磁盘和安装异常（2026-12-31 清理前）。** 根分区与 /boot 均在 /dev/sda2，117G，普通用户仅剩 58M，使用率 100%，inode 18%。APT 缓存约 491M、/var/log 3.0G（含 journal 2.6G）、用户缓存 10G，尚未清理。当前 `5.15.129-rt67-intel-ese-standard-lts-rt` 的 ighethercat-dkms/1.6 显示 installed，ec_igb 和 ec_master 已加载。APT 日志明确显示 6.8.0-124-generic 不匹配模块的 BUILD_EXCLUSIVE_KERNEL（支持 5.10/5.15/6.1/6.6/6.12），导致 DKMS 钩子退出 11 和包配置失败。SSH 已 ii 且 active。不要据此认定实时内核的伺服跟随有故障。GRUB_DEFAULT=0、GRUB_TIMEOUT=0，实际下次引导项未经核实。核实引导项及实时内核依赖前勿盲目重启、修包或卸载 EtherCAT。

**注意示例启动行为。** 工控机当前 `demo_presented_by_teacher/Kingtrol_for_Codroid_S5/ESTUN_control/main.cpp` 第 1288 行起仍用与新臂不同的六轴零点（首轴 −46.433029°，新臂 39.702530°），第 1510 行请求使能。PC 副本已改为新臂零点。工控机示例 test.out 的内置标定尚未独立验证，勿直接启动。主线 web_control.cpp 核实零点、方向与 PC 相同。老师示例状态路径为 `/api/state`，主线为 `/status`，默认都使用 8080。

**后端差异已解决（2026-12-31 工控机本地 12:29）。** 在 `~/桌面/shiyan3` 更新了 `web_control.cpp` 和 `web_robot.out`。工控机原网页 v12、axis.cpp 和 general_6s_new.cpp 与 PC 一致，均未覆盖。旧源码和程序已备份到 `~/桌面/shiyan3/.s5-update-CJGvH581/old/`，SHA256SUMS 可供复核。该备份只有旧版 Y 往返，不能配合新版短程诊断。更新目录中还保留 changes.diff、build.args、build.log、新旧校验清单和 stage/demo.log。新程序沿用原版无 MVS 配置，链接 libethercat.so.1。演示测试结束时 8080、18089 均未监听，未启动真机。保护 0.5 mm 仍在，厘米级笔尖异常待查，详见 [实验室排查表](Y向漂移_实验室排查.md)。

**2026-12-31 网线直连，PC 端已恢复共享，工控机公网 ping、系统域名解析通过，浏览器访问待排查。** Windows PC 用 `Get-NetAdapter`、`Get-NetIPAddress -AddressFamily IPv4`、`Get-NetConnectionProfile`、`Get-NetRoute -DestinationPrefix 0.0.0.0/0` 和 `Get-Service SharedAccess` 实测。WLAN 有互联网连接，地址 `192.168.43.122/24`，默认网关 `192.168.43.1`。物理「以太网」为 Up、1 Gbps、`192.168.137.1/24`，未设默认网关符合共享下游的用法。

初查 Windows Internet 连接共享服务 SharedAccess 已停止。管理员启动服务后，原有共享方向已是 WLAN → 以太网，但未见 UDP 67/53 监听。重新应用该共享后，`netstat -ano -p udp` 显示 SharedAccess 监听 `192.168.137.1:67`（DHCP）和 `0.0.0.0:53`（DNS）。PC 端 `Resolve-DnsName www.baidu.com -Server 192.168.137.1 -Type A` 成功。PC 端 `ping -4 yq2-pc.local` 解析到 `192.168.137.27`，按主机名和 IP 共 3 次应答，均 <1 ms。地址可能变化，下次先按主机名复核。服务启动类型仍为手动，重启后是否持续生效待测。

用户提供的工控机终端截图确认 `enp2s0` 为 `192.168.137.27/24`，`ip route` 的两条默认路由都经该口到 `192.168.137.1`（metric 101、1024）。`ping -c 3 223.5.5.5`、`ping -c 3 www.baidu.com`（解析到 `153.3.238.127`）均 3 发 3 收。用户反馈浏览器仍打不开百度等网站。PC 用 curl 跳过代理，经 IPv4 访问百度默认解析地址及截图中的同一地址均返回 HTTP 200，仅验证 PC 端 HTTPS。

**工控机直连 HTTPS 已验证，浏览器待复测。** 2026-12-31 用户终端截图显示 `gsettings get org.gnome.system.proxy mode` 返回 `'manual'`，`curl -q -4 -I --noproxy '*' --max-time 12 https://www.baidu.com` 返回 `HTTP/1.1 200 OK`。优先排查桌面手动代理，尚未确认浏览器失败的原因。建议在工控机图形桌面的当前用户终端执行 `gsettings set org.gnome.system.proxy mode 'none'`（无需 sudo），重开浏览器测试百度。此操作保留原代理参数，若需恢复原模式用 `gsettings set org.gnome.system.proxy mode 'manual'`。若仍失败，查看浏览器错误码并复核代理模式。保留现有路由，避开 EtherCAT 主站专用口和相机口（此前为 `enp5s0`），不要桥接，不向公网转发机器人控制端口 8080。

**工控机 Codex CLI（2026-12-31）** 用户实测 v0.137.0 能启动，工控机通过 curl 查询 DeepKey 的 `GET /v1/models` 成功。该次返回列表包含 `gpt-6.3-astra`，未列出 `gpt-5.4`。列表仅代表本次查询，尚未确认模型生成权限及 `POST /v1/responses` 兼容性。下一步在同一终端 `export DEEPKEY_API_KEY`，沿用自定义服务配置，将 `-m` 改为 `gpt-6.3-astra` 做简单对话验证。不要在项目文件、命令历史或截图中保留密钥。

**历史记录（PC 访问网页）** 后端监听 `0.0.0.0:8080`。当时新工控机 `ip -br addr` 快照如下。

- `enp1s0/enp2s0/enp4s0/enp5s0/enp6s0`：DOWN，无 IP；
- `usb0`：`192.168.42.46/24`（工控机 USB 连手机上网）；
- `Mihomo`：`198.18.0.1/30`（代理虚拟网卡，不要用它当访问地址）；
- `docker0`：`172.17.0.1/16`，DOWN。

当时 PC 连手机 Wi-Fi 热点、工控机走 USB 连同一手机，分属不同网段，PC `ping 192.168.42.46` 100% 超时。用户已表态：实在不行就在工控机本机访问，不纠结 PC 端。

可选路径（待用户定，非阻塞本机开发）：

1. **本机访问（当前默认）**：工控机浏览器 `http://localhost:8080/`，开发、调试、阶段演示足够。
2. 工控机改连同一 Wi-Fi 热点（需确认无线网卡：`nmcli device wifi list`；当前快照未见 `wlan` 网卡）——拿到与 PC 同网段 IP 后直接用。
3. 仅两机互访的旧备选方案为工控机 `192.168.100.1/24`、PC `192.168.100.2/24`。这组地址不能单独提供互联网连接，当前排查 Windows 共享时不要套用。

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
# 本机模拟，不使用 sudo。在工控机本机打开 http://127.0.0.1:18089/ ，确认 demo=true、draw_trace_version=2
./web_robot.out --demo --demo-local
# 原有局域网演示命令 ./web_robot.out --demo 仍监听 8080。真机模式需现场安全确认，勿将无参数启动当作模拟。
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

# 图片绘画轨迹生成器手动测试（后端实际调用同一脚本；尺寸/中心单位 mm）
python3 image_to_path.py <线稿图片> draw_path.csv draw_preview.png \
    --width-mm 220 --height-mm 160 --center-x-mm <中心X> --center-y-mm <中心Y>
# 输出 STROKES=/POINTS= 统计；生成后先打开 draw_preview.png 核对红线，再点网页“开始绘画”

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

PC 独立演示与回归（Windows PowerShell，在项目根运行，MSYS2 clang64 + 本地桩，仅监听 127.0.0.1:18089，强制演示）

```powershell
clang++ -std=c++11 -static -O1 -DS5_LOCAL_DEMO -pthread -I.verify_tmp/stub -I. -include .verify_tmp/stub/compat.h -D_WIN32_WINNT=0x0A00 -DWINVER=0x0A00 web_control.cpp vision_detect.cpp general_6s_new.cpp axis.cpp -o "$env:TEMP\s5-control-pc.exe" -lws2_32 -lcrypt32
Start-Process -WindowStyle Hidden -FilePath "$env:TEMP\s5-control-pc.exe" -ArgumentList '--demo' -WorkingDirectory $PWD.Path
node .verify_tmp/s5_control_test.cjs
```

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
| 3D 只有网格或没有机械臂 | 查模型状态、WebGL、三个本地脚本、URDF 和七个 STL 的 HTTP 状态 | 预览正常应显示「7 个部件 · 6 关节」。若仅 `/status` 404，仍可静态查看。若已加载却只有网格，检查是否又缩小了 STL 或改了装配原点。 |

---

## 11. 更新日志

- 2026-12-31（续43，工控机本地时间）用户操作设备，助手仅 GET /status、/draw/trace.csv。工控机 draw_traces/ 已分别保存 19:36:20 完整 7,725 条、19:43:15 取消 749 条、19:48:59 完整 21,320 条。PC 按 SHA-256 前缀 fb0e242a7df1、1028fc59f8a3、2530625c7525 归档原始 CSV 和结束状态，两张原照分别校验保存。两次完整记录均 13 笔 21 段，指令 XY 与 914 点图稿逐段一致，已复核正解和时间顺序。10 mm/s 法兰偏差 −0.959 至 +0.937 mm，30 mm/s 为 −2.670 至 +2.637 mm。中途取消轮指令 284.0 mm，不混入两轮 283.5 mm 整图。离线运行 [compare_full_drawings.py](assets/diagnostics/20261231/compare_full_drawings.py)，早先悬空参数预测这两档的平均绝对差分别 0.038 和 0.074 mm。相邻圆换向后高低侧互换，支持轴间动态跟随差异，尚不能判定驱动器故障。慢速图三圈底部仍缺线，Y ≤420 mm 的中圈平均反馈 Z 283.273 mm。后续需独立查板面、工具和着墨。未改运动、保护、驱动器或启动真机。见 [数据与复算包](assets/diagnostics/20261231/drawing-comparison-20261231.zip) 和 [详细记录](Y向漂移_实验室排查.md)。

- 2026-12-31（续42，工控机本地 19:30:45）用户确认解除使能、制动可靠且程序退出后，经主机指纹核对和本人 SSH 认证，用 [.verify_tmp/s5_ipc_trace.ps1](.verify_tmp/s5_ipc_trace.ps1) 备份后只合并采集变化。更新前工控机源文件 197f7fac… 已同 PC 基线，旧二进制 8bb0d2a9…，备份在工控机项目目录 `.s5-update-fCqdNGd6/old/`。Linux 原生编译，保留原依赖。隔离模拟在 127.0.0.1:18089 完成 Y 往返 636 条、下载与落盘一致，中途取消分文件验证通过，演示已退出。已校验新版 web_robot.out 为 539eea6f…，源码 d0093ba0…，网页和 draw_trace.h 与 PC 同步。图稿、依赖和运动停止判断未修改。后续只读 GET /status 已见 demo=false 和 draw_trace_limit=250000。助手未启动真机。见 [部署日志](assets/diagnostics/20261231/trace-deploy-193045.txt)。

- 2026-12-31（续41，设备本地日期）用户确认两次均在同一块亚克力板上。PC [整图尝试前归档](assets/diagnostics/20261231/acrylic-before-full-8d3a5dc83c20.zip) 内含 285 条原始 CSV、原图、分析图、参考路径、复算脚本与 SHA256 清单，逐文件核对通过。固定旧 +Y 一阶模型在其余 34 个运动段中均预测对中段平均方向，也均低估绝对峰值。绘画 −Y 首段 265 条，逐点平均绝对差 0.0364 mm，最大差 0.1459 mm。见 [仿真对比](Y向漂移_实验室排查.md)。
- 同日 PC 采集与导出验证。用 clang++、S5_LOCAL_DEMO 和本地桩构建 [离线测试](tests/draw_trace_pc.cpp)，23,000 条分块下载与归档逐字节相同，第二轮单独保存，重名保留原件。250,001 条保留末尾 250,000 条，标注截断且保留原时间轴。验证空轮、模拟归档失败仍可下载 285 条，以及 X/Y 各 16,000 条。运行 [v15 离线速度检查](.verify_tmp/verify_speed_v15.py) 20 组通过，node --check web/app.js 通过。手动停止对应 partial 文件，未测断电恢复或工控机写盘。只读查看现场状态，未部署或下发动作，PC 保持唤醒。

- 2026-12-31（续40，沿用设备记录日期）用户确认两次画图均由本人中止，第一次误停，第二次主动停下核对采集。第三次只读复核仍是续39同一份 CSV，不能算作两次独立实测。记录里的第 1、2 段属于同一轮。取消原因已明确，但 234 个样本低于 −0.5 mm 仍无 trip 的问题尚未核实。未要求重画或启动设备。

- 2026-12-31（续39，设备本地日期）只读 GET /status 和 /draw/trace.csv 两次取得相同的 [真机绘画记录](assets/diagnostics/20261231/ipc-D-8d3a5dc83c20.csv)。网页报告 demo=false、draw_trace_version=4、绘画已取消、已使能静止，已提醒现场停机。共 285 条，未确认触纸，未重新核实在运行的二进制文件。第一段沿 −Y 约 24.2 mm，约 10 mm/s，Z 指令 284.5 mm，中段平均 dZ −0.802 mm，最低 −0.899 mm。连续 234 个采样点低于 −0.5 mm，仍进入下一段，未见 trip。当前运行行为与之前保存的 v15 停止逻辑不符，不能假定保护有效。见 [曲线](assets/diagnostics/20261231/ipc-D-8d3a5dc83c20.png) 与 [排查记录](Y向漂移_实验室排查.md)。未向工控机写文件或发送操作指令。

- 2026-12-31（续38，设备本地日期）PC 根目录 web_control.cpp 在 18:37:58 再次变更，SHA-256 前缀 197f7fac5181。用 Get-FileHash 对照续37的工控机 18:31:51 只读清单，19 个文件中另 18 个仍一致。PC 根目录版本的落笔后和连续运动期间两项 0.5 mm Z 偏差停止检查均已移除，后者也影响悬空往返。此项更新了续37对 PC 源码的描述。v16 实验版在独立目录。未将该变更同步到工控机，未编译、启动或操作真机，本轮未重新登录工控机。

- 2026-12-31（续37，工控机本地 18:31:51，UTC+8）使用 `.verify_tmp/s5_compare_versions.ps1` 经 SSH 只读核对，结果见 `%TEMP%/s5-read-version-20261231-183148-013.txt`。19 个对应文件中，v15 两个网页文件、10 个编译依赖、v16 独立目录中 6 个文件均与 PC 一致。唯一差异为根目录 web_control.cpp。PC 18:27:16 的文件哈希以 252f5730948d 开头，工控机仍为原 v15 的 86f65110b560。仅在内存中还原落笔后高度检查块，完整哈希与工控机一致。PC 此处已无落笔后 0.5 mm 判断，连续绘图中的 0.5 mm 判断仍存在。工控机两份可执行程序仍匹配各自的构建记录。此次未改源码或工控机文件、未编译、未启动服务。只比较指定文件，未比较整个工作区。

- 2026-12-31（续36，工控机本地时间 +08:00）现场确认解除使能、制动可靠并退出旧程序。18:01:22–18:02:19 用 `.verify_tmp/s5_ipc_v16.ps1` 经用户本人 OpenSSH 认证、普通用户执行。核实 v15 进程及端口空闲，备份到 `~/桌面/shiyan3/.s5-v16-WknIwPKu/old/`，在同级 `stage/` 用 g++ 11.4.0、S5_V16_LAB、无 MVS 独立编译 web_robot_v16.out，SHA256 为 8c9d84af203b39ffa78f0b95c609f339a2271b21d42780d03f9ed1b80f3825ea。该构建具备硬件能力，只以 `--demo --demo-local` 在 127.0.0.1:18096 做演示，校验监听 PID、demo=true、ethercat=null、无 EtherCAT 设备句柄。Y 10 mm、2 mm/s 模拟 A、B 各 1135 条，指令 Z 调整峰值 0 与 0.0599004 mm。B 模拟中途停止、过期请求和重复请求拒绝通过。演示已退出，v15、备份、依赖与原图稿校验通过，未启动真机、未撤销 0.5 mm 与 2° 保护。报告 `%TEMP%/s5-ipc-v16-20261231-175933-218.txt`。目录、使用边界见 [部署说明](DRAWING_DEPLOY.md)。

- 2026-12-31（续35，设备本地日期）新建 [experiments/y_comp_v16](experiments/y_comp_v16/README.md)，未改根目录 v15 三文件，未连接工控机。运行 `& ./experiments/y_comp_v16/tests/verify.ps1`，编译 Windows 模拟桩、虚拟时钟测试及 Node 网页检查通过。A 组 20 种 Y 组合和 X 对照、B 组 Y 单程 10 mm 四档通过，B 组 J2、J3 按前后 37 个样本取差，整程等比例限幅，首尾 150 ms 平滑归零。模拟仅原路径越限 −0.526 mm 或仅指令跟随越限 +0.532 mm 均停止，未回程。CSV 为 45 列，compare.py 验证四档 A/B，拒绝混合来源。回环 18096 核对 demo=true、版本 5、网页、Three.js 和 URDF，已退出测试进程，旧 18089 服务未动。工控机编译及硬件验证待安排。不得把 0.0599 mm 的指令改变量当作实测精度改善。

- 2026-12-31（续34，设备本地日期）PC 单独提取 v15 的 buildDrawStrokeTraj，以 `python -B -X utf8 assets/diagnostics/20261231/compensation-v15/speed_sweep.py`（需 NumPy、clang++）复算同一条 10 mm Y 往返，四档命令采样点核对通过。2 mm/s 去程固定延时模型峰值 0.181，实测 0.285 mm，说明模型会低估峰值。5 mm/s 去程模型 0.452 mm，若低速最大低估量重现则为 0.556 mm。仅为敏感性检查，不是实测、安全界限或补偿效果。见[结果表](assets/diagnostics/20261231/compensation-v15/speed-sweep.csv)。工控机 v15 没有补偿开关，未更改运动程序、档位或保护，未操作硬件。

- 2026-12-31（续33，设备本地日期）用户确认落笔时水彩笔软头轻微受压，防撞弹簧较硬，尚未因落笔压缩。不能把弹簧总行程当作向上跟随余量。用 PowerShell `Import-Csv` 复核 v15 的悬空原始数据。2 mm/s 单程目标行程 20%–80% 中，+Y 有 296/300 条 dZ > +0.1 mm，−Y 有 300/300 条 dZ < −0.1 mm。0.1 mm 只是分析用的比较尺度，不能推算实际断线比例或设为压笔参数。优先在独立台架核对软笔头的有效回弹、出墨和受力，未发运动、未部署补偿或修改保护。详见 [接触条件](Y向漂移_实验室排查.md)。

- 2026-12-31（续32，设备本地日期）据用户提供的[画笔照片](assets/diagnostics/20261231/pen-inspection-v15.jpg)核对刚性工具影响。用 `compensation-v15/study.py` 及 `.verify_tmp/axis_trace_summary.py` 的两种正解复算 6,472 条悬空记录。仅作示例，假设法兰到笔尖 200 mm 且沿法兰 +Z，2 mm/s 姿态误差额外引起的 Z 峰值约 0.00005 mm，任意方向同长度上界约 0.128 mm。见 [四档汇总](assets/diagnostics/20261231/pen-rigid-v15.csv) 和 [排查说明](Y向漂移_实验室排查.md)。真实笔长、弹簧余量、接触和高速状态未确认。旧日志压笔 0 不代表实际弹簧没有压缩。当前 v15 没有补偿，本轮无上机操作，未改保护。

- 2026-12-31（续31，设备本地日期）用 `assets/diagnostics/20261231/compensation-v15/` 下的 `study.py` 和 `plot.py` 在 PC 复算四档 v15 与八份历史往返。共 12 份记录、516 行汇总。只用 1 mm/s 档估出 J2 相对 J3 等效落后约 74.06 ms。2 mm/s 固定延时模型、两轴分担且指令 Z 变化上限 0.06 mm 时，原路径法兰 Z 峰值从实测 0.2854 降至估算 0.2254 mm，换向从 0.2083 降至 0.1483 mm，跟随峰值仍约 0.2854 mm。三档对照的 18 种非零响应组合中，10 种跟随峰值增大。见 [报告与复现命令](assets/diagnostics/20261231/compensation-v15/README.md)、[对比图](assets/diagnostics/20261231/compensation-v15/comparison.png)。未连接真机，未改控制程序、工控机或保护。后续优先核对夹具和真实笔尖间隙。用户本轮明确要求保持 PC 唤醒，后续等用户主动提出睡眠。

- 2026-12-31（续30，设备本地时间）16:55–16:57 现场 v15 完成四次 Y 单程 10 mm 悬空往返。16:58 GET /status 与 /draw/trace.csv 读到 2 mm/s，显示已使能、静止、8 站 OP。随后经普通用户 SSH 只读取回四个下载文件，2 mm/s 与网页哈希一致。共 6472 条，两端有 hold，均无 trip。用 `python -B -X utf8 .verify_tmp/check_v15_delay.py`、axis_trace_summary.py 和 trace_speed_v14.py 复算。1 → 2 mm/s 中段 +Y 偏差 +0.096 → +0.187，−Y 偏差 −0.092 → −0.183 mm，最大绝对峰值 0.285 mm，停稳末次均 <0.018 mm。各轴反馈模型不能测真实笔尖。J2 和 J3 的中位等效时间差约 72–75 ms，只用基准估计可解释提速档均值但低估峰值，未用于补偿。见 [实测图](assets/diagnostics/20261231/Y-v15-speed.png)、[记录和方法](Y向漂移_实验室排查.md)。未发运动、IO 或修改参数，未让 PC 休眠。请勿直接将速度关系外推到普通绘画或落笔。

- 2026-12-31（续29，设备本地时间）现场确认解除使能、可靠制动并退出 v14。用 .verify_tmp/s5_ipc_v15.ps1 经普通用户 SSH 核对 v14 哈希、备份至 `~/桌面/shiyan3/.s5-update-q3JPt2ae/old/`、g++ 11.4.0 无相机编译。在临时目录 `--demo --demo-local` 隔离模拟，X 5 @1.25、Y 10 @1.5、Y 5 @2、Y 5 @1 分别 934、1469、634、1135 条。校验了 33 列 CSV、时间、端点、中途 STOP、旧版和错误请求。16:50:09 DEPLOY_VERIFIED，v15 源码 SHA256 86f65110b560c8bf417284ef34141e9c815f6f5a16b91fa0f940405ccec7a7ff，程序 9268e8e1ddbf821298b81b7a15541c0136eb762028d307e3147254a7913f362f。报告 `%TEMP%/s5-ipc-v15-20261231-164847-184.txt`。备份、依赖、原图稿和发布文件校验通过，未启动真机服务，未发送硬件操作。v15 真机速度影响与接触状态待测。

- 2026-12-31（续28，设备本地时间）PC v15 增加悬空速度对照，诊断菜单提供 1、1.25、1.5、2 mm/s，普通绘画、伺服参数和偏差停止阈值不变。网页预览、执行按钮和状态显示速度。修改参数须重新预览。后端拒绝旧请求、缺失、重复或非法速度。诊断 CSV 增加设定速度和单程距离，下载名包含方向、距离、速度。运行 `node .verify_tmp/v15_ui.cjs`、`python -B -X utf8 .verify_tmp/verify_speed_v15.py`，按第 9 节模拟编译 .verify_tmp/v15_offline.cpp 与 .verify_tmp/probe_y_drift.cpp。四档速度 × 五种 Y 距离的指令速度、往返时间、CSV、两端收敛和预览失效测试通过。+0.502、−0.567、端点 +0.800 mm 三组越限模拟均停止且未重发。模拟不能预测真实负载、接触压力或停止距离。

- 2026-12-31（续27，设备本地时间）16:34 只读 GET /status 和 /draw/trace.csv 取回 X 5，16:35 普通用户 SSH 取回工控机下载目录 (6) 至 (10)。六份真机记录共 17,802 条，两端均有 hold，无 trip。PC 从项目根目录用 `python -B -X utf8 .verify_tmp/axis_trace_summary.py` 及 `.verify_tmp/trace_speed_v14.py` 后接 assets/diagnostics/20261231 下 X-v14、Y-v14 开头的六个 CSV，复核正解和 [速度结果](assets/diagnostics/20261231/speed-v14.csv)。中段 X 0.9965–1.0010、Y 0.9998–1.0012 mm/s。X 固定 5 mm。Y 10、20、40 mm 最大绝对 Z 偏差分别 0.172、0.185、0.173 mm。40 mm 去回程中段 +0.095 / −0.092 mm，端点末次 +0.006 / −0.010 mm。用户报告跑完各距离，80 mm 未找到记录，不能推断该次结果。见 [曲线](assets/diagnostics/20261231/Y-v14-40mm-162359.png)。未调整速度或保护，未发送运动指令。高速同条件试验、笔尖实测和接触仍未验证。

- 2026-12-31（续26，设备本地时间）16:14 第一次部署因检查旧路径 /draw/short-x 在写入前退出。核实 v13 哈希和 /draw/check/x-5 后重新连接。16:16 用 .verify_tmp/s5_ipc_v14.ps1 经普通用户 SSH 核对停机、备份至 `~/桌面/shiyan3/.s5-update-lx2hpF3W/old/`、按第 9 节 g++ 11.4.0 无相机编译。临时目录 `--demo --demo-local` 仅监听 127.0.0.1:18089，X 5 后直接 Y 10 均完成（1133、2135 条），80 mm 模拟中停、旧预览、方向和距离不符、未使能和非法路由测试通过。16:17:10 DEPLOY_VERIFIED，v14 已发布。源码 SHA256 bc0d9127b7dd89346bf2e987708457d7f30ad6c6a1b356fc6c72a19ec5a2585c，程序 e929c1722732b178fefdb43e417cc540ed66860bd8bea1b0e6d42cb5d390110a。报告 `%TEMP%/s5-ipc-v14-20261231-161558-966.txt`。原依赖及 draw_path.csv 校验未变。未启动真机服务或发送硬件操作。真机 v14 尚未验证。

- 2026-12-31（续25，设备本地时间）用户指定 Y 五种单程距离都直接选，确认已解除使能、可靠制动、退出程序并同意备份后更新。PC v14 更改 web_control.cpp、web/app.js 和 web/index.html。运行 `node .verify_tmp/v14_ui.cjs` 和 `python -B -X utf8 .verify_tmp/verify_direct_v14.py` 后用第 9 节 Windows 模拟参数编译 v14_offline.cpp 与 probe_y_drift.cpp。虚拟时钟按 80、10、40、5、20 mm 任意次序完成，记录 16132、2132、8132、1132、4132 条。重复、过期、起点不符、方向或距离不符的预览均拒绝，过期反馈停止。注入 +0.502、−0.567、端点 +0.800 mm 均停机且未补发。均为模拟。

- 2026-12-31（续24，设备本地时间）v13 重启后再取 [16:03:41 Y 5 mm](assets/diagnostics/20261231/Y-v13-5mm-160341.csv) 和 [16:04:22 X 5 mm](assets/diagnostics/20261231/X-v13-5mm-160422.csv)。Y 峰值 +0.149 / −0.167 mm，1135 条，check_max_y_mm=10。X 峰值 +0.055 / −0.069 mm，1134 条，check_max_y_mm=5。用 axis_trace_summary.py 复核。工控机 GET /index.html 和 /app.js?v=13 与 PC v13 哈希相同。Node VM 按现场顺序回放，Y 后可选 10，X 后又回到 5。现场表示很可能执行过 X。此处为 v13 历史行为。

- 2026-12-31（续23，设备本地时间）用户确认现场有意重启。16:01:23 只读 GET /status 遇 8080 拒绝，随后服务恢复，check_revision 变更，op_mask 由 1 经 127 到 255。16:02:48 静止、网页显示已使能、8 站 OP、check_max_y_mm=5，draw_text 为空，GET /draw/trace.csv 返回 404。v13 的 AxisProgress 为进程内状态，重启后不会读取已下载的 CSV 恢复档位。PC 未发控制或重启命令。

- 2026-12-31（续22，设备本地时间）15:55–15:57 只读 SSH 核对工控机下载目录。共找到无编号、(1)、(2)、(3) 四份 draw_trace CSV，未找到 (4)。15:32:42 的 (3) 与续21 的 X 完全相同。15:32:15 的 (2) 为另一次 Y，SHA256 098749458206268861f5c96c722c14e0927df0c145b005607d8552be804fe16a。取回 [原始记录](assets/diagnostics/20261231/Y-v13-5mm-153215.csv)，用 `python -B -X utf8 .verify_tmp/axis_trace_summary.py assets/diagnostics/20261231/Y-v13-5mm-153215.csv` 和 analyze_short_trace.py 复核 1134 条，往返完整，Z 偏差峰值 +0.145 / −0.161 mm，末次 +0.022 / −0.012 mm，见 [曲线](assets/diagnostics/20261231/Y-v13-5mm-153215.png)。续20 的 1132 条 Y 仍单独保留。SSH 已结束，未改控制程序、保护或档位，未发运动指令。

- 2026-12-31（续21，设备本地时间）15:33:52 GET /status 和 /draw/trace.csv 取得绘图区附近 X 对照，1133 条，SHA256 f4be07d08f72463e844f40786862be330350b8de135ba224dc851b8c8f0787b4。+X / −X 峰值 +0.053 / −0.069 mm，X、Y 首帧相距 0.0323 mm。Y 去程 J2/J3 目标角变化量约为 X 的 6.2 倍，X 测后 Y 上限按设计回到 5 mm。用户表示短程肉眼无法判断，希望以后看纸面效果。见 [对比图](assets/diagnostics/20261231/XY-v13-5mm.png)、[统计方法与纸面判断](Y向漂移_实验室排查.md)。使用 .verify_tmp/axis_trace_summary.py 复核法兰正解与刚性工具姿态引入的高度偏差上界。15:35:51 抽查 powered=true、静止、8 站 OP。未发控制命令，未休眠 PC。长行程、实际速度与接触仍待测。

- 2026-12-31（续20，PC 与工控机本地）现场启动 v13。15:29:18 启动初期 ethercat=null、随后 op_mask=0 时显示了全零编码器换算值，不作为实际位姿。15:29:38 GET /status 真机、8 站 OP、未使能，约 (81.6,523.3,298.5) mm。现场操作员完成 5 mm、1 mm/s Y 往返。15:31:07 PC 只读获取 [CSV](assets/diagnostics/20261231/Y-v13-5mm-153107.csv) 共 1132 条，SHA256 381e306097bff7ad8727eddcf59157edba8cb09a6b4e9b00a66f2b0f18f8c1ad。用 `python -B .verify_tmp/analyze_short_trace.py assets/diagnostics/20261231/Y-v13-5mm-153107.csv` 和 compare_joint_response.py 复核。Zcmd 极差 0.0000684 mm，±Y 反馈偏差峰值 +0.149 / −0.160 mm，停稳末次 +0.030 / −0.012 mm，J2、J3 等效时间差 71.4 / 71.5 ms。无保护触发，check_max_y_mm=10。详见 [曲线](assets/diagnostics/20261231/Y-v13-5mm-153107.png)。未远程操作运动，未测长线和接触。

- 2026-12-31（续19，工控机本地）15:20 升级前检查因当前程序与上次哈希不同停止，源码和网页一致。15:22 再次经用户本人 SSH 认证，核对现场程序时间 12:33:49、SHA256 8b527ea714d903057c3825deee40d319a240d4a05abfd5774c9d14ab4b420686、诊断标记及依赖，未判定差异成因。普通用户运行 .verify_tmp/s5_ipc_v13b.ps1 所含流程，将原程序、源码和两份页面备份在 `~/桌面/shiyan3/.s5-update-nfRZT9yi/old/`，按第 9 节无相机 g++ 11.4.0 编译并在单独目录以 `--demo --demo-local` 验证 127.0.0.1:18089 对应 PID。模拟 X 5、Y 5、Y 10 各 1134 / 1133 / 2133 条，峰值绝对偏差均 <0.006 mm。跳档、旧版、过期、异源、未使能与起点检查均通过，Y 20 中停未重发，回到 5 mm，模拟下电退出。复核原始文件未变后 15:23:49 完成发布和校验，web_control.cpp SHA256 a32b59e04f6b233f998bbb72b1f7a98968c5dd8bf8db9992f347ac829b8fb416，web_robot.out SHA256 5f84e7eff54945c792c2089340173da17ec158aba90703803a651e392a78954c。依赖与 draw_path.csv 未变。报告 `%TEMP%/s5-ipc-v13-20261231-152223-738.txt` 末尾 DEPLOY_VERIFIED。一次性脚本不应重跑。未远程启动真机、下发使能、运动或 IO。

- 2026-12-31（续18，PC、工控机本地时间）15:05 GET /status 与 /draw/trace.csv 读回的仍是 12:40 记录，无绘图区新真机数据。现场确认解除使能、制动可靠并退出旧程序。PC 加入第 7.2 节 v13。用绘图区附近关节快照做模拟。PC 回环 18237 测过 5、10 mm 和拒绝、STOP。一次完成 10 mm 后可选距离回到 5 mm，未定位原因，加日志重测时正常开放 20 mm。保留反馈过期等失效条件。Windows 采样间隔有波动，未以 Windows 响应估计真机。Node VM 前端测试、其它运动演示回归通过。PC 虚拟时钟测试五档分别有 1132、2132、4132、8132、16132 条，两端各 50 条 hold，过期、起点变化、STOP 均失效。离线注入 +0.502 / −0.567 / 端点 +0.800 mm 均清队列，停后未重发。命令与结果见 [排查记录](Y向漂移_实验室排查.md)。未改变伺服参数、补偿或保护阈值。

- 2026-12-31（续17，PC 本地）WTX 项目 `node test/test.js` 12/12 通过。实际生成 I 首条竖线 ΔY=−24.196 mm，执行器拒绝 XYZ，模拟运动调用为 0。用 `python -B .verify_tmp/compare_wtx_trace.py` 对照历史循环与现版预检指令，核对 12:29 部署 SHA256 和笔内函数，60 组结果重复一致。80 mm 线、30 mm/s、假设 J2 纯滞后 25 ms 而其余 5 ms，旧回加使目标终点分别偏 +6.201/−5.539 mm，现版编码器目标回算全程偏差 <0.006 mm。仅为软件放大机制验证，未推定真机峰值。详见 assets/diagnostics/20261231/wtx-*。本轮未改主程序或学长代码，未连工控机、未运动、未部署、未改保护。

- 2026-12-31（续16 状态复查）PC 当地 14:27 再读 GET /status，真机 powered=true、moving=false、busy=false、8 站 OP。未让 PC 休眠，现场是否已安全停机须由操作人员确认。

- 2026-12-31（续16，工控机与 PC 当地）14:00 GET /status 仍显示已使能、静止、8 站 OP。核对手册第 125、130–131、136–139、191–192 页、培训第 55–56 页和老师示例，未确认原厂低速参数在直控模式下是否生效。PC 未发现本机原厂配置。14:08 通过 `.verify_tmp/s5_ipc_export_names.ps1` 普通 SSH 只读检查工控机常用目录，5 个 ZIP 检查其中 3 个条目名，另 2 个只比对文件名，0 个候选。未使用 sudo、未访问总线、未部署、未运动，SSH 已结束。已生成本地技术核查 PDF 并用 pdftoppm、pypdf 核对两页，未对外发送。

- 2026-12-31（续15 附件）[S5 驱动器核查清单](assets/diagnostics/20261231/S5_驱动器核查清单.md) 已在 PC 整理，未向外发送。13:53（PC 当地时间）只读 GET /status 仍为真机、powered=true、moving=false、busy=false，8 站 OP。该时刻未让 PC 休眠，未远程下电。

- 2026-12-31 工控机已查到 DeepKey 模型列表，当前列表未含 `gpt-5.4`。Codex 换用列表中的 `gpt-6.3-astra` 后能否收到回复待测，见第 8 节。

- 2026-12-31 网线直连上网排查（第 8 节）。PC 管理员启动 SharedAccess 和 Netman，重新应用 WLAN → 以太网共享。DHCP、DNS 已监听，已 ping 通 `yq2-pc.local`（当次 `192.168.137.27`）。用户实测工控机经 `enp2s0` 能 ping 通公网 IP 和百度域名。PC 和工控机直连百度 HTTPS 均返回 200。工控机 GNOME 代理为 manual，建议临时切到 none 后复测浏览器，结果待反馈。未改相机及机器人配置。

- 2026-12-19：创建本文件，汇总实验一/二/三、DH 参数、IO 位映射、EtherCAT 卡死故障史、新臂方向（已验证相同）与零点（已写入两主文件、待验证归零）、网页骨架进度（本机 HTTP 已通、PC 跨网段待定）、网络快照与排查手册。
- 2026-12-19：工作区整理（均为可逆移动，未删除任何文件）：确认实验三权威版为 `correct_example_of_exp3/main_io.cpp`（基础任务）与 `main_pick.cpp`（扩展任务），`main_new.cpp` 路线 IO 实测不可靠，第 5、7.4 节已据此更正；整夹副本 `实验三-部分/` 移至 `archive/exp3_partial_backup/`，备份 `main_111.cpp`、`general_6s_111.cpp`、老师旧变体 `main3.cpp` 移至 `archive/legacy-backups/`，`cmd.txt` 移至 `archive/scratch/`，16 张截图移至 `assets/screenshots/` 并更新 `requirements_1/2/3.md` 引用路径。
- 2026-12-19：`web_control.cpp` 升级 v0.2 可动版（三线程：HTTP/运动规划/实时 1 kHz）：回零、MoveJ/MoveL 目标移动（MoveL 复用四重安全检查）、单关节 Jog、示教记录/回放（`teach_points.txt` 持久化）、MSC 数字 IO（含 1 秒脉冲、SDO 周期刷新状态机）、停止；EtherCAT 移植源改为 `correct_example_of_exp3/main_pick.cpp`（`main_new.cpp` 路线弃用）。PC 本机演示模式验证通过：接口冒烟 25/25 PASS，桌面 1400px + 手机 400px 截图渲染正常（修复 `.connection-status` CSS 层叠顺序竖条 bug、`min-width:0` 收缩溢出）。跨线程轨迹 deque 竞态改用 mutex pending 队列中转。**真机 EtherCAT 编译/上电/运动/IO 尚未验证**，下次上机优先做（见第 7.4 节）。
- 2026-12-22：手册核对（pypdf 抽取三本手册原文）+ MoveL 三项改进：①回零按钮与命令统一命名「回到机械零位」（功能原有 `/home`；手册 p113 定义回到零位 = 回 home 点位、机械零点靠零点标定，手册无零位坐标数值表，零位法兰坐标按 FK 计算并已显示在网页提示中）；②MoveL 单步限速由「整条拒绝」改为超速时间拉伸（>0.05°/ms 拉伸、>0.40°/ms 判逆解跳变拒绝；依据手册 p62 轴最大速度 150/180°/s），拒绝信息带实际数值；③MoveL 前端新增偏航/俯仰/横滚角输入与状态卡显示，后端参数 `yaw/pitch/roll`（顺序与运动库一致，兼容旧 `rx/ry/rz`），「填入当前位姿」一并填姿态角。PC 演示验证：冒烟 25/25、MoveL 位置到位、姿态 pitch +5° 精确跟随、大步拉伸后成功完成、桌面 1400px + 手机 400px 两轮截图复验（第 9 轮干净）。**真机仍未验证。**
- 2026-12-22：机械零位由示教器实测确定为关节角 `[0,0,90,0,-90,0]`（用户确认关节5为 -90°），`web_control.cpp` 的 `/home` 目标由六关节全 0 改为该值；FK 对照验证姿态与示教器读数（a=-180°、b=0°、c=-90°）完全一致，法兰坐标差约 55mm（模型不含工具法兰偏移）。演示冒烟 25/25 与 MoveL 位置/姿态测试复跑通过。**真机回零动作仍未验证。**
- 2026-12-22（续）：新增「回到蜡烛位」按钮/接口 `POST /candle`（与机械零位并存）；Jog 增加笛卡尔步进模式（`POST /cartjog`，X/Y/Z/Yaw/Pitch/Roll 单轴小步、MoveL 检查、服务端限幅）。示教回放真机反馈异常（到第一个点后高速冲回零位再去第二点）已定位根因并修复：回放循环本身不回零，根因是轨迹完成判定竞态（`waitIdle` 在轨迹入队后读到旧计数 0 误判完成，下一段用途中位置规划）加实时循环绝对时间追赶突发（落后后一帧吃掉几十个轨迹点）；修复：`waitQueueDone`、节拍落后只对齐不追赶、回放连续性保护（未到位即停）、回放限速（≤30 且 MoveJ 峰值 ≤0.05°/ms 拉伸）、MoveJ 通用峰值限速 0.15°/ms 并输出轨迹日志。PC 演示验证：多点回放按序到位不回零（T1 8.3s/T2 11.7s/T3 16.0s）、冒烟 33/33、MoveL/姿态/拉伸专项通过、桌面+手机两轮截图复验干净（第 11 轮）。**真机回放与笛卡尔步进仍未验证，上机先小步确认。**
- 2026-12-22（续2）：真机反馈两故障已修复：①笛卡尔步进切换无效、蜡烛位按钮无反应——根因为浏览器混跑旧版缓存 `app.js`（新页面 + 旧脚本时初始化在缺失元素处中断，后续绑定全失效；用户截图证实下拉已选笛卡尔但速度标签/面板未变）。修复：前端绑定改安全助手（元素缺失只警告跳过、生成区空元素保护、轮询渲染空元素跳过）、`app.js?v=3` 版本号、服务端全部响应加 `Cache-Control: no-store` 禁缓存头。②MoveJ 插补偶发空轨迹——`move_joint_interp` 内部重试收敛失败直接返回空，`executeMoveJ` 改为降速重试最多 3 次再拒绝。PC 演示验证：蜡烛位专项（速度 30、从机械零位出发及任意位姿）两项 OK；浏览器交互实测（CDP 真实点击）笛卡尔切换/切回/蜡烛位按钮三断言全过；冒烟 33/33；桌面+手机两轮截图复验（第 13 轮干净，期间删除一版损坏的页面禁缓存 第三方——标签名损坏会以可见文本显示，服务端响应头已足够）。**真机蜡烛位与笛卡尔步进仍待上机验证；更新工控机时务必整文件覆盖 `web/index.html`、`web/app.js`、`web_control.cpp` 并重新编译，浏览器首次打开请 Ctrl+F5 强刷。**
- 2026-12-23：静态核查 `demo_presented_by_teacher/final_good_zhb/` 末端相机抓取候选代码（未上机运行、未接入 `web_control.cpp`）。确认其技术栈为海康 MVS + OpenCV，图像统一缩放 800×600，识别顺序为圆形（Hough）→ 矩形 → 梯形，像素中心经单应性矩阵换算为物料世界 XY 与相对位移；`main.cpp` 中 `CIRCLE/SQUARE/LADDER` 序列只完成 XY 对中、Z 下探/抬升和按形状的硬编码关节位搬运，**未包含吸盘吸合/释放或夹爪闭合动作**。旧单应性、固定拍照 TCP `(-0.0375,-0.4555,0.3094)`、下探量和分拣关节位均与旧机标定绑定，禁止直接照搬。后续按第 7.4 节第 5 项分阶段接入：先独立验证相机取图与识别，再在本机固定拍照姿态重标定像素→基坐标映射和工具中心偏移，只开放 XY 对中，合格后再接吸盘抓取与放置。
- 2026-12-23（续）：末端相机识别与吸盘抓取第一版接入完成（代码已写，演示已验证，**真机未验证**）。新增独立模块 `vision_detect.h/.cpp`（`-DHAVE_VISION=1` 走海康 MVS + OpenCV 识别圆/矩形/梯形并经单应性换算基坐标 XY；无宏编译为演示桩，与机器人其他功能解耦）、`web_control.cpp` 三个接口（`/vision/detect` 仅识别、`/vision/center` XY 对中、`/vision/pick` 对中→下探→吸盘吸合等待 3 秒→抬升→可选示教放置点→下探释放→抬升，均在运动规划线程串行执行、速度上限 30、复用 MoveJ/MoveL 安全检查；`vision_calib.txt` 未标定/无效时真机拒绝运动）、前端「末端相机与吸盘抓取」卡、`calibrate_vision.py` 标定拟合脚本、`vision_calib.example.txt` 模板与 `VISION_DEPLOY.md` 上机清单。第一版只开放吸盘、**不开放夹爪自动抓取**。PC 演示验证：视觉专项链路跑通（识别 CIRCLE、像素 `(430,318)`、相对 XY `(+3.4,-5.7)mm`，对中位移 `(+3.5,-5.8)mm`，抓放回到示教起始关节位且 `msc_out=0` 无报错）、全量冒烟回归 33/33、标定脚本合成 9 点拟合平均/最大误差 0.000mm、桌面 1400px + 手机 400px 两轮截图复验干净（顺带修复一处陈旧上电请求在显式下电后“复活”演示电源的竞态并清掉显式下电时未消费的上电请求）。**Linux 真机编译（`HAVE_VISION=1`）、相机枚举/取图/识别阈值、本机单应性标定、吸盘真空与下探深度、放置落点均待上机**；拷贝到工控机时 `web_control.cpp`、`vision_detect.*`、`web/index.html`、`web/app.js`、`calibrate_vision.py`、`vision_calib.example.txt`、`VISION_DEPLOY.md` 须整套覆盖，旧 `final_good_zhb/build/run_robot` 禁止直接运行。
- 2026-12-26：相机真机网络联调进展（部分验证）：确认相机为海康 `MV-CS060-10GC`（序列号 DA5169223，GigE 网口相机）；网线直连工控机 `enp5s0` 后，在 MVS GUI 中改为静态 IP `192.168.1.100`，工控机同网口配 `192.168.1.99/24` 后 ping 通，GUI 可打开取图。独立 C++ 测试程序可枚举 3 个重复条目中的设备、打开并取到 3072×2048 原图，说明 MVS C API 与网络正常；Python 绑定 `MV_CC_CreateHandle` 失败属于绑定用法问题，不要据此判断相机损坏。网页真机模式启动时相机初始化显示就绪，但 `MV_CC_GetImageForBGR` 仍返回 `0x80000000`（句柄无效）；已把取图超时 1500ms 改为 5000ms，并给初始化/取图失败补具体错误码打印，**网页真机取图仍未通过，本机单应性标定、识别稳定性、对中和吸盘抓取仍待继续调试**。期间确认重复枚举源于交换机/多路径广播发现，`enp3s0` 为 EtherCAT 口不可挪作相机口，相机应走独立网口（当前 `enp5s0`）。
- 2026-12-26（续）：图片绘画第一版接入完成（代码已写，PC 演示已验证，**真机未验证**）。新增 `image_to_path.py`（OpenCV/Pillow 读取、Otsu 二值化、Zhang-Suen 细化、骨架追踪、RDP 简化、等比例映射到固定纸面，输出 `draw_path.csv` 与红线叠加预览）；`web_control.cpp` 新增 `/draw/generate`、`GET /draw/preview.png`、`/draw/start` 和 `/status` 的 `draw_*` 字段，生成由规划线程调用 `python3 image_to_path.py` 完成，执行逐笔在安全高度移动/落笔/MoveL 绘图/抬笔并复用现有安全检查，速度上限 20；前端新增「图片绘画」卡（传图、绘图区、纸面中心/落笔 Z 一键记录、预览、开始按钮）。PC 验证：合成小屋线稿生成 17 笔/377 点且预览接口正常，小横线生成 1 笔/21 点，并从机械零位俯姿完成短距离演示绘画（状态“绘画完成”）；桌面 1400px + 手机 400px 两轮截图干净，期间修正了手机端纸面中心占位文字截断、并确认从蜡烛位奇异姿态直接 MoveL 可能被拒绝，真机应从纸面上方有效俯姿启动。**真机装笔、固定纸面、实际落笔接触/压纸、长轨迹分段停顿和速度均待上机按 `DRAWING_DEPLOY.md` 先悬空试跑再落笔验证**；拷贝到工控机时 `image_to_path.py` 必须放在后端运行目录（项目根目录），并整套覆盖 `web_control.cpp`、`web/index.html`、`web/app.js` 后重新编译、浏览器强刷。
- 2026-12-27：真机绘画两问题修复（代码已改，PC 演示复验通过，**真机待复测**）。①识别断线：用户 logo 图（三重圆+倒三角+小庙）旧生成器输出 183 笔/1068 点，圆被切成十几笔且三角斜边、小圆丢失；诊断确认骨架像素中度数≠2 的点有 5000+ 个（斜线/圆弧的楼梯骨架），旧 `trace_segments` 在每个这种点断开。改为像素链贪心追踪（端点起笔、每步按最近几像素的走直方向直行、交叉口直行通过、回到起点附近闭合），复测 logo 30 笔/1264 点/2916mm，预览中三圆、三角三边、小庙与小圆完整；合成小屋变为 8 笔/427 点，小横线仍 1 笔/21 点。②速度一顿一顿：根因为旧执行对每个路径点单独调用 `executeMoveL` 五次曲线启停，速度在每点归零。改为整笔连续执行：落笔前对全图路径点逐个逆解预检（FK 误差>2mm 或相邻关节步进>8° 整幅停下，不落笔），每笔按弧长五次曲线生成 1kHz 关节轨迹一次入队（峰值关节步进>0.05°/ms 自动整段拉伸），笔内不再停顿；抬笔/落笔/起点移动仍走 MoveL，起笔偏差>2° 或未到达终点即停。网页速度控件改为默认 25mm/s、上限 50（后端 speed 即整笔平均线速度 mm/s）。PC 验证：clang++ 编译演示版通过，logo 生成 30 笔断言通过，小屋以 50mm/s 完整画完（56.9s，状态“绘画完成”），桌面+手机两轮截图干净。**真机复测待做**：同一 logo 图先看预览是否连贯，再以 25~50mm/s 悬空试跑听/看是否仍有顿挫，最后真落笔。
- 2026-12-27（续2）：真机绘画反馈三项已修（代码已改，PC 演示复验通过，**真机待复测**）：①从下往上走的线偶尔离纸画不到（根因：2.5mm 路径点做关节插值时 TCP 弓起，且纸面可能不平；改为笛卡尔加密到 ≤0.5mm 逐点逆解、3 点纸面平面补偿、默认压笔 0.7mm 可调 0~2mm）。②横竖直角被画圆（根因：同一整笔五次曲线在尖角不停留直接转弯；生成器在 ≥50° 尖角拆 `join` 子笔，后端不抬笔停 60ms 再转弯）。③圆周墨点（根因：贴主线碎笔被单独落笔 + 落笔停 100ms；生成器增加走廊标记与碎笔剪枝，落笔停留降到 20ms）。PC 验证：logo 生成 13 个逻辑笔画/21 子笔/1231 点（无 <6mm 独立碎笔，仅一 `join` 3.9mm）、小屋 4 笔/402 点以 50mm/s+压笔 0.7mm 完整画完 43.2s，桌面+手机两轮截图干净。**真机待复测**：同一 logo 图看向上线条是否连贯、直角是否尖锐、圆周是否还有墨点，压笔深度按 0.2mm 步进调整。
- 2026-12-27（续3）：图片绘画网页预填真机常用值：纸面中心 X=140mm、Y=477mm，落笔高度 Z=288mm，速度默认 30mm/s（后端缺省速度同步 30；“用当前TCP填纸面中心/记录当前Z”按钮仍可覆盖）。PC 演示两轮桌面+手机截图确认初值可见、不溢出，记录按钮交互正常。
- 2026-12-27（续4）：真机仍反馈向上线条离纸后定位纠正并升级高度方案（代码已改，PC 演示复验通过，**真机待复测**）。离线探针用与网页后端相同参数计算：默认中心 (140,477,288) 逆解误差约 0mm，2.5mm 间距关节插值弓起仅约 +0.002mm，正负 Y 方向无差异，证明“插值弓起”不是主因；更可能为纸面有效高度随位置变化超过原 0.7mm 压笔余量，且旧版纸面高度点刷新页面即丢失。已改：后端高度点改为平面基准 + IDW 残差修正，支持 5~9 点；压笔深度默认 1.2mm、上限放宽至 3mm；前端绘画设置与高度点存浏览器 localStorage，刷新不丢；新增 `POST /draw/testpattern` 方向测试线（横两向/竖上下/斜向上/方框/圆）区分方向性与区域性高度问题。PC 验证：clang++ 编译通过，logo 生成 13 笔断言与小屋连续执行通过（43.1s），测试线接口生成 7 笔，桌面+手机两轮截图干净。**真机待复测**：先画方向测试线定位，再按缺线区域补高度点或以 0.2~0.3mm 步进加压笔。
- 2026-12-29（续5）：真机方向测试线仍见向上线小弓连大弧/抖动感，整线探针确认当前 0.5mm 关节插值名义偏差约 0.0001mm、仅端点插值约 2.89mm，宏观弧更可能是连续运动跟随滞后累积，且旧分块纠偏在 100ms 边界重置会阶跃激励。已改：速度轮廓改为平滑梯形（A=140mm/s² + 两次 121ms 滑动平均去加速度阶跃）；执行改为 100ms 时间片分块连续一阶低通纠偏（期望残差每轴限幅 ±0.75°、时间常数约 200ms、最近邻法向残差、单调样本计数器同步、残差 >2° 停笔）。PC 演示复验：clang++ 编译通过，logo 13 笔/1231 点，小屋完整画完约 49.2s、方向测试线完整画完约 85.0s，演示残差上限约 0.0141°（理想跟随，不能替代真机）。**真机待复测**：先画方向测试线看向上线是否连贯；若仍抖动/离纸，降低速度或调整纠偏限幅/时间常数，并补碰撞/接触异常停机等运动保护。
- 2026-12-29（续6）：真机方向测试线后又反馈平稳斜线式抬笔（Z 随方向线性漂移、换位置不变、纸为水平面）与第20/21段起点偏差 2.19° 整幅停机。Node 合成测试确认：旧 `computeDrawPlane` 对分散点正确，但点集聚集（20mm 跨度/0.5mm 噪声）可拟出 b=-0.01、近共线可达 0.33 的假坡度，后端旧允许上限 0.05 会把噪声坡度直接变成命令 Z 漂移。已改：前端中心化拟合 + 点集 X/Y 跨度均 ≥40mm 且 |a|,|b|≤0.01 才发平面，存档升 v2 作废旧高度点；后端坡度 >0.01 忽略平面改固定高度（不再整单拒绝）、IDW 修正限幅 ±1.5mm；当时还改了逐段重新种子化逆解，次轮真机证明其加重跟随残差、已回退（见续7），仍保留 >2° 停机。PC 验证：clang++ 编译通过，logo 生成 13 笔/1231 点、小屋完整画完 49.2s、方向测试线完整画完 85.3s，桌面+手机两轮截图干净。**真机待复测**：升级后须按四角+中心重记高度点（旧存档已作废），先画方向测试线看斜线式漂移是否消失，再画整图看第20段附近是否还停机。
- 2026-12-29（续7）：真机复测反馈问题依然存在且加重——第 17 笔跟随残差升至约 0.927°、下一段起点偏差 2.38° 停机，证明续6的逐段重新种子化（用落笔后实际快照逐段重解）会选不一致腕部分支、加重跟随误差，已删除该代码块及 `allDense` 存储，执行恢复为直接使用全图预检 IK 链（保留 >2° 起点偏差与 >2° 跟随残差停机保护）。平面/IDW 安全改动（中心化拟合、跨度 ≥40mm、|a|,|b|≤0.01、存档升 v2、后端坡度忽略、IDW 限幅 ±1.5mm、压笔默认 1.2mm）保留；新增诊断：后端打印实际高度模式/平面系数/压笔/高度点数、起点偏差 >0.3° 时打印偏差向量、每笔结束打印各轴最大残差，前端高度点提示显示跨度与拟合结论并在开始绘画时输出控制台。PC 演示复验：clang++ 编译通过，logo 13 笔/1231 点、小屋完整画完 49.0s、方向测试线 7 笔完整画完 85.3s，日志含高度模式与各轴残差，桌面 1400px + 手机 400px 两轮截图干净。**真机待复测**：先画方向测试线看平稳斜线漂移是否消失并核对平面系数日志，再画整图看第 17 笔后残差是否还升至停机；运动保护仍待补（碰撞/接触停机、关节与工作区限位、急停恢复流程），跟随偏差停机已部分实现。
- 2026-12-30：在 PC 的 Live Server `http://127.0.0.1:5500/web/index.html` 复现「6 关节但只有网格」。模型与老师文件逐字节一致，原代码逐件居中并缩小至 1%，大臂约 536 mm 被画成 5.36 mm。已修复装配、朝向、视角、画布缩放和提示，脚本改成本地加载（`npm pack three@0.140.2 --ignore-scripts`，仅保留所需脚本和 LICENSE），`app.js?v=8`。`node --check web/app.js` 通过。无头 Edge 限制为本地 GET，实测 7 个网格、6 关节、4 个视角及页面宽 1600/1366/400 px 正常。模拟 `/status` 机械零位及另一组关节角，按老师法兰偏距 59.5 mm 和基座高度 180 mm 对齐后，各坐标与项目 FK 相差 <0.2 mm。缺少 Link3.STL 和 WebGL 不可用的提示已测试。未发送控制命令，工控机浏览器和真机姿态同步待测。
- 2026-12-31：修正新版网页跨坐标运动、点动轴号及单位，接通正逆解预览、从站状态、真实编码器、目标虚影和末端轨迹。PC clang++ C++11 演示版 + `node .verify_tmp/s5_control_test.cjs` 通过，机械零位 FK 为 (494,191,258.5) mm，X +5mm 到 499mm，pitch +1° 到 0.0175rad，J6 +0.5°、不可达拒绝、运动途中停止与排队取消均通过。Edge 1620/1366/400px click、像素和截图测试通过，运动请求在浏览器测试中被拦截，从站 7/8 和 8/8 由模拟响应验证。未接入真机，需整套更新 web 目录和后端并重新编译。
- 2026-12-31（续）：用户观察到画 +Y 抬笔、−Y 压笔。离线 `.verify_tmp/probe_y_drift.cpp` 复现软件放大机制。X=140、Y=437↔517、Z=288mm 时 MoveL 与密点标称高度偏差 <0.0001mm。各轴延迟 5ms、仅 J2 再迟 5ms 的假设下，旧方式终点命令漂移 +1.606/−1.412mm，取消残差回加后含编码器量化的命令偏差 <0.006mm。J3 延迟则反向，不能据此认定 J2 故障或排除倾斜。使用第 9 节 PC 编译命令，将 web_control.cpp 替换为 .verify_tmp/probe_y_drift.cpp，输出改为 s5-offline-drift.exe 后执行。注入 +0.800mm 反馈、关节偏差仅 0.149°，确认触发清队列。新版仅本机演示桩实测：Y=437→457→437，maxAbsDZ 0.0054/0.0058mm，未使能和起点变更被拒，普通绘画压笔 0 生效，笔内 STOP 成功，七笔完整结束。新接口和保护见 7.2，真机需编译配套后端，未验证。
- 2026-12-31（续2）用户真机日志显示 +Y 悬空目标 Z 约 328.510 mm，反馈 329.012 mm，偏差 +0.502 mm，轴偏差峰值 0.103°。固定 Z 绘画首段目标 288 mm，反馈 287.433 mm，偏差 −0.567 mm，轴偏差峰值 0.286°。两次均请求停止，未取得同姿态回程或实际笔尖峰值。绘画与普通 MoveL 各自对 X/Y 共用插补算法。第 7.2 节 v11 新增短程对照和六轴记录，未加运动补偿。PC 按第 9 节 clang++ 演示命令在临时端口 18132/18134 测试，`node --check web/app.js`、前端预览/确认与取消、未使能及旧起点拒绝、两向往返与 CSV、笔内 STOP 均通过。演示 X/Y 各从约 (140,437,288) mm 出发，峰值绝对偏差 0.00577/0.00585 mm。七段测试完整执行且保留末尾 2000 条。按上条方法编译运行 `.verify_tmp/probe_y_drift.cpp`，注入 +0.502、−0.567、端点 +0.800 mm 均停止，停止后模拟 ±10 mm 再恢复仍如实记录且未重新入队。假设 X=140 mm、Y=513.199 mm、Z=328.5095 mm、姿态 −90/0/−180°，各轴同迟 100 ms 的标称高度偏差 <0.0001 mm，额外令 J2 迟 50 ms、速度 5 mm/s 时 X/Y 方向峰值为 0.085/0.307 mm。仅为合成机理演示，无法判断真机轴故障。新版 Linux 编译、真机跟随、急停联锁、碰撞/接触、关节和工作区限制待查。
- 2026-12-31（续3）用户澄清 5–10 mm 是目测笔尖偏移，不能当作实测的法兰 Z。真机曾有向下跟随偏差 −0.567 mm 且关节偏差峰值仅 0.286°，2° 关节保护在该次未触发。保留 0.5 mm Z 保护，未修改运动后端。v12 只读观察见第 7.2 节。PC `node --check web/app.js` 与 Node VM 模拟轮询通过，基准 288 mm → 293 → 278 → 288，保留上升 5 mm、下降 10 mm、末次变化 0 mm。验证手动冻结、断线、从站无效及切换数据来源，观察过程中无 POST。未接入真机，现场真实间隙和同步反馈待核对。
- 2026-12-31（续4，按 PC 本地日期）受用户委托尝试远程排查。PC 端 `ping -4 -n 2 yq2-pc.local` 两次均 1 ms，`Test-NetConnection 192.168.137.27 -Port 22` 确认走以太网但 TCP 失败。带主机校验的非交互 SSH 连接被拒，`curl.exe -q -4 --noproxy "*" --max-time 5 http://192.168.137.27:8080/status` 连接失败。未改网络、服务、机器人源码或运动参数。PC 源码对比显示老师示例与主线当前零点、方向、正解几何和标称 1 kHz 一致，逆解选支不同，不能代替工控机实测。待查第 8 节的两项服务状态。
- 2026-12-31（续5，按 PC 本地日期）工控机本地确认 SSH 服务与套接字均 inactive，22 和 8080 均无监听。PC 用 `Get-Command ssh.exe,ssh-keygen.exe` 确认系统客户端和指纹工具可用。详见第 8 节。尚未登录，未启动服务或改动机器人。
- 2026-12-31（续6，按 PC 本地日期）用户安装 SSH 时收到 dpkg 错误 1，涉及 linux-image-6.8.0-124-generic 等四个包。复查 `Test-NetConnection 192.168.137.27 -Port 22` 已为 True。SSH 严格校验因本机尚未信任该主机而停止，收到的 ED25519 指纹为 `SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8`，仅供比对，待工控机本地确认。未登录或更改系统与机器人。
- 2026-12-31（续7，PC 本地日期）工控机实测运行 5.15.129 实时内核。主机公钥指纹与续6一致，Windows 原生 ssh-keyscan 握手不兼容，改用 Git 的 OpenSSH 读取公钥并比对，Windows SSH 严格校验通过。非交互登录遭拒，未配置长期凭据。新增 PC 端一次性 `.verify_tmp/s5_ipc_readonly.ps1`，通过 PowerShell 语法检查和 `bash -n`，需 PowerShell ≥7.3 并由用户在 Windows 的 SSH 窗口本地认证。仅读取内核/包、项目版本、现有状态与绘画记录，成功后断开，报告在 PC 的 `%TEMP%\s5-ipc-report-*.txt`。不使用 sudo，不启动后端，不发运动指令。
- 2026-12-31（续8，工控机本地日期）两次只读 SSH 已完成，用户本人在 PC 上认证。通过 `df -h / /boot`、`dkms status`、APT term.log、`dpkg-query -l`、`sha256sum`、二进制字符串和路径复核确认第 8 节部署差异和磁盘、内核情况。`dpkg --audit` 无权限，未提权。PC 临时报告 s5-ipc-report-20261231-120835-286.txt 及 s5-ipc-report-20261231-121039-551.txt。已读回工控机 draw_path.csv，保存在 `.verify_tmp/ipc_path_20261231.csv`，SHA256 与远端相同。PC `.verify_tmp/replay_ipc_path.cpp` 离线验证 21 段、914 点、2083.839 mm，首段 −Y 24.196 mm，三条 Ycmd 与真机日志在 0.001 mm 内一致，假设姿态下全图笔内标称 Z 最大偏差 0.000085 mm 以内，量化后 0.0059 mm 以内。没有当时的完整关节反馈。未部署、未操作机器人、未改服务或清理磁盘。
- 2026-12-31（续9，工控机本地日期）用户删除文件后授权检查缓存。PC 运行 `.verify_tmp/s5_ipc_cache.ps1`，用户本人在 SSH 窗口认证。用 df、du、find 和 journalctl --disk-usage 只读核对，根分区可用空间从约 58 MiB 增至 5.12 GiB。详情见第 8 节。报告位于 PC 的 `%TEMP%\s5-ipc-cache-20261231-121829-777.txt`。会话已结束，未用 sudo、未清理、未改动机器人。
- 2026-12-31（续10，工控机本地日期）用户同意两项缓存清理。PC 经已核验的 SSH 连接，以 seuauto 普通用户核对主机、目录、挂载与占用后，用限定目录的 find 清理本用户缓存文件与空子目录。两项剩余条目均为 0。`df -B1 /` 前后可用 5,501,468,672 → 13,759,639,552 字节。报告在 PC `%TEMP%\s5-ipc-clean-20261231-122136-140.txt`。SSH 已断开，未启动机器人。下一步仍待对比和备份工控机后端、配套编译、演示验证。
- 2026-12-31（续11，工控机本地日期）经用户确认，SSH 单次部署。先核验工控机源码及旧程序，再备份，按第 9 节无相机版 g++ 11.4.0、C++11、-O2 命令构建。待发布程序以 `--demo --demo-local` 在独立目录测试，校验监听地址、进程 PID、demo=true 与 draw_trace_version=1 后才向模拟进程发送测试。网页 v12、空记录 404、未使能及起点变化拒绝、两端停稳观察、模拟中停和下电通过。X/Y 模拟轨迹单程 4.99949/4.99941 mm，31 列 CSV 1133/1132 条，最大绝对 dZ 0.0057413/0.0058546 mm。通过后再校验原文件并替换，新源码 SHA256 55992e659a5d7d08c663650d1afb7c10132bebb22ef5d4cfb300d6d988613fca，新程序 ba4021f5439000dbd02ddc0c86e6cc64399331fa50f4c00d84c848bfea0b8310，原 draw_path.csv 与依赖文件未变。PC 部署记录 `%TEMP%\s5-ipc-deploy-20261231-122755-605.txt` 结尾 DEPLOY_VERIFIED。`.verify_tmp/s5_ipc_deploy.ps1` 为本次按哈希限定的一次性脚本，不适合重复部署。物理安全检查、真机六轴反馈与实测笔尖高度仍待现场核查。未改内核、服务或老师示例。
- 2026-12-31（续12，工控机本地日期）用户运行 X、Y 两组 5 mm、1 mm/s 往返。PC 于 12:38 和 12:40 分别只读 GET /status 和 /draw/trace.csv，demo=false，8 站 OP，ethercat 数据 1133 / 1134 条。两方向均完成，峰值 +X −0.143、−X +0.179、+Y +0.384、−Y −0.417 mm。PC 用 python .verify_tmp/analyze_short_trace.py 核对正解、同位置中段及各轴等效落后量。原始 CSV、曲线与仿真输出在 assets/diagnostics/20261231/。PC 用 clang++、S5_LOCAL_DEMO 和桩分步执行整幅图模拟，复现脚本 .verify_tmp/replay_full_drawing_pc.ps1。两种起点理想跟随均完成 13 笔 21 段，各轴一阶滞后假设均首段停止，另做 7 档速度逐段复算。参数来自低速估算，不可直接用于真机。发现旧参数下测试位初始动作会下降约 10.41 mm，待解决。未修改或部署运动程序、未发送上电或运动请求。
- 2026-12-31（续13，PC 本地）仅修改 PC web_control.cpp，SHA256 85776779F3EE21A00D0A1736C4FB57880903ED434AE896FF098A5603A1E54937，与工控机 12:29 版本不同。修复高位起笔先降及横移中下降的指令逻辑，增加分步到位检查，见第 7.2 节。按 .verify_tmp/replay_full_drawing_pc.ps1 分步用 clang++ 和模拟桩验证。高位横移指令 308.408 → 308.408 mm，低位 258.500 先抬到 298 mm。理想跟随两组均完成 13 笔 21 段，滞后模型首段分别 −0.535 / −0.592 mm 停止。draw_approach_test.cpp 检查未使能、过期、总线、XY、Z、零距离、STOP 通过。offline_lead_study.inc 复算 525 个组合，30 mm/s 假设下仍可能越限，响应接近时反而引入误差。仅离线试算，未启用补偿。结果见 assets/diagnostics/20261231/pc-approach-summary.txt 和 simulated-lead-summary.csv。未连接或更改工控机、未操作真机。
- 2026-12-31（续14，工控机本地）PC 只读 GET /status，普通用户 SSH 核对工控机代码版本及已有驱动资料。经授权仅用 sudo ethercat slaves -m 0 -p 2,3 -v、pdos -m 0 -p 2,3、domains -m 0 -d 0 -v 查询主站缓存，保存 J2/J3 摘录。两轴控制字 0x000F，状态字 0x0237，模式指令及显示均 8，静态目标和反馈相差 0/1 计数，Domain0 WC 24/24。未执行 SDO、未发上电或运动请求、未改变设备配置，SSH 会话已结束。python -B .verify_tmp/compare_joint_response.py assets/diagnostics/20261231/X-123827.csv assets/diagnostics/20261231/Y-124039.csv 复算，±Y 进入并维持 5 计数范围的时间 J2 260/370 ms，J3 170/100 ms。非硬件定性。资料见 assets/diagnostics/20261231/j2-j3-*。PC 起笔修复仍未上机。
- 2026-12-31（续15，工控机本地）用户进一步授权查数据后，在设备空闲时另用 SSH 读取 J2/J3 标准对象，调用 ethercat sdos、upload 和 domains。未写参数、未发使能、下电、运动或 IO 命令，未部署，SSH 已结束。SDO Info 未启用，字典为空，多项标准对象返回 0x06020000，抽查 WC 24/24。留存 0x6077 原始值 J2 655–729、J3 −255 至 −252，无法换算负载。ps 抽查 web_robot.out 线程均为 FIFO 99，StartEC 在创建工作线程前设置最高实时优先级，调度风险待查。PC 执行 `python -B .verify_tmp/check_draw_response.py assets/diagnostics/20261231/X-123827.csv assets/diagnostics/20261231/Y-124039.csv` 及末尾追加 `crossings`、`ripple` 的两次复算。仅用 +Y 估参的模型预测 −Y 最低 −0.258 mm，实测 −0.417 mm，最低点 11 帧均值 −0.379 mm。相对稳速均值多降 0.152 mm，其中 J3 抵消减少 0.092 mm。短窗频谱不能定性为共振。记录见 [排查表](Y向漂移_实验室排查.md) 和 assets/diagnostics/20261231/response-*.csv。保留 0.5 mm 软件保护，未启用补偿，暂停接触绘画。
- 待记：新臂蜡烛位 `current_pos` 验证结果；PC↔工控机网络最终方案；真机验证 `web_robot.out` 的日期与结果（含回到机械零位的实际落点、MoveL 拉伸在真机上的实际速度）；网页真机相机取图 `0x80000000` 的定位结果、标定复测误差 mm 与吸盘抓取成功率；图片绘画真机复测结果（向上线条是否断线、高度图补偿、同线往返、Z 偏差保护与实际笔尖间隙、直角尖锐度、圆周墨点、落笔 Z 与长轨迹速度）；每次新增后端接口同步记入第 7 节。
