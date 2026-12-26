# Kingtrol for Codroid S5

基于 Linux、EtherCAT 和 IgH EtherCAT Master 的 ESTUN S5-90 Eco 六轴机械臂控制程序。

项目提供一个内置 Web 示教控制台，可用于查看 EtherCAT 从站状态、读取关节角和笛卡尔位姿，并执行关节插补（MoveJ）和直线插补（MoveL）。

> **安全提示：程序可直接控制真实伺服和夹爪。首次运行前请确认急停、机械限位、EtherCAT 设备配置、编码器零点及运动区域。不可在人员进入机械臂工作空间时试运行。**

## 功能

- 1 kHz EtherCAT 实时周期控制，使用 `CLOCK_MONOTONIC` 和 `SCHED_FIFO`
- 6 个六轴伺服的 CiA402 上/下使能与目标位置控制
- 6轴正运动学和逆运动学
- 关节插补（MoveJ）与笛卡尔直线插补（MoveL）
- 轨迹突变、非法数值、奇异点和末端误差校验
- 内置 HTTP Web 示教界面
- 实时关节角、笛卡尔位姿、EtherCAT 从站状态和轨迹状态
- EtherCAT 状态下的夹爪输出与控制
- 内置 S5-90 Eco URDF 和 STL 模型展示
- ROS 通信模块预留接口

## EtherCAT 从站布局

程序在 EtherCAT 主站 0 上配置以下设备：

| 位置 | 设备 |
|---|---|
| 0 | MSC Unit |
| 1-6 | J1-J6 Panasonic 伺服 |
| 7 | HITBOT 夹爪 |

从站相关的 Vendor ID、Product Code、PDO 和偏移地址均在 `ESTUN_control/main.cpp` 中定义。

## 目录结构

```text
Kingtrol_for_Codroid_S5/
├─ README.md
└─ ESTUN_control/
   ├─ main.cpp                  EtherCAT 初始化、实时周期、上下使能和夹爪控制
   ├─ general_6s.cpp/.h         S5-90 Eco 正/逆运动学和插补算法
   ├─ axis.cpp/.h               编码器、关节角和运动队列管理
   ├─ webui.cpp/.h              内置 Web UI 和 HTTP API
   ├─ roscomm.cpp/.h            ROS 通信接口
   ├─ struct_define.h           DH、编码器、电机和笛卡尔参数结构
   ├─ ecrt.h                    IgH EtherCAT Master 用户空间接口
   ├─ libethercat.a             EtherCAT 静态库
   ├─ eigen/                    Eigen 线性代数库
   ├─ S5-90 Eco/               URDF 和 STL 模型
   ├─ 视频/                    仿真、真机和演示视频
   ├─ data.txt                  数据或轨迹相关文件
   ├─ 编译指令.txt               编译和启动示例
   └─ test.out                  已编译的可执行文件
```

## 环境要求

- Linux 工控机
- g++，支持 C++11
- 已安装 IgH EtherCAT Master
- EtherCAT 网卡和对应内核驱动
- root 权限用于锁定内存、设置实时调度和访问 EtherCAT 主站
- 浏览器可访问控制器的 8080 端口（或自定义端口）

## 编译

在 Linux 环境中进入 `ESTUN_control`目录：

```bash
cd ESTUN_control
g++ -o test.out main.cpp roscomm.cpp axis.cpp general_6s.cpp webui.cpp libethercat.a -lrt -lpthread -std=c++11
```

该命令等效于项目中的 `编译指令.txt`。

如果修改了编译配置或依赖，请重新生成可执行文件；不要在确认硬件和参数前直接运行旧的二进制文件。

## 启动

1. 启动 EtherCAT Master：

```bash
sudo /etc/init.d/ethercat start
```

2. 确认 EtherCAT 网络和所有从站配置无误后运行：

```bash
cd ESTUN_control
sudo ./test.out
```

默认监听端口为 `8080`：

```text
http://127.0.0.1:8080
```

局域网内可使用工控机的 IP 地址访问：

```text
http://<工控机IP>:8080
```

指定自定义端口：

```bash
sudo ./test.out 8090
```

运行时应保持工作目录为 `ESTUN_control`，以便程序加载 `S5-90 Eco/` 下的 URDF 和 STL 模型。

## 使用流程

1. 启动程序并打开 Web 控制台。
2. 确认界面中 EtherCAT 8 个从站均进入 OP 状态。
3. 点击“伺服上使能”，等待 CiA402 使能流程完成。
4. 使用“填入当前关节角/笛卡尔位姿”确认当前位置。
5. 先使用正解或逆解预览检查目标。
6. 低速、低加速度参数下验证 MoveJ 或 MoveL。
7. 异常时立即点击“立即停止”，也可使用硬件急停。

程序启动时会请求上使能，但不会自动执行测试运动。所有运动目标仍需通过 Web UI 或相应接口下发。

## Web 控制功能

界面可用于：

- 查看 J1-J6 实时关节角和编码器脉冲
- 查看末端笛卡尔位姿：`x, y, z, rz, ry, rx`
- 查看 8 个 EtherCAT 从站状态
- 伺服上使能
- 立即停止并清空剩余轨迹
- 关节正解预览
- 笛卡尔逆解预览
- 基于关节角执行 MoveJ
- 基于笛卡尔位姿执行 MoveL
- 基于笛卡尔目标逆解后执行 MoveJ
- 通过 URDF/STL 模型查看机器人姿态和末端轨迹

笛卡尔坐标单位为米，欧拉角单位为度。Web UI 使用 ZYX 欧拉角定义位姿。

## HTTP API

内置 API 返回 JSON：

| 方法 | 路径 | 功能 |
|---|---|---|
| `GET` | `/api/state` | 实时状态、关节角、笛卡尔位姿、使能及队列状态 |
| `POST` | `/api/power_on` | 请求伺服上使能 |
| `POST` | `/api/stop` | 清空运动轨迹并立即停止 |
| `POST` | `/api/fk` | 根据关节角计算笛卡尔位姿 |
| `POST` | `/api/ik` | 根据笛卡尔位姿计算关节角 |
| `POST` | `/api/move_joint` | 执行关节插补 |
| `POST` | `/api/move_line` | 执行笛卡尔直线插补 |
| `POST` | `/api/move_joint_cartesian` |笛卡尔目标逆解后执行关节插补 |
| `GET` | `/api/urdf` | 获取机器人 URDF 模型 |
| `GET` | `/meshes/<文件名>` | 获取 STL 网格模型 |

示例：查询状态

```bash
curl http://127.0.0.1:8080/api/state
```

示例：请求上使能

```bash
curl -X POST http://127.0.0.1:8080/api/power_on \
  -H "Content-Type: application/json" \
  -d '{}'
```

示例：关节运动

```bash
curl -X POST http://127.0.0.1:8080/api/move_joint \
  -H "Content-Type: application/json" \
  -d '{"j1":0,"j2":0,"j3":0,"j4":0,"j5":0,"j6":0,"velPerc":10,"accPerc":5,"decPerc":5,"jerkPerc":5}'
```

## 参数配置

主要硬件和运动参数位于 `ESTUN_control/main.cpp`：

- EtherCAT 周期：`FREQUENCY = 1000`，即 1 ms
- EtherCAT 实时优先级：`SCHED_FIFO`
- 伺服和夹爪 Vendor ID/Product Code
- 关节编码器方向、零点偏移和分辨率
- DH 参数
- 最大速度、加速度、减速度和 jerk 参数
- Web 端口和轨迹安全阈值

修改参数前应保存原始配置，并在仿真或低速干涉检查环境中验证。编码器零点、方向和 DH 参数直接影响运动学和真实运动方向。

## 实时控制说明

- EtherCAT 循环以 1 kHz 下发目标位置。
- 运动队列按每 1 ms 弹出一个六关节数据帧。
- Web 下发轨迹前会检查轨迹维度、连续性、数值合法性和逆解误差。
- 当前版本不应作为未经功能安全评估和风险评估的生产级安全控制系统使用。

## 常见问题

### EtherCAT 主站无法启动

- 检查网卡是否被正确绑定到 IgH EtherCAT Master。
- 检查 `/etc/init.d/ethercat` 配置和主站编号。
- 确认 8 个从站的 Vendor ID、Product Code 和接线顺序。
- 使用 root 权限启动程序。

### Web 页面无法访问

- 确认程序已运行且没有端口冲突。
- 检查防火墙是否允许目标端口。
- 尝试使用 `sudo ./test.out 8090` 更换端口。
- URDF/STL 模型加载需要从 `ESTUN_control`目录启动程序。

### 伺服无法上使能

- 确认急停已释放。
- 检查全部 8 个从站是否处于 OP 状态。
- 检查伺服报警、PDO 配置和电源状态。
- 等待 CiA402 状态机序列完成，不要在状态未稳定时反复触发。

### 逆解失败或目标不可达

- 检查笛卡尔目标单位是否正确。
- 检查位置是否处于机械臂工作空间之外。
- 检查目标姿态是否接近奇异点。
- 使用正解结果作为逆解参考值进行测试。
