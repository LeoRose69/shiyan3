/*
 * 机器人网页控制后端 (v0.2: 可动版)
 * ---------------------------------------------------------------------------
 * 编译 (工控机 Linux):
 *   g++ -std=c++11 -O2 -pthread -I. web_control.cpp vision_detect.cpp general_6s_new.cpp axis.cpp roscomm.cpp \
 *       -o web_robot.out -lrt /usr/lib/x86_64-linux-gnu/libethercat.so.1
 *   // 真机相机版额外加 -DHAVE_VISION=1，并链接 MVS/OpenCV（详见 VISION_DEPLOY.md）
 *
 * 运行:
 *   sudo ./web_robot.out           // 真机模式: 连控制柜 EtherCAT (需要 root 实时权限)
 *   sudo ./web_robot.out --demo    // 演示模式: 不连硬件, 关节动画模拟 (本机/无机械臂时调试网页用)
 *   // EtherCAT 初始化失败时也会自动回退到演示模式, 网页仍可打开
 *
 * 线程结构 (三线程, 这是本程序最重要的设计, 先看懂这个):
 *   1. HTTP 线程 (主线程): 只负责收请求、回 JSON。绝不直接碰机械臂运动库。
 *   2. 规划线程 motion_thread: 唯一负责"算轨迹 + 下发运动"的线程。
 *      HTTP 只把命令推进一个命令队列, 它负责按顺序执行(上电等待/轨迹规划/安全检查/等到位)。
 *   3. 实时线程 cyclic_task: 1ms 周期收发 EtherCAT 数据、执行上电状态机、把运动队列喂给伺服。
 *                            EtherCAT 失败时它退化成演示动画循环。
 *   线程之间只通过共享状态 + mutex / atomic 标志通信, 不互相直接调用运动函数。
 *
 * EtherCAT 部分移植自 correct_example_of_exp3/main_pick.cpp (老师框架, IO 已实测正确),
 * 运动参数(新臂零点/方向/DH)抄 main.cpp 已验证值。不要改回 main_new.cpp 那套路线。
 */

#include <iostream>
#include <fstream>
#include <sstream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <deque>
#include <vector>
#include <algorithm>
#include <unistd.h>
#include <time.h>
#include <sched.h>
#include <sys/mman.h>

#include "httplib.h"      // 单头文件 HTTP 库 (yhirose/cpp-httplib), 放在本目录
#include "general_6s.h"   // 运动学/插补库
#include "vision_detect.h" // 末端相机识别（无相机编译时为演示桩）
#include "axis.h"
#include <ecrt.h>         // IgH EtherCAT Master 头文件

using namespace std;
using namespace Eigen;

// ==================== 全局共享状态 (HTTP线程 ↔ 规划线程 ↔ 实时线程) ====================
// g_general_6s 的实体在 general_6s_new.cpp, 这里只 extern 声明 (两个定义会链接报错)
extern General_6S* g_general_6s;

atomic<bool> PowerStatus(false);    // 伺服实际上电状态 (实时线程维护)
atomic<bool> NeedPowerOn(false);    // 请求上电标志 (HTTP/规划线程置位, 实时线程执行状态机)
atomic<bool> NeedPowerOff(false);   // 请求下电标志
atomic<bool> g_demo_mode(false);    // 演示模式: true=不连硬件, 用动画模拟关节运动
atomic<bool> g_motion_busy(false);  // 规划线程正在执行一条运动指令
atomic<bool> g_cancel_seq(false);   // 示教回放取消标志 (/stop 置位)
atomic<int>  g_msc_out(0);          // MSC 数字输出字节 (实时线程每周期写入 PDO)
atomic<int>  g_gripper_out(0);      // 夹爪数字输出字节
atomic<int>  g_teach_count(0);      // 示教点数量 (供状态发布, 避免多把锁嵌套)
atomic<bool> g_vision_ready(false);
atomic<bool> g_vision_calibrated(false);
atomic<bool> g_vision_ok(false);
atomic<int>  g_vision_shape(0);
atomic<double> g_vision_pu(0.0);
atomic<double> g_vision_pv(0.0);
atomic<double> g_vision_dx(0.0);
atomic<double> g_vision_dy(0.0);
atomic<double> g_vision_radius(0.0);

// 规划队列: 规划线程算出轨迹后先放这里 (带锁), 实时线程再搬进运动库队列。
// 为什么多这一层? 运动库队列是 std::deque, 规划线程一边 push_back、实时线程一边 pop_front
// 属于跨线程并发读写同一容器, 实测会出现元素丢失/错位 (关节对不齐、队列尾巴清不掉)。
// 多一層缓冲后, 运动库队列只有实时线程一个人碰 (搬入+消费), 彻底消除竞态。
static deque<double> g_pending_traj;
static mutex g_pending_mutex;
atomic<bool> g_stop_requested(false);   // /stop 标志: 实时线程在周期开头处理 (清运动库队列)
atomic<long> g_queue_remaining(0);
static double g_last_end_q[6] = {0, 0, 0, 0, 0, 0};  // 规划线程用: 上一条成功运动的终点关节角 (回放连续性保护)
static bool g_last_end_valid = false;      // 待执行点总数 = 规划队列 + 运动库队列 (实时线程更新, 规划线程只读它等空闲)

void enqueueTraj(const deque<double>& traj) {
    lock_guard<mutex> lk(g_pending_mutex);
    g_pending_traj.insert(g_pending_traj.end(), traj.begin(), traj.end());
}
// 只有实时线程调用: 运动库队列空了才把规划队列整批搬过去 (同一线程搬入+消费, 无竞态)
static void transferPending() {
    deque<double> chunk;
    {
        lock_guard<mutex> lk(g_pending_mutex);
        if (g_pending_traj.empty()) return;
        if (!g_general_6s->get_angle_deque().empty()) return;   // 上一批还没执行完, 等下一周期
        chunk.swap(g_pending_traj);
    }
    g_general_6s->add_angle_deque(chunk);
}
static void updateRemaining() {
    size_t rem = g_general_6s->get_angle_deque().size();
    { lock_guard<mutex> lk(g_pending_mutex); rem += g_pending_traj.size(); }
    g_queue_remaining.store((long)rem);
}

mutex g_status_mutex;               // 保护 g_robot_status
struct RobotStatus {
    double joint_angles[6];         // 当前关节角 (度)
    double tool_position[3];        // 末端位置 XYZ (米)
    double tool_rpy[3];             // 末端姿态 [yaw(Z), pitch(Y), roll(X)] (弧度, 与运动库 tr_2_rpy 顺序一致)
    bool   is_powered;              // 上电状态
    bool   is_moving;               // 关节运动队列非空
    bool   is_demo;                 // 演示模式
    bool   busy;                    // 规划线程忙
    int    msc_out;                 // 当前 MSC 输出字节
    int    teach_count;             // 示教点数
    bool   vision_ready;
    bool   vision_calibrated;
    bool   vision_ok;
    int    vision_shape;
    double vision_pu;
    double vision_pv;
    double vision_dx;
    double vision_dy;
    double vision_radius;
    string vision_text;
    string current_cmd;             // 当前正在执行的命令描述
    string last_error;              // 最近一次错误/拒绝原因 (给网页看)
} g_robot_status;                   // 机械臂的当前状态。快照，服务于HTTP线程

void setLastError(const string& msg) {
    lock_guard<mutex> lock(g_status_mutex);
    g_robot_status.last_error = msg;
    if (!msg.empty()) cout << "[运动] 错误: " << msg << endl;
}
void setCurrentCmd(const string& msg) {
    lock_guard<mutex> lock(g_status_mutex);
    g_robot_status.current_cmd = msg;
    if (!msg.empty()) cout << "[运动] " << msg << endl;
}
void setVisionText(const string& msg) {
    lock_guard<mutex> lock(g_status_mutex);
    g_robot_status.vision_text = msg;
}

// 把运动库当前关节角 + 正运动学结果发布到共享状态 (实时线程调用)
void publishStatus(bool moving) {
    double q[6];
    for (int i = 0; i < 6; i++) q[i] = g_general_6s->getActPositionAngle(i);
    VectorXd qv(6);
    for (int i = 0; i < 6; i++) qv(i) = q[i];
    MatrixXd T;
    g_general_6s->calc_forward_kin(qv, T);
    VectorXd c = g_general_6s->tr_2_MCS(T);   // x y z(米) + rpy(弧度)

    lock_guard<mutex> lock(g_status_mutex);
    for (int i = 0; i < 6; i++) g_robot_status.joint_angles[i] = q[i];
    for (int i = 0; i < 3; i++) {
        g_robot_status.tool_position[i] = c(i);
        g_robot_status.tool_rpy[i] = c(3 + i);
    }
    g_robot_status.is_powered = PowerStatus.load();
    g_robot_status.is_moving = moving;
    g_robot_status.is_demo = g_demo_mode.load();
    g_robot_status.busy = g_motion_busy.load();
    g_robot_status.msc_out = g_msc_out.load();
    g_robot_status.teach_count = g_teach_count.load();
    g_robot_status.vision_ready = g_vision_ready.load();
    g_robot_status.vision_calibrated = g_vision_calibrated.load();
    g_robot_status.vision_ok = g_vision_ok.load();
    g_robot_status.vision_shape = g_vision_shape.load();
    g_robot_status.vision_pu = g_vision_pu.load();
    g_robot_status.vision_pv = g_vision_pv.load();
    g_robot_status.vision_dx = g_vision_dx.load();
    g_robot_status.vision_dy = g_vision_dy.load();
    g_robot_status.vision_radius = g_vision_radius.load();
    // vision_text 只由规划线程在识别完成后更新, 实时发布不覆盖它
}

// 规划线程读取当前关节快照 (用共享状态, 不直接碰实时线程的数据)
void getSnapshotJoints(double q[6]) {
    lock_guard<mutex> lock(g_status_mutex);
    for (int i = 0; i < 6; i++) q[i] = g_robot_status.joint_angles[i];
}
void getSnapshotPose(double xyz[3], double rpy[3]) {
    lock_guard<mutex> lock(g_status_mutex);
    for (int i = 0; i < 3; i++) { xyz[i] = g_robot_status.tool_position[i]; rpy[i] = g_robot_status.tool_rpy[i]; }
}

// 由关节角算末端位姿 (纯数学, 哪个线程调都安全)
bool calcToolPose(const double q[6], double xyz[3], double rpy[3]) {
    VectorXd qv(6);
    for (int i = 0; i < 6; i++) qv(i) = q[i];
    MatrixXd T;
    g_general_6s->calc_forward_kin(qv, T);
    if (T.rows() != 4 || T.cols() != 4) return false;
    VectorXd c = g_general_6s->tr_2_MCS(T);
    for (int i = 0; i < 3; i++) { xyz[i] = c(i); rpy[i] = c(3 + i); }
    return true;
}

// ==================== EtherCAT 配置 (移植自 main_pick.cpp, 不要乱改) ====================
#define FREQUENCY 1000
#define CLOCK_TO_USE CLOCK_MONOTONIC
#define CYCLIC_POSITION 8                       // CSP 循环同步位置模式 (0x6060 = 8)
#define NSEC_PER_SEC (1000000000L)
#define PERIOD_NS (NSEC_PER_SEC / FREQUENCY)    // 1ms
#define TIMESPEC2NS(T) ((uint64_t)(T).tv_sec * NSEC_PER_SEC + (T).tv_nsec)

static ec_master_t* master = nullptr;
static ec_master_state_t master_state = {};
static ec_domain_t* domain1 = nullptr;
static ec_domain_state_t domain1_state = {};
static ec_slave_config_t* sc[8] = {};
static ec_slave_config_state_t sc_state[8] = {};
static uint8_t* domain1_pd = nullptr;

static int flag[8] = {0};       // 各从站 operational 标志 (上电状态机要等 8 个全 1)
static int flag2 = 0;           // 上电状态机步号: 0等待 ->2断使能 ->3预备 ->4运行
static int flag_io = 0;         // MSC SDO 使能状态机: 1=发0xFFFF -> 2=正常输出
static int count_ = 0;          // IO 周期计数 (约 1000 周期重发一次 SDO 使能)

#define PANASONIC_0 0,1
#define PANASONIC_1 0,2
#define PANASONIC_2 0,3
#define PANASONIC_3 0,4
#define PANASONIC_4 0,5
#define PANASONIC_5 0,6
#define HITBOT_0    0,7
#define MSC_Unit    0,0
#define num_ 8
#define VID_PID  0x0000060a,0xed310001
#define VID_PID2 0x0000060a,0x00000002
#define VID_PID3 0x0000060a,0x00000001

static uint16_t a_[8] = {0};
static uint16_t p_[8] = {0, 1, 2, 3, 4, 5, 6, 7};

// 伺服 PDO 偏移 (domain1_regs 注册后自动填充)
static struct {
    unsigned int ctrl_word[6];
    unsigned int operation_mode[6];
    unsigned int target_position[6];
    unsigned int status_word[6];
    unsigned int position_actual_value[6];
    unsigned int modes_of_operation[6];
} offset;
// 夹爪 HITBOT PDO 偏移
static struct {
    unsigned int write_output1;
    unsigned int led_mode;
    unsigned int transfer_serial_index;
    unsigned int transfer_serial_data;
    unsigned int read_io_input;
    unsigned int switch_input;
    unsigned int receiver_status;
    unsigned int received_data_length;
    unsigned int receiver_serial_index;
    unsigned int receiver_serial_data;
    unsigned int transfer_enable;
} gripper_offset;
// MSC 模块 PDO 偏移
static struct {
    unsigned int write_output_1_8;
    unsigned int write_output_9_16;
    unsigned int A_output1, A_output2, A_output3, A_output4;
    unsigned int read_input_1_8;
    unsigned int read_input_9_16;
    unsigned int A_input1, A_input2, A_input3, A_input4;
} msc_offset;

static const ec_pdo_entry_reg_t domain1_regs[] = {
    {PANASONIC_0, VID_PID, 0x6040, 0, &offset.ctrl_word[0]},
    {PANASONIC_0, VID_PID, 0x607A, 0, &offset.target_position[0]},
    {PANASONIC_0, VID_PID, 0x6060, 0, &offset.operation_mode[0]},
    {PANASONIC_0, VID_PID, 0x6041, 0, &offset.status_word[0]},
    {PANASONIC_0, VID_PID, 0x6064, 0, &offset.position_actual_value[0]},
    {PANASONIC_0, VID_PID, 0x6061, 0, &offset.modes_of_operation[0]},
    {PANASONIC_1, VID_PID, 0x6040, 0, &offset.ctrl_word[1]},
    {PANASONIC_1, VID_PID, 0x607A, 0, &offset.target_position[1]},
    {PANASONIC_1, VID_PID, 0x6060, 0, &offset.operation_mode[1]},
    {PANASONIC_1, VID_PID, 0x6041, 0, &offset.status_word[1]},
    {PANASONIC_1, VID_PID, 0x6064, 0, &offset.position_actual_value[1]},
    {PANASONIC_1, VID_PID, 0x6061, 0, &offset.modes_of_operation[1]},
    {PANASONIC_2, VID_PID, 0x6040, 0, &offset.ctrl_word[2]},
    {PANASONIC_2, VID_PID, 0x607A, 0, &offset.target_position[2]},
    {PANASONIC_2, VID_PID, 0x6060, 0, &offset.operation_mode[2]},
    {PANASONIC_2, VID_PID, 0x6041, 0, &offset.status_word[2]},
    {PANASONIC_2, VID_PID, 0x6064, 0, &offset.position_actual_value[2]},
    {PANASONIC_2, VID_PID, 0x6061, 0, &offset.modes_of_operation[2]},
    {PANASONIC_3, VID_PID, 0x6040, 0, &offset.ctrl_word[3]},
    {PANASONIC_3, VID_PID, 0x607A, 0, &offset.target_position[3]},
    {PANASONIC_3, VID_PID, 0x6060, 0, &offset.operation_mode[3]},
    {PANASONIC_3, VID_PID, 0x6041, 0, &offset.status_word[3]},
    {PANASONIC_3, VID_PID, 0x6064, 0, &offset.position_actual_value[3]},
    {PANASONIC_3, VID_PID, 0x6061, 0, &offset.modes_of_operation[3]},
    {PANASONIC_4, VID_PID, 0x6040, 0, &offset.ctrl_word[4]},
    {PANASONIC_4, VID_PID, 0x607A, 0, &offset.target_position[4]},
    {PANASONIC_4, VID_PID, 0x6060, 0, &offset.operation_mode[4]},
    {PANASONIC_4, VID_PID, 0x6041, 0, &offset.status_word[4]},
    {PANASONIC_4, VID_PID, 0x6064, 0, &offset.position_actual_value[4]},
    {PANASONIC_4, VID_PID, 0x6061, 0, &offset.modes_of_operation[4]},
    {PANASONIC_5, VID_PID, 0x6040, 0, &offset.ctrl_word[5]},
    {PANASONIC_5, VID_PID, 0x607A, 0, &offset.target_position[5]},
    {PANASONIC_5, VID_PID, 0x6060, 0, &offset.operation_mode[5]},
    {PANASONIC_5, VID_PID, 0x6041, 0, &offset.status_word[5]},
    {PANASONIC_5, VID_PID, 0x6064, 0, &offset.position_actual_value[5]},
    {PANASONIC_5, VID_PID, 0x6061, 0, &offset.modes_of_operation[5]},
    {HITBOT_0, VID_PID2, 0x6200, 0x01, &gripper_offset.write_output1},
    {HITBOT_0, VID_PID2, 0x2a00, 0x00, &gripper_offset.led_mode},
    {HITBOT_0, VID_PID2, 0x2022, 0x01, &gripper_offset.transfer_enable},
    {HITBOT_0, VID_PID2, 0x2022, 0x06, &gripper_offset.transfer_serial_index},
    {HITBOT_0, VID_PID2, 0x2022, 0x07, &gripper_offset.transfer_serial_data},
    {HITBOT_0, VID_PID2, 0x6000, 0x01, &gripper_offset.read_io_input},
    {HITBOT_0, VID_PID2, 0x6000, 0x02, &gripper_offset.switch_input},
    {HITBOT_0, VID_PID2, 0x2022, 0x02, &gripper_offset.receiver_status},
    {HITBOT_0, VID_PID2, 0x2022, 0x03, &gripper_offset.received_data_length},
    {HITBOT_0, VID_PID2, 0x2022, 0x04, &gripper_offset.receiver_serial_index},
    {HITBOT_0, VID_PID2, 0x2022, 0x05, &gripper_offset.receiver_serial_data},
    {MSC_Unit, VID_PID3, 0x6200, 0x01, &msc_offset.write_output_1_8},
    {MSC_Unit, VID_PID3, 0x6200, 0x02, &msc_offset.write_output_9_16},
    {MSC_Unit, VID_PID3, 0x6411, 0x01, &msc_offset.A_output1},
    {MSC_Unit, VID_PID3, 0x6411, 0x02, &msc_offset.A_output2},
    {MSC_Unit, VID_PID3, 0x6411, 0x03, &msc_offset.A_output3},
    {MSC_Unit, VID_PID3, 0x6411, 0x04, &msc_offset.A_output4},
    {MSC_Unit, VID_PID3, 0x6000, 0x01, &msc_offset.read_input_1_8},
    {MSC_Unit, VID_PID3, 0x6000, 0x02, &msc_offset.read_input_9_16},
    {MSC_Unit, VID_PID3, 0x6401, 0x01, &msc_offset.A_input1},
    {MSC_Unit, VID_PID3, 0x6401, 0x02, &msc_offset.A_input2},
    {MSC_Unit, VID_PID3, 0x6401, 0x03, &msc_offset.A_input3},
    {MSC_Unit, VID_PID3, 0x6401, 0x04, &msc_offset.A_input4},
    {}
};

// 伺服 PDO 定义 (Rx: 控制字/目标位置/模式; Tx: 状态字/实际位置/模式显示)
static ec_pdo_entry_info_t device_pdo_entries[] = {
    {0x6040, 0x00, 16}, {0x607a, 0x00, 32}, {0x6060, 0x00, 8},
    {0x6041, 0x00, 16}, {0x6064, 0x00, 32}, {0x6061, 0x00, 8},
};
static ec_pdo_info_t device_pdos[] = {
    {0x1600, 3, device_pdo_entries + 0},
    {0x1A00, 3, device_pdo_entries + 3},
};
static ec_sync_info_t device_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device_pdos + 1, EC_WD_DISABLE},
    {0xFF}
};
// 夹爪 PDO 定义
static ec_pdo_entry_info_t device2_pdo_entries[] = {
    {0x6200, 0x01, 8}, {0x2a00, 0x00, 8}, {0x2022, 0x01, 8},
    {0x2022, 0x06, 8}, {0x2022, 0x07, 32}, {0x6000, 0x01, 8},
    {0x6000, 0x02, 8}, {0x2022, 0x02, 8}, {0x2022, 0x03, 8},
    {0x2022, 0x04, 8}, {0x2022, 0x05, 32},
};
static ec_pdo_info_t device2_pdos[] = {
    {0x1600, 5, device2_pdo_entries + 0},
    {0x1a00, 6, device2_pdo_entries + 5},
};
static ec_sync_info_t device2_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device2_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device2_pdos + 1, EC_WD_DISABLE},
    {0xff}
};
// MSC 模块 PDO 定义
static ec_pdo_entry_info_t device3_pdo_entries[] = {
    {0x6200, 0x01, 8}, {0x6200, 0x02, 8},
    {0x6411, 0x01, 16}, {0x6411, 0x02, 16}, {0x6411, 0x03, 16}, {0x6411, 0x04, 16},
    {0x6000, 0x01, 8}, {0x6000, 0x02, 8},
    {0x6401, 0x01, 16}, {0x6401, 0x02, 16}, {0x6401, 0x03, 16}, {0x6401, 0x04, 16},
};
static ec_pdo_info_t device3_pdos[] = {
    {0x1600, 6, device3_pdo_entries + 0},
    {0x1a00, 6, device3_pdo_entries + 6},
};
static ec_sync_info_t device3_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device3_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device3_pdos + 1, EC_WD_DISABLE},
    {0xff}
};

static struct timespec timespec_add(struct timespec t1, struct timespec t2) {
    struct timespec r;
    if (t1.tv_nsec + t2.tv_nsec >= NSEC_PER_SEC) {
        r.tv_sec = t1.tv_sec + t2.tv_sec + 1;
        r.tv_nsec = t1.tv_nsec + t2.tv_nsec - NSEC_PER_SEC;
    } else {
        r.tv_sec = t1.tv_sec + t2.tv_sec;
        r.tv_nsec = t1.tv_nsec + t2.tv_nsec;
    }
    return r;
}
static const struct timespec cycletime = {0, PERIOD_NS};

static void check_domain1_state() {
    ec_domain_state_t ds;
    ecrt_domain_state(domain1, &ds);
    if (ds.working_counter != domain1_state.working_counter)
        printf("[EtherCAT] Domain1 WC %u\n", ds.working_counter);
    if (ds.wc_state != domain1_state.wc_state)
        printf("[EtherCAT] Domain1 State %u\n", ds.wc_state);
    domain1_state = ds;
}
static void check_master_state() {
    ec_master_state_t ms;
    ecrt_master_state(master, &ms);
    if (ms.slaves_responding != master_state.slaves_responding)
        printf("[EtherCAT] %u slave(s) responding\n", ms.slaves_responding);
    if (ms.al_states != master_state.al_states)
        printf("[EtherCAT] AL states: 0x%02X\n", ms.al_states);
    if (ms.link_up != master_state.link_up)
        printf("[EtherCAT] Link is %s\n", ms.link_up ? "up" : "down");
    master_state = ms;
}
static void check_slave_config_states(int i) {
    ec_slave_config_state_t s;
    ecrt_slave_config_state(sc[i], &s);
    if (s.operational == 1) flag[i] = 1;
    sc_state[i] = s;
}

// 伺服上电状态机 (每 100ms 在实时线程里推进一步, 比老师版 2s 一步更快但顺序相同)。
// 顺序: 0x0080(复位故障) -> 0x0006(伺服准备) -> 0x0007+目标位置=当前编码器(防跳动) -> 0x000F(使能运行)
static void power_state_machine(const signed int actualInc[6]) {
    if (PowerStatus.load() && NeedPowerOn.load()) NeedPowerOn.store(false);  // 已上电时的重复上电请求直接清掉, 防下电后复活
    if (!PowerStatus.load() && NeedPowerOn.load()) {
        if (flag2 == 0) {
            bool all = true;
            for (int i = 0; i < 8; i++) if (flag[i] != 1) all = false;
            if (!all) return;  // 还没等到 8 个从站全部 operational, 继续等
            for (int i = 0; i < 6; i++) EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0080);
            flag2 = 2;
        } else if (flag2 == 2) {
            for (int i = 0; i < 6; i++) EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0006);
            flag2 = 3;
        } else if (flag2 == 3) {
            for (int i = 0; i < 6; i++) {
                EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0007);
                EC_WRITE_S8(domain1_pd + offset.operation_mode[i], CYCLIC_POSITION);
                EC_WRITE_S32(domain1_pd + offset.target_position[i], actualInc[i]);
            }
            flag2 = 4;
        } else if (flag2 == 4) {
            for (int i = 0; i < 6; i++) {
                EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x000F);
                EC_WRITE_S32(domain1_pd + offset.target_position[i], actualInc[i]);
            }
            flag2 = 5;
            count_ = 0;
            flag_io = 1;                    // 上电成功后才允许打开 IO 输出级 (SDO 使能)
            PowerStatus.store(true);
            NeedPowerOn.store(false);
            cout << "[EtherCAT] 伺服上电完成" << endl;
        }
    }
    if (NeedPowerOff.load() && PowerStatus.load()) {
        deque<double> empty;
        g_general_6s->set_angle_deque(empty);   // 先停运动队列
        { lock_guard<mutex> lk(g_pending_mutex); g_pending_traj.clear(); }
        g_msc_out.store(0);
        for (int i = 0; i < 6; i++) EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0000);
        PowerStatus.store(false);
        NeedPowerOff.store(false);
        NeedPowerOn.store(false);  // 显式下电取消尚未消费的上电请求, 防下电后被旧请求复活
        flag2 = 0;
        flag_io = 0;
        cout << "[EtherCAT] 伺服下电完成" << endl;
    }
}

// ==================== 实时循环 (1ms) ====================
void cyclic_task() {
    struct timespec wakeupTime;
    clock_gettime(CLOCK_TO_USE, &wakeupTime);

    // MSC 输出使能 SDO 请求 (0x2000:0x01 写 0xFFFF 才能打开输出级), 老师框架的关键一步
    ec_sdo_request_t* sdo_request_msc = nullptr;
    if (!g_demo_mode.load() && sc[0] != nullptr) {
        sdo_request_msc = ecrt_slave_config_create_sdo_request(sc[0], 0x2000, 0x01, 2);
        if (!sdo_request_msc)
            fprintf(stderr, "[EtherCAT] 警告: MSC SDO 请求创建失败, IO 输出级可能打不开\n");
    }

    unsigned int cycle = 0;
    long missedResync = 0;
    while (true) {
        wakeupTime = timespec_add(wakeupTime, cycletime);
        // 节拍: 绝对时间睡眠, 若提前返回就补睡剩余时间; 若已落后超过 5ms 就直接对齐到现在
        // (跳过错过的周期, 轨迹只是被拉长)。绝不能追赶式突发——否则一帧吃掉几十个轨迹点, 机器人会猛冲。
        while (true) {
            struct timespec nowTs;
            clock_gettime(CLOCK_TO_USE, &nowTs);
            long long diff_ns = (long long)(wakeupTime.tv_sec - nowTs.tv_sec) * (long long)NSEC_PER_SEC
                              + (long long)(wakeupTime.tv_nsec - nowTs.tv_nsec);
            if (diff_ns <= 0) break;
            struct timespec rem;
            rem.tv_sec = (time_t)(diff_ns / (long long)NSEC_PER_SEC);
            rem.tv_nsec = (long)(diff_ns % (long long)NSEC_PER_SEC);
            clock_nanosleep(CLOCK_TO_USE, 0, &rem, nullptr);
        }
        {
            struct timespec nowTs;
            clock_gettime(CLOCK_TO_USE, &nowTs);
            long long late_ns = (long long)(nowTs.tv_sec - wakeupTime.tv_sec) * (long long)NSEC_PER_SEC
                              + (long long)(nowTs.tv_nsec - wakeupTime.tv_nsec);
            if (late_ns > (long long)5 * (long long)NSEC_PER_SEC / 1000) {
                wakeupTime = nowTs;
                if ((++missedResync % 1000) == 1)
                    cout << "[实时] 检测到落后 " << (late_ns / 1000000) << "ms, 已对齐时间跳过追赶 (累计" << missedResync << "次)" << endl;
            }
        }
        cycle++;

        // ---------- 演示模式: 不碰 EtherCAT, 用运动队列做动画 ----------
        if (g_demo_mode.load()) {
            if (NeedPowerOn.load()) {
                NeedPowerOn.store(false);
                if (!PowerStatus.load()) {
                    PowerStatus.store(true);
                    flag_io = 1;
                    cout << "[演示] 模拟上电完成" << endl;
                }
            }
            if (NeedPowerOff.load() && PowerStatus.load()) {
                NeedPowerOn.store(false);  // 显式下电取消尚未消费的上电请求, 防下电后被旧请求复活
                deque<double> empty;
                g_general_6s->set_angle_deque(empty);
                { lock_guard<mutex> lk(g_pending_mutex); g_pending_traj.clear(); }
                g_msc_out.store(0);
                PowerStatus.store(false);
                NeedPowerOff.store(false);
                flag_io = 0;
                cout << "[演示] 模拟下电完成" << endl;
            }
            if (g_stop_requested.exchange(false)) {
                deque<double> empty;
                g_general_6s->set_angle_deque(empty);
            }
            transferPending();
            if (PowerStatus.load() && g_general_6s->get_angle_deque().size() >= 6) {
                int inc[6];
                for (int i = 0; i < 6; i++) inc[i] = g_general_6s->set_target_pos_to_servo(i);
                g_general_6s->set_act_inc(inc);   // 把目标点当作实际位置 (匀速跟随, 仅调试用)
            }
            updateRemaining();
            if (cycle % 10 == 0)
                publishStatus(g_queue_remaining.load() > 0);
            continue;
        }

        // ---------- 真机模式 ----------
        ecrt_master_application_time(master, TIMESPEC2NS(wakeupTime));
        ecrt_master_receive(master);
        ecrt_domain_process(domain1);

        signed int actualInc[6];
        for (int i = 0; i < 6; i++)
            actualInc[i] = EC_READ_S32(domain1_pd + offset.position_actual_value[i]);
        g_general_6s->set_act_inc(actualInc);

        if (cycle % 2000 == 0) {   // 每 2 秒打印一次总线状态 (老师版同节奏)
            check_domain1_state();
            check_master_state();
        }
        if (cycle % 100 == 0) {    // 每 100ms 更新从站就绪标志 + 推进一步上电状态机
            for (int i = 0; i < 8; i++) check_slave_config_states(i);
            power_state_machine(actualInc);
        }

        if (g_stop_requested.exchange(false)) {
            deque<double> empty;
            g_general_6s->set_angle_deque(empty);
        }
        transferPending();

        // 运动队列喂给伺服: 每周期 6 个关节角 (队列是按 关节1..6, 关节1..6... 排列的)
        if (PowerStatus.load() && g_general_6s->get_angle_deque().size() >= 6) {
            for (int i = 0; i < 6; i++)
                EC_WRITE_S32(domain1_pd + offset.target_position[i],
                             g_general_6s->set_target_pos_to_servo(i));
        }

        // 夹爪数字输出 (每周期写当前值, 网页 IO 命令改的就是这个 atomic 变量)
        EC_WRITE_U8(domain1_pd + gripper_offset.write_output1, (uint8_t)g_gripper_out.load());

        // MSC 数字输出 + SDO 使能状态机 (移植自 main_pick):
        // flag_io=1 时发一次 0xFFFF 打开输出级; =2 时每周期写 g_msc_out, 每约 1 秒重发使能保持。
        if (sdo_request_msc != nullptr) {
            if (flag_io == 1) {
                uint8_t* sdo_data = ecrt_sdo_request_data(sdo_request_msc);
                EC_WRITE_U16(sdo_data, (uint16_t)0xFFFF);
                ecrt_sdo_request_write(sdo_request_msc);
                flag_io = 2;
            }
            if (flag_io == 2) {
                EC_WRITE_U8(domain1_pd + msc_offset.write_output_1_8, (uint8_t)g_msc_out.load());
                if (count_ >= 1000) { count_ = 0; flag_io = 1; }
            }
        } else if (flag_io == 2) {
            EC_WRITE_U8(domain1_pd + msc_offset.write_output_1_8, (uint8_t)g_msc_out.load());
        }
        count_++;

        ecrt_master_sync_reference_clock(master);
        ecrt_master_sync_slave_clocks(master);
        ecrt_domain_queue(domain1);
        ecrt_master_send(master);

        updateRemaining();
        if (cycle % 10 == 0)
            publishStatus(g_queue_remaining.load() > 0);
    }
}

// ==================== EtherCAT 初始化 (移植自 main_pick::StartEC, 改为返回成败) ====================
int StartEC() {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
        fprintf(stderr, "[EtherCAT] 警告: mlockall 失败 (%s), 继续尝试 (真机建议 sudo 运行)\n", strerror(errno));

    master = ecrt_request_master(0);
    if (!master) { fprintf(stderr, "[EtherCAT] 请求 master 失败 (没权限或总线没起来?)\n"); return -1; }

    domain1 = ecrt_master_create_domain(master);
    if (!domain1) { fprintf(stderr, "[EtherCAT] 创建 domain 失败\n"); return -1; }

    for (int i = 0; i < num_; i++) {
        if (i == 0) {   // MSC 模块 (地址 0,0)
            if (!(sc[i] = ecrt_master_slave_config(master, a_[i], p_[i], VID_PID3))) {
                fprintf(stderr, "[EtherCAT] 从站 %d 配置获取失败\n", i); return -1;
            }
            if (ecrt_slave_config_pdos(sc[i], EC_END, device3_syncs)) {
                fprintf(stderr, "[EtherCAT] 从站 %d PDO 配置失败\n", i); return -1;
            }
            if (ecrt_slave_config_sdo16(sc[i], 0x2000, 0x01, 0x0000)) {
                fprintf(stderr, "[EtherCAT] SDO 0x2000:0x01 预配置失败\n"); return -1;
            }
        } else if (i > 0 && i < 7) {   // 6 个松下伺服
            if (!(sc[i] = ecrt_master_slave_config(master, a_[i], p_[i], VID_PID))) {
                fprintf(stderr, "[EtherCAT] 从站 %d 配置获取失败\n", i); return -1;
            }
            if (ecrt_slave_config_pdos(sc[i], EC_END, device_syncs)) {
                fprintf(stderr, "[EtherCAT] 从站 %d PDO 配置失败\n", i); return -1;
            }
        } else {   // 夹爪 HITBOT
            if (!(sc[i] = ecrt_master_slave_config(master, a_[i], p_[i], VID_PID2))) {
                fprintf(stderr, "[EtherCAT] 从站 %d 配置获取失败\n", i); return -1;
            }
            if (ecrt_slave_config_pdos(sc[i], EC_END, device2_syncs)) {
                fprintf(stderr, "[EtherCAT] 从站 %d PDO 配置失败\n", i); return -1;
            }
        }
    }
    printf("[EtherCAT] 从站 PDO 配置完成\n");

    if (ecrt_domain_reg_pdo_entry_list(domain1, domain1_regs)) {
        fprintf(stderr, "[EtherCAT] PDO 条目注册失败\n");
        return -1;
    }
    for (int i = 0; i < num_; i++)
        ecrt_slave_config_dc(sc[i], 0x0300, PERIOD_NS, PERIOD_NS / 2, 0, 0);

    printf("[EtherCAT] 激活 master...\n");
    if (ecrt_master_activate(master)) { fprintf(stderr, "[EtherCAT] master 激活失败\n"); return -1; }

    if (!(domain1_pd = ecrt_domain_data(domain1))) {
        fprintf(stderr, "[EtherCAT] 获取 domain 数据失败\n"); return -1;
    }
    struct sched_param param = {};
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1)
        fprintf(stderr, "[EtherCAT] 警告: 设置实时优先级失败 (%s), 真机调试建议 sudo 运行\n", strerror(errno));
    printf("[EtherCAT] 初始化完成, 实时循环已启动\n");
    return 0;
}

// ==================== 机器人参数 (新臂已验证值, 抄 main.cpp) ====================
void setup_robot_params() {
    DH_param dh;
    dh.a[0] = 0.0;     dh.a[1] = 0;       dh.a[2] = 249.356;
    dh.a[3] = 220.574; dh.a[4] = 0.0;     dh.a[5] = 0.0;
    dh.alpha[0] = M_PI * 0 / 180;
    dh.alpha[1] = M_PI * (-90) / 180;
    dh.alpha[2] = M_PI * 0 / 180;
    dh.alpha[3] = M_PI * 180 / 180;
    dh.alpha[4] = M_PI * 90 / 180;
    dh.alpha[5] = M_PI * 90 / 180;
    dh.d[0] = 176;     dh.d[1] = 162.968; dh.d[2] = -158;
    dh.d[3] = -106;    dh.d[4] = -106.21; dh.d[5] = 138.5;
    dh.theta[0] = M_PI * 0 / 180;
    dh.theta[1] = M_PI * (-90) / 180;
    dh.theta[2] = M_PI * 0 / 180;
    dh.theta[3] = M_PI * (-90) / 180;
    dh.theta[4] = M_PI * 0 / 180;
    dh.theta[5] = M_PI * 0 / 180;

    Decare_Para decare; // 全局速度/加速度/加加速度上限
    decare.maxacc = 5;
    decare.maxdec = -5;
    decare.maxjerk = 10000;
    decare.maxvel = 3000;

    Motor_Param mp;
    const double zero_new[6] = {39.702530, 142.877884, 70.585785, -5.778122, -29.757156, 18.001099}; // 新臂蜡烛位标定
    const int    dir_new[6]  = {-1, -1, 1, -1, -1, -1};                                               // 新臂方向(实测同旧臂)
    const double rpm_new[6]  = {49.5, 49.5, 49.5, 34.6, 34.6, 34.6};
    for (int i = 0; i < 6; i++) {
        mp.encoder.reducRatio[i] = 1;
        mp.encoder.singleTurnEncoder[i] = zero_new[i];
        mp.encoder.direction[i] = dir_new[i];
        mp.encoder.deviation[i] = 0;
        mp.encoder.encoderResolution[i] = 19;
        mp.RatedVel_rpm[i] = rpm_new[i];
        mp.maxAcc[i] = 1.0;
        mp.maxDecel[i] = -1.0;
        mp.maxRotSpeed[i] = 5000;
        mp.RatedVel[i] = mp.RatedVel_rpm[i] * 6 / mp.encoder.reducRatio[i];
        mp.DeRatedVel[i] = -mp.RatedVel[i];
    }
    g_general_6s->set_param(mp.encoder, mp, dh, decare);

    // 演示模式初始位姿 = 蜡烛位(全 0°): 把编码器虚拟值设成零点对应的 inc,
    // 否则 inc=0 换算出的角度不是 0, 页面一开机就会显示一堆怪数。
    int inc0[6];
    for (int i = 0; i < 6; i++) 
        g_general_6s->angleToInc(0.0, inc0[i], i);
    g_general_6s->set_act_inc(inc0);
    
    publishStatus(false);
}

// ==================== 示教点存储 (内存 + teach_points.txt 落盘) ====================
struct TeachPoint {
    string name;
    int    kind;        // 0=movej(关节角), 1=movel(位姿 x y z yaw pitch roll)
    double pose[6];
    double speed;       // 该点记录时的速度参数, 回放时用
};
static vector<TeachPoint> g_teach_points;
static mutex g_teach_mutex;
static const char* TEACH_FILE = "teach_points.txt";

void saveTeachPoints() {
    vector<TeachPoint> copy;
    { lock_guard<mutex> lock(g_teach_mutex); copy = g_teach_points; }
    ofstream f(TEACH_FILE);
    if (!f) { fprintf(stderr, "[示教] 保存失败: 打不开 %s\n", TEACH_FILE); return; }
    for (size_t i = 0; i < copy.size(); i++) {
        f << copy[i].name << "|" << copy[i].kind << "|" << copy[i].speed;
        for (int j = 0; j < 6; j++) f << "|" << copy[i].pose[j];
        f << "\n";
    }
}
void loadTeachPoints() {
    ifstream f(TEACH_FILE);
    if (!f) return;
    string line;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        vector<string> parts;
        string cur;
        for (size_t i = 0; i < line.size(); i++) {
            if (line[i] == '|') { parts.push_back(cur); cur.clear(); }
            else cur += line[i];
        }
        parts.push_back(cur);
        if (parts.size() < 9) continue;
        TeachPoint tp;
        tp.name = parts[0];
        tp.kind = atoi(parts[1].c_str());
        tp.speed = atof(parts[2].c_str());
        for (int j = 0; j < 6; j++) tp.pose[j] = atof(parts[3 + j].c_str());
        g_teach_points.push_back(tp);
    }
    g_teach_count.store((int)g_teach_points.size());
    if (!g_teach_points.empty())
        cout << "[示教] 已加载 " << g_teach_points.size() << " 个示教点" << endl;
}

// ==================== 运动规划线程 (唯一算轨迹+下发的地方) ====================
enum MotionType { MT_HOME, MT_CANDLE, MT_MOVEJ, MT_MOVEL, CMD_JOG, CMD_CARTJOG, MT_VISION_DETECT, MT_VISION_CENTER, MT_VISION_PICK, MT_PLAY, MT_STOP, MT_IO_PULSE };
struct MotionCmd {
    MotionType type;
    double v[6];        // movej: 目标关节角(度) / movel: x y z yaw pitch roll(米,弧度,顺序与运动库一致) / jog: v[0]=delta
    double speed;       // movej/jog: 速度百分比 1~100; movel: 直线速度参数(老师实验值 50)
    int    joint;       // jog 用: 关节号 1~6
    bool   has_rpy;     // movel 用: 是否给了目标姿态 (没给=保持当前姿态不变)
    int    io_byte;     // io pulse 用
    int    vision_shape; // 相机识别: VISION_SHAPE_ANY/CIRCLE/RECT/TRAPEZOID
    int    place_index;  // 视觉抓放放置点下标, -1=只抓起不放置
    double descend_m;    // 视觉抓取/放置下探深度 (米)
    MotionCmd() : type(MT_STOP), speed(30), joint(0), has_rpy(false), io_byte(0),
                  vision_shape(VISION_SHAPE_ANY), place_index(-1), descend_m(0.065) {
        for (int i = 0; i < 6; i++) v[i] = 0;
    }
};
static deque<MotionCmd> g_cmd_queue;
static mutex g_cmd_mutex;
static condition_variable g_cmd_cv;

void enqueueCmd(const MotionCmd& c) {
    { lock_guard<mutex> lock(g_cmd_mutex); g_cmd_queue.push_back(c); }
    g_cmd_cv.notify_one();
}

static bool allFinite(const double v[6]) {
    for (int i = 0; i < 6; i++) if (!std::isfinite(v[i])) return false;
    return true;
}

// 等两层队列都排空 (只看实时线程发布的计数, 不直接读运动库 deque, 避免跨线程读容器)
static bool waitIdle(int timeout_ms) {
    int waited = 0;
    while (waited < timeout_ms) {
        if (g_queue_remaining.load() == 0) return true;
        usleep(5000);
        waited += 5;
    }
    return g_queue_remaining.load() == 0;
}

// 等待本条轨迹真正执行完: 轨迹入队后实时线程要到下一个周期才更新计数,
// 若立刻查计数会读到上一条运动的旧 0 并误判完成 (下一段起点就会读到错误位置)。
// 先等计数 >0 (确认实时线程已看到本条轨迹, 最多等 2 秒), 再等排空。
static bool waitQueueDone(int timeout_ms) {
    int waited = 0;
    while (waited < 2000) {
        if (g_queue_remaining.load() > 0) break;
        usleep(2000);
        waited += 2;
    }
    return waitIdle(timeout_ms);
}

// 确保已上电 (没上电就请求上电并等), 最多等 15 秒 (状态机约需数秒)
static bool ensurePowered() {
    if (PowerStatus.load()) return true;
    NeedPowerOn.store(true);
    for (int i = 0; i < 150; i++) {
        if (PowerStatus.load()) return true;
        usleep(100000);
    }
    setLastError("上电超时: 伺服没上来。请检查: 已 sudo 运行? 控制柜已开? 8 个从站是否都 operational?");
    return false;
}

// 轨迹通用安全检查 (思路同老师 plan_line_move, 但关节运动阈值按关节插补放宽):
// 非空且长度是 6 的倍数、没有 NaN、第一个点离当前角不太远、单步变化不太大。
static bool checkTraj(const deque<double>& traj, const double q0[6], string& why) {
    if (traj.empty() || traj.size() % 6 != 0) { why = "轨迹为空或长度异常"; return false; }
    size_t n = traj.size() / 6;
    double maxJump0 = 0, maxStep = 0;
    for (size_t k = 0; k < n; k++) {
        for (int j = 0; j < 6; j++) {
            double v = traj[k * 6 + j];
            if (!std::isfinite(v)) { why = "轨迹含 NaN/Inf"; return false; }
            if (k == 0) maxJump0 = max(maxJump0, fabs(v - q0[j]));
            else maxStep = max(maxStep, fabs(v - traj[(k - 1) * 6 + j]));
        }
    }
    if (maxJump0 > 2.0) { why = "轨迹起点与当前角相差过大(>2°)"; return false; }
    if (maxStep > 0.6)  { why = "单步关节变化过大(>0.6°/ms), 可能解跳变"; return false; }
    return true;
}

// 轨迹限速拉伸: 若峰值单步关节变化超过目标 (°/ms), 按比例插入中间点拉伸时间 (轨迹形状不变, 只是变慢)。
// 返回拉伸前的峰值单步。
static double stretchTraj(deque<double>& traj, double targetStep, const string& label) {
    size_t n0 = traj.size() / 6;
    if (n0 < 2 || targetStep <= 0) return 0;
    double peak = 0;
    for (size_t k = 1; k < n0; k++)
        for (int j = 0; j < 6; j++)
            peak = max(peak, fabs(traj[k * 6 + j] - traj[(k - 1) * 6 + j]));
    if (peak <= targetStep) return peak;
    int s = (int)ceil(peak / targetStep);
    deque<double> slow;
    for (size_t k = 0; k + 1 < n0; k++) {
        for (int f = 0; f < s; f++) {
            double fr = (double)f / (double)s;
            for (int j = 0; j < 6; j++) {
                double a = traj[k * 6 + j], b = traj[(k + 1) * 6 + j];
                slow.push_back(a + (b - a) * fr);
            }
        }
    }
    for (int j = 0; j < 6; j++) slow.push_back(traj[(n0 - 1) * 6 + j]);
    traj.swap(slow);
    cout << "[运动] " << label << " 峰值单步 " << peak << "°/ms 超过目标 " << targetStep
         << ", 已拉伸 " << s << " 倍 (时长约 " << (traj.size() / 6) << "ms)" << endl;
    return peak;
}

// 关节点到点运动 (MoveJ): 关节插补, 速度百分比 speed (1~100); stepTarget 为峰值关节速度上限 (°/ms, 默认 0.15 = 手册轴上限 150°/s)
static bool executeMoveJ(const double target[6], double speed, const string& label, double stepTarget = 0.15) {
    if (!allFinite(target)) { setLastError(label + "被拒绝: 目标含 NaN/Inf"); return false; }
    if (!ensurePowered()) return false;
    if (!waitIdle(30000)) { setLastError(label + "被拒绝: 前一条运动还没结束"); return false; }

    double origin[6];
    getSnapshotJoints(origin);
    double maxDelta = 0;
    for (int i = 0; i < 6; i++) maxDelta = max(maxDelta, fabs(target[i] - origin[i]));
    if (maxDelta < 1e-6) { cout << "[运动] " << label << ": 已在目标位置, 无需运动" << endl; return true; }
    if (maxDelta > 180.0) { setLastError(label + "被拒绝: 单关节变化 >180°, 请减小步幅"); return false; }

    double velPerc = speed < 1 ? 1 : (speed > 100 ? 100 : speed);
    double accPerc = max(10.0, min(50.0, velPerc / 2));   // 加/减速/加加速度百分比随速度联动
    VectorXd tQ(6), oQ(6), v0 = VectorXd::Zero(6), a0 = VectorXd::Zero(6);
    for (int i = 0; i < 6; i++) { tQ(i) = target[i]; oQ(i) = origin[i]; }
    deque<double> traj;
    g_general_6s->move_joint_interp(tQ, oQ, v0, a0, 0.001, velPerc, accPerc, accPerc, accPerc, traj);
    // 运动库插补偶发空轨迹 (内部重试收敛失败时直接返回空) 时降速重试, 最多 3 次, 避免整条命令被拒
    for (int attempt = 0; traj.empty() && attempt < 3; attempt++) {
        velPerc = max(1.0, velPerc * 0.5);
        accPerc = max(5.0, accPerc * 0.5);
        cout << "[运动] " << label << " 插补为空, 降速重试(vel=" << velPerc << " acc=" << accPerc << ")" << endl;
        g_general_6s->move_joint_interp(tQ, oQ, v0, a0, 0.001, velPerc, accPerc, accPerc, accPerc, traj);
    }

    string why;
    if (!checkTraj(traj, origin, why)) { setLastError(label + "被拒绝: " + why); return false; }

    double peakStep = stretchTraj(traj, stepTarget, label);
    cout << "[运动] " << label << " 轨迹: 点数=" << (traj.size() / 6) << " 峰值单步=" << peakStep << "°/ms" << endl;

    setCurrentCmd(label);
    enqueueTraj(traj);   // 只进规划队列, 由实时线程搬进运动库 (避免跨线程并发读写 deque)
    int dur_ms = (int)(traj.size() / 6) + 10000;
    if (!waitQueueDone(dur_ms)) setLastError(label + "警告: 超时仍在运动中");
    for (int i = 0; i < 6; i++) g_last_end_q[i] = target[i];
    g_last_end_valid = true;
    setCurrentCmd("");
    cout << "[运动] " << label << " 完成" << endl;
    return true;
}

// 直线运动 (MoveL): 保持姿态(或给定的 yaw/pitch/roll), 沿基坐标系直线走到目标 XYZ。
// 安全检查沿用老师 plan_line_move 的四项思路 (起点跳变/单步/总变化/终点误差), 但单步超速不再直接拒绝:
// 运动库给出的轨迹若只是整体太快 (峰值关节速度 >0.05°/ms), 就按比例插入中间点拉伸时间后执行;
// 只有单步 >0.40°/ms (疑似逆解跳变) 才整条拒绝。姿态顺序与运动库一致: [yaw(Z), pitch(Y), roll(X)] (弧度)。
static bool executeMoveL(const double targetPose[6], bool has_rpy, double maxVel, const string& label) {
    if (!allFinite(targetPose)) { setLastError(label + "被拒绝: 目标含 NaN/Inf"); return false; }
    if (!ensurePowered()) return false;
    if (!waitIdle(30000)) { setLastError(label + "被拒绝: 前一条运动还没结束"); return false; }

    double originQ[6];
    getSnapshotJoints(originQ);
    double oXyz[3], oRpy[3];
    if (!calcToolPose(originQ, oXyz, oRpy)) { setLastError(label + "正运动学失败"); return false; }

    VectorXd c0(6), c1(6);
    c0 << oXyz[0], oXyz[1], oXyz[2], oRpy[0], oRpy[1], oRpy[2];
    c1 << targetPose[0], targetPose[1], targetPose[2],
          has_rpy ? targetPose[3] : oRpy[0],
          has_rpy ? targetPose[4] : oRpy[1],
          has_rpy ? targetPose[5] : oRpy[2];
    VectorXd q0(6);
    for (int i = 0; i < 6; i++) q0(i) = originQ[i];

    double vel = maxVel < 1 ? 1 : maxVel;
    deque<double> traj;
    g_general_6s->move_line_interp(c1, c0, q0, 0.0, 0.0, 0.001, vel, vel * 9, vel * 9, vel * 2, traj);

    // ---- 老师四项安全检查 ----
    if (traj.empty() || traj.size() % 6 != 0) {
        setLastError(label + "被拒绝: 轨迹为空(目标可能不可达/超工作空间, 或腕部奇异5轴≈0)。可先用 MoveJ 靠近再试");
        return false;
    }
    size_t n = traj.size() / 6;
    double maxJump0 = 0, maxStep = 0, maxDev = 0;
    for (size_t k = 0; k < n; k++) {
        for (int j = 0; j < 6; j++) {
            double v = traj[k * 6 + j];
            if (!std::isfinite(v)) { setLastError(label + "被拒绝: 轨迹含 NaN/Inf"); return false; }
            maxDev = max(maxDev, fabs(v - originQ[j]));
            if (k == 0) maxJump0 = max(maxJump0, fabs(v - originQ[j]));
            else maxStep = max(maxStep, fabs(v - traj[(k - 1) * 6 + j]));
        }
    }
    VectorXd qe(6);
    for (int j = 0; j < 6; j++) qe(j) = traj[(n - 1) * 6 + j];
    MatrixXd Te;
    g_general_6s->calc_forward_kin(qe, Te);
    double perr = sqrt(pow(Te(0, 3) - c1(0), 2) + pow(Te(1, 3) - c1(1), 2) + pow(Te(2, 3) - c1(2), 2));
    cout << "[运动] " << label << " 检查: 点数=" << n << " 跳变=" << maxJump0
         << "° 单步=" << maxStep << "°/ms 最大变化=" << maxDev << "° 终点误差=" << perr << "m" << endl;

    char msg[256];
    if (maxJump0 > 1.0) {
        snprintf(msg, sizeof(msg), "%s被拒绝: 轨迹起点跳变 %.3f° (>1°)", label.c_str(), maxJump0);
        setLastError(msg); return false;
    }
    // 单步处理: >0.40°/ms 多半是逆解跳变, 直接拒绝; 只是整体太快 (>0.05) 就插入中间点拉伸时间, 不再整条拒绝
    const double STEP_TARGET = 0.05;  // 拉伸后的峰值关节速度目标 (°/ms = 50°/s)
    const double STEP_JUMP = 0.40;    // 逆解跳变判定线 (°/ms)
    if (maxStep > STEP_JUMP) {
        snprintf(msg, sizeof(msg), "%s被拒绝: 单步变化 %.3f°/ms 过大(>0.40), 疑似逆解跳变。请先用 MoveJ 靠近目标或换一个目标点", label.c_str(), maxStep);
        setLastError(msg); return false;
    }
    stretchTraj(traj, STEP_TARGET, label);
    n = traj.size() / 6;
    if (maxDev > 60.0)   { setLastError(label + "被拒绝: 关节总变化 >60° (直线走太远, 请分步或先 MoveJ 中转)"); return false; }
    if (perr > 0.002)    { setLastError(label + "被拒绝: 终点位置误差 >2mm (目标可能不可达)"); return false; }

    setCurrentCmd(label);
    enqueueTraj(traj);   // 只进规划队列, 由实时线程搬进运动库 (避免跨线程并发读写 deque)
    if (!waitQueueDone((int)(n + 10000))) setLastError(label + "警告: 超时仍在运动中");
    for (int j = 0; j < 6; j++) g_last_end_q[j] = traj[(n - 1) * 6 + j];
    g_last_end_valid = true;
    setCurrentCmd("");
    cout << "[运动] " << label << " 完成" << endl;
    return true;
}

// ==================== 末端相机识别与吸盘抓放 ====================
// 识别只在规划线程执行：HTTP 线程只下发命令，避免相机取图阻塞页面统计，也不绕过现有轨迹安全检查。
static void publishVisionResult(const VisionResult& r, double rel_dx, double rel_dy) {
    g_vision_ready.store(visionDetector().ready());
    g_vision_calibrated.store(visionDetector().calibrated());
    g_vision_ok.store(r.ok);
    g_vision_shape.store(r.shape);
    g_vision_pu.store(r.pu);
    g_vision_pv.store(r.pv);
    g_vision_dx.store(rel_dx);
    g_vision_dy.store(rel_dy);
    g_vision_radius.store(r.radius);
    char text[512];
    if (r.ok && visionDetector().calibrated()) {
        snprintf(text, sizeof(text), "识别成功: %s, 中心像素 (%.0f, %.0f), 目标TCP (%.3f, %.3f)m, 相对当前XY (%+.1f, %+.1f)mm",
                 VisionDetector::shapeName(r.shape), r.pu, r.pv, r.target_x, r.target_y, rel_dx * 1000.0, rel_dy * 1000.0);
    } else if (r.ok) {
        snprintf(text, sizeof(text), "识别成功: %s, 中心像素 (%.0f, %.0f); 未标定，只能显示像素，不能自动对中",
                 VisionDetector::shapeName(r.shape), r.pu, r.pv);
    } else {
        snprintf(text, sizeof(text), "识别失败: %s", r.error.c_str());
    }
    setVisionText(text);
}

static bool runVisionDetect(int desired_shape, VisionResult& out, const char* label) {
    setCurrentCmd(label);
    bool ready = visionDetector().init();
    g_vision_ready.store(ready);
    g_vision_calibrated.store(visionDetector().calibrated());
    if (!ready) {
        out = VisionResult();
        out.error = visionDetector().lastError();
        if (out.error.empty()) out.error = "相机未就绪";
        publishVisionResult(out, 0.0, 0.0);
        setLastError(string(label) + "失败: " + out.error);
        setCurrentCmd("");
        return false;
    }
    bool ok = visionDetector().detect(desired_shape, out);
    double rel_dx = 0.0, rel_dy = 0.0;
    if (ok && visionDetector().calibrated() && std::isfinite(out.target_x) && std::isfinite(out.target_y)) {
        double q[6], xyz[3], rpy[3];
        getSnapshotJoints(q);
        if (calcToolPose(q, xyz, rpy)) {
            if (g_demo_mode.load()) {
                // 演示假检测没有真实标定平面：把像素偏差直接当作当前TCP附近的小XY偏移，
                // 这样任意非奇异起点都能真实走通“识别→对中→抓放”链路；真实模式不走此分支。
                rel_dx = (out.pv - 300.0) * 0.00019;
                rel_dy = -(out.pu - 400.0) * 0.00019;
                out.target_x = xyz[0] + rel_dx;
                out.target_y = xyz[1] + rel_dy;
            } else {
                rel_dx = out.target_x - xyz[0];
                rel_dy = out.target_y - xyz[1];
            }
            out.dx = rel_dx;
            out.dy = rel_dy;
        }
    }
    publishVisionResult(out, rel_dx, rel_dy);
    if (!ok) {
        setLastError(string(label) + "失败: " + out.error);
        setCurrentCmd("");
        return false;
    }
    cout << "[相机] " << VisionDetector::shapeName(out.shape)
         << " pu=" << out.pu << " pv=" << out.pv
         << " target=(" << out.target_x << "," << out.target_y << ")"
         << " rel_mm=(" << rel_dx * 1000.0 << "," << rel_dy * 1000.0 << ")" << endl;
    return true;
}

static bool movePoseDelta(double dx, double dy, double dz, double speed, const std::string& label) {
    double q[6], xyz[3], rpy[3];
    getSnapshotJoints(q);
    if (!calcToolPose(q, xyz, rpy)) {
        setLastError(label + "正运动学失败");
        return false;
    }
    double pose[6] = {xyz[0] + dx, xyz[1] + dy, xyz[2] + dz, rpy[0], rpy[1], rpy[2]};
    return executeMoveL(pose, true, speed, label);
}

static bool sleepCancellableMs(int total_ms) {
    for (int waited = 0; waited < total_ms; waited += 100) {
        if (g_cancel_seq.load()) return false;
        usleep(100000);
    }
    return !g_cancel_seq.load();
}

static bool executeVisionCenter(int desired_shape, double speed, const char* label) {
    if (!ensurePowered()) return false;
    VisionResult det;
    if (!runVisionDetect(desired_shape, det, label)) return false;
    if (!visionDetector().calibrated() || !std::isfinite(det.target_x) || !std::isfinite(det.target_y)) {
        setLastError("视觉对中被拒绝: 尚未完成单应性标定（vision_calib.txt），只能显示像素中心");
        return false;
    }
    double dist = sqrt(det.dx * det.dx + det.dy * det.dy);
    if (dist > 0.35) {
        char msg[256];
        snprintf(msg, sizeof(msg), "视觉对中被拒绝: 计算位移 %.1fmm 超过 350mm，请检查标定或物料位置", dist * 1000.0);
        setLastError(msg);
        return false;
    }
    if (dist < 0.0005) {
        cout << "[相机] 已在目标XY中心，无需移动" << endl;
        setCurrentCmd("");
        return true;
    }
    char buf[256];
    snprintf(buf, sizeof(buf), "%s: XY对中 (%+.1f, %+.1f)mm", label, det.dx * 1000.0, det.dy * 1000.0);
    return movePoseDelta(det.dx, det.dy, 0.0, speed, buf);
}

static bool suctionOnAndWait() {
    g_msc_out.store(0x04);  // Q4.0 保持吸气
    cout << "[视觉抓取] 吸盘吸合，等待真空建立..." << endl;
    bool ok = sleepCancellableMs(3000);
    if (!ok) g_msc_out.store(0);
    return ok;
}

static bool suctionReleaseAndWait() {
    g_msc_out.store(0x08);  // Q4.1 脉冲释放
    cout << "[视觉抓取] 吸盘释放脉冲..." << endl;
    bool ok = sleepCancellableMs(1000);
    if (g_msc_out.load() == 0x08) g_msc_out.store(0);
    return ok;
}

static bool executeVisionPick(const MotionCmd& cmd) {
    if (!ensurePowered()) return false;
    if (!waitIdle(30000)) { setLastError("视觉抓取被拒绝: 前一条运动还没结束"); return false; }
    if (!std::isfinite(cmd.descend_m) || cmd.descend_m <= 0.0 || cmd.descend_m > 0.15) {
        setLastError("视觉抓取被拒绝: 下探深度须为 1~150mm");
        return false;
    }

    // 放置点必须在动作开始前验证，避免已经吸起物料后才发现点位无效。
    bool has_place = cmd.place_index >= 0;
    TeachPoint place;
    if (has_place) {
        vector<TeachPoint> pts;
        { lock_guard<mutex> lk(g_teach_mutex); pts = g_teach_points; }
        if (cmd.place_index >= (int)pts.size()) {
            setLastError("视觉抓取被拒绝: 放置示教点下标不存在");
            return false;
        }
        place = pts[(size_t)cmd.place_index];
    }

    double speed = cmd.speed < 1 ? 1 : cmd.speed;
    if (speed > 30.0) {
        cout << "[视觉抓取] 速度 " << speed << " 超过第一版安全上限 30，已限速" << endl;
        speed = 30.0;
    }

    if (!executeVisionCenter(cmd.vision_shape, speed, "视觉抓取")) return false;

    if (!movePoseDelta(0.0, 0.0, -cmd.descend_m, speed, "视觉抓取: 下探拾取")) return false;
    setCurrentCmd("视觉抓取: 吸盘吸合");
    if (!suctionOnAndWait()) {
        setLastError("视觉抓取已取消: 吸合等待被停止");
        return false;
    }
    cout << "[视觉抓取] 吸合完成，抬升" << endl;
    if (!movePoseDelta(0.0, 0.0, cmd.descend_m, speed, "视觉抓取: 拾取后抬升")) return false;

    if (has_place) {
        std::string move_label = "视觉抓放: 移动到放置点 " + place.name;
        bool moved = (place.kind == 1)
                         ? executeMoveL(place.pose, true, speed, move_label)
                         : executeMoveJ(place.pose, speed, move_label, 0.05);
        if (!moved) return false;
        if (!movePoseDelta(0.0, 0.0, -cmd.descend_m, speed, "视觉抓放: 下探放置")) return false;
        setCurrentCmd("视觉抓放: 吸盘释放");
        if (!suctionReleaseAndWait()) {
            setLastError("视觉抓放已取消: 释放等待被停止");
            return false;
        }
        if (!movePoseDelta(0.0, 0.0, cmd.descend_m, speed, "视觉抓放: 放置后抬升")) return false;
    }

    setCurrentCmd("");
    cout << "[视觉抓取] 流程完成" << endl;
    return true;
}

// 规划线程主循环: 按队列顺序逐条执行; 回放途中可被 /stop 取消
void motion_thread() {
    while (true) {
        MotionCmd cmd;
        {
            unique_lock<mutex> lk(g_cmd_mutex);
            g_cmd_cv.wait(lk, [] { return !g_cmd_queue.empty(); });
            cmd = g_cmd_queue.front();
            g_cmd_queue.pop_front();
        }
        g_motion_busy.store(true);
        setLastError("");
        if (cmd.type != MT_PLAY) g_cancel_seq.store(false);

        char buf[256];
        switch (cmd.type) {
            case MT_HOME: {
                // 机械零位目标 = 示教器实测零位在本坐标系的关节角 [0,0,90,0,-90,0]
                // (FK 验证: 姿态与示教器读数 yaw-90/pitch0/roll-180 完全一致; 全0是蜡烛标定位, 不是机械零位)
                double home[6] = {0, 0, 90, 0, -90, 0};
                executeMoveJ(home, cmd.speed > 0 ? cmd.speed : 30, "回到机械零位");
                break;
            }
            case MT_CANDLE: {
                // 蜡烛位 = 六关节全 0° (编码器零点标定参考位, 不是机械零位)
                double candle[6] = {0, 0, 0, 0, 0, 0};
                executeMoveJ(candle, cmd.speed > 0 ? cmd.speed : 30, "回到蜡烛位");
                break;
            }
            case MT_MOVEJ:
                executeMoveJ(cmd.v, cmd.speed, "MoveJ 关节运动");
                break;
            case MT_MOVEL:
                executeMoveL(cmd.v, cmd.has_rpy, cmd.speed > 0 ? cmd.speed : 50, "MoveL 直线运动");
                break;
            case CMD_JOG: {
                double cur[6], tgt[6];
                getSnapshotJoints(cur);
                for (int i = 0; i < 6; i++) tgt[i] = cur[i];
                if (cmd.joint >= 1 && cmd.joint <= 6) {
                    tgt[cmd.joint - 1] += cmd.v[0];
                    snprintf(buf, sizeof(buf), "Jog 关节%d %+0.3f°", cmd.joint, cmd.v[0]);
                    executeMoveJ(tgt, cmd.speed > 0 ? cmd.speed : 20, buf);
                } else setLastError("Jog 被拒绝: 关节号须为 1~6");
                break;
            }
            case CMD_CARTJOG: {
                // 笛卡尔步进: 基坐标系下 XYZ 平移 (米) 或姿态角增量 (弧度, v[3..5]=yaw/pitch/roll 增量), 走 MoveL 全部安全检查
                double cur[6], xyz[3], rpy[3];
                getSnapshotJoints(cur);
                if (!calcToolPose(cur, xyz, rpy)) { setLastError("笛卡尔步进正运动学失败"); break; }
                double pose[6] = {xyz[0] + cmd.v[0], xyz[1] + cmd.v[1], xyz[2] + cmd.v[2],
                                  rpy[0] + cmd.v[3], rpy[1] + cmd.v[4], rpy[2] + cmd.v[5]};
                snprintf(buf, sizeof(buf), "笛卡尔步进 %+.1f %+.1f %+.1f mm / 姿态 %+.1f %+.1f %+.1f°",
                         cmd.v[0] * 1000, cmd.v[1] * 1000, cmd.v[2] * 1000,
                         cmd.v[3] * 180 / M_PI, cmd.v[4] * 180 / M_PI, cmd.v[5] * 180 / M_PI);
                executeMoveL(pose, true, cmd.speed > 0 ? cmd.speed : 50, buf);
                break;
            }
            case MT_VISION_DETECT: {
                VisionResult det;
                runVisionDetect(cmd.vision_shape, det, "相机识别");
                break;
            }
            case MT_VISION_CENTER:
                executeVisionCenter(cmd.vision_shape, cmd.speed > 0 ? cmd.speed : 30, "视觉对中");
                break;
            case MT_VISION_PICK:
                executeVisionPick(cmd);
                break;
            case MT_PLAY: {
                // 示教回放: 从当前位置直接依次到每个示教点 (点间不回零位)。
                // 连续性保护: 每段到达后等实际反馈进入目标 2° 内再规划下一段, 超时就停并报错, 防止起点快照异常时跳位。
                // 回放限速: 速度上限 30 (MoveJ % / MoveL 参数), MoveJ 峰值关节速度拉伸到 ≤0.05°/ms。
                vector<TeachPoint> pts;
                { lock_guard<mutex> lk(g_teach_mutex); pts = g_teach_points; }
                if (pts.empty()) { setLastError("回放被拒绝: 还没有示教点, 先记录"); break; }
                cout << "[示教] 开始回放 " << pts.size() << " 个点" << endl;
                double expectQ[6] = {0, 0, 0, 0, 0, 0};
                bool haveExpect = false;
                char msg2[256];
                for (size_t i = 0; i < pts.size(); i++) {
                    if (g_cancel_seq.load()) { setLastError("回放已取消"); break; }
                    if (haveExpect) {
                        bool settled = false;
                        double snap[6];
                        double dev = 0;
                        for (int w = 0; w < 30; w++) {
                            getSnapshotJoints(snap);
                            dev = 0;
                            for (int j = 0; j < 6; j++) dev = max(dev, fabs(snap[j] - expectQ[j]));
                            if (dev < 2.0) { settled = true; break; }
                            usleep(100000);
                        }
                        if (!settled) {
                            snprintf(msg2, sizeof(msg2), "示教回放已停止: 机器人未到达上一示教点 (最大偏差 %.1f°), 请检查是否被遮挡/跟踪误差过大", dev);
                            setLastError(msg2);
                            break;
                        }
                    }
                    snprintf(buf, sizeof(buf), "示教回放 %d/%d: %s", (int)i + 1, (int)pts.size(), pts[i].name.c_str());
                    double spd = pts[i].speed;
                    double capped = spd < 1 ? 1 : (spd > 30 ? 30 : spd);
                    if (capped != spd)
                        cout << "[示教] " << pts[i].name << " 记录速度 " << spd << " 超过回放上限 30, 已限速" << endl;
                    bool ok = (pts[i].kind == 1)
                        ? executeMoveL(pts[i].pose, true, capped, buf)
                        : executeMoveJ(pts[i].pose, capped, buf, 0.05);
                    if (!ok) break;   // 任一点被安全检查拒绝就停, 不继续往下硬走
                    if (g_last_end_valid) {
                        for (int j = 0; j < 6; j++) expectQ[j] = g_last_end_q[j];
                        haveExpect = true;
                    }
                }
                setCurrentCmd("");
                break;
            }
            case MT_STOP: {
                { lock_guard<mutex> lk(g_pending_mutex); g_pending_traj.clear(); }
                g_stop_requested.store(true);   // 实时线程在下一周期清空运动库队列 (只有它碰那个 deque)
                { lock_guard<mutex> lk(g_cmd_mutex); g_cmd_queue.clear(); }
                g_cancel_seq.store(true);
                setCurrentCmd("已停止");
                cout << "[运动] STOP: 运动队列已清空" << endl;
                break;
            }
            case MT_IO_PULSE: {
                // IO 脉冲在规划线程计时 (HTTP 线程不能睡 1 秒等自己): 置位 -> 等 1 秒 -> 清零
                g_msc_out.store(cmd.io_byte);
                cout << "[IO] 脉冲输出 0x" << hex << cmd.io_byte << dec << endl;
                usleep(1000000);
                if (g_msc_out.load() == cmd.io_byte) g_msc_out.store(0);
                break;
            }
        }
        g_motion_busy.store(false);
        if (cmd.type == MT_STOP) setCurrentCmd("");
    }
}

// ==================== 小型 JSON 工具 (不引入第三方 JSON 库, 只够本接口用) ====================
static string jsonEscape(const string& s) {
    string out;
    for (size_t i = 0; i < s.size(); i++) {
        if (s[i] == '"' || s[i] == '\\') out += '\\';
        out += s[i];
    }
    return out;
}
static string stripSpaces(const string& s) {
    string o;
    for (size_t i = 0; i < s.size(); i++) if (s[i] != ' ' && s[i] != '\t' && s[i] != '\n' && s[i] != '\r') o += s[i];
    return o;
}
static bool jsonGetDouble(const string& body, const char* key, double& out) {
    string pat = string("\"") + key + "\"";
    size_t p = body.find(pat);
    if (p == string::npos) return false;
    p = body.find(':', p + pat.size());
    if (p == string::npos) return false;
    char* end = nullptr;
    out = strtod(body.c_str() + p + 1, &end);
    return end != body.c_str() + p + 1;
}
static bool jsonGetArray(const string& body, const char* key, double out[], int maxn) {
    string pat = string("\"") + key + "\"";
    size_t p = body.find(pat);
    if (p == string::npos) return false;
    p = body.find('[', p);
    if (p == string::npos) return false;
    int n = 0;
    const char* s = body.c_str() + p + 1;
    while (*s && *s != ']' && n < maxn) {
        char* end = nullptr;
        double v = strtod(s, &end);
        if (end == s) { s++; continue; }
        out[n++] = v;
        s = end;
        while (*s == ' ' || *s == ',') s++;
    }
    return n == maxn;
}
static bool jsonGetString(const string& body, const char* key, string& out) {
    string pat = string("\"") + key + "\"";
    size_t p = body.find(pat);
    if (p == string::npos) return false;
    p = body.find(':', p + pat.size());
    if (p == string::npos) return false;
    p = body.find('"', p);
    if (p == string::npos) return false;
    size_t q = body.find('"', p + 1);
    if (q == string::npos) return false;
    out = body.substr(p + 1, q - p - 1);
    return true;
}
static string okJson(const string& msg) {
    return string("{\"ok\":true,\"status\":\"") + jsonEscape(msg) + "\"}";
}
static string errJson(const string& msg) {
    return string("{\"ok\":false,\"error\":\"") + jsonEscape(msg) + "\"}";
}
static int parseVisionShape(const string& s) {
    if (s == "circle") return VISION_SHAPE_CIRCLE;
    if (s == "rect" || s == "square") return VISION_SHAPE_RECT;
    if (s == "trapezoid" || s == "ladder") return VISION_SHAPE_TRAPEZOID;
    return VISION_SHAPE_ANY;
}

// ==================== HTTP 服务 ====================
void http_server_thread() {
    httplib::Server svr;
    svr.set_post_routing_handler([](const httplib::Request&, httplib::Response& res) {
        res.set_header("Access-Control-Allow-Origin", "*");
        res.set_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
        res.set_header("Access-Control-Allow-Headers", "Content-Type");
        // 禁止浏览器缓存页面/脚本: 曾出现新 index.html + 旧 app.js 混跑, 导致蜡烛位按钮无绑定、Jog切换无效
        res.set_header("Cache-Control", "no-store, no-cache, must-revalidate");
        res.set_header("Pragma", "no-cache");
    });

    // GET /status: 状态全量 (前端每 100ms 轮询)
    svr.Get("/status", [](const httplib::Request&, httplib::Response& res) {
        RobotStatus s;
        { lock_guard<mutex> lock(g_status_mutex); s = g_robot_status; }
        char json[2048];
        snprintf(json, sizeof(json),
            "{\"joints\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f],"
            "\"tool_xyz\":[%.4f,%.4f,%.4f],\"tool_rpy\":[%.4f,%.4f,%.4f],"
            "\"powered\":%s,\"moving\":%s,\"busy\":%s,\"demo\":%s,"
            "\"msc_out\":%d,\"teach_count\":%d,"
            "\"vision_ready\":%s,\"vision_calibrated\":%s,\"vision_ok\":%s,\"vision_shape\":%d,"
            "\"vision_pu\":%.1f,\"vision_pv\":%.1f,\"vision_dx\":%.4f,\"vision_dy\":%.4f,\"vision_radius\":%.1f,"
            "\"vision_text\":\"%s\","
            "\"current_cmd\":\"%s\",\"last_error\":\"%s\"}",
            s.joint_angles[0], s.joint_angles[1], s.joint_angles[2],
            s.joint_angles[3], s.joint_angles[4], s.joint_angles[5],
            s.tool_position[0], s.tool_position[1], s.tool_position[2],
            s.tool_rpy[0], s.tool_rpy[1], s.tool_rpy[2],
            s.is_powered ? "true" : "false", s.is_moving ? "true" : "false",
            s.busy ? "true" : "false", s.is_demo ? "true" : "false",
            s.msc_out, s.teach_count,
            s.vision_ready ? "true" : "false", s.vision_calibrated ? "true" : "false",
            s.vision_ok ? "true" : "false", s.vision_shape,
            s.vision_pu, s.vision_pv, s.vision_dx, s.vision_dy, s.vision_radius,
            jsonEscape(s.vision_text).c_str(),
            jsonEscape(s.current_cmd).c_str(), jsonEscape(s.last_error).c_str());
        res.set_content(json, "application/json");
    });

    // POST /power {"on":true/false}
    svr.Post("/power", [](const httplib::Request& req, httplib::Response& res) {
        string compact = stripSpaces(req.body);
        bool on = compact.find("\"on\":true") != string::npos;
        if (on) NeedPowerOn.store(true); else NeedPowerOff.store(true);
        res.set_content(okJson(on ? "上电请求已发送" : "下电请求已发送"), "application/json");
    });

    // POST /home {"speed":30} 回到机械零位 (示教器实测零位, 本站关节角 [0,0,90,0,-90,0], MoveJ)
    svr.Post("/home", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_HOME;
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("回机械零位命令已下发"), "application/json");
    });

    // POST /candle {"speed":30} 回到蜡烛位 (六关节全 0°, MoveJ; 编码器标定参考位, 不是机械零位)
    svr.Post("/candle", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_CANDLE;
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("回蜡烛位命令已下发"), "application/json");
    });

    // POST /movej {"joints":[6个度数],"speed":50}
    svr.Post("/movej", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_MOVEJ;
        if (!jsonGetArray(req.body, "joints", c.v, 6)) {
            res.set_content(errJson("参数错误: 需要 joints 数组(6个数字)"), "application/json"); return;
        }
        double sp = 50; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("MoveJ 命令已下发"), "application/json");
    });

    // POST /movel {"x":..,"y":..,"z":..,"yaw":..,"pitch":..,"roll":..,"speed":50}
    // 坐标单位: 米, 姿态: 弧度, 顺序 [yaw(Z), pitch(Y), roll(X)] 与运动库一致。姿态不给 = 保持当前姿态。前端已把 mm/° 换算好。
    // 兼容旧字段 rx/ry/rz: rx 按 yaw、ry 按 pitch、rz 按 roll 解释。
    svr.Post("/movel", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_MOVEL;
        double dummy;
        if (!jsonGetDouble(req.body, "x", c.v[0]) || !jsonGetDouble(req.body, "y", c.v[1]) ||
            !jsonGetDouble(req.body, "z", c.v[2])) {
            res.set_content(errJson("参数错误: 需要 x y z (米)"), "application/json"); return;
        }
        c.has_rpy = jsonGetDouble(req.body, "yaw", c.v[3]);
        if (c.has_rpy) {
            jsonGetDouble(req.body, "pitch", c.v[4]);
            jsonGetDouble(req.body, "roll", c.v[5]);
        } else {  // 兼容旧字段 rx/ry/rz (=yaw/pitch/roll)
            c.has_rpy = jsonGetDouble(req.body, "rx", c.v[3]);
            if (c.has_rpy) {
                jsonGetDouble(req.body, "ry", c.v[4]);
                jsonGetDouble(req.body, "rz", c.v[5]);
            }
        }
        double sp = 50; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("MoveL 命令已下发 (注意大距离移动可能被安全检查拒绝)"), "application/json");
    });

    // POST /jog {"joint":1,"delta":5,"speed":20} 单关节步进 (正负号在 delta 里)
    svr.Post("/jog", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = CMD_JOG;
        double j = 0, d = 0;
        if (!jsonGetDouble(req.body, "joint", j) || !jsonGetDouble(req.body, "delta", d)) {
            res.set_content(errJson("参数错误: 需要 joint(1~6) 和 delta(度)"), "application/json"); return;
        }
        c.joint = (int)j; c.v[0] = d;
        double sp = 20; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("Jog 命令已下发"), "application/json");
    });

    // POST /cartjog {"axis":"x","delta":10,"speed":50} 笛卡尔步进: 基坐标系单轴小步, 其余轴保持
    // axis: x/y/z 时 delta 单位 mm; axis: yaw/pitch/roll 时 delta 单位 度 (这里换算)
    // 服务端限幅: 平移 ≤100mm, 旋转 ≤30°, 防误发大步
    svr.Post("/cartjog", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = CMD_CARTJOG;
        string axis;
        double d = 0;
        if (!jsonGetString(req.body, "axis", axis) || !jsonGetDouble(req.body, "delta", d)) {
            res.set_content(errJson("参数错误: 需要 axis 和 delta"), "application/json"); return;
        }
        int idx = (axis == "x") ? 0 : (axis == "y") ? 1 : (axis == "z") ? 2
                : (axis == "yaw") ? 3 : (axis == "pitch") ? 4 : (axis == "roll") ? 5 : -1;
        if (idx < 0) { res.set_content(errJson("参数错误: axis 须为 x/y/z/yaw/pitch/roll"), "application/json"); return; }
        if (idx < 3) {
            if (fabs(d) > 100.0) { res.set_content(errJson("笛卡尔步进被拒绝: 平移单步限 100mm"), "application/json"); return; }
            c.v[idx] = d / 1000.0;
        } else {
            if (fabs(d) > 30.0) { res.set_content(errJson("笛卡尔步进被拒绝: 旋转单步限 30°"), "application/json"); return; }
            c.v[idx] = d * M_PI / 180.0;
        }
        double sp = 50; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("笛卡尔步进命令已下发"), "application/json");
    });

    // POST /vision/detect {"shape":"any|circle|rect|trapezoid"} 只识别，不运动
    svr.Post("/vision/detect", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_VISION_DETECT;
        string shapeStr = "any"; jsonGetString(req.body, "shape", shapeStr);
        c.vision_shape = parseVisionShape(shapeStr);
        enqueueCmd(c);
        res.set_content(okJson("相机识别命令已下发，结果看状态卡"), "application/json");
    });

    // POST /vision/center {"shape":"any|...","speed":30} 识别并做一次XY对中
    svr.Post("/vision/center", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_VISION_CENTER;
        string shapeStr = "any"; jsonGetString(req.body, "shape", shapeStr);
        c.vision_shape = parseVisionShape(shapeStr);
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        enqueueCmd(c);
        res.set_content(okJson("视觉对中命令已下发"), "application/json");
    });

    // POST /vision/pick {"shape":"any|...","speed":30,"descend_mm":65,"place_index":-1}
    // place_index 为示教点下标（放置点应记录在悬停高度），-1 表示只拾取抬升不放置
    svr.Post("/vision/pick", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_VISION_PICK;
        string shapeStr = "any"; jsonGetString(req.body, "shape", shapeStr);
        c.vision_shape = parseVisionShape(shapeStr);
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        double dm = 65; if (jsonGetDouble(req.body, "descend_mm", dm)) c.descend_m = dm / 1000.0;
        if (c.descend_m <= 0.0 || c.descend_m > 0.15) {
            res.set_content(errJson("参数错误: descend_mm 须为 1~150"), "application/json"); return;
        }
        double pidx = -1; if (jsonGetDouble(req.body, "place_index", pidx)) c.place_index = (int)pidx;
        if (c.place_index >= 0) {
            lock_guard<mutex> lk(g_teach_mutex);
            if (c.place_index >= (int)g_teach_points.size()) {
                res.set_content(errJson("参数错误: place_index 示教点不存在"), "application/json"); return;
            }
        }
        enqueueCmd(c);
        res.set_content(okJson(c.place_index >= 0 ? "视觉抓放命令已下发" : "视觉拾取命令已下发"), "application/json");
    });

    // POST /stop 停止当前运动并清空待执行队列 (示教回放也会被取消)
    svr.Post("/stop", [](const httplib::Request&, httplib::Response& res) {
        MotionCmd c; c.type = MT_STOP;
        enqueueCmd(c);
        g_cancel_seq.store(true);
        res.set_content(okJson("停止命令已下发"), "application/json");
    });

    // ---- 示教 ----
    // GET /teach 点列表
    svr.Get("/teach", [](const httplib::Request&, httplib::Response& res) {
        vector<TeachPoint> pts;
        { lock_guard<mutex> lock(g_teach_mutex); pts = g_teach_points; }
        string json = "{\"points\":[";
        char line[512];
        for (size_t i = 0; i < pts.size(); i++) {
            snprintf(line, sizeof(line),
                "%s{\"name\":\"%s\",\"kind\":%d,\"speed\":%.2f,\"pose\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f]}",
                i ? "," : "", jsonEscape(pts[i].name).c_str(), pts[i].kind, pts[i].speed,
                pts[i].pose[0], pts[i].pose[1], pts[i].pose[2], pts[i].pose[3], pts[i].pose[4], pts[i].pose[5]);
            json += line;
        }
        json += "]}";
        res.set_content(json, "application/json");
    });

    // POST /teach/record {"name":"A点","kind":"movej"|"movel","speed":30} 记录当前位姿
    svr.Post("/teach/record", [](const httplib::Request& req, httplib::Response& res) {
        TeachPoint tp;
        string kindStr = "movej";
        jsonGetString(req.body, "kind", kindStr);
        jsonGetString(req.body, "name", tp.name);
        if (tp.name.empty()) {
            char nb[32]; snprintf(nb, sizeof(nb), "P%d", (int)g_teach_points.size() + 1); tp.name = nb;
        }
        // 名字里不许有会破坏落盘格式的字符
        for (size_t i = 0; i < tp.name.size(); i++)
            if (tp.name[i] == '|' || tp.name[i] == '\n') tp.name[i] = '_';
        double sp = (kindStr == "movel") ? 50 : 30;
        jsonGetDouble(req.body, "speed", sp);
        tp.speed = sp;
        double q[6];
        getSnapshotJoints(q);
        if (kindStr == "movel") {
            tp.kind = 1;
            double xyz[3], rpy[3];
            calcToolPose(q, xyz, rpy);
            tp.pose[0] = xyz[0]; tp.pose[1] = xyz[1]; tp.pose[2] = xyz[2];
            tp.pose[3] = rpy[0]; tp.pose[4] = rpy[1]; tp.pose[5] = rpy[2];
        } else {
            tp.kind = 0;
            for (int i = 0; i < 6; i++) tp.pose[i] = q[i];
        }
        { lock_guard<mutex> lock(g_teach_mutex); g_teach_points.push_back(tp); }
        g_teach_count.store((int)g_teach_points.size());
        saveTeachPoints();
        cout << "[示教] 已记录: " << tp.name << endl;
        res.set_content(okJson("已记录示教点: " + tp.name), "application/json");
    });

    // POST /teach/delete {"index":0}
    svr.Post("/teach/delete", [](const httplib::Request& req, httplib::Response& res) {
        double idx = -1;
        if (!jsonGetDouble(req.body, "index", idx)) {
            res.set_content(errJson("参数错误: 需要 index"), "application/json"); return;
        }
        bool ok = false;
        { lock_guard<mutex> lock(g_teach_mutex);
          if (idx >= 0 && idx < (double)g_teach_points.size()) {
              g_teach_points.erase(g_teach_points.begin() + (int)idx); ok = true; } }
        if (!ok) { res.set_content(errJson("下标越界"), "application/json"); return; }
        g_teach_count.store((int)g_teach_points.size());
        saveTeachPoints();
        res.set_content(okJson("已删除"), "application/json");
    });

    // POST /teach/clear 清空全部示教点
    svr.Post("/teach/clear", [](const httplib::Request&, httplib::Response& res) {
        { lock_guard<mutex> lock(g_teach_mutex); g_teach_points.clear(); }
        g_teach_count.store(0);
        saveTeachPoints();
        res.set_content(okJson("已清空全部示教点"), "application/json");
    });

    // POST /teach/play 按顺序执行全部示教点 (movel/movej 混合, 途中可 /stop 取消)
    svr.Post("/teach/play", [](const httplib::Request&, httplib::Response& res) {
        MotionCmd c; c.type = MT_PLAY;
        enqueueCmd(c);
        res.set_content(okJson("示教回放已开始"), "application/json");
    });

    // ---- IO (MSC 数字输出) ----
    // POST /io {"byte":4} 直接置位保持; 或 {"action":"install_tool"} 等语义动作(脉冲类经规划线程计时)
    // 位定义(实验三): 0x01=Q1.0装工具(脉冲) 0x02=Q1.1卸工具(脉冲) 0x04=Q4.0吸气(保持) 0x08=Q4.1关吸气(脉冲)
    svr.Post("/io", [](const httplib::Request& req, httplib::Response& res) {
        string action;
        if (jsonGetString(req.body, "action", action)) {
            MotionCmd c; c.type = MT_IO_PULSE;
            if (action == "install_tool") c.io_byte = 0x01;
            else if (action == "unload_tool") c.io_byte = 0x02;
            else if (action == "suction_off") c.io_byte = 0x08;
            else if (action == "suction_on") { g_msc_out.store(0x04); res.set_content(okJson("吸气已打开(保持)"), "application/json"); return; }
            else if (action == "clear") { g_msc_out.store(0); res.set_content(okJson("IO 已清零"), "application/json"); return; }
            else { res.set_content(errJson("未知 action: " + action), "application/json"); return; }
            enqueueCmd(c);
            res.set_content(okJson("IO 脉冲已下发: " + action), "application/json");
            return;
        }
        double b = 0;
        if (jsonGetDouble(req.body, "byte", b)) {
            g_msc_out.store((int)b & 0xFF);
            res.set_content(okJson("MSC 输出字节已设为该值"), "application/json");
            return;
        }
        res.set_content(errJson("参数错误: 需要 byte 或 action"), "application/json");
    });

    // 静态文件 (必须在 API 路由之后挂载); 访问 / 跳转到 web/index.html
    cout << "[HTTP] 静态文件目录: ./web/" << endl;
    svr.set_mount_point("/", "./web");
    svr.Get("/", [](const httplib::Request&, httplib::Response& res) {
        res.set_redirect("/index.html");
    });

    cout << "[HTTP] Server starting on 0.0.0.0:8080 (外部可访问)" << endl;
    cout << "[HTTP] 本机访问: http://localhost:8080" << endl;
    cout << "[HTTP] 外部访问: http://<工控机IP>:8080" << endl;
    svr.listen("0.0.0.0", 8080);
}

// ==================== 主函数 ====================
int main(int argc, char* argv[]) {
    bool force_demo = false;
    for (int i = 1; i < argc; i++)
        if (string(argv[i]) == "--demo") force_demo = true;

    cout << "=== 机器人网页控制系统 v0.2 ===" << endl;

    // 1. 运动库 + 参数 (新臂标定值在这里统一设置; EtherCAT 线程和规划线程共用这一个对象)
    g_general_6s = new General_6S();
    setup_robot_params();

    // 2. 示教点读盘 (上次记录的点开机自动恢复)
    loadTeachPoints();

    // 3. EtherCAT: 失败就自动进演示模式 (网页照常能开, 关节是模拟动画)
    if (force_demo) {
        g_demo_mode.store(true);
        cout << "[演示] 已用 --demo 启动: 不连机械臂, 仅模拟" << endl;
    } else if (StartEC() != 0) {
        g_demo_mode.store(true);
        cout << "[WARN] EtherCAT 初始化失败, 自动回退到演示模式。真机请用 sudo 运行并检查配置!" << endl;
    }

    // 3b. 末端相机: 演示模式自动使用假检测；真实模式打开失败只禁用识别，不阻断机械臂控制。
    visionDetector().setDemoMode(g_demo_mode.load());
    visionDetector().loadCalibration("vision_calib.txt");
    {
        bool vision_ready = visionDetector().init();
        g_vision_ready.store(vision_ready);
        g_vision_calibrated.store(visionDetector().calibrated());
        if (vision_ready) {
            cout << "[相机] 已就绪, 标定状态: " << (visionDetector().calibrated() ? "已标定" : "未标定(只能识别像素)") << endl;
        } else {
            cout << "[相机] 未就绪: " << visionDetector().lastError() << endl;
        }
        publishStatus(false);
    }

    // 4. 实时线程 + 规划线程
    thread rt_thread(cyclic_task); rt_thread.detach();
    thread motion_thr(motion_thread); motion_thr.detach();

    // 5. HTTP 服务 (主线程阻塞在这里)
    http_server_thread();
    return 0;
}
