/*
 * v16 独立实验版。只从项目根目录使用配套实验网页，构建见同目录 README。
 * ---------------------------------------------------------------------------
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
#include <chrono>
#include <iomanip>
#include <sstream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <future>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <deque>
#include <vector>
#include <algorithm>
#include <cctype>
#include <utility>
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
atomic<bool> g_draw_ready(false);
atomic<int>  g_draw_strokes(0);
atomic<int>  g_draw_points(0);
atomic<int>  g_draw_gen_id(0);
struct DrawStrokePath {
    vector<pair<double, double> > pts;  // XY 点(米)
    bool join;                          // true=尖角续笔: 与上一子笔一起不抬笔
    DrawStrokePath() : join(false) {}
};
static vector<DrawStrokePath> g_draw_path;  // 绘画轨迹: 只在规划线程生成/读取
static mutex g_draw_mutex;

// 规划队列: 规划线程算出轨迹后先放这里 (带锁), 实时线程再搬进运动库队列。
// 为什么多这一层? 运动库队列是 std::deque, 规划线程一边 push_back、实时线程一边 pop_front
// 属于跨线程并发读写同一容器, 实测会出现元素丢失/错位 (关节对不齐、队列尾巴清不掉)。
// 多一層缓冲后, 运动库队列只有实时线程一个人碰 (搬入+消费), 彻底消除竞态。
static deque<double> g_pending_traj;
static mutex g_pending_mutex;
atomic<bool> g_stop_requested(false);   // /stop 标志: 实时线程在周期开头处理 (清运动库队列)
atomic<long> g_queue_remaining(0);
atomic<long> g_sample_counter(0);       // 实时线程已消费的轨迹样本总数，绘画监测同步用
static double g_last_end_q[6] = {0, 0, 0, 0, 0, 0};  // 规划线程用: 上一条成功运动的终点关节角 (回放连续性保护)
static bool g_last_end_valid = false;      // 待执行点总数 = 规划队列 + 运动库队列 (实时线程更新, 规划线程只读它等空闲)

void enqueueTraj(const deque<double>& traj) {
    lock_guard<mutex> lk(g_pending_mutex);
    if (g_cancel_seq.load()) return; // 计算期间收到停止，禁止旧轨迹重新入队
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
    long sample_count;              // 与关节反馈在同一次实时循环发布
    long long sample_us;            // 单调时钟，队列停止后仍能区分新反馈
    bool   is_powered;              // 上电状态
    bool   is_moving;               // 关节运动队列非空
    bool   is_demo;                 // 演示模式
    bool   ec_sampled;
    bool   ec_link;
    unsigned int ec_responding, ec_online_mask, ec_op_mask;
    int    actual_inc[6];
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
    bool   draw_ready;
    int    draw_strokes;
    int    draw_points;
    int    draw_gen_id;
    string draw_text;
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
void setDrawText(const string& msg) {
    lock_guard<mutex> lock(g_status_mutex);
    g_robot_status.draw_text = msg;
}

// 把运动库当前关节角 + 正运动学结果发布到共享状态 (实时线程调用)
static long long steadyUs() {
    return chrono::duration_cast<chrono::microseconds>(chrono::steady_clock::now().time_since_epoch()).count();
}

static bool drawBusReady(const RobotStatus& s);

// 与反馈快照共用 g_status_mutex。距离独立选择，预览只允许使用一次。
static long long g_check_revision = steadyUs();

void publishStatus(bool moving) {
    const long long stamp = steadyUs();
    double q[6];
    for (int i = 0; i < 6; i++) q[i] = g_general_6s->getActPositionAngle(i);
    VectorXd qv(6);
    for (int i = 0; i < 6; i++) qv(i) = q[i];
    MatrixXd T;
    g_general_6s->calc_forward_kin(qv, T);
    VectorXd c = g_general_6s->tr_2_MCS(T);   // x y z(米) + rpy(弧度)

    lock_guard<mutex> lock(g_status_mutex);
    if (g_robot_status.is_powered != PowerStatus.load() || g_robot_status.is_demo != g_demo_mode.load() ||
        stamp - g_robot_status.sample_us > 100000 || !drawBusReady(g_robot_status))
        ++g_check_revision;
    for (int i = 0; i < 6; i++) g_robot_status.joint_angles[i] = q[i];
    g_robot_status.sample_count = g_sample_counter.load();
    g_robot_status.sample_us = stamp;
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
    g_robot_status.draw_ready = g_draw_ready.load();
    g_robot_status.draw_strokes = g_draw_strokes.load();
    g_robot_status.draw_points = g_draw_points.load();
    g_robot_status.draw_gen_id = g_draw_gen_id.load();
    // vision_text/draw_text 只由规划线程在识别/生成完成后更新, 实时发布不覆盖它们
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
    ec_master_state_t ms = {};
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
    ec_slave_config_state_t s = {};
    ecrt_slave_config_state(sc[i], &s);
    if (s.operational == 1) flag[i] = 1;
    sc_state[i] = s;
}

// 只转发实时线程本轮采样值。上电状态机的 flag 会保留历史状态，不能用于显示。
static void publishBusStatus(const int actualInc[6]) {
    unsigned online = 0, op = 0;
    for (int i = 0; i < num_; ++i) {
        if (sc_state[i].online) online |= 1u << i;
        if (sc_state[i].online && sc_state[i].operational) op |= 1u << i;
    }
    lock_guard<mutex> lock(g_status_mutex);
    g_robot_status.ec_sampled = true;
    g_robot_status.ec_link = master_state.link_up;
    g_robot_status.ec_responding = master_state.slaves_responding;
    g_robot_status.ec_online_mask = online;
    g_robot_status.ec_op_mask = op;
    for (int j = 0; j < 6; ++j) g_robot_status.actual_inc[j] = actualInc[j];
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
                g_sample_counter.fetch_add(1);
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
        }
        if (cycle % 100 == 0) {    // 每 100ms 更新从站就绪标志 + 推进一步上电状态机
            check_master_state();
            for (int i = 0; i < 8; i++) check_slave_config_states(i);
            publishBusStatus(actualInc);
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
            g_sample_counter.fetch_add(1);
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
enum MotionType { MT_HOME, MT_CANDLE, MT_MOVEJ, MT_MOVEL, CMD_JOG, CMD_CARTJOG, MT_VISION_DETECT, MT_VISION_CENTER, MT_VISION_PICK, MT_DRAW_GENERATE, MT_DRAW, MT_PLAY, MT_STOP, MT_IO_PULSE,
                  MT_FK, MT_IK, MT_MOVEL_FROM_JOINTS, MT_MOVEJ_FROM_POSE };
struct Conversion {
    double values[6] = {};
    string error;
};
struct DrawHeightPt {
    double x;
    double y;
    double z;
    DrawHeightPt() : x(0.0), y(0.0), z(0.0) {}
    DrawHeightPt(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}
};
struct MotionCmd {
    shared_ptr<promise<Conversion> > preview;  // 只读预览的返回通道，不会发运动命令
    MotionType type;
    double v[6];        // movej: 目标关节角(度) / movel: x y z yaw pitch roll(米,弧度,顺序与运动库一致) / jog: v[0]=delta
    double speed;       // movej/jog: 速度百分比 1~100; movel: 直线速度参数(老师实验值 50)
    int    joint;       // jog 用: 关节号 1~6
    bool   has_rpy;     // movel 用: 是否给了目标姿态 (没给=保持当前姿态不变)
    int    io_byte;     // io pulse 用
    int    vision_shape; // 相机识别: VISION_SHAPE_ANY/CIRCLE/RECT/TRAPEZOID
    int    place_index;  // 视觉抓放放置点下标, -1=只抓起不放置
    double descend_m;    // 视觉抓取/放置下探深度 (米)
    string draw_input;   // 绘画生成用: 已保存到运行目录的上传图片文件名
    bool check_comp = false;  // 只对单次独立悬空请求生效
    char check_axis = 0;   // 0 表示普通绘画，'X' / 'Y' 表示单独确认的悬空往返
    double check_mm = 0;   // 由后端路由固定，网页不能任意指定距离
    long long check_revision = 0, check_queued_us = 0;
    double pen_down_z_m; // 绘画执行用: 笔尖接触纸面时的 TCP Z (米)
    double lift_m;       // 绘画执行用: 落笔后抬起高度 (米)
    bool   has_plane;    // 绘画执行用: 是否给出纸面平面 z=a*x+b*y+c (米)
    double plane_a;
    double plane_b;
    double plane_c;
    double press_m;      // 绘画执行用: 在接触高度之上再压低的深度 (米)
    vector<DrawHeightPt> draw_hpts;  // 绘画执行用: 实测纸面高度点(米), >=3 时做 IDW 高度修正
    MotionCmd() : type(MT_STOP), speed(30), joint(0), has_rpy(false), io_byte(0),
                  vision_shape(VISION_SHAPE_ANY), place_index(-1), descend_m(0.065),
                  pen_down_z_m(0.0), lift_m(0.015), has_plane(false),
                  plane_a(0.0), plane_b(0.0), plane_c(0.0), press_m(0.0012) {
        for (int i = 0; i < 6; i++) v[i] = 0;
    }
};
static deque<MotionCmd> g_cmd_queue;
static mutex g_cmd_mutex;
static condition_variable g_cmd_cv;
static bool g_check_active = false;  // g_cmd_mutex，包含尚未出队的诊断

static bool enqueueCmd(const MotionCmd& c, httplib::Response& res) {
    {
        lock_guard<mutex> lock(g_cmd_mutex);
        if (g_check_active || g_stop_requested.load()) {
            res.set_content(R"({"ok":false,"error":"正在悬空诊断或停止，未排队"})", "application/json");
            return false;
        }
        g_cmd_queue.push_back(c);
    }
    g_cmd_cv.notify_one();
    return true;
}

// 停止请求与绘画越限共用同一条清队列路径。只有实时线程操作运动库队列。
static void cancelPendingMotion() {
    lock_guard<mutex> commands(g_cmd_mutex);
    g_cancel_seq.store(true);
    if (!g_motion_busy.load()) g_check_active = false;
    g_cmd_queue.clear();
    NeedPowerOn.store(false);
    {
        lock_guard<mutex> pending(g_pending_mutex);
        g_pending_traj.clear();
        g_stop_requested.store(true);
    }
    lock_guard<mutex> snapshot(g_status_mutex);
    ++g_check_revision;
}

static bool allFinite(const double v[6]) {
    for (int i = 0; i < 6; i++) if (!std::isfinite(v[i])) return false;
    return true;
}

// 以旋转矩阵检查姿态，避免同一姿态的 ±180° 欧拉角被当作大偏差。
static bool poseMatches(const MatrixXd& actual, const MatrixXd& goal, double metres, double radians) {
    if (!actual.allFinite() || !goal.allFinite()) return false;
    Matrix3d delta = actual.block<3,3>(0,0).transpose() * goal.block<3,3>(0,0);
    return (actual.block<3,1>(0,3) - goal.block<3,1>(0,3)).norm() <= metres
        && AngleAxisd(delta).angle() <= radians;
}

// 只在规划线程调用。正解预览与跨坐标运动共用同一套单位和逆解分支。
static Conversion convertTarget(const MotionCmd& cmd) {
    Conversion out;
    if (cmd.type == MT_FK || cmd.type == MT_MOVEL_FROM_JOINTS) {
        if (!calcToolPose(cmd.v, out.values, out.values + 3) || !allFinite(out.values))
            out.error = "正解失败，请核对关节角";
        return out;
    }
    double current[6];
    getSnapshotJoints(current);
    VectorXd seed = Map<const VectorXd>(current, 6);
    VectorXd pose = Map<const VectorXd>(cmd.v, 6);
    MatrixXd goal = g_general_6s->rpy_2_tr(pose), actual;
    VectorXd solution = seed;
    g_general_6s->calc_inverse_kin(goal, seed, solution);
    // 解析逆解在无解时可能原样返回 seed，必须以正解回算核对。
    g_general_6s->calc_forward_kin(solution, actual);
    if (!solution.allFinite() || !poseMatches(actual, goal, 0.00001, 0.0001)) {
        out.error = "逆解未通过位置和姿态复核，请检查目标可达性及腕部奇异位形";
    } else {
        for (int i = 0; i < 6; ++i) out.values[i] = solution(i);
    }
    return out;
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
        if (g_cancel_seq.load()) return false;
        if (g_queue_remaining.load() > 0) break;
        usleep(2000);
        waited += 2;
    }
    return waitIdle(timeout_ms);
}

// 确保已上电 (没上电就请求上电并等), 最多等 15 秒 (状态机约需数秒)
static bool ensurePowered() {
    if (g_cancel_seq.load()) return false;
    if (PowerStatus.load()) return true;
    NeedPowerOn.store(true);
    for (int i = 0; i < 150; i++) {
        if (g_cancel_seq.load()) { NeedPowerOn.store(false); return false; }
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
    if (!waitQueueDone(dur_ms) || g_cancel_seq.load()) {
        setLastError(label + (g_cancel_seq.load() ? "已取消" : "超时，请检查运动状态"));
        setCurrentCmd(""); g_last_end_valid = false; return false;
    }
    for (int i = 0; i < 6; i++) g_last_end_q[i] = target[i];
    g_last_end_valid = true;
    setCurrentCmd("");
    cout << "[运动] " << label << " 完成" << endl;
    return true;
}

enum class DrawMove { None, Raise, Travel, Lower };

// 只用于绘画的分步 MoveL。队列排空不代表实际到位，核对新的静止反馈再继续。
static bool drawPosition(double p[3], long long* stamp = nullptr, bool* idle = nullptr) {
    if (g_cancel_seq.load() || g_stop_requested.load() || NeedPowerOff.load() || !PowerStatus.load()) return false;
    lock_guard<mutex> lock(g_status_mutex);
    const RobotStatus& s = g_robot_status;
    if (!s.is_powered || !drawBusReady(s) || steadyUs() - s.sample_us > 100000) return false;
    if (stamp) *stamp = s.sample_us;
    if (idle) *idle = !s.is_moving;
    for (int j = 0; j < 3; ++j) p[j] = s.tool_position[j];
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
}

static bool waitDrawArrival(const double goal[3]) {
    const long long start = steadyUs();
    long long since = 0;
    while (steadyUs() - start < 1000000) {
        double p[3];
        long long stamp;
        bool idle;
        if (!drawPosition(p, &stamp, &idle)) return false;
        if (!idle || stamp <= start || hypot(p[0]-goal[0], p[1]-goal[1]) > 0.0001 ||
            fabs(p[2]-goal[2]) > 0.0001) {
            since = 0;
        } else {
            if (!since) since = stamp;
            if (stamp - since >= 50000) return true;
        }
        usleep(2000);
    }
    return false;
}

// 直线运动 (MoveL): 保持姿态(或给定的 yaw/pitch/roll), 沿基坐标系直线走到目标 XYZ。
// 安全检查沿用老师 plan_line_move 的四项思路 (起点跳变/单步/总变化/终点误差), 但单步超速不再直接拒绝:
// 运动库给出的轨迹若只是整体太快 (峰值关节速度 >0.05°/ms), 就按比例插入中间点拉伸时间后执行;
// 只有单步 >0.40°/ms (疑似逆解跳变) 才整条拒绝。姿态顺序与运动库一致: [yaw(Z), pitch(Y), roll(X)] (弧度)。
static bool executeMoveL(const double targetPose[6], bool has_rpy, double maxVel, const string& label,
                         const double* requestedJoints = nullptr, DrawMove draw = DrawMove::None) {
    if (!allFinite(targetPose)) { setLastError(label + "被拒绝: 目标含 NaN/Inf"); return false; }
    if (draw == DrawMove::None && !ensurePowered()) return false;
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
    if (draw != DrawMove::None) {
        double p[3];
        if (!drawPosition(p) || !c0.allFinite()) {
            setLastError(label + "停止: 反馈失效或已取消"); return false;
        }
        // 用本次插补的起点锁定不动的轴，避免把上一快照的 Z 带入横移。
        if (draw == DrawMove::Travel) {
            if (c0(2) < c1(2) - 0.0001) {
                setLastError(label + "停止: 未达到横移高度"); return false;
            }
            c1(2) = c0(2);
            // 已在正上方时不构造零长度 MoveL，调用者仍要验证到位。
            if (hypot(c1(0)-c0(0), c1(1)-c0(1)) < 1e-9) return true;
        } else {
            if (draw == DrawMove::Lower && (hypot(c1(0)-c0(0), c1(1)-c0(1)) > 0.0001 ||
                                            c0(2) <= c1(2))) {
                setLastError(label + "停止: 尚未到达落笔点上方"); return false;
            }
            c1(0) = c0(0);
            c1(1) = c0(1);
            if (draw == DrawMove::Raise && c1(2) <= c0(2)) return true;
        }
    }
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
    if (!poseMatches(Te, g_general_6s->rpy_2_tr(c1), 0.002, 0.5 * M_PI / 180)) {
        setLastError(label + "被拒绝: 终点姿态误差超过 0.5°"); return false;
    }
    if (requestedJoints) {
        for (int i = 0; i < 6; ++i) {
            if (fabs(qe(i) - requestedJoints[i]) > 0.5) {
                setLastError(label + "被拒绝: 直线终点与给定关节角不一致，请核对逆解分支");
                return false;
            }
        }
    }

    if (draw != DrawMove::None) {
        double p[3];
        if (!drawPosition(p) || hypot(p[0]-c0(0), p[1]-c0(1)) > 0.0001 || fabs(p[2]-c0(2)) > 0.0001) {
            setLastError(label + "停止: 规划期间起点变化或反馈失效"); return false;
        }
        cout << "[绘画过渡] " << label << " Z(mm) " << c0(2)*1000 << " -> " << c1(2)*1000 << endl;
    }
    setCurrentCmd(label);
    enqueueTraj(traj);   // 只进规划队列, 由实时线程搬进运动库 (避免跨线程并发读写 deque)
    if (!waitQueueDone((int)(n + 10000)) || g_cancel_seq.load()) {
        setLastError(label + (g_cancel_seq.load() ? "已取消" : "超时，请检查运动状态"));
        setCurrentCmd(""); g_last_end_valid = false; return false;
    }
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

// ==================== 图片绘画: 生成轨迹 + 按笔画执行 ====================
// 生成在规划线程调用本机 Python 脚本 image_to_path.py: 只读运行目录里的
// draw_input.* / draw_path.csv / draw_preview.png 三个固定文件名, 参数全部
// 已经在 HTTP 入口校验并格式化成数字, 不把用户原始字符串拼进 shell。
static string trimCopy(const string& s) {
    size_t b = 0;
    while (b < s.size() && std::isspace((unsigned char)s[b])) b++;
    size_t e = s.size();
    while (e > b && std::isspace((unsigned char)s[e - 1])) e--;
    return s.substr(b, e - b);
}
static string lastNonEmptyLine(const string& s) {
    std::istringstream in(s);
    string line, last;
    while (std::getline(in, line)) {
        string t = trimCopy(line);
        if (!t.empty()) last = t;
    }
    return last;
}
static bool runDrawGeneratorCommand(const string& command, string& output) {
    output.clear();
#ifdef _WIN32
    FILE* pipe = _popen(command.c_str(), "r");
#else
    FILE* pipe = popen(command.c_str(), "r");
#endif
    if (!pipe) return false;
    char buf[512];
    while (std::fgets(buf, sizeof(buf), pipe) != NULL) output += buf;
#ifdef _WIN32
    int code = _pclose(pipe);
#else
    int code = pclose(pipe);
#endif
    return code == 0;
}
static bool parseDrawCsv(vector<DrawStrokePath>& strokes, int& totalPoints, string& error) {
    strokes.clear();
    totalPoints = 0;
    std::ifstream in("draw_path.csv");
    if (!in) { error = "未生成 draw_path.csv"; return false; }
    string line;
    if (!std::getline(in, line)) { error = "draw_path.csv 为空"; return false; }
    if (trimCopy(line).rfind("stroke", 0) != 0) { error = "draw_path.csv 表头不正确"; return false; }
    int currentId = -999999;
    while (std::getline(in, line)) {
        if (trimCopy(line).empty()) continue;
        vector<string> parts;
        size_t start = 0;
        while (true) {
            size_t pos = line.find(',', start);
            if (pos == string::npos) { parts.push_back(line.substr(start)); break; }
            parts.push_back(line.substr(start, pos - start));
            start = pos + 1;
        }
        if (parts.size() < 3) { error = "draw_path.csv 行格式错误: " + line; return false; }
        string action = parts.size() >= 4 ? trimCopy(parts[3]) : "";
        if (action == "up") continue;  // 抬笔行不算路径点
        int sid = 0;
        try { sid = std::stoi(trimCopy(parts[0])); }
        catch (...) { error = "draw_path.csv 笔号错误: " + line; return false; }
        char* end = nullptr;
        double x = std::strtod(parts[1].c_str(), &end);
        if (end == parts[1].c_str()) { error = "draw_path.csv X错误: " + line; return false; }
        double y = std::strtod(parts[2].c_str(), &end);
        if (end == parts[2].c_str()) { error = "draw_path.csv Y错误: " + line; return false; }
        if (!std::isfinite(x) || !std::isfinite(y)) { error = "draw_path.csv 坐标不是有限数"; return false; }
        if (sid != currentId) {
            DrawStrokePath sp;
            sp.join = (action == "join");  // 尖角续笔: 与上一子笔一起不抬笔
            strokes.push_back(sp);
            currentId = sid;
        }
        strokes.back().pts.push_back(make_pair(x / 1000.0, y / 1000.0));
        totalPoints++;
        if ((int)strokes.size() > 300) { error = "笔画数超过 300，请换更简单的线稿"; return false; }
        if (totalPoints > 12000) { error = "路径点超过 12000，请减小绘图区或换更简单的线稿"; return false; }
    }
    vector<DrawStrokePath> filtered;
    int filteredPoints = 0;
    for (size_t i = 0; i < strokes.size(); i++) {
        if (strokes[i].pts.size() >= 2) {
            filtered.push_back(strokes[i]);
            filteredPoints += (int)strokes[i].pts.size();
        }
    }
    strokes.swap(filtered);
    totalPoints = filteredPoints;
    if (strokes.empty()) { error = "CSV 中没有有效笔画"; return false; }
    return true;
}
static bool executeDrawGenerate(const MotionCmd& cmd) {
    setCurrentCmd("生成绘画轨迹");
    setDrawText("正在生成绘画轨迹，请稍候...");
    g_draw_ready.store(false);
    g_draw_strokes.store(0);
    g_draw_points.store(0);
    { lock_guard<mutex> lk(g_draw_mutex); g_draw_path.clear(); }

#ifdef _WIN32
    const char* pythonExe = "python";
#else
    const char* pythonExe = "python3";
#endif
    char command[1024];
    snprintf(command, sizeof(command),
             "%s image_to_path.py %s draw_path.csv draw_preview.png "
             "--width-mm %.3f --height-mm %.3f --center-x-mm %.3f --center-y-mm %.3f 2>&1",
             pythonExe, cmd.draw_input.c_str(), cmd.v[0], cmd.v[1], cmd.v[2], cmd.v[3]);
    string output;
    if (!runDrawGeneratorCommand(command, output)) {
        string detail = lastNonEmptyLine(output);
        if (detail.empty()) detail = "请检查 image_to_path.py 与 Python/OpenCV 环境";
        string msg = "轨迹生成失败: " + detail;
        setDrawText(msg);
        setLastError(msg);
        setCurrentCmd("");
        return false;
    }
    vector<DrawStrokePath> strokes;
    int points = 0;
    string error;
    if (!parseDrawCsv(strokes, points, error)) {
        string msg = "轨迹生成失败: " + error;
        setDrawText(msg);
        setLastError(msg);
        setCurrentCmd("");
        return false;
    }
    double lengthMm = 0.0;
    int logicalStrokes = 0;
    for (size_t i = 0; i < strokes.size(); i++) {
        if (!strokes[i].join) logicalStrokes++;
        for (size_t j = 1; j < strokes[i].pts.size(); j++) {
            double dx = strokes[i].pts[j].first - strokes[i].pts[j - 1].first;
            double dy = strokes[i].pts[j].second - strokes[i].pts[j - 1].second;
            lengthMm += sqrt(dx * dx + dy * dy) * 1000.0;
        }
    }
    if (logicalStrokes == 0) logicalStrokes = (int)strokes.size();
    { lock_guard<mutex> lk(g_draw_mutex); g_draw_path = strokes; }
    int gen = g_draw_gen_id.load() + 1;
    g_draw_gen_id.store(gen);
    g_draw_strokes.store(logicalStrokes);
    g_draw_points.store(points);
    g_draw_ready.store(true);
    char text[384];
    snprintf(text, sizeof(text), "轨迹已生成: %d 笔(%d段), %d 点, 约 %.0f mm。请核对预览图、纸面中心和落笔高度后开始。",
             logicalStrokes, (int)strokes.size(), points, lengthMm);
    setDrawText(text);
    cout << "[绘画] " << text << " | " << lastNonEmptyLine(output) << endl;
    setCurrentCmd("");
    return true;
}
static bool moveToDrawPoint(DrawMove mode, double x, double y, double z, double speed, const string& label) {
    double pose[6] = {x, y, z, 0, 0, 0};
    if (!executeMoveL(pose, false, speed, label, nullptr, mode)) return false;
    if (!waitDrawArrival(pose)) {
        setLastError(label + "停止: 反馈失效、已取消或未停稳到位");
        return false;
    }
    return true;
}

// 连续轨迹执行辅助: 先把整幅图的每个路径点逆解成关节角并预检,
// 再按整笔弧长生成梯形速度轮廓的关节轨迹 (峰值速度≈设定巡航速度, 起止速度为0, 中间不逐点停)。
// 速度轮廓在离线生成时用两次121ms滑动平均平滑(等效限加加速度), 避免梯形
// 加速段切换点出现加速度阶跃, 减少对伺服/结构共振的激励。
struct DrawIkPoint {
    double q[6];
    double cum;  // 距本笔起点的弧长 (米)
};
static bool buildDrawStrokeTraj(const vector<DrawIkPoint>& pts, double speedMmS, deque<double>& traj) {
    traj.clear();
    if (pts.size() < 2 || speedMmS <= 0) return false;
    double total = pts.back().cum;
    if (total <= 0 || !std::isfinite(total)) return false;
    const double Lmm = total * 1000.0;
    const double V = speedMmS;          // 巡航速度 (mm/s), 不再是五次曲线的平均速度
    const double A = 140.0;             // 加速度 (mm/s^2), 比旧250更gentle, 再由滑动平均摊开加加速度
    double Vp, ta, tc;
    double daCruise = V * V / (2.0 * A);
    if (2.0 * daCruise >= Lmm) {        // 短线: 三角形轮廓, 峰值速度达不到巡航值
        Vp = sqrt(A * Lmm);
        ta = Vp / A;
        tc = 0.0;
    } else {
        Vp = V;
        ta = V / A;
        tc = (Lmm - 2.0 * daCruise) / V;
    }
    const double T0 = 2.0 * ta + tc;
    if (!(T0 > 0.0) || !std::isfinite(T0)) return false;
    auto velAt = [&](double te) -> double {
        if (te <= 0.0 || te >= T0) return 0.0;
        if (te < ta) return A * te;
        if (te < ta + tc) return Vp;
        return A * (T0 - te);
    };
    const int PAD = 75;                 // 两侧留白(ms), 容纳平滑窗口的尾巴
    const int WIN = 121;                // 滑动平均窗口(ms)
    const int HW = WIN / 2;
    double timeScale = 1.0;
    for (int attempt = 0; attempt < 6; attempt++) {
        double T = T0 * timeScale;
        int baseN = (int)ceil(T * 1000.0) + 1;
        int M = baseN + 2 * PAD;
        vector<double> vel((size_t)M, 0.0), smoothed((size_t)M, 0.0), sarr((size_t)M, 0.0);
        for (int i = 0; i < M; i++) vel[(size_t)i] = velAt(((double)i - PAD) * 0.001 / timeScale);
        for (int pass = 0; pass < 2; pass++) {
            vector<double> pref((size_t)M + 1, 0.0);
            for (int i = 0; i < M; i++) pref[(size_t)i + 1] = pref[(size_t)i] + vel[(size_t)i];
            for (int i = 0; i < M; i++) {
                int lo = i - HW < 0 ? 0 : i - HW;
                int hi = i + HW >= M ? M - 1 : i + HW;
                smoothed[(size_t)i] = (pref[(size_t)hi + 1] - pref[(size_t)lo]) / (double)WIN;
            }
            vel.swap(smoothed);
        }
        double distM = 0.0;
        for (int i = 1; i < M; i++) distM += 0.5 * (vel[(size_t)i - 1] + vel[(size_t)i]) * 0.001;
        if (!(distM > 0.0) || !std::isfinite(distM)) return false;
        double shrink = total / distM;
        for (int i = 1; i < M; i++)
            sarr[(size_t)i] = sarr[(size_t)i - 1] + 0.5 * (vel[(size_t)i - 1] + vel[(size_t)i]) * 0.001 * shrink;
        sarr[(size_t)M - 1] = total;

        deque<double> cand;
        size_t seg = 0;
        for (int i = 0; i < M; i++) {
            double s = sarr[(size_t)i];
            if (s < 0.0) s = 0.0;
            if (s > total) s = total;
            while (seg + 1 < pts.size() - 1 && pts[seg + 1].cum < s) seg++;
            double segLen = pts[seg + 1].cum - pts[seg].cum;
            double frac = segLen > 1e-12 ? (s - pts[seg].cum) / segLen : 0.0;
            if (frac < 0) frac = 0;
            if (frac > 1) frac = 1;
            if (i == M - 1) frac = 1.0;
            for (int j = 0; j < 6; j++) {
                double a = pts[seg].q[j], b = pts[seg + 1].q[j];
                cand.push_back(a + (b - a) * frac);
            }
        }
        double peak = 0;
        size_t m = cand.size() / 6;
        for (size_t k = 1; k < m; k++) {
            for (int j = 0; j < 6; j++) peak = max(peak, fabs(cand[k * 6 + j] - cand[(k - 1) * 6 + j]));
        }
        if (peak <= 0.05) { traj.swap(cand); return true; }
        timeScale *= (peak / 0.05);  // 关节太快就整段拉长, 形状不变
    }
    return false;
}
// 保护比较始终使用原始偏差。显示和导出不截断越限值，也不做延迟补偿。
static const double DRAW_Z_LIMIT_MM = 0.5;
static bool drawBusReady(const RobotStatus& s) {
    return s.is_demo || (s.ec_sampled && s.ec_link && s.ec_responding == num_ &&
                         s.ec_online_mask == 255 && s.ec_op_mask == 255);
}

#include "y_compensation.h"

struct DrawReading {
    double originalQ[6], original[3], pathDz, pathJoint;
    long long us;
    long k;
    size_t stroke;
    const char* phase;
    double command[6], feedback[6], ref[3], actual[3], dz, maxJoint;
    double axisZ[6]; // 只替换一个轴，估算其对模型 Z 的影响，不是故障判定
};

static DrawReading drawSnapshot(long base, size_t stroke, bool& ready) {
    DrawReading r = {};
    r.stroke = stroke;
    lock_guard<mutex> lock(g_status_mutex);
    r.us = g_robot_status.sample_us;
    r.k = g_robot_status.sample_count - base;
    ready = drawBusReady(g_robot_status);
    for (int j = 0; j < 6; ++j) r.feedback[j] = g_robot_status.joint_angles[j];
    return r;
}

static bool compareDrawSample(DrawReading& r, const deque<double>& traj,
                              const deque<double>* original = nullptr) {
    if (original && original->size()!=traj.size()) return false;
    if (r.k <= 0 || r.k > (long)(traj.size()/6) || !allFinite(r.feedback)) return false;
    double rpy[3];
    for (int j = 0; j < 6; ++j) {
        r.command[j] = traj[(r.k - 1)*6 + j];
        r.maxJoint = max(r.maxJoint, fabs(r.feedback[j] - r.command[j]));
    }
    if (!allFinite(r.command) || !calcToolPose(r.command,r.ref,rpy) ||
        !calcToolPose(r.feedback,r.actual,rpy)) return false;
    for (int j = 0; j < 3; ++j) {
        r.ref[j] *= 1000;
        r.actual[j] *= 1000;
        if (!std::isfinite(r.ref[j]) || !std::isfinite(r.actual[j])) return false;
    }
    r.dz = r.actual[2] - r.ref[2];
    const deque<double>& path = original ? *original : traj;
    copy_n(path.begin()+(r.k-1)*6,6,r.originalQ);
    if (original) {
        if (!allFinite(r.originalQ) || !calcToolPose(r.originalQ,r.original,rpy)) return false;
        for (double& v : r.original) {
            v*=1000;
            if (!std::isfinite(v)) return false;
        }
    } else copy_n(r.ref,3,r.original);
    r.pathDz=r.actual[2]-r.original[2];
    r.pathJoint=0;
    for(int j=0;j<6;++j)
        r.pathJoint=max(r.pathJoint,fabs(r.feedback[j]-r.originalQ[j]));
    return true;
}

// 仅规划线程记录。HTTP 只读已完成的结果，不在 1 kHz 线程写文件或做额外正解。
static mutex g_trace_mutex;
static deque<DrawReading> g_last_trace;
struct TraceInfo {
    char mode;
    double speedMmS, distanceMm;
    bool compensated;
};
static TraceInfo g_trace_info = {};
struct DrawTrace {
    const char mode;
    const double speedMmS, distanceMm;
    const bool compensated;
    double pathPeak[2] = {};
    double peakDz = 0;
    double legPeak[2] = {}, legEnd[2] = {};
    bool seen[2] = {}, truncated = false;
    deque<DrawReading> rows;
    explicit DrawTrace(char m, double speed = 0, double distance = 0, bool comp = false)
        : mode(m), speedMmS(speed), distanceMm(distance), compensated(comp) {
        lock_guard<mutex> lk(g_trace_mutex);
        g_last_trace.clear();
    }
    ~DrawTrace() {
        lock_guard<mutex> lk(g_trace_mutex);
        g_trace_info = {mode, speedMmS, distanceMm, compensated};
        g_last_trace.swap(rows);
    }
    void record(DrawReading& r, const char* phase, bool print) {
        r.phase = phase;
        if (fabs(r.dz) > fabs(peakDz)) peakDz = r.dz;
        double mixed[6], xyz[3], rpy[3];
        copy(r.command, r.command+6, mixed);
        for (int j = 0; j < 6; ++j) {
            mixed[j] = r.feedback[j];
            r.axisZ[j] = calcToolPose(mixed,xyz,rpy) ? xyz[2]*1000 - r.ref[2] : NAN;
            mixed[j] = r.command[j];
        }
        if (mode != 'D' && r.stroke >= 1 && r.stroke <= 2) {
            size_t leg = r.stroke - 1;
            seen[leg] = true;
            legEnd[leg] = r.dz;
            if (fabs(r.pathDz)>fabs(pathPeak[leg])) pathPeak[leg]=r.pathDz;
            if (fabs(r.dz) > fabs(legPeak[leg])) legPeak[leg] = r.dz;
        }
        // 80 mm 往返约 16134 条，另留停机观察余量。整幅绘画保留原有尾部窗口。
        if (rows.size() >= (mode == 'D' ? 2000u : 20000u)) {
            rows.pop_front();
            truncated = true;
        }
        rows.push_back(r);
        if (print) {
            printf("[DrawYZ] stroke=%zu k=%ld Ycmd=%.3f Zcmd=%.4f Yfb=%.3f Zfb=%.4f dZ=%+.4f mm Xcmd=%.3f Xfb=%.3f phase=%s\n",
                   r.stroke,r.k,r.ref[1],r.ref[2],r.actual[1],r.actual[2],r.dz,r.ref[0],r.actual[0],phase);
        }
    }
};

static string drawTraceCsv(string* filename = nullptr) {
    deque<DrawReading> rows;
    TraceInfo info;
    {
        lock_guard<mutex> lk(g_trace_mutex);
        if (g_last_trace.empty()) return "";
        info = g_trace_info;
        rows = g_last_trace;
    }
    const char mode = info.mode;
    const bool check = mode == 'X' || mode == 'Y';
    if (filename) {
        ostringstream name;
        name << "draw_trace";
        if (check) name << '_' << mode << '_' << info.distanceMm << "mm_" << info.speedMmS << "mmps";
        if (check) name << (info.compensated ? "_B_v16" : "_A_v16");
        *filename = name.str() + ".csv";
    }
    ostringstream out;
    out << "mode,t_ms,stroke,k,phase,Xcmd_mm,Ycmd_mm,Zcmd_mm,Xfb_mm,Yfb_mm,Zfb_mm,dZ_mm";
    for (const char* key : {"qcmd_deg_","qfb_deg_","single_axis_dZ_mm_"})
        for (int j = 1; j <= 6; ++j) out << "," << key << j;
    out << ",source";
    if (check) {
        out << ",requested_speed_mm_s,check_distance_mm,experiment,Xpath_mm,Ypath_mm,Zpath_mm,dZ_path_mm,cmd_shift_z_mm";
        for (int j=1;j<=6;++j) out << ",qpath_deg_" << j;
    }
    out << '\n' << fixed << setprecision(7);
    const char* source = g_demo_mode.load() ? "demo" : "ethercat";
    for (const DrawReading& r : rows) {
        out << mode << ',' << (r.us-rows.front().us)/1000.0 << ',' << r.stroke << ',' << r.k << ',' << r.phase;
        for (double x : r.ref) out << ',' << x;
        for (double x : r.actual) out << ',' << x;
        out << ',' << r.dz;
        for (double q : r.command) out << ',' << q;
        for (double q : r.feedback) out << ',' << q;
        for (double z : r.axisZ) out << ',' << z;
        out << ',' << source;
        if (check) {
            out << ',' << info.speedMmS << ',' << info.distanceMm << (info.compensated ? ",B" : ",A");
            for (double x : r.original) out << ',' << x;
            out << ',' << r.pathDz << ',' << (r.ref[2]-r.original[2]);
            for (double q : r.originalQ) out << ',' << q;
        }
        out << '\n';
    }
    return out.str();
}

// 已经请求清队列，后续只读反馈。使用最终已消费的样本作参考，不能假定按下停止就瞬时到位。
static void observeDrawStop(DrawTrace& trace, const deque<double>& traj, long base, const DrawReading& trip,
                            const deque<double>* original) {
    const long long deadline = steadyUs() + 1000000;
    long long last = trip.us, printed = trip.us;
    double peak = fabs(trip.dz), finalDz = trip.dz;
    while (steadyUs() < deadline && PowerStatus.load() && !NeedPowerOff.load()) {
        usleep(2000);
        bool ready;
        DrawReading r = drawSnapshot(base, trip.stroke, ready);
        if (!ready || steadyUs()-r.us > 100000 || r.k < trip.k) break;
        if (r.us <= last) continue;
        if (!compareDrawSample(r,traj,original)) break;
        last = r.us;
        const bool print = last-printed >= 100000;
        trace.record(r,"after_stop",print);
        if (print) printed = last;
        peak = max(peak,fabs(r.dz));
        finalDz = r.dz;
    }
    printf("[DrawYZ] stop observation=%.1fms maxAbsDZ=%.4fmm lastDZ=%+.4fmm\n",
           (last-trip.us)/1000.0, peak, finalDz);
}

// 使用同一快照里的样本计数和反馈角。只发送预检轨迹，绝不把反馈偏差加回指令。
static bool streamDrawStroke(const deque<double>& traj, size_t stroke, DrawTrace& trace, bool check,
                             long long revision = 0, const deque<double>* original = nullptr) {
    if (trace.compensated != (original!=nullptr) ||
        (original && (!check || !yExperimentAllowed(trace.mode,trace.distanceMm,trace.speedMmS) ||
                      original->size()!=traj.size()))) {
        setLastError("对照路径不匹配，未下发"); return false;
    }
    const long total = (long)(traj.size()/6), base = g_sample_counter.load();
    long sent = 0, last = 0;
    long long progress = steadyUs(), lastStamp = 0, holdStart = 0;
    double peakJoint = 0, peakZ = 0, minZ = 1e9, maxZ = -1e9;
    auto fail = [&](const string& why) {
        cancelPendingMotion();
        g_last_end_valid = false;
        setLastError("绘画已请求停止: " + why);
        return false;
    };
    while (true) {
        if (g_cancel_seq.load()) return false;
        if (!PowerStatus.load() || NeedPowerOff.load()) return fail("伺服未使能或已请求下电");
        bool ready;
        DrawReading r = drawSnapshot(base,stroke,ready);
        if (revision) {
            lock_guard<mutex> lock(g_status_mutex);
            if (revision != g_check_revision) ready = false;
        }
        const long long now = steadyUs();
        if (!ready || now-r.us > 100000) return fail("总线未就绪或反馈快照过期");
        if (r.k > sent || (last > 0 && r.k < last)) return fail("样本计数异常");
        if (now-progress > 500000) return fail("执行计数或反馈更新超时");
        if (r.k > last || (holdStart && r.us > lastStamp)) {
            if (!compareDrawSample(r,traj,original)) return fail("反馈无效或高度回算失败");
            peakJoint = max(peakJoint,r.maxJoint);
            peakZ = max(peakZ,fabs(r.dz));
            minZ = min(minZ,r.ref[2]);
            maxZ = max(maxZ,r.ref[2]);
            const bool endCheck = holdStart && r.us-holdStart >= 500000;
            const bool missedEnd = endCheck && (r.maxJoint > 0.05 || fabs(r.dz) > 0.1 ||
                hypot(r.actual[0]-r.ref[0], r.actual[1]-r.ref[1]) > 0.1);
            const bool pathTrip=r.pathJoint>2.0 || fabs(r.pathDz)>DRAW_Z_LIMIT_MM;
            if (r.maxJoint > 2.0 || fabs(r.dz) > DRAW_Z_LIMIT_MM || pathTrip || missedEnd) {
                // 先停止，再记录、回算单轴贡献和观察，不能为收集数据多走一段。
                char msg[320];
                snprintf(msg, sizeof(msg), "第%zu段 %s，轴偏差峰值 %.3f°，Y %.2f mm，目标Z %.3f mm，反馈Z %.3f mm，偏差 %+.3f mm",
                         stroke, missedEnd ? "悬空终点未收敛" : "跟随偏差越限",peakJoint,r.actual[1],r.ref[2],r.actual[2],r.dz);
                fail(string(msg)+(original ? "，相对原路径 dZ "+to_string(r.pathDz)+" mm，轴偏差 "+to_string(r.pathJoint)+"°" : ""));
                trace.record(r,"trip",true);
                observeDrawStop(trace,traj,base,r,original);
                return false;
            }
            trace.record(r,holdStart ? "hold" : "move",
                         !last || r.k/100 != last/100 || (!holdStart && r.k==total) || endCheck);
            last = r.k;
            lastStamp = r.us;
            progress = now;
            if (last == total) {
                if (!check || endCheck) break;
                if (!holdStart) holdStart = r.us; // 两个端点都监测 500 ms，不再盲等折返
            }
        }
        // 100 ms 分块，余量不足 40 ms 时补下一块。
        if (sent < total && sent - (g_sample_counter.load()-base) <= 40) {
            long next = min(sent+100, total);
            enqueueTraj(deque<double>(traj.begin()+6*sent,traj.begin()+6*next));
            sent = next;
        }
        usleep(2000);
    }
    printf("[DrawYZ] stroke=%zu Zcmd=[%.4f,%.4f]mm maxAbsDZ=%.4fmm maxJoint=%.4fdeg\n",
           stroke,minZ,maxZ,peakZ,peakJoint);
    return !g_cancel_seq.load();
}

static bool executeDraw(const MotionCmd& cmd) {
    const bool check = cmd.check_axis != 0;
    if (cmd.check_comp && !yExperimentAllowed(cmd.check_axis,cmd.check_mm,cmd.speed)) {
        setLastError("B 组只允许 Y 单程 10 mm 悬空对照"); return false;
    }
    double penZ = cmd.pen_down_z_m;
    vector<DrawStrokePath> strokes;
    if (check) {
        double q[6], p[3], r[3];
        bool valid;
        {
            lock_guard<mutex> lk(g_status_mutex);
            const RobotStatus& s = g_robot_status;
            valid = cmd.check_revision == g_check_revision && steadyUs()-cmd.check_queued_us <= 1000000 &&
                    s.is_powered && !s.is_moving && drawBusReady(s) && steadyUs()-s.sample_us <= 100000;
            copy(s.joint_angles, s.joint_angles+6, q);
        }
        if (!valid || !PowerStatus.load() || NeedPowerOff.load() || g_cancel_seq.load() ||
            !allFinite(q) || !calcToolPose(q, p, r) || fabs(sin(q[4]*M_PI/180.0)) < 0.05) {
            setLastError("悬空诊断未运行：检查使能、停止状态、反馈和腕部奇异位形"); return false;
        }
        for (int i = 0; i < 6; ++i) {
            if (fabs(q[i] - cmd.v[i]) > 0.05) {
                setLastError("悬空诊断未运行：起点已变，请重新生成"); return false;
            }
        }
        // 诊断的 XYZ 必须来自同一个快照，避免沿用 HTTP 请求时的旧 Z。
        if (cmd.check_comp && !yExperimentPose(q,p)) {
            setLastError("起点超出 B 组建模范围，未运动"); return false;
        }
        penZ = p[2];
        DrawStrokePath line;
        line.pts = {{p[0],p[1]}, {p[0],p[1]}};
        if (cmd.check_axis == 'X') line.pts.back().first += cmd.check_mm / 1000;
        else if (cmd.check_axis == 'Y') line.pts.back().second += cmd.check_mm / 1000;
        else { setLastError("无效诊断方向"); return false; }
        cout << "[绘画诊断] " << cmd.check_axis << " 单程 " << cmd.check_mm << "mm 速度 " << cmd.speed << "mm/s" << endl;
        strokes.push_back(line);
        reverse(line.pts.begin(), line.pts.end());
        line.join = true;
        strokes.push_back(line);
    } else {
        lock_guard<mutex> lk(g_draw_mutex);
        strokes = g_draw_path;
    }
    if (strokes.empty()) {
        setDrawText("还没有绘画轨迹，请先上传图片并生成轨迹。");
        setLastError("绘画被拒绝: 还没有生成轨迹");
        return false;
    }
    bool planeBad = cmd.has_plane &&
                   (!std::isfinite(cmd.plane_a) || !std::isfinite(cmd.plane_b) || !std::isfinite(cmd.plane_c) ||
                    fabs(cmd.plane_a) > 0.01 || fabs(cmd.plane_b) > 0.01 || fabs(cmd.plane_c) > 3.0);
    bool hptsBad = cmd.draw_hpts.size() > 12;
    for (size_t i = 0; i < cmd.draw_hpts.size() && !hptsBad; i++) {
        const DrawHeightPt& hp = cmd.draw_hpts[i];
        if (!std::isfinite(hp.x) || !std::isfinite(hp.y) || !std::isfinite(hp.z) ||
            fabs(hp.x) > 3.0 || fabs(hp.y) > 3.0 || hp.z < -0.5 || hp.z > 2.0) hptsBad = true;
    }
    if (!std::isfinite(penZ) || !std::isfinite(cmd.lift_m) || !std::isfinite(cmd.press_m) ||
        cmd.lift_m < 0.005 || cmd.lift_m > 0.050 || cmd.press_m < 0.0 || cmd.press_m > 0.003 || planeBad || hptsBad) {
        setDrawText("绘画参数错误: 抬笔高度须为 5~50mm、压笔深度须为 0~3mm，并填写落笔高度 Z。");
        setLastError("绘画被拒绝: 落笔高度、抬笔高度或压笔深度参数错误");
        return false;
    }
    if (!check && (!PowerStatus.load() || NeedPowerOff.load() || g_cancel_seq.load())) {
        setDrawText("绘画未启动，请核对使能和停止状态。");
        setLastError("绘画被拒绝: 需已使能且未请求停止，绘画不会自动上电");
        return false;
    }
    if (!waitIdle(30000)) {
        setDrawText("绘画被拒绝: 前一条运动还没结束。");
        setLastError("绘画被拒绝: 前一条运动还没结束");
        return false;
    }
    double speed = cmd.speed < 1 ? 1 : cmd.speed;
    if (speed > 50.0) {
        cout << "[绘画] 速度 " << speed << " 超过第一版安全上限 50mm/s，已限速" << endl;
        speed = 50.0;
    }
    // 逐点落笔高度: 先取固定高度或纸面平面, 再用实测高度点的残差做 IDW 修正
    // (记录点越密, 纸面不平/模型误差的非线性部分越能被跟住); 最后减压笔深度
    // 留接触余量。没有高度点时退化为原来的固定高度/平面行为。
    auto baseZFor = [&](double x, double y) {
        return cmd.has_plane ? (cmd.plane_a * x + cmd.plane_b * y + cmd.plane_c)
                             : penZ;
    };
    auto downZFor = [&](double x, double y) {
        double base = baseZFor(x, y);
        if (cmd.draw_hpts.size() >= 3) {
            double wsum = 0.0;
            double csum = 0.0;
            for (size_t i = 0; i < cmd.draw_hpts.size(); i++) {
                const DrawHeightPt& hp = cmd.draw_hpts[i];
                double resid = hp.z - baseZFor(hp.x, hp.y);
                double d2 = (x - hp.x) * (x - hp.x) + (y - hp.y) * (y - hp.y);
                double w = 1.0 / (d2 + 0.0001);  // 10mm 尺度防除零
                wsum += w;
                csum += w * resid;
            }
            if (wsum > 0) {
                double corr = csum / wsum;
                // IDW 残差修正限幅 ±1.5mm: 记录噪声(触纸深浅不一致)不应被 IDW 放大成斜坡
                if (corr > 0.0015) corr = 0.0015;
                if (corr < -0.0015) corr = -0.0015;
                base += corr;
            }
        }
        return base - cmd.press_m;
    };
    // 诊断: 把本笔实际执行的高度方案打出来, 和真机现象对照可直接判定斜线漂移来源
    cout << "[绘画诊断] 高度模式=" << (check ? "悬空往返" : cmd.has_plane ? "平面" : "固定高度")
         << " penZ=" << penZ * 1000.0 << "mm press=" << cmd.press_m * 1000.0 << "mm"
         << " lift=" << cmd.lift_m * 1000.0 << "mm 高度点=" << cmd.draw_hpts.size() << "个";
    if (cmd.has_plane) cout << " plane[a=" << cmd.plane_a << " b=" << cmd.plane_b << " c=" << cmd.plane_c << "]";
    cout << endl;
    int logicalStrokes = 0;
    for (size_t i = 0; i < strokes.size(); i++) if (!strokes[i].join) logicalStrokes++;
    if (logicalStrokes == 0) logicalStrokes = (int)strokes.size();
    setCurrentCmd(check ? "悬空往返预检" : "图片绘画");
    char text[256];
    snprintf(text, sizeof(text), "绘画开始: %d 笔。保持高度或抬笔，移到起点后落笔，落笔高度 %.1fmm%s。",
             logicalStrokes, penZ * 1000.0,
             cmd.draw_hpts.size() >= 3 ? "，已启用纸面高度图补偿" : (cmd.has_plane ? "，已启用纸面平面补偿" : ""));
    setDrawText(check ? "悬空往返诊断预检，保持当前 Z。" : text);

    double q[6], xyz[3], rpy[3];
    getSnapshotJoints(q);
    if (!calcToolPose(q, xyz, rpy)) {
        setDrawText("绘画失败: 正运动学失败。");
        setLastError("绘画失败: 正运动学失败");
        setCurrentCmd("");
        return false;
    }

    // 全图逆解预检: 在任何落笔运动前算完所有点, 任一点不可达/跳变就整幅停下
    vector<vector<DrawIkPoint> > allIk;
    {
        VectorXd prevQ(6);
        for (int j = 0; j < 6; j++) prevQ(j) = q[j];
        bool preOk = true;
        char preMsg[256] = "";
        for (size_t si = 0; si < strokes.size() && preOk; si++) {
            const vector<pair<double, double> >& orig = strokes[si].pts;
            vector<DrawIkPoint> ik;
            if (orig.size() < 2) { allIk.push_back(ik); continue; }
            // 密点：保留 ≤0.5mm 的预检间距，减少关节插值带来的几何偏差。
            vector<pair<double, double> > dense;
            dense.push_back(orig[0]);
            for (size_t oi = 1; oi < orig.size(); oi++) {
                double segLen = hypot(orig[oi].first - orig[oi - 1].first,
                                      orig[oi].second - orig[oi - 1].second);
                int steps = max(1, (int)ceil(segLen / 0.0005));
                for (int k = 1; k <= steps; k++) {
                    double f = (double)k / (double)steps;
                    pair<double, double> p(orig[oi - 1].first + (orig[oi].first - orig[oi - 1].first) * f,
                                           orig[oi - 1].second + (orig[oi].second - orig[oi - 1].second) * f);
                    if (hypot(p.first - dense.back().first, p.second - dense.back().second) > 1e-12)
                        dense.push_back(p);
                }
            }
            double cum = 0.0;
            for (size_t pi = 0; pi < dense.size(); pi++) {
                double z = downZFor(dense[pi].first, dense[pi].second);
                VectorXd pose(6);
                pose << dense[pi].first, dense[pi].second, z, rpy[0], rpy[1], rpy[2];
                VectorXd sol(6);
                g_general_6s->calc_inverse_kin(g_general_6s->rpy_2_tr(pose), prevQ, sol);
                bool finite = true;
                for (int j = 0; j < 6; j++) finite = finite && std::isfinite(sol(j));
                MatrixXd Te;
                g_general_6s->calc_forward_kin(sol, Te);
                double err = 1e9;
                if (finite && Te.rows() == 4 && Te.cols() == 4) {
                    VectorXd c = g_general_6s->tr_2_MCS(Te);
                    err = sqrt(pow(c(0) - pose(0), 2) + pow(c(1) - pose(1), 2) + pow(c(2) - pose(2), 2));
                }
                double step = 0;
                if (pi > 0 || check) for (int j = 0; j < 6; j++) step = max(step, fabs(sol(j) - prevQ(j)));
                if (!finite || !poseMatches(Te, g_general_6s->rpy_2_tr(pose), 0.0001, 0.001) || step > 8.0 ||
                    (check && (step > 1.0 || fabs(sin(sol(4)*M_PI/180.0)) < 0.05))) {
                    snprintf(preMsg, sizeof(preMsg), "绘画预检失败: 第%zu笔第%zu密点不可达或逆解跳变 (误差%.1fmm, 步进%.2f°), 已在落笔前停下",
                             si + 1, pi + 1, err * 1000.0, step);
                    preOk = false;
                    break;
                }
                if (pi > 0) cum += hypot(dense[pi].first - dense[pi - 1].first,
                                         dense[pi].second - dense[pi - 1].second);
                DrawIkPoint d;
                for (int j = 0; j < 6; j++) d.q[j] = sol(j);
                d.cum = cum;
                ik.push_back(d);
                prevQ = sol;
            }
            if (preOk) allIk.push_back(ik);
        }
        if (!preOk) {
            setDrawText(preMsg);
            setLastError(preMsg);
            setCurrentCmd("");
            return false;
        }
    }

    // 去程前确认两段都能生成。遇到需要大幅拉伸时间的姿态直接拒绝诊断。
    deque<double> checkTraj[2];
    if (check) {
        for (int i = 0; i < 2; ++i) {
            if (g_cancel_seq.load() || !buildDrawStrokeTraj(allIk[i], speed, checkTraj[i]) ||
                checkTraj[i].size() < 6 || checkTraj[i].size()/6 > (cmd.check_mm / speed + 1) * 1000) {
                setLastError("悬空往返预检未通过，请核对姿态和停止状态");
                setCurrentCmd("");
                return false;
            }
        }
    }
    deque<double> original[2];
    if (cmd.check_comp) {
        for (int i=0;i<2;++i) {
            original[i].swap(checkTraj[i]);
            if (!prepareYExperiment(original[i],checkTraj[i],i ? -1 : 1)) {
                setLastError("B 组双向轨迹校验未通过或已取消，未下发");
                setDrawText("B 组未运行。"); setCurrentCmd(""); return false;
            }
        }
    }
    DrawTrace trace(check ? cmd.check_axis : 'D', speed, cmd.check_mm, cmd.check_comp);
    bool ok = true;
    bool penIsDown = false;
    size_t failedStroke = 0;
    char label[256];
    for (size_t si = 0; si < strokes.size() && ok; si++) {
        const DrawStrokePath& dstroke = strokes[si];
        const vector<pair<double, double> >& stroke = dstroke.pts;
        if (stroke.size() < 2) continue;
        if (g_cancel_seq.load()) { ok = false; failedStroke = si; break; }
        snprintf(text, sizeof(text), "绘画中: 第 %d/%d 段，请勿移动纸张。", (int)si + 1, (int)strokes.size());
        if (check) snprintf(text, sizeof(text), "%s 悬空诊断 %c%c %.0f mm，%g mm/s", cmd.check_comp ? "B 两轴分担" : "A 原始", si ? '-' : '+', cmd.check_axis, cmd.check_mm, speed);
        setDrawText(text);
        bool join = dstroke.join && si > 0 && (penIsDown || check);
        bool nextJoin = (si + 1 < strokes.size() && strokes[si + 1].join);
        if (join) {
            // 尖角续笔: 笔不离纸, 原地短暂停一下让速度归零再转弯, 避免直角被画圆
            if (!check && !sleepCancellableMs(60)) { ok = false; failedStroke = si; break; }
        } else if (!check) {
            const double x = stroke[0].first, y = stroke[0].second;
            const double startDown = downZFor(x, y);
            double p[3];
            if (!drawPosition(p)) {
                setLastError("绘画停止: 起点反馈失效或已取消"); ok = false; failedStroke = si; break;
            }
            // 当前已经更高时保持该高度。先原地抬高，再水平移至起点，最后单独竖直落笔。
            const double required = max(downZFor(p[0], p[1]), startDown) + cmd.lift_m;
            const double travelZ = max(p[2], required);
            if (travelZ - p[2] > 0.00001 &&
                !moveToDrawPoint(DrawMove::Raise, p[0], p[1], travelZ, speed, "绘画: 抬笔到横移高度")) {
                ok = false; failedStroke = si; break;
            }
            snprintf(label, sizeof(label), "绘画 第%zu/%zu段 起点移动", si + 1, strokes.size());
            if (!moveToDrawPoint(DrawMove::Travel, x, y, travelZ, speed, label)) { ok = false; failedStroke = si; break; }
            // 高起点多出的高度单独在起点正上方消除，保留原设定的落笔行程。
            const double startUp = startDown + cmd.lift_m;
            if (travelZ > startUp + 0.0001 &&
                !moveToDrawPoint(DrawMove::Lower, x, y, startUp, speed, "绘画: 在起点上方降至预备高度")) {
                ok = false; failedStroke = si; break;
            }
            snprintf(label, sizeof(label), "绘画 第%zu/%zu段 落笔", si + 1, strokes.size());
            if (!moveToDrawPoint(DrawMove::Lower, x, y, startDown, speed, label)) { ok = false; failedStroke = si; break; }
            penIsDown = true;
            if (!sleepCancellableMs(20)) { ok = false; failedStroke = si; break; }
        }
        {   // 使用已预检的轨迹，保留跟随监测。
            const vector<DrawIkPoint>& ik = allIk[si];
            // 直接用全图预检得到的本段关节轨迹。真机日志证明逐段重新种子化
            // (用落笔后快照作逆解种子) 会让每段选到不同腕部分支, 跟随残差反而剧增, 故已回退。
            deque<double> traj;
            snprintf(label, sizeof(label), "绘画 第%zu/%zu笔 连续绘图", si + 1, strokes.size());
            if (check) {
                traj.swap(checkTraj[si]);
                snprintf(label, sizeof(label), "%s 悬空诊断 %c%c %.0f mm，%g mm/s", cmd.check_comp ? "B 两轴分担" : "A 原始", si ? '-' : '+', cmd.check_axis, cmd.check_mm, speed);
            } else if (!buildDrawStrokeTraj(ik, speed, traj) || traj.size() < 6) {
                setLastError("绘画失败: 本笔连续轨迹生成失败");
                ok = false; failedStroke = si; break;
            }
            double curQ[6];
            getSnapshotJoints(curQ);
            double dev0 = 0;
            for (int j = 0; j < 6; j++) dev0 = max(dev0, fabs(traj[j] - curQ[j]));
            if (dev0 > 0.3) {  // 诊断: 打印起点偏差向量, 看超阈值到底是哪个关节、方向如何
                cout << "[绘画诊断] 第" << si + 1 << "段起点偏差 max=" << dev0 << " dev=[";
                for (int j = 0; j < 6; j++) cout << (traj[j] - curQ[j]) << (j < 5 ? "," : "");
                cout << "]" << endl;
            }
            double landed[3], landedRpy[3];
            if (!allFinite(curQ) || !calcToolPose(curQ, landed, landedRpy) ||
                !std::isfinite(landed[2]) || fabs(landed[2] - downZFor(stroke[0].first, stroke[0].second)) * 1000 > DRAW_Z_LIMIT_MM) {
                cancelPendingMotion();
                setLastError("绘画停止: 落笔高度反馈异常或偏差超过 0.5 mm");
                ok = false; failedStroke = si; break;
            }
            if (check && (!(hypot(landed[0]-stroke[0].first, landed[1]-stroke[0].second) <= 0.0001) ||
                          fabs(landed[2]-penZ) > 0.0001)) {
                cancelPendingMotion();
                setLastError("悬空诊断停止：本段起点位置变化超过 0.1 mm");
                ok = false; failedStroke = si; break;
            }
            if (dev0 > (check ? 0.05 : 2.0)) {
                cancelPendingMotion();
                char msg[256];
                snprintf(msg, sizeof(msg), "绘画停止: 本笔起点与实际位置偏差 %.2f° 过大", dev0);
                setLastError(msg);
                ok = false; failedStroke = si; break;
            }
            setCurrentCmd(label);
            if (cmd.check_comp) {
                bool valid;
                {
                    lock_guard<mutex> lk(g_status_mutex);
                    const RobotStatus& s=g_robot_status;
                    valid=cmd.check_revision==g_check_revision && s.is_powered && !s.is_moving &&
                          drawBusReady(s) && steadyUs()-s.sample_us<=100000;
                    for(int j=0;j<6;++j) valid=valid && fabs(s.joint_angles[j]-traj[j])<=0.05;
                }
                if (!valid || g_cancel_seq.load() || NeedPowerOff.load() || !PowerStatus.load()) {
                    cancelPendingMotion();
                    setLastError("B 组未下发本段，起点或反馈已失效");
                    ok=false; failedStroke=si; break;
                }
            }
            if (!streamDrawStroke(traj, si + 1, trace, check, cmd.check_revision,
                                  cmd.check_comp ? &original[si] : nullptr)) {
                ok = false; failedStroke = si; break;
            }
            bool settled = false;
            for (int w = 0; w < 30 && !settled; w++) {
                double snap[6];
                getSnapshotJoints(snap);
                double dev = 0;
                for (int j = 0; j < 6; j++) dev = max(dev, fabs(snap[j] - ik.back().q[j]));
                if (dev < 2.0) settled = true;
                else usleep(100000);
            }
            if (!settled) {
                cancelPendingMotion();
                setLastError("绘画停止: 机器人未到达本笔终点");
                ok = false; failedStroke = si; break;
            }
            for (int j = 0; j < 6; j++) g_last_end_q[j] = ik.back().q[j];
            g_last_end_valid = true;
            setCurrentCmd(check ? "悬空往返" : "图片绘画");
        }
        if (ok && !nextJoin && !check) {
            snprintf(label, sizeof(label), "绘画 第%zu/%zu段 完成抬笔", si + 1, strokes.size());
            double p[3];
            if (!drawPosition(p)) {
                setLastError("绘画停止: 抬笔前反馈失效或已取消"); ok = false; failedStroke = si; break;
            }
            const double liftZ = max(p[2], downZFor(p[0], p[1])) + cmd.lift_m;
            if (!moveToDrawPoint(DrawMove::Raise, p[0], p[1], liftZ, speed, label)) { ok = false; failedStroke = si; break; }
            penIsDown = false;
        }
    }
    // 保留偏差最大的样本的符号，含保护请求后的只读观察。
    string summary;
    if (check) {
        snprintf(text, sizeof(text), "%c 单程 %.0f mm，设定 %g mm/s。", cmd.check_axis, cmd.check_mm, speed);
        summary = string(cmd.check_comp ? "B 两轴分担 · " : "A 原始指令 · ") + text;
        for (int i = 0; i < 2; ++i) {
            if (!trace.seen[i]) continue;
            snprintf(text, sizeof(text), "%c%c 偏差峰值 %+.3f，末次 %+.3f mm。", i ? '-' : '+',
                     cmd.check_axis, trace.legPeak[i], trace.legEnd[i]);
            summary += text;
            if (cmd.check_comp) {
                snprintf(text,sizeof(text),"相对原路径峰值 %+.3f mm。",trace.pathPeak[i]);
                summary += text;
            }
        }
        if (trace.truncated) summary += "记录已截断。";
        if (!trace.rows.empty()) summary += "请先下载 CSV。";
        if (g_cancel_seq.load() || trace.truncated) ok = false;
    } else if (!trace.rows.empty()) {
        snprintf(text, sizeof(text), "已记录的 Z 偏差峰值 %+.3f mm，末次 %+.3f mm。请先下载 CSV。",trace.peakDz,trace.rows.back().dz);
        summary = text;
    }
    if (!ok) {
        if (check) {
            setDrawText("悬空往返诊断中止，请核对停止原因。" + summary);
        } else if (!g_cancel_seq.load()) {
            cancelPendingMotion();  // 起点、反馈或规划异常后禁止自动补发升降动作。
            g_last_end_valid = false;
            snprintf(text, sizeof(text), "绘画已停止在第 %zu/%zu 段，未完成全部路径。", failedStroke + 1, strokes.size());
            setDrawText(text);
        } else {
            setDrawText("绘画已取消。" + summary);
            lock_guard<mutex> lock(g_status_mutex);
            if (g_robot_status.last_error.empty()) g_robot_status.last_error = "绘画已取消";
        }
        setCurrentCmd("");
        return false;
    }
    setDrawText(check ? "悬空往返诊断完成。" + summary : "绘画完成: 已画完全部笔画，笔已抬起。");
    cout << "[绘画] 流程完成" << endl;
    setCurrentCmd("");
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
            if (!cmd.preview) {
                g_motion_busy.store(true);
                g_cancel_seq.store(false);
                if (!cmd.check_axis) {
                    lock_guard<mutex> snapshot(g_status_mutex);
                    ++g_check_revision;
                }
            }
        }
        if (cmd.preview) {
            cmd.preview->set_value(convertTarget(cmd));
            continue;
        }
        setLastError("");

        char buf[256];
        switch (cmd.type) {
            case MT_FK:
            case MT_IK:
                break;  // 预览只能经上面的只读分支处理
            case MT_MOVEL_FROM_JOINTS:
            case MT_MOVEJ_FROM_POSE: {
                const Conversion target = convertTarget(cmd);
                if (!target.error.empty()) { setLastError(target.error); break; }
                if (cmd.type == MT_MOVEL_FROM_JOINTS)
                    executeMoveL(target.values, true, cmd.speed, "MoveL 关节目标直线插补", cmd.v);
                else
                    executeMoveJ(target.values, cmd.speed, "MoveJ 位姿目标关节插补");
                break;
            }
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
            case MT_DRAW_GENERATE:
                executeDrawGenerate(cmd);
                break;
            case MT_DRAW:
                executeDraw(cmd);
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
        {
            lock_guard<mutex> lk(g_cmd_mutex);
            if (cmd.check_axis) g_check_active = false;
            g_motion_busy.store(false);
        }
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
    istringstream input(body.substr(p + pat.size()));
    char ch;
    if (!(input >> ch) || ch != ':') return false;
    for (int i = 0; i < maxn; ++i) {
        if (!(input >> ch) || ch != (i ? ',' : '[') ||
            !(input >> out[i]) || !std::isfinite(out[i])) return false;
    }
    return (input >> ch) && ch == ']';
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
static bool jsonGetNumberArray(const string& body, const char* key, vector<double>& out) {
    out.clear();
    string pat = string("\"") + key + "\"";
    size_t p = body.find(pat);
    if (p == string::npos) return false;
    p = body.find('[', p);
    if (p == string::npos) return false;
    int depth = 0;
    size_t i = p;
    for (; i < body.size(); i++) {
        char c = body[i];
        if (c == '[') depth++;
        else if (c == ']') {
            depth--;
            if (depth == 0) break;
        } else if (depth == 1 && (c == '-' || c == '+' || c == '.' || (c >= '0' && c <= '9'))) {
            char* end = nullptr;
            double v = std::strtod(body.c_str() + i, &end);
            if (end == body.c_str() + i) break;
            // 只收二维数组内层的一组数: 内层 '[' 之后的数也算, 这里按顺序收全部数字
            out.push_back(v);
            i = (size_t)(end - body.c_str()) - 1;
        } else if (depth == 2 && (c == '-' || c == '+' || c == '.' || (c >= '0' && c <= '9'))) {
            char* end = nullptr;
            double v = std::strtod(body.c_str() + i, &end);
            if (end == body.c_str() + i) break;
            out.push_back(v);
            i = (size_t)(end - body.c_str()) - 1;
        }
    }
    return !out.empty();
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
static bool base64Decode(const string& input, string& out) {
    out.clear();
    int val = 0;
    int valb = -8;
    for (size_t i = 0; i < input.size(); i++) {
        char c = input[i];
        if (std::isspace((unsigned char)c)) continue;
        if (c == '=') break;
        int idx = -1;
        if (c >= 'A' && c <= 'Z') idx = c - 'A';
        else if (c >= 'a' && c <= 'z') idx = c - 'a' + 26;
        else if (c >= '0' && c <= '9') idx = c - '0' + 52;
        else if (c == '+') idx = 62;
        else if (c == '/') idx = 63;
        else return false;
        val = (val << 6) | idx;
        valb += 6;
        if (valb >= 0) {
            out.push_back(char((val >> valb) & 0xFF));
            val &= ((1 << valb) - 1);
            valb -= 8;
        }
    }
    return true;
}

// 预览不进入运动分支。规划线程忙时不让旧请求在队列中等待。
static string previewResult(const string& body, MotionType type) {
    MotionCmd c;
    c.type = type;
    if (!jsonGetArray(body, type == MT_FK ? "joints" : "pose", c.v, 6))
        return errJson("请填写完整的 6 个有限数值");
    c.preview = make_shared<promise<Conversion> >();
    future<Conversion> reply = c.preview->get_future();
    {
        lock_guard<mutex> lk(g_cmd_mutex);
        if (g_motion_busy.load() || !g_cmd_queue.empty() || g_stop_requested.load())
            return errJson("规划线程忙，请稍后预览");
        g_cmd_queue.push_back(c);
    }
    g_cmd_cv.notify_one();
    if (reply.wait_for(chrono::seconds(1)) != future_status::ready) return errJson("预览已超时或取消");
    Conversion result = reply.get();
    if (!result.error.empty()) return errJson(result.error);
    ostringstream json;
    json.precision(14);
    json << "{\"ok\":true,\"" << (type == MT_FK ? "pose" : "joints") << "\":[";
    for (int i = 0; i < 6; ++i) json << (i ? "," : "") << result.values[i];
    return json.str() + "]}";
}

static bool motionSpeed(const string& body, MotionCmd& c, double fallback, double maximum) {
    c.speed = fallback;
    if (body.find("\"speed\"") == string::npos) return true;
    return jsonGetDouble(body, "speed", c.speed) && std::isfinite(c.speed)
        && c.speed >= 1 && c.speed <= maximum;
}

// ==================== HTTP 服务 ====================
void http_server_thread(bool localDemo) {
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
        long long revision;
        { lock_guard<mutex> lock(g_status_mutex); s = g_robot_status; revision = g_check_revision; }
        string bus = "null", inc = "null";
        if (s.ec_sampled && !s.is_demo) {
            char fields[256];
            snprintf(fields, sizeof(fields),
                     "{\"link_up\":%s,\"responding\":%u,\"expected\":%d,\"online_mask\":%u,\"op_mask\":%u}",
                     s.ec_link ? "true" : "false", s.ec_responding, num_, s.ec_online_mask, s.ec_op_mask);
            bus = fields;
            const int* v = s.actual_inc;
            snprintf(fields, sizeof(fields), "[%d,%d,%d,%d,%d,%d]", v[0],v[1],v[2],v[3],v[4],v[5]);
            inc = fields;
        }
        char json[4096];
        snprintf(json, sizeof(json),
            "{\"joints\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f],"
            "\"tool_xyz\":[%.4f,%.4f,%.4f],\"tool_rpy\":[%.4f,%.4f,%.4f],"
            "\"powered\":%s,\"moving\":%s,\"busy\":%s,\"demo\":%s,"
            "\"ethercat\":%s,\"actual_inc\":%s,"
            "\"msc_out\":%d,\"teach_count\":%d,"
            "\"vision_ready\":%s,\"vision_calibrated\":%s,\"vision_ok\":%s,\"vision_shape\":%d,"
            "\"vision_pu\":%.1f,\"vision_pv\":%.1f,\"vision_dx\":%.4f,\"vision_dy\":%.4f,\"vision_radius\":%.1f,"
            "\"vision_text\":\"%s\","
            "\"draw_ready\":%s,\"draw_strokes\":%d,\"draw_points\":%d,\"draw_gen_id\":%d,"
            "\"draw_text\":\"%s\",\"draw_trace_version\":5,"
            "\"check_max_y_mm\":80,\"check_revision\":\"%lld\",\"check_sample_us\":%lld,"
            "\"current_cmd\":\"%s\",\"last_error\":\"%s\"}",
            s.joint_angles[0], s.joint_angles[1], s.joint_angles[2],
            s.joint_angles[3], s.joint_angles[4], s.joint_angles[5],
            s.tool_position[0], s.tool_position[1], s.tool_position[2],
            s.tool_rpy[0], s.tool_rpy[1], s.tool_rpy[2],
            s.is_powered ? "true" : "false", s.is_moving ? "true" : "false",
            s.busy ? "true" : "false", s.is_demo ? "true" : "false",
            bus.c_str(), inc.c_str(),
            s.msc_out, s.teach_count,
            s.vision_ready ? "true" : "false", s.vision_calibrated ? "true" : "false",
            s.vision_ok ? "true" : "false", s.vision_shape,
            s.vision_pu, s.vision_pv, s.vision_dx, s.vision_dy, s.vision_radius,
            jsonEscape(s.vision_text).c_str(),
            s.draw_ready ? "true" : "false", s.draw_strokes, s.draw_points, s.draw_gen_id,
            jsonEscape(s.draw_text).c_str(), revision, s.sample_us,
            jsonEscape(s.current_cmd).c_str(), jsonEscape(s.last_error).c_str());
        res.set_content(json, "application/json");
    });

    // POST /power {"on":true/false}
    svr.Post("/power", [](const httplib::Request& req, httplib::Response& res) {
        string compact = stripSpaces(req.body);
        bool on = compact.find("\"on\":true") != string::npos;
        bool stopCheck = false;
        {
            lock_guard<mutex> commands(g_cmd_mutex);
            if (on && (g_check_active || g_stop_requested.load())) {
                res.set_content(errJson("正在诊断或停止，未提交使能"), "application/json"); return;
            }
            if (on) NeedPowerOn.store(true);
            else { NeedPowerOff.store(true); stopCheck = g_check_active; }
            lock_guard<mutex> snapshot(g_status_mutex);
            ++g_check_revision;
        }
        if (stopCheck) cancelPendingMotion();
        res.set_content(okJson(on ? "上电请求已发送" : "下电请求已发送"), "application/json");
    });

    // POST /home {"speed":30} 回到机械零位 (示教器实测零位, 本站关节角 [0,0,90,0,-90,0], MoveJ)
    svr.Post("/home", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_HOME;
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("回机械零位命令已下发"), "application/json");
    });

    // POST /candle {"speed":30} 回到蜡烛位 (六关节全 0°, MoveJ; 编码器标定参考位, 不是机械零位)
    svr.Post("/candle", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_CANDLE;
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("回蜡烛位命令已下发"), "application/json");
    });

    svr.Post("/fk", [](const httplib::Request& req, httplib::Response& res) {
        res.set_content(previewResult(req.body, MT_FK), "application/json");
    });
    svr.Post("/ik", [](const httplib::Request& req, httplib::Response& res) {
        res.set_content(previewResult(req.body, MT_IK), "application/json");
    });

    // /movej 接受 joints(度) 或 pose([x,y,z,yaw,pitch,roll]，米/弧度) 二选一
    svr.Post("/movej", [](const httplib::Request& req, httplib::Response& res) {
        const bool pose = req.body.find("\"pose\"") != string::npos;
        MotionCmd c; c.type = pose ? MT_MOVEJ_FROM_POSE : MT_MOVEJ;
        if ((pose && req.body.find("\"joints\"") != string::npos) ||
            !jsonGetArray(req.body, pose ? "pose" : "joints", c.v, 6) || !motionSpeed(req.body, c, 50, 100)) {
            res.set_content(errJson("MoveJ 需要一个六维目标和 1~100 的速度百分比"), "application/json"); return;
        }
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("MoveJ 命令已下发"), "application/json");
    });

    // POST /movel {"x":..,"y":..,"z":..,"yaw":..,"pitch":..,"roll":..,"speed":50}
    // 坐标单位: 米, 姿态: 弧度, 顺序 [yaw(Z), pitch(Y), roll(X)] 与运动库一致。姿态不给 = 保持当前姿态。前端已把 mm/° 换算好。
    // 兼容旧字段 rx/ry/rz: rx 按 yaw、ry 按 pitch、rz 按 roll 解释。
    svr.Post("/movel", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_MOVEL;
        if (!motionSpeed(req.body, c, 50, 3000)) {
            res.set_content(errJson("MoveL 速度须在 1~3000 之间"), "application/json"); return;
        }
        if (req.body.find("\"joints\"") != string::npos) {
            if (req.body.find("\"x\"") != string::npos || !jsonGetArray(req.body, "joints", c.v, 6)) {
                res.set_content(errJson("MoveL 关节目标必须单独提供 6 个关节角"), "application/json"); return;
            }
            c.type = MT_MOVEL_FROM_JOINTS;
            if (!enqueueCmd(c, res)) return;
            res.set_content(okJson("MoveL 关节目标已提交"), "application/json"); return;
        }
        if (!jsonGetDouble(req.body, "x", c.v[0]) || !jsonGetDouble(req.body, "y", c.v[1]) ||
            !jsonGetDouble(req.body, "z", c.v[2])) {
            res.set_content(errJson("参数错误: 需要 x y z (米)"), "application/json"); return;
        }
        const char* keys[] = {"yaw","pitch","roll","rx","ry","rz"};
        int mask = 0;
        for (int i = 0; i < 6; ++i) {
            if (req.body.find(string("\"") + keys[i] + "\"") == string::npos) continue;
            if (!jsonGetDouble(req.body, keys[i], c.v[3 + i % 3])) { mask = -1; break; }
            mask |= 1 << i;
        }
        if ((mask != 0 && mask != 7 && mask != 56) || !allFinite(c.v)) {
            res.set_content(errJson("姿态必须完整提供三个有效角度或全部省略"), "application/json"); return;
        }
        c.has_rpy = mask != 0;
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("MoveL 命令已下发 (注意大距离移动可能被安全检查拒绝)"), "application/json");
    });

    // POST /jog {"joint":1,"delta":5,"speed":20} 单关节步进 (正负号在 delta 里)
    svr.Post("/jog", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = CMD_JOG;
        double j = 0, d = 0;
        if (!jsonGetDouble(req.body, "joint", j) || !jsonGetDouble(req.body, "delta", d)) {
            res.set_content(errJson("参数错误: 需要 joint(1~6) 和 delta(度)"), "application/json"); return;
        }
        if (!(j >= 1 && j <= 6 && floor(j) == j) || !std::isfinite(d) || fabs(d) > 10 ||
            !motionSpeed(req.body, c, 20, 100)) {
            res.set_content(errJson("点动需要 J1~J6，步长不超过 10°，速度 1~100"), "application/json"); return;
        }
        c.joint = (int)j; c.v[0] = d;
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("Jog 命令已下发"), "application/json");
    });

    // POST /cartjog {"axis":"x","delta":10,"speed":50} 笛卡尔步进: 基坐标系单轴小步, 其余轴保持
    // axis: x/y/z 时 delta 单位 mm; axis: yaw/pitch/roll 时 delta 单位 度 (这里换算)
    // 服务端限幅: 平移 ≤100mm, 旋转 ≤30°, 防误发大步
    svr.Post("/cartjog", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = CMD_CARTJOG;
        string axis;
        double d = 0;
        if (!jsonGetString(req.body, "axis", axis) || !jsonGetDouble(req.body, "delta", d) ||
            !std::isfinite(d) || !motionSpeed(req.body, c, 50, 3000)) {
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
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("笛卡尔步进命令已下发"), "application/json");
    });

    // POST /vision/detect {"shape":"any|circle|rect|trapezoid"} 只识别，不运动
    svr.Post("/vision/detect", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_VISION_DETECT;
        string shapeStr = "any"; jsonGetString(req.body, "shape", shapeStr);
        c.vision_shape = parseVisionShape(shapeStr);
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("相机识别命令已下发，结果看状态卡"), "application/json");
    });

    // POST /vision/center {"shape":"any|...","speed":30} 识别并做一次XY对中
    svr.Post("/vision/center", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c; c.type = MT_VISION_CENTER;
        string shapeStr = "any"; jsonGetString(req.body, "shape", shapeStr);
        c.vision_shape = parseVisionShape(shapeStr);
        double sp = 30; if (jsonGetDouble(req.body, "speed", sp)) c.speed = sp;
        if (!enqueueCmd(c, res)) return;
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
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson(c.place_index >= 0 ? "视觉抓放命令已下发" : "视觉拾取命令已下发"), "application/json");
    });

    // POST /draw/generate {"image_base64":"...","filename":"a.png","width_mm":220,"height_mm":160,"center_x_mm":500,"center_y_mm":-200}
    // HTTP 线程只落盘上传图片并把生成命令推给规划线程; 真正调用 Python 生成器、解析 CSV 都在规划线程做。
    svr.Post("/draw/generate", [](const httplib::Request& req, httplib::Response& res) {
        string b64;
        if (!jsonGetString(req.body, "image_base64", b64) || b64.empty()) {
            res.set_content(errJson("参数错误: 缺少 image_base64 图片数据"), "application/json"); return;
        }
        string decoded;
        if (!base64Decode(b64, decoded) || decoded.empty()) {
            res.set_content(errJson("图片数据解码失败，请重新选择图片"), "application/json"); return;
        }
        if (decoded.size() > 8 * 1024 * 1024) {
            res.set_content(errJson("图片过大，请选择 8MB 以内的图片"), "application/json"); return;
        }
        MotionCmd c;
        c.type = MT_DRAW_GENERATE;
        c.v[0] = 220; c.v[1] = 160; c.v[2] = 0; c.v[3] = 0;
        jsonGetDouble(req.body, "width_mm", c.v[0]);
        jsonGetDouble(req.body, "height_mm", c.v[1]);
        jsonGetDouble(req.body, "center_x_mm", c.v[2]);
        jsonGetDouble(req.body, "center_y_mm", c.v[3]);
        if (!std::isfinite(c.v[0]) || !std::isfinite(c.v[1]) || !std::isfinite(c.v[2]) || !std::isfinite(c.v[3]) ||
            c.v[0] < 50.0 || c.v[0] > 500.0 || c.v[1] < 30.0 || c.v[1] > 500.0 ||
            fabs(c.v[2]) > 2000.0 || fabs(c.v[3]) > 2000.0) {
            res.set_content(errJson("参数错误: 绘图区宽须 50~500mm、高须 30~500mm、纸面中心须在 -2000~2000mm"), "application/json"); return;
        }
        string filename = "draw_input.png";
        jsonGetString(req.body, "filename", filename);
        string ext = ".png";
        size_t dot = filename.rfind('.');
        if (dot != string::npos) {
            string cand = filename.substr(dot);
            std::transform(cand.begin(), cand.end(), cand.begin(),
                           [](unsigned char ch) { return std::tolower(ch); });
            if (cand == ".png" || cand == ".jpg" || cand == ".jpeg" || cand == ".bmp" ||
                cand == ".webp" || cand == ".ppm" || cand == ".pgm") ext = cand;
        }
        c.draw_input = "draw_input" + ext;
        std::ofstream out(c.draw_input.c_str(), std::ios::binary | std::ios::trunc);
        if (!out) {
            res.set_content(errJson("保存上传图片失败，请检查运行目录写权限"), "application/json"); return;
        }
        out.write(decoded.data(), (std::streamsize)decoded.size());
        if (!out) {
            res.set_content(errJson("保存上传图片失败，请检查运行目录写权限"), "application/json"); return;
        }
        if (!enqueueCmd(c, res)) return;
        res.set_content(okJson("轨迹生成已开始，完成后请核对预览图和绘画状态"), "application/json");
    });

    // GET /draw/preview.png 返回最近一次生成的路径叠加预览图
    svr.Get("/draw/preview.png", [](const httplib::Request&, httplib::Response& res) {
        std::ifstream in("draw_preview.png", std::ios::binary);
        if (!in) {
            res.status = 404;
            res.set_content(errJson("还没有预览图，请先生成轨迹"), "application/json");
            return;
        }
        string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        res.set_content(content, "image/png");
    });

    svr.Get("/draw/trace.csv", [](const httplib::Request&, httplib::Response& res) {
        string filename;
        string csv = drawTraceCsv(&filename);
        if (csv.empty()) {
            res.status = 404;
            res.set_content("暂无记录。请在诊断或绘画结束后下载。", "text/plain; charset=UTF-8");
            return;
        }
        res.set_header("Content-Disposition", "attachment; filename=" + filename);
        res.set_header("Cache-Control", "no-store");
        res.set_content(csv, "text/csv; charset=UTF-8");
    });

    // 旧页面不能触发新试验，旧后端也没有这些新路由。
    svr.Post(R"(/draw/(short-x|short-y|y-return))", [](const httplib::Request&, httplib::Response& res) {
        res.set_content(errJson("旧版诊断已停用，请刷新配套网页并重新预览"), "application/json");
    });
    svr.Post(R"(/draw/check/v16/(A|B)/(x-5|y-5|y-10|y-20|y-40|y-80))", [](const httplib::Request& req, httplib::Response& res) {
        MotionCmd c;
        c.type = MT_DRAW;
        c.check_comp = req.path.find("/v16/B/") != string::npos;
        c.check_axis = req.path.find("/x-5") != string::npos ? 'X' : 'Y';
        c.check_mm = stoi(req.path.substr(req.path.rfind('-')+1));
        c.press_m = 0;
        c.lift_m = 0.01; // 只为通过公共参数检查，悬空分支没有升降动作。
        string revision, source, previewAxis;
        double previewUs, previewMm;
        auto reject = [&](const string& why) { res.set_content(errJson(why), "application/json"); };
        // 组别必须同时匹配实验版 URL 和本次预览，不能继承上一次的开关。
        const string groupKey = "\"preview_group\"";
        const size_t groupAt=req.body.find(groupKey);
        if (groupAt==string::npos || groupAt!=req.body.rfind(groupKey))
            return reject("请先预览并确认唯一的实验组别");
        istringstream groupValue(req.body.substr(groupAt+groupKey.size()));
        char sep, first, group, last, next;
        if (!(groupValue>>sep>>first) || !groupValue.get(group) || !groupValue.get(last) ||
            !(groupValue>>next) || sep!=':' || first!='"' || last!='"' ||
            (next!=',' && next!='}') || group!=(c.check_comp?'B':'A'))
            return reject("组别与预览不一致，已拒绝");
        for (const string& key : {"preview_axis","preview_mm","start_joints","start_xyz","source","revision","preview_us"}) {
            const string quoted="\""+key+"\"";
            if (req.body.find(quoted)!=req.body.rfind(quoted))
                return reject("悬空诊断字段重复，请重新预览");
        }
        // 仍只接受路由列出的固定距离。预览与所提交的方向、距离必须一致。
        if (!jsonGetString(req.body, "preview_axis", previewAxis) || previewAxis != string(1, c.check_axis) ||
            !jsonGetDouble(req.body, "preview_mm", previewMm) || previewMm != c.check_mm)
            return reject("请用 v16 网页重新预览并核对方向及距离");
        // 悬空速度与普通绘画速度分开。缺省、重复或非法值均拒绝，不自动限幅后运行。
        const string speedKey = "\"preview_speed_mm_s\"";
        const size_t pos = req.body.find(speedKey);
        if (pos == string::npos || req.body.rfind(speedKey) != pos)
            return reject("请用 v16 网页选择悬空速度并重新预览");
        istringstream value(req.body.substr(pos + speedKey.size()));
        char colon, end;
        if (!(value >> colon >> c.speed >> end) || colon != ':' || (end != ',' && end != '}') ||
            !(c.speed == 1 || c.speed == 1.25 || c.speed == 1.5 || c.speed == 2))
            return reject("悬空速度只能选择 1、1.25、1.5 或 2 mm/s");
        if (c.check_comp && !yExperimentAllowed(c.check_axis,c.check_mm,c.speed))
            return reject("B 组仅限 Y 单程 10 mm 悬空往返");
        double xyz[3];
        if (!jsonGetArray(req.body, "start_joints", c.v, 6) || !jsonGetArray(req.body, "start_xyz", xyz, 3) ||
            !jsonGetString(req.body, "revision", revision) || !jsonGetString(req.body, "source", source) ||
            !jsonGetDouble(req.body, "preview_us", previewUs) || !std::isfinite(previewUs))
            return reject("请用配套网页重新预览起点和距离");
        {
            lock_guard<mutex> commands(g_cmd_mutex);
            lock_guard<mutex> snapshot(g_status_mutex);
            const RobotStatus& s = g_robot_status;
            const long long now = steadyUs();
            if (g_motion_busy.load() || g_check_active || !g_cmd_queue.empty() || g_queue_remaining.load() ||
                g_stop_requested.load() || !PowerStatus.load() || NeedPowerOff.load() || NeedPowerOn.load() ||
                !s.is_powered || s.is_moving || s.busy || !drawBusReady(s) || now - s.sample_us > 100000)
                return reject("请检查使能、从站、反馈和静止状态");
            if (revision != to_string(g_check_revision) || source != (s.is_demo ? "demo" : "ethercat") ||
                previewUs > s.sample_us || now-previewUs > 60000000)
                return reject("预览已失效，请重新核对来源和起点");
            for (int j = 0; j < 6; ++j)
                if (!(fabs(c.v[j]-s.joint_angles[j]) <= 0.05)) return reject("起点已变，请重新预览");
            for (int j = 0; j < 3; ++j)
                if (!(fabs(xyz[j]-s.tool_position[j]) <= 0.0001)) return reject("起点位置已变，请重新预览");
            if (c.check_comp && !yExperimentPose(s.joint_angles,s.tool_position))
                return reject("超出 B 组历史姿态范围，未运动");
            // 消耗当前预览。X 对照、服务重启或停止均不限制下次重新预览的距离。
            c.check_revision = ++g_check_revision;
            c.check_queued_us = now;
            g_check_active = true;
            g_cmd_queue.push_back(c);
        }
        g_cmd_cv.notify_one();
        res.set_content(okJson("已提交单次悬空往返"), "application/json");
    });

    // POST /draw/start {"pen_down_z_mm":288,"lift_mm":15,"speed":30,"press_mm":1.2,"plane_a":..,"plane_b":..,"plane_c":..,"height_points":[[x,y,z],...]}
    // 平面三参数与高度点可选: 有平面时按 z=a*x+b*y+c 逐点算落笔高度, 高度点>=3 时再做 IDW 残差修正; 最后减 press_mm。
    svr.Post("/draw/start", [](const httplib::Request& req, httplib::Response& res) {
        if (req.body.find("preview_group")!=string::npos || req.body.find("check_comp")!=string::npos) {
            res.set_content(errJson("普通绘画不接受实验组别"),"application/json"); return;
        }
        if (!g_draw_ready.load() || g_draw_strokes.load() <= 0) {
            res.set_content(errJson("还没有可执行的绘画轨迹，请先上传图片并生成轨迹"), "application/json"); return;
        }
        MotionCmd c;
        c.type = MT_DRAW;
        double penZmm = 0.0;
        if (!jsonGetDouble(req.body, "pen_down_z_mm", penZmm) || !std::isfinite(penZmm) ||
            penZmm < -500.0 || penZmm > 2000.0) {
            res.set_content(errJson("参数错误: 请填写落笔高度 pen_down_z_mm"), "application/json"); return;
        }
        double liftMm = 15; jsonGetDouble(req.body, "lift_mm", liftMm);
        double sp = 30; jsonGetDouble(req.body, "speed", sp);
        double pressMm = 0.0;
        if ((req.body.find("\"press_mm\"") != string::npos && !jsonGetDouble(req.body, "press_mm", pressMm))
            || !std::isfinite(sp) || sp < 1 || sp > 50) {
            res.set_content(errJson("压笔值无效或速度不在 1~50 mm/s"), "application/json"); return;
        }
        if (!std::isfinite(liftMm) || liftMm < 5.0 || liftMm > 50.0) {
            res.set_content(errJson("参数错误: 抬笔高度须为 5~50mm"), "application/json"); return;
        }
        if (!std::isfinite(pressMm) || pressMm < 0.0 || pressMm > 3.0) {
            res.set_content(errJson("参数错误: 压笔深度须为 0~3mm"), "application/json"); return;
        }
        double pa = 0.0, pb = 0.0, pc = 0.0;
        bool hasPa = jsonGetDouble(req.body, "plane_a", pa);
        bool hasPb = jsonGetDouble(req.body, "plane_b", pb);
        bool hasPc = jsonGetDouble(req.body, "plane_c", pc);
        if (hasPa || hasPb || hasPc) {
            if (!(hasPa && hasPb && hasPc) || !std::isfinite(pa) || !std::isfinite(pb) || !std::isfinite(pc) ||
                fabs(pc) > 3.0) {
                res.set_content(errJson("参数错误: 纸面平面参数无效"), "application/json"); return;
            }
            // 地面/桌面近水平: |坡度|>0.01(222mm 上漂移 >2.2mm) 多半是高度点噪声
            // 或点集聚集拟合污染, 忽略平面改用固定落笔高度, 不因坏平面整单拒绝。
            if (fabs(pa) <= 0.01 && fabs(pb) <= 0.01) {
                c.has_plane = true;
                c.plane_a = pa;
                c.plane_b = pb;
                c.plane_c = pc;
            } else {
                cout << "[绘画] 纸面平面坡度过大(a=" << pa << ", b=" << pb << "), 已忽略平面改用固定落笔高度" << endl;
            }
        }
        {
            vector<double> hnums;
            if (jsonGetNumberArray(req.body, "height_points", hnums)) {
                if (hnums.size() % 3 != 0 || hnums.size() / 3 > 12) {
                    res.set_content(errJson("参数错误: height_points 须为三元组数组(最多12点)"), "application/json"); return;
                }
                for (size_t i = 0; i + 2 < hnums.size(); i += 3) {
                    double hx = hnums[i], hy = hnums[i + 1], hz = hnums[i + 2];
                    if (!std::isfinite(hx) || !std::isfinite(hy) || !std::isfinite(hz) ||
                        fabs(hx) > 3.0 || fabs(hy) > 3.0 || hz < -0.5 || hz > 2.0) {
                        res.set_content(errJson("参数错误: height_points 数值超出范围"), "application/json"); return;
                    }
                    c.draw_hpts.push_back(DrawHeightPt(hx, hy, hz));
                }
            }
        }
        c.pen_down_z_m = penZmm / 1000.0;
        c.lift_m = liftMm / 1000.0;
        c.press_m = pressMm / 1000.0;
        c.speed = sp;
        // 新请求检查当前设备状态。上一任务的取消标志由规划线程取出新命令时复位。
        {
            lock_guard<mutex> lk(g_status_mutex);
            const RobotStatus& s = g_robot_status;
            if (!s.is_powered || s.is_moving || !drawBusReady(s) || steadyUs() - s.sample_us > 100000) {
                res.set_content(errJson("绘画需已使能、静止且反馈有效，请核对设备状态"), "application/json"); return;
            }
        }
        {
            lock_guard<mutex> lk(g_cmd_mutex);
            if (g_motion_busy.load() || !g_cmd_queue.empty() || g_stop_requested.load() ||
                !PowerStatus.load() || NeedPowerOff.load()) {
                res.set_content(errJson("机器人未空闲，绘画未提交"), "application/json"); return;
            }
            g_cmd_queue.push_back(c);
        }
        g_cmd_cv.notify_one();
        res.set_content(okJson("绘画命令已下发，请确认笔尖位置和纸张固定，急停在手边"), "application/json");
    });

    // POST /draw/testpattern {"center_x_mm":140,"center_y_mm":477} 生成方向测试线(覆盖当前轨迹)
    // 含横(左右两向)、竖(上下两向)、斜向上、方框、圆; 用来区分“方向性离纸”和“区域性高度”问题。
    svr.Post("/draw/testpattern", [](const httplib::Request& req, httplib::Response& res) {
        if (g_motion_busy.load()) {
            res.set_content(errJson("机器人正在执行命令，请等停稳后再生成测试线"), "application/json"); return;
        }
        double cxmm = 140.0, cymm = 477.0;
        jsonGetDouble(req.body, "center_x_mm", cxmm);
        jsonGetDouble(req.body, "center_y_mm", cymm);
        if (!std::isfinite(cxmm) || !std::isfinite(cymm) || fabs(cxmm) > 2000.0 || fabs(cymm) > 2000.0) {
            res.set_content(errJson("参数错误: 测试线中心须在 -2000~2000mm"), "application/json"); return;
        }
        double cx = cxmm / 1000.0, cy = cymm / 1000.0;
        const double H = 0.040, O = 0.012;
        vector<DrawStrokePath> strokes;
        int points = 0;
        auto addStroke = [&](const vector<pair<double, double> >& pts) {
            DrawStrokePath sp;
            sp.join = false;
            sp.pts = pts;
            points += (int)pts.size();
            strokes.push_back(sp);
        };
        addStroke({{cx - H, cy}, {cx + H, cy}});                                   // 横: 左->右
        addStroke({{cx + H, cy + O}, {cx - H, cy + O}});                           // 横: 右->左
        addStroke({{cx - O, cy - H}, {cx - O, cy + H}});                           // 竖: 下->上(+Y)
        addStroke({{cx + O, cy + H}, {cx + O, cy - H}});                           // 竖: 上->下(-Y)
        addStroke({{cx - H, cy - H}, {cx + H, cy + H}});                           // 斜向上(+Y)
        addStroke({{cx - H, cy - H}, {cx + H, cy - H}, {cx + H, cy + H}, {cx - H, cy + H}, {cx - H, cy - H}});  // 方框
        {
            vector<pair<double, double> > circle;
            for (int i = 0; i <= 24; i++) {
                double a = 2.0 * M_PI * i / 24.0;
                circle.push_back(make_pair(cx + H * cos(a), cy + H * sin(a)));
            }
            addStroke(circle);                                                     // 圆
        }
        { lock_guard<mutex> lk(g_draw_mutex); g_draw_path = strokes; }
        int gen = g_draw_gen_id.load() + 1;
        g_draw_gen_id.store(gen);
        g_draw_strokes.store((int)strokes.size());
        g_draw_points.store(points);
        g_draw_ready.store(true);
        setDrawText("已生成方向测试线: 横线左右两向、竖线上下两向、斜向上、方框和圆。点开始绘画后看哪条线画不到。");
        cout << "[绘画] 已生成方向测试线: " << strokes.size() << " 笔, " << points << " 点" << endl;
        res.set_content(okJson("方向测试线已生成，请点开始绘画"), "application/json");
    });

    // POST /stop 停止当前运动并清空待执行队列 (示教回放也会被取消)
    svr.Post("/stop", [](const httplib::Request&, httplib::Response& res) {
        // 不排在长时间运动之后。实时线程负责清空运动库队列，HTTP 只清共享队列。
        cancelPendingMotion();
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
        if (!enqueueCmd(c, res)) return;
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
            if (!enqueueCmd(c, res)) return;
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
    cout << "[HTTP] v16 独立实验页 ./experiments/y_comp_v16/web/" << endl;
    // 从项目根目录运行，只共用 v15 的静态模型和库，页面必须配套。
    svr.set_mount_point("/", "./experiments/y_comp_v16/web");
    svr.set_mount_point("/libs", "./web/libs");
    svr.set_mount_point("/S5-90 Eco", "./web/S5-90 Eco");
    svr.Get("/", [](const httplib::Request&, httplib::Response& res) {
        res.set_redirect("/index.html");
    });

    if (localDemo) {
        cout << "[HTTP] 本地演示 http://127.0.0.1:18096/" << endl;
        svr.listen("127.0.0.1", 18096);
        return;
    }
    cout << "[HTTP] Server starting on 0.0.0.0:8080 (外部可访问)" << endl;
    cout << "[HTTP] 本机访问: http://localhost:8080" << endl;
    cout << "[HTTP] 外部访问: http://<工控机IP>:8080" << endl;
    svr.listen("0.0.0.0", 8080);
}

// ==================== 主函数 ====================
int main(int argc, char* argv[]) {
    bool localDemo = false;
// 未显式选择实验构建时，只允许本机模拟。
#if defined(S5_LOCAL_DEMO) || !defined(S5_V16_LAB)
    localDemo = true;
#endif
    bool force_demo = false;
    for (int i = 1; i < argc; i++) {
        if (string(argv[i]) == "--demo-local") localDemo = true;
        if (string(argv[i]) == "--demo") force_demo = true;
    }

    cout << "=== v16 独立悬空实验版，B 组仅限 Y 10 mm ===" << endl;

    // 1. 运动库 + 参数 (新臂标定值在这里统一设置; EtherCAT 线程和规划线程共用这一个对象)
    g_general_6s = new General_6S();
    setup_robot_params();

    // 2. 示教点读盘 (上次记录的点开机自动恢复)
    loadTeachPoints();

    // 3. EtherCAT: 失败就自动进演示模式 (网页照常能开, 关节是模拟动画)
    if (localDemo || force_demo) {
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
    http_server_thread(localDemo);
    return 0;
}
