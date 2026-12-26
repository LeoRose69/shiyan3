#include <unistd.h>
#include "inc/general_6s.h"
#include "inc/roscomm.h"
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>
#include <time.h>
#include <sys/mman.h>
#include <malloc.h>
#include <sched.h>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include "inc/eigen/Eigen/Eigen"
#include <deque>
#include <iostream>
#include <sstream>
#include <fstream>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <fcntl.h>
#include "inc/ecrt.h"

#include "MvCameraControl.h"
#include <opencv2/opencv.hpp>

/****************************************************************************/
using namespace Eigen;
extern General_6S *g_general_6s;

//  Application parameters
#define FREQUENCY 1000
#define CLOCK_TO_USE CLOCK_MONOTONIC

#define TARGET_POSITION 0 /*target position*/
#define CYCLIC_POSITION 8 /*Operation mode for 0x6060:0*/

/****************************************************************************/

#define NSEC_PER_SEC (1000000000L)
#define PERIOD_NS (NSEC_PER_SEC / FREQUENCY) /*本次设置周期PERIOD_NS为1ms*/

#define DIFF_NS(A, B) (((B).tv_sec - (A).tv_sec) * NSEC_PER_SEC + \
                       (B).tv_nsec - (A).tv_nsec)

#define TIMESPEC2NS(T) ((uint64_t)(T).tv_sec * NSEC_PER_SEC + (T).tv_nsec)

/****************************************************************************/

// EtherCAT
static ec_master_t *master = NULL;
static ec_master_state_t master_state = {};

static ec_domain_t *domain1 = NULL;
static ec_domain_state_t domain1_state = {};

static ec_slave_config_t *sc[8] = {};
static ec_slave_config_state_t sc_state[8] = {};

int flag[8] = {0};
int flag2 = 0;
int step_ms = 0;
/****************************************************************************/

// process data
static uint8_t *domain1_pd = NULL;

#define PANASONIC_5 0, 6 /*EtherCAT address on the bus*/
#define PANASONIC_4 0, 5 /*EtherCAT address on the bus*/
#define PANASONIC_3 0, 4 /*EtherCAT address on the bus*/
#define PANASONIC_2 0, 3 /*EtherCAT address on the bus*/
#define PANASONIC_1 0, 2 /*EtherCAT address on the bus*/
#define PANASONIC_0 0, 1 /*EtherCAT address on the bus*/
#define num_ 8

#define HITBOT_0 0, 7
#define MSC_Unit 0, 0
uint16_t a[8] = {0};
uint16_t p[8] = {0, 1, 2, 3, 4, 5, 6, 7};
#define VID_PID 0x0000060a, 0xed310001 /*Vendor ID, product code*/

#define VID_PID2 0x0000060a, 0x00000002

#define VID_PID3 0x0000060a, 0x00000001

//
bool PowerStatus = 0;
bool NeedPowerOn = 0;
bool NeedPowerOff = 0;
extern bool flag_jiazhua;
extern uint8_t part;

std::deque<double> angle_deque;

std::deque<double> angle_deque_out;
std::deque<int> tor_deque_out;
bool count_start = 0;

using namespace std;

std::deque<double> trajectory; // 队列存储整个路径中对应六个关节角度的插值

/*Offsets for PDO entries*/
static struct
{
    unsigned int ctrl_word[6];
    unsigned int operation_mode[6];
    unsigned int target_position[6];
    unsigned int error_code[6];
    unsigned int status_word[6];
    unsigned int modes_of_operation_display[6];
    unsigned int position_actual_value[6];
    // unsigned int touch_probe_status[6];
    // unsigned int touch_probe_pos1_pos_value[6];
    unsigned int following_error_actual_value[6];
    // unsigned int digital_inputs[6];
    unsigned int digital[6];
    unsigned int target_velocity[6];
    unsigned int target_torque[6];
    unsigned int dummy_byte1[6];
    unsigned int position_offset[6];
    unsigned int velocity_offset[6];
    unsigned int torque_offset[6];
    unsigned int velocity_actual_value[6];
    unsigned int torque_actual_value[6];
    unsigned int dummy_byte2[6];
    unsigned int modes_of_operation[6];
    // unsigned int BC[6];
    unsigned int F[6];
} offset;

static struct
{
    unsigned int write_output1;         // 写入数字输出状态
    unsigned int led_mode;              // LED状态
    unsigned int transfer_serial_index; // RS485串行输入序号
    unsigned int transfer_serial_data;  // RS485串行输入数据
    unsigned int read_io_input;         // 读取数字输入状态
    unsigned int switch_input;
    unsigned int receiver_status;       // RS485数据接收状态
    unsigned int received_data_length;  // RS485已接收数据长度
    unsigned int receiver_serial_index; // RS485串行输出序号
    unsigned int receiver_serial_data;  // RS485串行输出数据
    unsigned int transfer_enable;       // RS485控制字
} gripper_offset;

static struct
{
    unsigned int write_output_1_8; // 写入数字输出状态
    unsigned int write_output_9_16;
    unsigned int A_output1; //
    unsigned int A_output2; //
    unsigned int A_output3; //
    unsigned int A_output4;
    unsigned int read_input_1_8;  //
    unsigned int read_input_9_16; //
    unsigned int A_input1;        //
    unsigned int A_input2;        //
    unsigned int A_input3;        //
    unsigned int A_input4;        //
} msc_offset;

const static ec_pdo_entry_reg_t domain1_regs[] = {
    {PANASONIC_0, VID_PID, 0x6040, 0, &offset.ctrl_word[0]},
    {PANASONIC_0, VID_PID, 0x607A, 0, &offset.target_position[0]},
    {PANASONIC_0, VID_PID, 0x6060, 0, &offset.operation_mode[0]},
    {PANASONIC_0, VID_PID, 0x6041, 0, &offset.status_word[0]},
    {PANASONIC_0, VID_PID, 0x6064, 0, &offset.position_actual_value[0]},
    {PANASONIC_0, VID_PID, 0x6061, 0, &offset.modes_of_operation[0]},
    //
    {PANASONIC_1, VID_PID, 0x6040, 0, &offset.ctrl_word[1]},
    {PANASONIC_1, VID_PID, 0x607A, 0, &offset.target_position[1]},
    {PANASONIC_1, VID_PID, 0x6060, 0, &offset.operation_mode[1]},
    {PANASONIC_1, VID_PID, 0x6041, 0, &offset.status_word[1]},
    {PANASONIC_1, VID_PID, 0x6064, 0, &offset.position_actual_value[1]},
    {PANASONIC_1, VID_PID, 0x6061, 0, &offset.modes_of_operation[1]},
    //
    {PANASONIC_2, VID_PID, 0x6040, 0, &offset.ctrl_word[2]},
    {PANASONIC_2, VID_PID, 0x607A, 0, &offset.target_position[2]},
    {PANASONIC_2, VID_PID, 0x6060, 0, &offset.operation_mode[2]},
    {PANASONIC_2, VID_PID, 0x6041, 0, &offset.status_word[2]},
    {PANASONIC_2, VID_PID, 0x6064, 0, &offset.position_actual_value[2]},
    {PANASONIC_2, VID_PID, 0x6061, 0, &offset.modes_of_operation[2]},
    //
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

    // jiahzua
    {HITBOT_0, VID_PID2, 0x6200, 0x01, &gripper_offset.write_output1},         // 写入数字输出状态
    {HITBOT_0, VID_PID2, 0x2a00, 0x00, &gripper_offset.led_mode},              // LED状态
    {HITBOT_0, VID_PID2, 0x2022, 0x01, &gripper_offset.transfer_enable},       // RS485控制字
    {HITBOT_0, VID_PID2, 0x2022, 0x06, &gripper_offset.transfer_serial_index}, // RS485串行输入序号
    {HITBOT_0, VID_PID2, 0x2022, 0x07, &gripper_offset.transfer_serial_data},  // RS485串行输入数据
    {HITBOT_0, VID_PID2, 0x6000, 0x01, &gripper_offset.read_io_input},         // 读取数字输入状态
    {HITBOT_0, VID_PID2, 0x6000, 0x02, &gripper_offset.switch_input},          //
    {HITBOT_0, VID_PID2, 0x2022, 0x02, &gripper_offset.receiver_status},       // RS485数据接收状态
    {HITBOT_0, VID_PID2, 0x2022, 0x03, &gripper_offset.received_data_length},  // RS485已接收数据长度
    {HITBOT_0, VID_PID2, 0x2022, 0x04, &gripper_offset.receiver_serial_index}, // RS485串行输出序号
    {HITBOT_0, VID_PID2, 0x2022, 0x05, &gripper_offset.receiver_serial_data},  // RS485串行输出数据

    // msc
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

/***************************************************************************/
/*Config PDOs*/
static ec_pdo_entry_info_t device_pdo_entries[] = {
    {0x6040, 0x00, 16},
    {0x607a, 0x00, 32},
    {0x6060, 0x00, 8},
    {0x6041, 0x00, 16},
    {0x6064, 0x00, 32},
    {0x6061, 0x00, 8},

};

static ec_pdo_info_t device_pdos[] = {
    // RxPdo
    {0x1600, 3, device_pdo_entries + 0},
    // TxPdo
    {0x1A00, 3, device_pdo_entries + 3}

};

static ec_sync_info_t device_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device_pdos + 1, EC_WD_DISABLE},
    {0xFF}};

// jiazhua
ec_pdo_entry_info_t device2_pdo_entries[] = {
    {0x6200, 0x01, 8},
    {0x2a00, 0x00, 8},
    {0x2022, 0x01, 8},
    {0x2022, 0x06, 8},
    {0x2022, 0x07, 32},
    {0x6000, 0x01, 8},
    {0x6000, 0x02, 8},
    {0x2022, 0x02, 8},
    {0x2022, 0x03, 8},
    {0x2022, 0x04, 8},
    {0x2022, 0x05, 32},
};

ec_pdo_info_t device2_pdos[] = {
    {0x1600, 5, device2_pdo_entries + 0},
    {0x1a00, 6, device2_pdo_entries + 5},
};

ec_sync_info_t device2_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device2_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device2_pdos + 1, EC_WD_DISABLE},
    {0xff}};

// MSC
ec_pdo_entry_info_t device3_pdo_entries[] = {
    {0x6200, 0x01, 8},
    {0x6200, 0x02, 8},
    {0x6411, 0x01, 16},
    {0x6411, 0x02, 16},
    {0x6411, 0x03, 16},
    {0x6411, 0x04, 16},
    {0x6000, 0x01, 8},
    {0x6000, 0x02, 8},
    {0x6401, 0x01, 16},
    {0x6401, 0x02, 16},
    {0x6401, 0x03, 16},
    {0x6401, 0x04, 16},
};

ec_pdo_info_t device3_pdos[] = {
    {0x1600, 6, device3_pdo_entries + 0},
    {0x1a00, 6, device3_pdo_entries + 6},
};

ec_sync_info_t device3_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, device3_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, device3_pdos + 1, EC_WD_DISABLE},
    {0xff}};

static unsigned int counter = 0;
static unsigned int blink = 0;
static unsigned int sync_ref_counter = 0;
const struct timespec cycletime = {0, PERIOD_NS};

/*****************************************************************************/

struct timespec timespec_add(struct timespec time1, struct timespec time2)
{
    struct timespec result;

    if ((time1.tv_nsec + time2.tv_nsec) >= NSEC_PER_SEC)
    {
        result.tv_sec = time1.tv_sec + time2.tv_sec + 1;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec - NSEC_PER_SEC;
    }
    else
    {
        result.tv_sec = time1.tv_sec + time2.tv_sec;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
    }

    return result;
}

// jiazhua
// 发送Modbus指令到夹爪
void send_modbus_command(uint8_t Index, uint32_t data)
{
    EC_WRITE_U8(domain1_pd + gripper_offset.transfer_serial_index, Index);
    // usleep(100000);
    EC_WRITE_U32(domain1_pd + gripper_offset.transfer_serial_data, data);
    // usleep(100000);
}

// 设置数字输出状态
void set_msc_digital_output(uint8_t out1_state)
{
    EC_WRITE_U8(domain1_pd + msc_offset.write_output_1_8, out1_state);
}

void set_gripper_digital_output(uint8_t out2_state)
{
    EC_WRITE_U8(domain1_pd + gripper_offset.write_output1, out2_state);
}

// 读取数字输入状态
uint8_t read_gripper_digital_input()
{
    return EC_READ_U8(domain1_pd + msc_offset.read_input_1_8);
}

void print_current_pos(Encoder_Param encoder_param)
{
    double pos_cur_ang[6];                /// 当前位置角度值,角度制
    double pos_cur_ang_inc[6];            /// 当前位置角度值,角度制
    double pos_cur_ang_inc_zero_angle[6]; /// 当前位置角度值,角度制
    double inc;
    for (int i = 0; i < 6; i++)
    {
        pos_cur_ang[i] = g_general_6s->getActPositionAngle(i); /// 获取当前位置角度值
        pos_cur_ang_inc[i] = (pos_cur_ang[i] * encoder_param.direction[i] * encoder_param.reducRatio[i] + encoder_param.singleTurnEncoder[i] + encoder_param.deviation[i]) * (1 << encoder_param.encoderResolution[i]) / 360.0;
        // pos_cur_ang_inc[i] = angleToInc(pos_cur_ang[i],i,encoder_); ///获取当前位置角度值
        pos_cur_ang_inc_zero_angle[i] = pos_cur_ang_inc[i] * 360 / (1 << encoder_param.encoderResolution[i]) - encoder_param.singleTurnEncoder[i];
    }
    printf("current_pos %lf %lf %lf %lf %lf %lf \n", pos_cur_ang[0], pos_cur_ang[1], pos_cur_ang[2], pos_cur_ang[3], pos_cur_ang[4], pos_cur_ang[5]);
    printf("absolute_pos_inc %lf %lf %lf %lf %lf %lf \n", pos_cur_ang_inc[0], pos_cur_ang_inc[1], pos_cur_ang_inc[2], pos_cur_ang_inc[3], pos_cur_ang_inc[4], pos_cur_ang_inc[5]);
    printf("pos_offset_inc %lf %lf %lf %lf %lf %lf \n", pos_cur_ang_inc_zero_angle[0], pos_cur_ang_inc_zero_angle[1], pos_cur_ang_inc_zero_angle[2], pos_cur_ang_inc_zero_angle[3], pos_cur_ang_inc_zero_angle[4], pos_cur_ang_inc_zero_angle[5]);
}
/*****************************************************************************/

void check_domain1_state(void)
{
    ec_domain_state_t ds;

    ecrt_domain_state(domain1, &ds);

    if (ds.working_counter != domain1_state.working_counter)
        printf("Domain1: WC %u.\n", ds.working_counter);
    if (ds.wc_state != domain1_state.wc_state)
        printf("Domain1: State %u.\n", ds.wc_state);

    domain1_state = ds;
}

/*****************************************************************************/

void check_master_state(void)
{
    ec_master_state_t ms;

    ecrt_master_state(master, &ms);

    if (ms.slaves_responding != master_state.slaves_responding)
        printf("%u slave(s).\n", ms.slaves_responding);
    if (ms.al_states != master_state.al_states)
        printf("AL states: 0x%02X.\n", ms.al_states);
    if (ms.link_up != master_state.link_up)
        printf("Link is %s.\n", ms.link_up ? "up" : "down");

    master_state = ms;
}

/****************************************************************************/

void check_slave_config_states(ec_slave_config_t *sc, int i)
{

    ec_slave_config_state_t s;
    ecrt_slave_config_state(sc, &s);

    if (s.operational == 1)
        flag[i] = 1;
    sc_state[i] = s;
}

/****************************************************************************/

void cyclic_task()
{
    static uint16_t command = 0x004F; // 用来帮助判断状态字的值
    uint16_t status;                  // 读取伺服状态

    struct timespec wakeupTime, time;
#ifdef MEASURE_TIMING
    struct timespec startTime, endTime, lastStartTime = {};
    uint32_t period_ns = 0, exec_ns = 0, latency_ns = 0,
             latency_min_ns = 0, latency_max_ns = 0,
             period_min_ns = 0, period_max_ns = 0,
             exec_min_ns = 0, exec_max_ns = 0;
#endif

    // get current time
    clock_gettime(CLOCK_TO_USE, &wakeupTime);

    while (1)
    {
        wakeupTime = timespec_add(wakeupTime, cycletime);
        clock_nanosleep(CLOCK_TO_USE, TIMER_ABSTIME, &wakeupTime, NULL);
        ecrt_master_application_time(master, TIMESPEC2NS(wakeupTime));

#ifdef MEASURE_TIMING
        clock_gettime(CLOCK_TO_USE, &startTime);
        latency_ns = DIFF_NS(wakeupTime, startTime);
        period_ns = DIFF_NS(lastStartTime, startTime);
        exec_ns = DIFF_NS(lastStartTime, endTime);
        lastStartTime = startTime;

        if (latency_ns > latency_max_ns)
        {
            latency_max_ns = latency_ns;
        }
        if (latency_ns < latency_min_ns)
        {
            latency_min_ns = latency_ns;
        }
        if (period_ns > period_max_ns)
        {
            period_max_ns = period_ns;
        }
        if (period_ns < period_min_ns)
        {
            period_min_ns = period_ns;
        }
        if (exec_ns > exec_max_ns)
        {
            actualInc
                exec_max_ns = exec_ns;
        }
        if (exec_ns < exec_min_ns)
        {
            exec_min_ns = exec_ns;
        }
#endif

        // receive process data
        ecrt_master_receive(master);
        ecrt_domain_process(domain1);

        // check process data state (optional)
        // check_domain1_state();
        signed int actualInc[6];
        // 依次将六个位置实际值写入过程数据domain1_pd中
        for (unsigned int i = 0; i < 6; i++)
        {
            actualInc[i] = EC_READ_S32(domain1_pd + offset.position_actual_value[i]);
        }
        signed int actualtor[6];

        g_general_6s->set_act_inc(actualInc); // 写入真实编码值

        if (counter)
        {
            counter--;
        }
        else
        {
            // do this at 1 Hz
            counter = FREQUENCY * 2;
            // printf("Inc %d %d %d %d %d %d \n", actualInc[0], actualInc[1], actualInc[2], actualInc[3], actualInc[4], actualInc[5]);
            //  check for master state (optional)
            // check_master_state();
            // check for slave configuration state(s)
            for (int i = 0; i < 8; i++) // 检查从站
            {
                check_slave_config_states(sc[i], i);
                // cout << flag[0] << " " << flag[1] << " " << flag[2] << " " << flag[3] << " " << flag[4] << " " << flag[5] << " " << flag[6] << " " << flag[7] << "\n";
            }

            if (!PowerStatus && NeedPowerOn)
            {

                if (flag[0] == 1 && flag[1] == 1 && flag[2] == 1 && flag[3] == 1 && flag[4] == 1 && flag[5] == 1 && flag[6] == 1 && flag[7] == 1 && flag2 == 0)
                {
                    for (int i = 0; i < 6; i++)
                    {
                        EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0080);
                    }

                    flag2 = 2;
                }
                else if (flag2 == 2)
                {
                    for (int i = 0; i < 6; i++)
                    {
                        EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0006);
                    }
                    flag2 = 3;
                }
                else if (flag2 == 3)
                {
                    for (int i = 0; i < 6; i++)
                    {
                        EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x0007);
                        EC_WRITE_S8(domain1_pd + offset.operation_mode[i], CYCLIC_POSITION);
                        EC_WRITE_S32(domain1_pd + offset.target_position[i], actualInc[i]);
                    }
                    flag2 = 4;
                }
                else if (flag2 == 4)
                {
                    for (int i = 0; i < 6; i++)
                    {
                        EC_WRITE_U16(domain1_pd + offset.ctrl_word[i], 0x000f);
                        EC_WRITE_S32(domain1_pd + offset.target_position[i], actualInc[i]);
                    }
                    flag2 = 5;
                    printf("Power Up");
                    PowerStatus = 1;
                    NeedPowerOn = 0;
                }
            }

#ifdef MEASURE_TIMING
            // output timing stats
            printf("period     %10u ... %10u\n",
                   period_min_ns, period_max_ns);
            printf("exec       %10u ... %10u\n",
                   exec_min_ns, exec_max_ns);
            printf("latency    %10u ... %10u\n",
                   latency_min_ns, latency_max_ns);
            period_max_ns = 0;
            period_min_ns = 0xffffffff;
            exec_max_ns = 0;
            exec_min_ns = 0xffffffff;
            latency_max_ns = 0;
            latency_min_ns = 0xffffffff;
#endif
            // calculate new process data
            blink = !blink;
        }

        /*主程序*/

        if (PowerStatus && !g_general_6s->get_angle_deque().empty())
        {
            for (int i = 0; i < 6; i++)
            {
                EC_WRITE_S32(domain1_pd + offset.target_position[i], g_general_6s->set_target_pos_to_servo(i));
                actualtor[i] = EC_READ_S16(domain1_pd + offset.torque_actual_value[i]);
                tor_deque_out.push_back(actualtor[i]);
                angle_deque_out.push_back(g_general_6s->getActPositionAngle(i));
            }
        }

        if (flag_jiazhua)
        {
            set_gripper_digital_output(part);
            cout << "夹爪接受成功： " << hex << static_cast<int>(part) << dec << endl;
            flag_jiazhua = 0;
        }

        if (sync_ref_counter)
        {
            sync_ref_counter--;
        }
        else
        {
            sync_ref_counter = 1;

            clock_gettime(CLOCK_TO_USE, &time);
            ecrt_master_sync_reference_clock(master);
        }
        ecrt_master_sync_slave_clocks(master);

        // send process data
        ecrt_domain_queue(domain1);
        ecrt_master_send(master);

#ifdef MEASURE_TIMING
        clock_gettime(CLOCK_TO_USE, &endTime);
#endif
    }
}

void check_angle_queue_empty()
{
    while (PowerStatus)
    {
        if (g_general_6s->get_angle_deque().empty() && PowerStatus) // 判断运动状态
        {
            NeedPowerOff = 1;
            return;
        }
        sleep(1);
    }
}

void get_joint_Position(VectorXd &position_current_angle)
{
    for (int i = 0; i < 6; i++)
    {
        position_current_angle[i] = g_general_6s->getActPositionAngle(i); // 获取当前位置角度值
    }
}

void move_home_position(double velocityPercent_joint_test = 50)
{
    VectorXd origin_point_joint_test = VectorXd::Zero(6);
    VectorXd target_point_joint_test(6);         // 目标位置,角度制
    VectorXd velocity_current_joint_test(6);     // 当前速度,角度制
    VectorXd acceleration_current_joint_test(6); // 当前加速度,角度制

    // 设置目标位置角度值，从当前位置开始运动固定角度
    target_point_joint_test(0) = 0;
    target_point_joint_test(1) = 0;
    target_point_joint_test(2) = 0;
    target_point_joint_test(3) = 0;
    target_point_joint_test(4) = 0;
    target_point_joint_test(5) = 0;
    velocity_current_joint_test << 0, 0, 0, 0, 0, 0;     // 设置当前速度
    acceleration_current_joint_test << 0, 0, 0, 0, 0, 0; // 设置当前加速度
    double Ts_joint_test = 0.001;                        // 设置运动周期
    // double velocityPercent_joint_test = 50;              // 设置速度百分比
    double accelerationPercent_joint_test = 10; // 设置加速度百分比
    double decelerationPercent_joint_test = 10; // 设置减速度百分比
    double jacobiPercent_joint_test = 10;       // 设置雅可比速度百分比 ，这些参数对应的是什么

    //************************************ 计算关节角度插补 ********************************
    std::deque<double> trajectory_joint_test; // 队列存储整个路径中对应六个关节角度的插值

    get_joint_Position(origin_point_joint_test);

    // 计算完整个运动过程的的六关节角度序列，存入trajectory_joint_test队列中
    g_general_6s->move_joint_interp(target_point_joint_test,
                                    origin_point_joint_test, velocity_current_joint_test, acceleration_current_joint_test, Ts_joint_test, velocityPercent_joint_test,
                                    accelerationPercent_joint_test, decelerationPercent_joint_test, jacobiPercent_joint_test, trajectory_joint_test);

    if (!PowerStatus)       // 判断使能状态
        NeedPowerOn = true; // 开启使能

    // 插补轨迹写入运动队列
    g_general_6s->add_angle_deque(trajectory_joint_test); // 设置运动轨迹，整个轨迹的关节角度序列
}

void joint_motion_test(VectorXd joint_angles_degree_offset, VectorXd origin_point_joint_test, VectorXd &target_point_joint_test, VectorXd &target_point_cartesian_test, double velocityPercent_joint_test = 50)
{
    VectorXd velocity_current_joint_test(6);     // 当前速度,角度制
    VectorXd acceleration_current_joint_test(6); // 当前加速度,角度制
    MatrixXd trans_matrix;

    target_point_joint_test = joint_angles_degree_offset + origin_point_joint_test;

    velocity_current_joint_test << 0, 0, 0, 0, 0, 0;     // 设置当前速度
    acceleration_current_joint_test << 0, 0, 0, 0, 0, 0; // 设置当前加速度
    double Ts_joint_test = 0.001;                        // 设置运动周期
    // double velocityPercent_joint_test = 50;              // 设置速度百分比
    double accelerationPercent_joint_test = 10; // 设置加速度百分比
    double decelerationPercent_joint_test = 10; // 设置减速度百分比
    double jacobiPercent_joint_test = 10;       // 设置雅可比速度百分比 ，这些参数对应的是什么

    //************************************ 计算关节角度插补 ********************************
    std::deque<double> trajectory_joint_test; // 队列存储整个路径中对应六个关节角度的插值

    // 计算完整个运动过程的的六关节角度序列，存入trajectory_joint_test队列中
    g_general_6s->move_joint_interp(target_point_joint_test,
                                    origin_point_joint_test, velocity_current_joint_test, acceleration_current_joint_test, Ts_joint_test, velocityPercent_joint_test,
                                    accelerationPercent_joint_test, decelerationPercent_joint_test, jacobiPercent_joint_test, trajectory_joint_test);

    if (!PowerStatus)       // 判断使能状态
        NeedPowerOn = true; // 开启使能

    // 插补轨迹写入运动队列
    g_general_6s->add_angle_deque(trajectory_joint_test); // 设置运动轨迹，整个轨迹的关节角度序列

    return;
}

/****************************************************************************/
VectorXd lining_motion_test(double x, double y, double z, VectorXd origin_point_angle_degree, VectorXd origin_point_cartesian_coordinate, VectorXd &target_point_joint_test, VectorXd &target_point_cartesian_coordinate, double velocityPercent_joint_test = 50)
{
    double velocity_current_rectangular;     // 当前速度
    double acceleration_current_rectangular; // 当前加速度
    MatrixXd trans_matrix;                   // 存储正解矩阵
    Matrix3d rotate_matrix;
    Vector3d rpy;

    g_general_6s->calc_forward_kin(origin_point_angle_degree, trans_matrix);
    rotate_matrix << trans_matrix(0, 0), trans_matrix(0, 1), trans_matrix(0, 2), trans_matrix(1, 0), trans_matrix(1, 1), trans_matrix(1, 2), trans_matrix(2, 0), trans_matrix(2, 1), trans_matrix(2, 2);

    double gamma = atan2(trans_matrix(1, 0), trans_matrix(0, 0));
    double beta = atan2(-trans_matrix(2, 0), sqrt(pow(trans_matrix(2, 1), 2) + pow(trans_matrix(2, 2), 2)));
    double alpha = atan2(trans_matrix(2, 1), trans_matrix(2, 2));

    rpy << gamma, beta, alpha;
    origin_point_cartesian_coordinate << trans_matrix(0, 3), trans_matrix(1, 3), trans_matrix(2, 3), rpy(0), rpy(1), rpy(2);

    // 设置目标笛卡尔直角坐标，在起始笛卡尔直角坐标上平移所得
    target_point_cartesian_coordinate(0) = origin_point_cartesian_coordinate[0] + x;
    target_point_cartesian_coordinate(1) = origin_point_cartesian_coordinate[1] + y;
    target_point_cartesian_coordinate(2) = origin_point_cartesian_coordinate[2] + z;
    target_point_cartesian_coordinate(3) = origin_point_cartesian_coordinate[3];
    target_point_cartesian_coordinate(4) = origin_point_cartesian_coordinate[4];
    target_point_cartesian_coordinate(5) = origin_point_cartesian_coordinate[5];
    // 由目标笛卡尔直角坐标，通过逆解计算目标关节角度值
    trans_matrix = g_general_6s->rpy_2_tr(target_point_cartesian_coordinate);
    g_general_6s->calc_inverse_kin(trans_matrix, origin_point_angle_degree, target_point_joint_test);

    velocity_current_rectangular = 0.0;                               // 设置当前速度
    acceleration_current_rectangular = 0.0;                           // 设置当前加速度
    double Ts_joint = 0.001;                                          // 设置运动周期
    double maxVelocityLimit = 200 * velocityPercent_joint_test / 100; // 设置最大直线速度
    double maxAccelerationLimit = 1800;                               // 设置最大直线加速度
    double maxDecelerationLimit = -1800;                              // 设置最大直线减速度
    double maxJerkLimit = 100;                                        // 设置最大雅可比速度

    //************************************ 计算关节角度插补 ********************************
    std::deque<double> trajectory_line; // 队列存储整个路径中对应六个关节角度的插值
    // 计算完整个运动过程的的六关节角度序列，存入trajectory_joint队列中
    g_general_6s->move_line_interp(target_point_cartesian_coordinate,
                                   origin_point_cartesian_coordinate, origin_point_angle_degree, velocity_current_rectangular, acceleration_current_rectangular, Ts_joint, maxVelocityLimit,
                                   maxAccelerationLimit, maxDecelerationLimit, maxJerkLimit, trajectory_line);
    std::cout << trajectory_line.size() << endl;

    if (!PowerStatus)    // 判断使能状态
        NeedPowerOn = 1; // 开启使能

    // 插补轨迹写入运动队列
    g_general_6s->add_angle_deque(trajectory_line); // 设置运动轨迹，整个轨迹的关节角度序列
    return target_point_cartesian_coordinate;
}

VectorXd circling_motion_test(double xm, double ym, double zm,
                              double xe, double ye, double ze,
                              VectorXd &origin_point_angle_degree,
                              VectorXd &origin_point_cartesian_coordinate,
                              VectorXd &target_point_joint_test,
                              VectorXd &target_point_cartesian_coordinate)
{
    Eigen::MatrixXd trans_matrix(4, 4);
    g_general_6s->calc_forward_kin(origin_point_angle_degree, trans_matrix);

    double gamma = atan2(trans_matrix(1, 0), trans_matrix(0, 0));
    double beta = atan2(-trans_matrix(2, 0), sqrt(pow(trans_matrix(2, 1), 2) + pow(trans_matrix(2, 2), 2)));
    double alpha = atan2(trans_matrix(2, 1), trans_matrix(2, 2));

    origin_point_cartesian_coordinate.resize(6);
    origin_point_cartesian_coordinate << trans_matrix(0, 3), trans_matrix(1, 3), trans_matrix(2, 3),
        gamma, beta, alpha;

    // 中间点 / 终点：在起点基础上平移
    Eigen::VectorXd via_point_cartesian_coordinate(6);
    via_point_cartesian_coordinate = origin_point_cartesian_coordinate;
    via_point_cartesian_coordinate(0) += xm;
    via_point_cartesian_coordinate(1) += ym;
    via_point_cartesian_coordinate(2) += zm;

    target_point_cartesian_coordinate.resize(6);
    target_point_cartesian_coordinate = origin_point_cartesian_coordinate;
    target_point_cartesian_coordinate(0) += xe;
    target_point_cartesian_coordinate(1) += ye;
    target_point_cartesian_coordinate(2) += ze;

    // 速度/加速度（和你的直线测试保持一致即可）
    double velocity_current_rectangular = 0.0;
    double acceleration_current_rectangular = 0.0;

    // 采样周期与约束（直接复用你直线测试的参数）
    velocity_current_rectangular = 0.0;     // 设置当前速度
    acceleration_current_rectangular = 0.0; // 设置当前加速度
    double Ts_joint = 0.001;                // 设置运动周期
    double maxVelocityLimit = 200;          // 设置最大直线速度
    double maxAccelerationLimit = 1800;     // 设置最大直线加速度
    double maxDecelerationLimit = -1800;    // 设置最大直线减速度
    double maxJerkLimit = 100;              // 设置最大雅可比速度

    std::deque<double> trajectory_circle;

    // 关键：调用你改造后的“圆弧插补（输出关节序列）”
    g_general_6s->move_circle_interp(target_point_cartesian_coordinate,
                                     via_point_cartesian_coordinate,
                                     origin_point_cartesian_coordinate,
                                     origin_point_angle_degree,
                                     velocity_current_rectangular,
                                     acceleration_current_rectangular,
                                     Ts_joint,
                                     maxVelocityLimit,
                                     maxAccelerationLimit,
                                     maxDecelerationLimit,
                                     maxJerkLimit,
                                     trajectory_circle);

    std::cout << "circle traj size = " << trajectory_circle.size() << std::endl;

    if (!PowerStatus)
        NeedPowerOn = 1;

    for (int i = 0; i < (int)trajectory_circle.size(); i++)
    {
        std::cout << trajectory_circle[i] << " ";
        if (i % 6 == 5)
            std::cout << "\n";
    }

    g_general_6s->add_angle_deque(trajectory_circle);
    return target_point_cartesian_coordinate;
}

void test_robot_move_demo()
{
    VectorXd position_joint(6);         // 初始关节位置
    VectorXd target_point_joint(6);     // 目标关节位置
    VectorXd target_point_cartesian(6); // 目标直角坐标

    // 1. 复位
    // move_home_position();
    // sleep(10);

    // VectorXd joint_angles_degree_offset(6);
    // joint_angles_degree_offset << -20, 25, -25, 5, -30, 30;
    // get_joint_Position(position_joint);
    // joint_motion_test(joint_angles_degree_offset, position_joint, target_point_joint, target_point_cartesian);
    // sleep(10);
    // check_angle_queue_empty();

    // get_joint_Position(position_joint);
    // lining_motion_test(0, 0, -0.05, position_joint, target_point_joint, target_point_joint, target_point_cartesian);
    // sleep(5);

    check_angle_queue_empty();
    get_joint_Position(position_joint);
    circling_motion_test(20, 20, 50, 100, 0, 0,
                         position_joint,
                         target_point_cartesian,
                         target_point_joint,
                         target_point_cartesian);
}

void general_init()
{
    /// 设置DH参数
    DH_param dh_example;
    dh_example.a[0] = 0.0; // L6
    dh_example.a[1] = 0;   // L2

    dh_example.a[2] = 0.425; // L3
    dh_example.a[3] = 0.330;
    dh_example.a[4] = 0.0;
    dh_example.a[5] = 0.0;
    dh_example.alpha[0] = 0;
    dh_example.alpha[1] = -M_PI / 2;
    dh_example.alpha[2] = 0;
    dh_example.alpha[3] = 0;
    dh_example.alpha[4] = M_PI / 2;
    dh_example.alpha[5] = -M_PI / 2;
    dh_example.d[0] = 0; // L1
    dh_example.d[1] = 0; // L7
    dh_example.d[2] = 0;
    dh_example.d[3] = 0.191; // L4
    dh_example.d[4] = 0.164;
    dh_example.d[5] = 0.1665; // L5
    dh_example.theta[0] = 0;
    dh_example.theta[1] = -M_PI / 2;
    dh_example.theta[2] = 0;
    dh_example.theta[3] = M_PI / 2;
    dh_example.theta[4] = 0;
    dh_example.theta[5] = 0;

    Decare_Para decare;
    decare.maxacc = 5;
    decare.maxdec = -5;
    decare.maxjerk = 10000;
    decare.maxvel = 3000;

    Motor_Param motor_pa;
    motor_pa.encoder.reducRatio[0] = 1;
    motor_pa.encoder.reducRatio[1] = 1;
    motor_pa.encoder.reducRatio[2] = 1;
    motor_pa.encoder.reducRatio[3] = 1;
    motor_pa.encoder.reducRatio[4] = 1;
    motor_pa.encoder.reducRatio[5] = 1;

    motor_pa.encoder.singleTurnEncoder[0] = -46.335526 + (-148.546142);
    motor_pa.encoder.singleTurnEncoder[1] = -55.025024 + 5.156021;
    motor_pa.encoder.singleTurnEncoder[2] = -107.322006 + 117.320938;
    motor_pa.encoder.singleTurnEncoder[3] = -33.737640 + (-18.392487);
    motor_pa.encoder.singleTurnEncoder[4] = 38.137665 + 18.679504;
    motor_pa.encoder.singleTurnEncoder[5] = 38.006516 - 3.749772;

    motor_pa.encoder.direction[0] = 1;
    motor_pa.encoder.direction[1] = 1;
    motor_pa.encoder.direction[2] = -1;
    motor_pa.encoder.direction[3] = 1;
    motor_pa.encoder.direction[4] = 1;
    motor_pa.encoder.direction[5] = 1;

    motor_pa.RatedVel_rpm[0] = 49.5;
    motor_pa.RatedVel_rpm[1] = 49.5;
    motor_pa.RatedVel_rpm[2] = 49.5;
    motor_pa.RatedVel_rpm[3] = 34.6;
    motor_pa.RatedVel_rpm[4] = 34.6;
    motor_pa.RatedVel_rpm[5] = 34.6;

    for (int i = 0; i < 6; i++)
    {
        motor_pa.encoder.deviation[i] = 0;
        motor_pa.encoder.encoderResolution[i] = 19;
        motor_pa.maxAcc[i] = 1.0;
        motor_pa.maxDecel[i] = -1.0;
        motor_pa.maxRotSpeed[i] = 5000;
        motor_pa.RatedVel[i] = motor_pa.RatedVel_rpm[i] * 6 / motor_pa.encoder.reducRatio[i];
        motor_pa.DeRatedVel[i] = -motor_pa.RatedVel[i];
    }
    g_general_6s->set_param(motor_pa.encoder, motor_pa, dh_example, decare);
}

int StartEC()
{
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        perror("mlockall failed");
        return -1;
    }

    master = ecrt_request_master(0);
    if (!master)
        return -1;

    domain1 = ecrt_master_create_domain(master);
    if (!domain1)
        return -1;

    // Create configuration for bus coupler
    for (int i = 0; i < num_; i++)
    {

        if (i == 0)
        {
            if (!(sc[i] = ecrt_master_slave_config(master, a[i], p[i], VID_PID3)))
            {
                fprintf(stderr, "Failed to get slave %d configuration.\n", i);
                return -1;
            }

            if (ecrt_slave_config_pdos(sc[i], EC_END, device3_syncs))
            {
                fprintf(stderr, "Failed to configure slave %d PDOs.\n", i);
                return -1;
            }
        }

        else if (i > 0 && i < 7)
        {
            if (!(sc[i] = ecrt_master_slave_config(master, a[i], p[i], VID_PID)))
            {
                fprintf(stderr, "Failed to get slave %d configuration.\n", i);
                return -1;
            }

            if (ecrt_slave_config_pdos(sc[i], EC_END, device_syncs))
            {
                fprintf(stderr, "Failed to configure slave %d PDOs.\n", i);
                return -1;
            }
        }

        // jiazhua
        else
        {
            if (!(sc[i] = ecrt_master_slave_config(master, a[i], p[i], VID_PID2)))
            {
                fprintf(stderr, "Failed to get slave %d configuration.\n", i);
                return -1;
            }

            if (ecrt_slave_config_pdos(sc[i], EC_END, device2_syncs))
            {
                fprintf(stderr, "Failed to configure slave %d PDOs.\n", i);
                return -1;
            }
        }
    }
    printf("*Success to configuring slave PDOs*\n");

    if (ecrt_domain_reg_pdo_entry_list(domain1, domain1_regs))
    {
        fprintf(stderr, "PDO entry registration failed!\n");
        exit(EXIT_FAILURE);
    }

    // configure SYNC signals for this slave
    for (int i = 0; i < num_; i++)
    {
        ecrt_slave_config_dc(sc[i], 0x0300, PERIOD_NS, PERIOD_NS / 2, 0, 0);
    }

    printf("Activating master...\n");
    if (ecrt_master_activate(master))
        return -1;

    if (!(domain1_pd = ecrt_domain_data(domain1)))
    {
        return -1;
    }

    struct sched_param param = {};
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);

    // printf("Using priority %i.", param.sched_priority);
    // if (sched_setscheduler(0, SCHED_FIFO, &param) == -1)
    // {
    //     perror("sched_setscheduler failed");
    // }

    printf("Starting cyclic function.\n");
    cyclic_task();
    return 0;
}

#define LISTEN_PORT 4000

// ===================== Material Detection Camera Module =====================
// 供 TCP_server 在收到 START 命令时调用：抓取一帧 -> 识别(CIRCLE/RECT/TRAPEZOID) -> 输出中心像素与推荐 MOVEL(dx,dy)
// 注意：坐标算法与阈值保持与你已验证版本一致；仅将其封装为可调用函数。
// ===========================================================================

namespace material_detect
{

    using cv::Mat;
    using cv::Point;
    using cv::Point2f;
    using cv::Vec3f;

    static const int WIN_W = 800;
    static const int WIN_H = 600;
    static const double WIN_CENTER_U = WIN_W / 2.0;
    static const double WIN_CENTER_V = WIN_H / 2.0;

    // 固定拍照位姿下的 TCP 世界坐标（保持不改）
    static const double CAPTURE_TCP_X = -0.0375;
    static const double CAPTURE_TCP_Y = -0.4555;


    // ===== START 动态追踪（仅X方向）辅助：画面按 Y(v) 方向三等分 =====
// 注意：相机视角坐标系与机械臂坐标系存在轴映射关系（已按你的最新现场反馈修正正负方向）：
//   - 物料位于画面 Y 轴“负方向”（更靠上，v 更小）时：机器人应当往 X 轴负方向移动（MOVEL -X）
//   - 物料位于画面 Y 轴“正方向”（更靠下，v 更大）时：机器人应当往 X 轴正方向移动（MOVEL +X）
//
// 规则（仅动 X；Y/Z 恒为 0；每次步进固定 0.005m）：
//  - 若物料中心 v < 1/3H（画面更靠上，Y负方向）：MOVEL  -0.005 0 0
//  - 若物料中心 v > 2/3H（画面更靠下，Y正方向）：MOVEL  +0.005 0 0
//  - 中间 1/3H：不动作（安全区）
static inline double recommendTrackMoveX(double pv)
{
    const double top = WIN_H / 3.0;
    const double bottom = 2.0 * WIN_H / 3.0;

    const double step = 0.005; // 每次追踪步进（米）
    if (pv < top)    return -step;  // 画面上方（Y负方向）=> 机器人 -X
    if (pv > bottom) return  step;  // 画面下方（Y正方向）=> 机器人 +X
    return 0.0;                     // 安全区
}

// Homography（保持不改）
    static const double H00 = -1.91398600e-06;
    static const double H01 = 1.89101383e-04;
    static const double H02 = -2.15120714e-01;
    static const double H10 = -1.97851782e-04;
    static const double H11 = 2.90923521e-05;
    static const double H12 = -3.32844851e-01;
    static const double H20 = 1.34973754e-05;
    static const double H21 = -6.93839004e-05;
    static const double H22 = 1.00000000e+00;

    static inline void pixelToWorldByH(double pu, double pv, double &xw, double &yw)
    {
        double denom = H20 * pu + H21 * pv + H22;
        xw = (H00 * pu + H01 * pv + H02) / denom;
        yw = (H10 * pu + H11 * pv + H12) / denom;
    }

    // 由像素中心点计算推荐相对位移 dx,dy（保持你原来的坐标算法：Homography）
    static inline void calcDeltaXY(double pu, double pv, double &dx, double &dy)
    {
        double x_tar = 0.0, y_tar = 0.0;
        pixelToWorldByH(pu, pv, x_tar, y_tar);
        dx = x_tar - CAPTURE_TCP_X;
        dy = y_tar - CAPTURE_TCP_Y;
    }

    enum ShapeType
    {
        SHAPE_NONE = 0,
        SHAPE_CIRCLE,
        SHAPE_RECT,
        SHAPE_TRAPEZOID
    };

    static inline const char *shapeName(ShapeType t)
    {
        switch (t)
        {
        case SHAPE_CIRCLE:
            return "CIRCLE";
        case SHAPE_RECT:
            return "RECT";
        case SHAPE_TRAPEZOID:
            return "TRAPEZOID";
        default:
            return "NONE";
        }
    }

    struct DetectionResult
    {
        ShapeType shape = SHAPE_NONE;
        double pu = 0.0;
        double pv = 0.0;
        double dx = 0.0;
        double dy = 0.0;
        double r = 0.0; // circle radius if circle
    };

    // -------- circle (保持你已验证版本阈值不变：HoughCircles param2=30, r in [20,300]) --------
    static bool detectBestCircle(const Mat &bgr800x600, Vec3f &bestCircle)
    {
        Mat gray, blurImg;
        cv::cvtColor(bgr800x600, gray, cv::COLOR_BGR2GRAY);
        cv::medianBlur(gray, blurImg, 7);

        std::vector<Vec3f> circles;
        cv::HoughCircles(
            blurImg,
            circles,
            cv::HOUGH_GRADIENT,
            1.2,
            WIN_H / 6.0,
            120,
            30,
            20, 300);

        if (circles.empty())
            return false;

        int bestIdx = 0;
        for (int i = 1; i < (int)circles.size(); ++i)
            if (circles[i][2] > circles[bestIdx][2])
                bestIdx = i;

        bestCircle = circles[bestIdx];
        return true;
    }

    // -------- rect (保持你已验证版本：Otsu+形态学，近直角 maxAbsCos<0.25，MIN_AREA=2500) --------
    static inline double angleCos(const Point &a, const Point &b, const Point &c)
    {
        Point2f v1((float)(a.x - b.x), (float)(a.y - b.y));
        Point2f v2((float)(c.x - b.x), (float)(c.y - b.y));
        double dot = v1.x * v2.x + v1.y * v2.y;
        double n1 = std::sqrt(v1.x * v1.x + v1.y * v1.y);
        double n2 = std::sqrt(v2.x * v2.x + v2.y * v2.y);
        if (n1 < 1e-6 || n2 < 1e-6)
            return 1.0;
        return dot / (n1 * n2);
    }

    static bool detectBestRect(const Mat &bgr800x600, std::vector<Point> &bestQuad, Point2f &bestCenter, double &bestArea)
    {
        bestArea = 0.0;
        bestQuad.clear();

        Mat gray, blurImg, binImg;
        cv::cvtColor(bgr800x600, gray, cv::COLOR_BGR2GRAY);
        cv::GaussianBlur(gray, blurImg, cv::Size(7, 7), 0);

        cv::threshold(blurImg, binImg, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

        double whiteRatio = (double)cv::countNonZero(binImg) / (double)(binImg.rows * binImg.cols);
        if (whiteRatio > 0.6)
            cv::bitwise_not(binImg, binImg);

        Mat k = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
        cv::morphologyEx(binImg, binImg, cv::MORPH_OPEN, k, cv::Point(-1, -1), 1);
        cv::morphologyEx(binImg, binImg, cv::MORPH_CLOSE, k, cv::Point(-1, -1), 2);

        std::vector<std::vector<Point>> contours;
        cv::findContours(binImg, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (contours.empty())
            return false;

        const double MIN_AREA = 2500.0;

        for (auto &cnt : contours)
        {
            double area = cv::contourArea(cnt);
            if (area < MIN_AREA)
                continue;

            double peri = cv::arcLength(cnt, true);
            std::vector<Point> approx;
            cv::approxPolyDP(cnt, approx, 0.02 * peri, true);

            if ((int)approx.size() != 4)
                continue;
            if (!cv::isContourConvex(approx))
                continue;

            double maxAbsCos = 0.0;
            for (int i = 0; i < 4; ++i)
            {
                const Point &p0 = approx[(i + 3) % 4];
                const Point &p1 = approx[i];
                const Point &p2 = approx[(i + 1) % 4];
                maxAbsCos = std::max(maxAbsCos, std::abs(angleCos(p0, p1, p2)));
            }
            if (maxAbsCos > 0.25)
                continue;

            cv::Moments m = cv::moments(cnt);
            if (std::abs(m.m00) < 1e-6)
                continue;
            Point2f center((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));

            if (area > bestArea)
            {
                bestArea = area;
                bestQuad = approx;
                bestCenter = center;
            }
        }

        return bestArea > 0.0;
    }

    // -------- trapezoid (新增兜底：仅当 circle+rect 都失败时才调用；阈值尽量不干扰现有) --------
    static inline bool isNearlyParallel(const Point2f &v1, const Point2f &v2, double cosTol)
    {
        double dot = v1.x * v2.x + v1.y * v2.y;
        double n1 = std::sqrt(v1.x * v1.x + v1.y * v1.y);
        double n2 = std::sqrt(v2.x * v2.x + v2.y * v2.y);
        if (n1 < 1e-6 || n2 < 1e-6)
            return false;
        double c = dot / (n1 * n2);
        return std::abs(c) > cosTol;
    }

    static bool detectBestTrapezoid(const Mat &bgr800x600, std::vector<Point> &bestQuad, Point2f &bestCenter, double &bestArea)
    {
        bestArea = 0.0;
        bestQuad.clear();

        // 用“实心二值分割”而非 Canny 边缘，更适合梯形这种边缘不一定很强的情况
        Mat gray, blurImg, binImg;
        cv::cvtColor(bgr800x600, gray, cv::COLOR_BGR2GRAY);
        cv::GaussianBlur(gray, blurImg, cv::Size(7, 7), 0);

        cv::threshold(blurImg, binImg, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

        // 尽量保证物料为白色前景
        double whiteRatio = (double)cv::countNonZero(binImg) / (double)(binImg.rows * binImg.cols);
        if (whiteRatio > 0.6)
            cv::bitwise_not(binImg, binImg);

        Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
        cv::morphologyEx(binImg, binImg, cv::MORPH_OPEN, kernel, cv::Point(-1, -1), 1);
        cv::morphologyEx(binImg, binImg, cv::MORPH_CLOSE, kernel, cv::Point(-1, -1), 2);

        std::vector<std::vector<Point>> contours;
        cv::findContours(binImg, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (contours.empty())
            return false;

        const double MIN_AREA = 2500.0; // 与 RECT 接近，避免噪声
        const double PAR_COS = 0.90;    // 放宽：夹角约 < 26° 也算“近似平行”

        for (auto &cnt : contours)
        {
            double area = cv::contourArea(cnt);
            if (area < MIN_AREA)
                continue;

            double peri = cv::arcLength(cnt, true);
            std::vector<Point> approx;
            cv::approxPolyDP(cnt, approx, 0.02 * peri, true);

            if ((int)approx.size() != 4)
                continue;
            if (!cv::isContourConvex(approx))
                continue;

            // 计算两组对边“近似平行”情况
            Point2f v01((float)(approx[1].x - approx[0].x), (float)(approx[1].y - approx[0].y));
            Point2f v12((float)(approx[2].x - approx[1].x), (float)(approx[2].y - approx[1].y));
            Point2f v23((float)(approx[3].x - approx[2].x), (float)(approx[3].y - approx[2].y));
            Point2f v30((float)(approx[0].x - approx[3].x), (float)(approx[0].y - approx[3].y));

            bool p01_23 = isNearlyParallel(v01, v23, PAR_COS);
            bool p12_30 = isNearlyParallel(v12, v30, PAR_COS);

            // 梯形：仅存在一组对边近似平行
            // 两组都平行 -> 平行四边形/矩形（不当梯形兜底）
            if (!((p01_23 && !p12_30) || (!p01_23 && p12_30)))
                continue;

            // 中心
            cv::Moments m = cv::moments(cnt);
            if (std::abs(m.m00) < 1e-6)
                continue;
            Point2f center((float)(m.m10 / m.m00), (float)(m.m01 / m.m00));

            if (area > bestArea)
            {
                bestArea = area;
                bestQuad = approx;
                bestCenter = center;
            }
        }

        return bestArea > 0.0;
    }

    class MaterialCamera
    {
    public:
        ~MaterialCamera()
        {
            stopPreview();
            if (inited_ && handle_ != NULL)
            {
                MV_CC_StopGrabbing(handle_);
                MV_CC_DestroyHandle(handle_);
                handle_ = NULL;
            }
            inited_ = false;
        }

        // 初始化相机（只做一次），并启动预览线程（用于显示和缓存最新帧）
        bool init(bool enablePreviewWindow = true)
        {
            if (inited_)
            {
                displayEnabled_.store(enablePreviewWindow);
                return true;
            }

            memset(&stDeviceList_, 0, sizeof(stDeviceList_));
            int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList_);
            if (nRet != MV_OK || stDeviceList_.nDeviceNum == 0)
            {
                lastErr_ = "No camera found.";
                return false;
            }

            nRet = MV_CC_CreateHandle(&handle_, stDeviceList_.pDeviceInfo[0]);
            if (nRet != MV_OK)
            {
                lastErr_ = "CreateHandle failed.";
                handle_ = NULL;
                return false;
            }

            nRet = MV_CC_OpenDevice(handle_);
            if (nRet != MV_OK)
            {
                lastErr_ = "OpenDevice failed.";
                MV_CC_DestroyHandle(handle_);
                handle_ = NULL;
                return false;
            }

            // 连续采集
            MV_CC_SetEnumValue(handle_, "TriggerMode", 0);

            nRet = MV_CC_StartGrabbing(handle_);
            if (nRet != MV_OK)
            {
                lastErr_ = "StartGrabbing failed.";
                MV_CC_DestroyHandle(handle_);
                handle_ = NULL;
                return false;
            }

            buffer_.resize(40 * 1024 * 1024);
            displayEnabled_.store(enablePreviewWindow);

            inited_ = true;

            // 启动预览线程（持续抓图 + 可选显示 + 缓存最新帧）
            startPreview();
            return true;
        }

        // 开关预览窗口
        void setDisplayEnabled(bool enabled)
        {
            displayEnabled_.store(enabled);
        }

        const std::string &lastError() const { return lastErr_; }

        // 供 server 的 START 周期调用：使用“最新一帧”进行识别（不与抓图线程抢占相机）
        bool captureAndDetect(DetectionResult &res, ShapeType desiredShape = SHAPE_NONE)
        {
            res = DetectionResult{};

            if (!init(true))
                return false;

            Mat frame;
            if (!getLatestFrame(frame, 1500))
            {
                lastErr_ = "No frame available.";
                return false;
            }

            // === 按需识别：若指定 desiredShape，则只识别该形状；若为 SHAPE_NONE，则按旧优先级 CIRCLE->RECT->TRAPEZOID ===
            Vec3f circle;
            std::vector<Point> quad;
            Point2f center;
            double area = 0.0;

            bool ok = false;

            if (desiredShape == SHAPE_CIRCLE)
            {
                if (!detectBestCircle(frame, circle))
                {
                    lastErr_ = "Circle not detected.";
                    return false;
                }
                res.shape = SHAPE_CIRCLE;
                res.pu = circle[0];
                res.pv = circle[1];
                res.r = circle[2];
                ok = true;
            }
            else if (desiredShape == SHAPE_RECT)
            {
                if (!detectBestRect(frame, quad, center, area))
                {
                    lastErr_ = "Rect not detected.";
                    return false;
                }
                res.shape = SHAPE_RECT;
                res.pu = center.x;
                res.pv = center.y;
                ok = true;
            }
            else if (desiredShape == SHAPE_TRAPEZOID)
            {
                if (!detectBestTrapezoid(frame, quad, center, area))
                {
                    lastErr_ = "Trapezoid not detected.";
                    return false;
                }
                res.shape = SHAPE_TRAPEZOID;
                res.pu = center.x;
                res.pv = center.y;
                ok = true;
            }
            else
            {
                // 兼容旧逻辑（START）：CIRCLE -> RECT -> TRAPEZOID
                if (detectBestCircle(frame, circle))
                {
                    res.shape = SHAPE_CIRCLE;
                    res.pu = circle[0];
                    res.pv = circle[1];
                    res.r = circle[2];
                    ok = true;
                }
                else if (detectBestRect(frame, quad, center, area))
                {
                    res.shape = SHAPE_RECT;
                    res.pu = center.x;
                    res.pv = center.y;
                    ok = true;
                }
                else if (detectBestTrapezoid(frame, quad, center, area))
                {
                    res.shape = SHAPE_TRAPEZOID;
                    res.pu = center.x;
                    res.pv = center.y;
                    ok = true;
                }
            }

            if (!ok)
            {
                lastErr_ = "No shape detected.";
                return false;
            }

            // 计算推荐 dx,dy（你原算法不改）
            calcDeltaXY(res.pu, res.pv, res.dx, res.dy);

            // 生成 1s 覆盖层用于显示（不影响识别阈值）
            if (displayEnabled_.load())
            {
                Mat overlay = frame.clone();
                if (res.shape == SHAPE_CIRCLE)
                {
                    Point c((int)std::round(res.pu), (int)std::round(res.pv));
                    int r = (int)std::round(res.r);
                    cv::circle(overlay, c, r, cv::Scalar(0, 255, 0), 2);
                    cv::drawMarker(overlay, c, cv::Scalar(0, 255, 0), cv::MARKER_CROSS, 24, 2);
                }
                else
                {
                    if (quad.size() == 4)
                    {
                        const Point *pts = quad.data();
                        int n = 4;
                        cv::polylines(overlay, &pts, &n, 1, true, cv::Scalar(0, 255, 0), 2);
                    }
                    cv::drawMarker(overlay, Point((int)std::round(res.pu), (int)std::round(res.pv)),
                                   cv::Scalar(0, 255, 0), cv::MARKER_CROSS, 24, 2);
                }

                char buf[256];
                snprintf(buf, sizeof(buf), "%s C:(%.0f,%.0f) MOVEL(%.4f,%.4f,0)",
                         shapeName(res.shape), res.pu, res.pv, res.dx, res.dy);
                cv::putText(overlay, buf, cv::Point(10, 30),
                            cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);

                setOverlayFrame(overlay, 1000);
            }

            return true;
        }

    private:
        void startPreview()
        {
            if (previewRunning_.load())
                return;

            stopFlag_.store(false);
            previewRunning_.store(true);

            previewThread_ = std::thread([this]()
                                         {
            if (displayEnabled_.load()) {
                cv::namedWindow("Camera", cv::WINDOW_AUTOSIZE);
            }

            while (!stopFlag_.load())
            {
                MV_FRAME_OUT_INFO_EX stInfo = {0};
                int ret = MV_CC_GetImageForBGR(handle_, buffer_.data(), (unsigned int)buffer_.size(), &stInfo, 1000);
                if (ret != MV_OK) {
                    // 轻微超时不致命
                    continue;
                }

                Mat src(stInfo.nHeight, stInfo.nWidth, CV_8UC3, buffer_.data());
                Mat resized;
                cv::resize(src, resized, cv::Size(WIN_W, WIN_H));

                Mat toShow;
                {
                    std::lock_guard<std::mutex> lk(frameMtx_);
                    lastFrame_ = resized.clone();
                    hasFrame_ = true;

                    auto now = std::chrono::steady_clock::now();
                    if (overlayActive_ && now < overlayUntil_ && !overlayFrame_.empty())
                        toShow = overlayFrame_;
                    else {
                        overlayActive_ = false;
                        toShow = lastFrame_;
                    }
                }
                frameCv_.notify_all();

                if (displayEnabled_.load())
                {
                    cv::imshow("Camera", toShow);
                    int key = cv::waitKey(1);
                    if (key == 27 || key == 'q') {
                        // 只关闭显示，不影响 server
                        displayEnabled_.store(false);
                        cv::destroyWindow("Camera");
                    }
                }
            }

            if (displayEnabled_.load())
            {
                cv::destroyWindow("Camera");
            }

            previewRunning_.store(false); });
            previewThread_.detach();
        }

        void stopPreview()
        {
            stopFlag_.store(true);
        }

        bool getLatestFrame(Mat &out, int timeoutMs)
        {
            std::unique_lock<std::mutex> lk(frameMtx_);
            if (!hasFrame_)
            {
                if (!frameCv_.wait_for(lk, std::chrono::milliseconds(timeoutMs), [this]
                                       { return hasFrame_; }))
                    return false;
            }
            out = lastFrame_.clone();
            return !out.empty();
        }

        void setOverlayFrame(const Mat &overlay, int durationMs)
        {
            std::lock_guard<std::mutex> lk(frameMtx_);
            overlayFrame_ = overlay.clone();
            overlayUntil_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(durationMs);
            overlayActive_ = true;
        }

    private:
        bool inited_ = false;
        void *handle_ = NULL;
        MV_CC_DEVICE_INFO_LIST stDeviceList_;
        std::vector<unsigned char> buffer_;
        std::string lastErr_;

        std::atomic<bool> displayEnabled_{true};
        std::atomic<bool> previewRunning_{false};
        std::atomic<bool> stopFlag_{false};
        std::thread previewThread_;

        std::mutex frameMtx_;
        std::condition_variable frameCv_;
        Mat lastFrame_;
        bool hasFrame_ = false;

        Mat overlayFrame_;
        bool overlayActive_ = false;
        std::chrono::steady_clock::time_point overlayUntil_;
    };

    // 全局相机对象：供 TCP_server 调用（相机常开）
    static MaterialCamera g_camera;

} // namespace material_detect

// ===== Dynamic tracking state (START/STOP) =====
static std::atomic<bool> tracking_active(false);
static std::atomic<bool> tracking_stop(false);
static std::thread tracking_thread;

void TCP_server()
{
    int server_fd, client_sock;
    struct sockaddr_in address;
    int opt = 1;
    int addrlen = sizeof(address);
    char buffer[1024] = {0};
    double velocityPercent_joint_test = 50;

    // 1. 创建 Socket 文件描述符
    if ((server_fd = socket(AF_INET, SOCK_STREAM, 0)) == 0)
    {
        perror("socket failed");
        return;
    }

    // 2. 设置端口复用 (防止重启程序时报 "Address already in use")
    if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt)))
    {
        perror("setsockopt");
        return;
    }

    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY; // 监听本机所有网卡 (包括 127.0.0.1 和 192.168.x.x)
    address.sin_port = htons(LISTEN_PORT);

    // 3. 绑定端口
    if (bind(server_fd, (struct sockaddr *)&address, sizeof(address)) < 0)
    {
        perror("bind failed");
        return;
    }

    // 4. 开始监听 (最大等待队列设置为 3)
    if (listen(server_fd, 3) < 0)
    {
        perror("listen");
        return;
    }

    printf("Robot Server Listening on port %d...\n", LISTEN_PORT);

    while (1) // 外层循环：用于断线后重新等待新连接
    {
        printf("Waiting for connection...\n");

        // 5. 阻塞等待客户端连接
        if ((client_sock = accept(server_fd, (struct sockaddr *)&address, (socklen_t *)&addrlen)) < 0)
        {
            perror("accept");
            continue;
        }

        printf("New Client Connected! IP: %s\n", inet_ntoa(address.sin_addr));

        // 内层循环：处理当前连接的数据
        while (1)
        {
            memset(buffer, 0, 1024);
            int valread = read(client_sock, buffer, 1024);

            if (valread <= 0)
            {
                printf("Client disconnected.\n");

                // 断线时确保退出追踪线程
                if (tracking_active.load())
                {
                    tracking_stop.store(true);
                    if (tracking_thread.joinable())
                        tracking_thread.join();
                    tracking_active.store(false);
                }

                close(client_sock);
                break; // 跳出内层循环，回到外层 accept 等待新连接
            }

            std::string cmd_str(buffer);
            std::stringstream ss(cmd_str);
            std::string command;
            ss >> command;

            printf("Received Command: %s\n", buffer);

            // --- 指令解析与执行 ---

            if (command == "RESET")
            {
                PowerStatus = 1;
                const char *msg = "Robot Powering On...\n";
                send(client_sock, msg, strlen(msg), 0);
            }
            else if (command == "ESTOP")
            {
                PowerStatus = 0;
                const char *msg = "Robot Power Off.\n";
                send(client_sock, msg, strlen(msg), 0);
            }
            else if (command == "HOME")
            {
                if (PowerStatus)
                {
                    if (!g_general_6s->get_angle_deque().empty())
                    {
                        char reply[100];
                        sprintf(reply, "ERROR: ROBOT IS MOVING");
                        send(client_sock, reply, strlen(reply), 0);
                    }
                    else
                    {
                        move_home_position(velocityPercent_joint_test);
                        const char *msg = "Moving Home...\n";
                        send(client_sock, msg, strlen(msg), 0);
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }
            else if (command == "CAMERA")
            {
                if (PowerStatus)
                {
                    if (1)
                    {
                        if (1)
                        {
                            VectorXd position_joint(6); // 当前关节位置（绝对）
                            VectorXd target_point_joint(6);
                            VectorXd target_point_cartesian(6);

                            get_joint_Position(position_joint);

                            // 复用原有MOVEJ（相对）关节运动实现：输入为相对关节偏移（deg）
                            VectorXd joint_angles_degree_offset(6);
                            joint_angles_degree_offset << (110.0 - position_joint(0)),
                                (10.0 - position_joint(1)),
                                (-90.0 - position_joint(2)),
                                (-10.0 - position_joint(3)),
                                (90.0 - position_joint(4)),
                                (20.0 - position_joint(5));

                            joint_motion_test(joint_angles_degree_offset, position_joint, target_point_joint, target_point_cartesian, velocityPercent_joint_test);

                            char reply[140];
                            sprintf(reply, "MOVEJA Executing -> %.4f %.4f %.4f %.4f %.4f %.4f\n", 110.0, 10.0, -90.0, -10.0, 90.0, 20.0);
                            send(client_sock, reply, strlen(reply), 0);
                            check_angle_queue_empty();
                        }
                        else
                        {
                            const char *msg = "Error: MOVEJA requires 6 arguments\n";
                            send(client_sock, msg, strlen(msg), 0);
                        }
                    }
                    else
                    {
                        const char *msg = "ERROR: ROBOT IS MOVING\n";
                        send(client_sock, msg, strlen(msg), 0);
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }

            else if (command == "MOVELA") // 绝对直角坐标运动: MOVELA X Y Z (单位m, 世界系绝对坐标)
            {
                if (PowerStatus)
                {
                    if (g_general_6s->get_angle_deque().empty())
                    {
                        double xt, yt, zt;
                        if (ss >> xt >> yt >> zt)
                        {
                            VectorXd current_joint(6);
                            VectorXd current_cartesian(6);
                            VectorXd target_joint(6);
                            VectorXd target_cartesian(6);

                            // 读取当前关节并正解得到当前TCP世界坐标
                            get_joint_Position(current_joint);
                            MatrixXd trans_matrix;
                            g_general_6s->calc_forward_kin(current_joint, trans_matrix);

                            double dx = xt - trans_matrix(0, 3);
                            double dy = yt - trans_matrix(1, 3);
                            double dz = zt - trans_matrix(2, 3);

                            // 复用原有MOVEL（相对）直线运动实现：输入为相对位移 dx,dy,dz
                            lining_motion_test(dx, dy, dz, current_joint, current_cartesian, target_joint, target_cartesian, velocityPercent_joint_test);

                            char reply[160];
                            sprintf(reply, "MOVELA Executing -> target(%.4f %.4f %.4f) delta(%.4f %.4f %.4f)\n",
                                    xt, yt, zt, dx, dy, dz);
                            send(client_sock, reply, strlen(reply), 0);
                        }
                        else
                        {
                            const char *msg = "Error: MOVELA requires 3 arguments\n";
                            send(client_sock, msg, strlen(msg), 0);
                        }
                    }
                    else
                    {
                        const char *msg = "ERROR: ROBOT IS MOVING\n";
                        send(client_sock, msg, strlen(msg), 0);
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }
            else if (command == "MOVEJA") // 绝对关节角运动： MOVEJA J1...J6 (单位deg, 绝对关节角)
            {
                if (PowerStatus)
                {
                    if (g_general_6s->get_angle_deque().empty())
                    {
                        double j1, j2, j3, j4, j5, j6;
                        if (ss >> j1 >> j2 >> j3 >> j4 >> j5 >> j6)
                        {
                            VectorXd position_joint(6); // 当前关节位置（绝对）
                            VectorXd target_point_joint(6);
                            VectorXd target_point_cartesian(6);

                            get_joint_Position(position_joint);

                            // 复用原有MOVEJ（相对）关节运动实现：输入为相对关节偏移（deg）
                            VectorXd joint_angles_degree_offset(6);
                            joint_angles_degree_offset << (j1 - position_joint(0)),
                                (j2 - position_joint(1)),
                                (j3 - position_joint(2)),
                                (j4 - position_joint(3)),
                                (j5 - position_joint(4)),
                                (j6 - position_joint(5));

                            joint_motion_test(joint_angles_degree_offset, position_joint, target_point_joint, target_point_cartesian, velocityPercent_joint_test);

                            char reply[140];
                            sprintf(reply, "MOVEJA Executing -> %.4f %.4f %.4f %.4f %.4f %.4f\n", j1, j2, j3, j4, j5, j6);
                            send(client_sock, reply, strlen(reply), 0);
                            check_angle_queue_empty();
                        }
                        else
                        {
                            const char *msg = "Error: MOVEJA requires 6 arguments\n";
                            send(client_sock, msg, strlen(msg), 0);
                        }
                    }
                    else
                    {
                        const char *msg = "ERROR: ROBOT IS MOVING\n";
                        send(client_sock, msg, strlen(msg), 0);
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }
            else if (command == "MOVEL") // 直线运动: MOVEL x y z (单位m)
            {
                if (PowerStatus)
                {
                    if (g_general_6s->get_angle_deque().empty())
                    {
                        double x, y, z;
                        if (ss >> x >> y >> z)
                        {
                            VectorXd current_joint(6);
                            VectorXd current_cartesian(6);
                            VectorXd target_joint(6);
                            VectorXd target_cartesian(6);

                            // 获取当前位置
                            get_joint_Position(current_joint);
                            lining_motion_test(x, y, z, current_joint, current_cartesian, target_joint, target_cartesian, velocityPercent_joint_test);

                            char reply[100];
                            sprintf(reply, "Line Move Executed: %.3f %.3f %.3f\n", x, y, z);
                            send(client_sock, reply, strlen(reply), 0);
                        }
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }

            else if (command == "STOP" || command == "stop")
            {
                // 停止 START 动态追踪
                if (tracking_active.load())
                {
                    tracking_stop.store(true);
                    if (tracking_thread.joinable())
                        tracking_thread.join();
                    tracking_active.store(false);

                    const char *msg = "TRACKING STOPPED\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
                else
                {
                    const char *msg = "TRACKING NOT RUNNING\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }
            else if (command == "START" || command == "start")
            {
                // START：动态追踪（只在 X 方向 MOVEL，Y/Z 不动）
                // 追踪物料优先级：圆形 -> 方形/长方形 -> 梯形（由 captureAndDetect 的 SHAPE_NONE 实现）
                if (!PowerStatus)
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
                else if (tracking_active.load())
                {
                    const char *msg = "ERROR: TRACKING ALREADY RUNNING (send STOP to exit)\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
                else
                {
                    // 启动追踪线程：循环执行【采集画面 -> 判断位置 -> MOVEL(dx,0,0)】直到收到 STOP
                    tracking_stop.store(false);
                    tracking_active.store(true);

                    tracking_thread = std::thread([&]()
                    {
                        while (!tracking_stop.load())
                        {
                            if (!PowerStatus)
                                break;

                            // 取一帧并按优先级识别一个物料
                            material_detect::DetectionResult det;
                            if (!material_detect::g_camera.captureAndDetect(det, material_detect::SHAPE_NONE))
                            {
                                usleep(100000); // 100ms
                                continue;
                            }

                            // 仅依据像素 Y(v) 三等分判断（相机视角），输出固定 MOVEL 步长（Y/Z=0）
                            double movel_x = material_detect::recommendTrackMoveX(det.pv);

                            // 安全区：不动作，但继续追踪直到 STOP
                            if (std::abs(movel_x) < 1e-9)
                            {
                                usleep(80000); // 80ms
                                continue;
                            }

                            // 等待机械臂空闲
                            while (!tracking_stop.load() && !g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }
                            if (tracking_stop.load())
                                break;

                            // 执行相对直线运动：只动 X，Y/Z 都为 0
                            VectorXd current_joint(6);
                            VectorXd current_cartesian(6);
                            VectorXd target_joint(6);
                            VectorXd target_cartesian(6);

                            get_joint_Position(current_joint);
                            lining_motion_test(movel_x, 0.0, 0.0,
                                               current_joint, current_cartesian,
                                               target_joint, target_cartesian,
                                               velocityPercent_joint_test);

                            // 等待本次 MOVEL 完成再回到视觉判断
                            while (!tracking_stop.load() && !g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }

                            // 回传一次追踪步进信息（可选）
                            char reply[256];
                            snprintf(reply, sizeof(reply),
                                     "TRACK shape=%s pixel_v=%.1f MOVEL(%.3f 0 0)\n",
                                     material_detect::shapeName(det.shape), det.pv, movel_x);
                            send(client_sock, reply, strlen(reply), 0);
                        }

                        tracking_active.store(false);
                    });

                    const char *msg = "TRACKING STARTED (send STOP to exit)\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }
            else if (command == "CIRCLE" || command == "SQUARE" || command == "LADDER")
            {
                // 单次识别抓取（平级）：CIRCLE / SQUARE / LADDER
                if (tracking_active.load())
                {
                    const char *msg = "ERROR: TRACKING IS RUNNING (send STOP first)\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
                else if (PowerStatus)
                {
                    if (g_general_6s->get_angle_deque().empty())
                    {
                        material_detect::DetectionResult det;

                        material_detect::ShapeType desiredShape = material_detect::SHAPE_NONE;
                        if (command == "CIRCLE") desiredShape = material_detect::SHAPE_CIRCLE;
                        else if (command == "SQUARE") desiredShape = material_detect::SHAPE_RECT;
                        else if (command == "LADDER") desiredShape = material_detect::SHAPE_TRAPEZOID;

                        if (!material_detect::g_camera.captureAndDetect(det, desiredShape))
                        {
                            std::string err = std::string("ERROR...DETECT FAIL - ") + material_detect::g_camera.lastError() + "\n";
                            send(client_sock, err.c_str(), err.size(), 0);
                        }
                        else
                        {
                            // 原有后续动作保持不变
                            // 1) XY 平移（相对位移）
                            VectorXd current_joint(6);
                            VectorXd current_cartesian(6);
                            VectorXd target_joint(6);
                            VectorXd target_cartesian(6);

                            get_joint_Position(current_joint);

                            lining_motion_test(det.dx, det.dy, 0.0, current_joint, current_cartesian,
                                               target_joint, target_cartesian, velocityPercent_joint_test);

                            // 等待 XY 完成
                            while (!g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }

                            // 2) Z 下探 -0.065，停 3s，再回退 +0.065
                            VectorXd cj2(6), cc2(6), tj2(6), tc2(6);
                            get_joint_Position(cj2);
                            lining_motion_test(0.0, 0.0, -0.065, cj2, cc2, tj2, tc2, velocityPercent_joint_test);
                            while (!g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }
                            sleep(1);

                            VectorXd cj3(6), cc3(6), tj3(6), tc3(6);
                            get_joint_Position(cj3);
                            lining_motion_test(0.0, 0.0, 0.065, cj3, cc3, tj3, tc3, velocityPercent_joint_test);
                            while (!g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }

                            // 3) 按识别形状 MOVEJA 到指定 GETPOS（绝对关节角度，单位deg）
                            double j1 = 0, j2 = 0, j3 = 0, j4 = 0, j5 = 0, j6 = 0;
                            if (det.shape == material_detect::SHAPE_CIRCLE)
                            {
                                j1 = 53.0619;
                                j2 = -18.7138;
                                j3 = -61.9595;
                                j4 = -9.2814;
                                j5 = 89.9883;
                                j6 = -36.9374;
                            }
                            else if (det.shape == material_detect::SHAPE_RECT)
                            {
                                j1 = 56.1992;
                                j2 = -24.8936;
                                j3 = -52.7612;
                                j4 = -12.2910;
                                j5 = 89.9760;
                                j6 = -33.8029;
                            }
                            else if (det.shape == material_detect::SHAPE_TRAPEZOID)
                            {
                                j1 = 49.4666;
                                j2 = -13.4912;
                                j3 = -69.0649;
                                j4 = -7.3945;
                                j5 = 89.9966;
                                j6 = -40.5320;
                            }

                            VectorXd position_joint(6);
                            VectorXd target_point_joint(6);
                            VectorXd target_point_cartesian(6);

                            get_joint_Position(position_joint);

                            VectorXd joint_angles_degree_offset(6);
                            joint_angles_degree_offset << (j1 - position_joint(0)),
                                (j2 - position_joint(1)),
                                (j3 - position_joint(2)),
                                (j4 - position_joint(3)),
                                (j5 - position_joint(4)),
                                (j6 - position_joint(5));

                            joint_motion_test(joint_angles_degree_offset, position_joint, target_point_joint, target_point_cartesian, velocityPercent_joint_test);

                            while (!g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }

                            // 4) 再做一次 Z 下探 -0.07，停 3s，再回退 +0.07
                            VectorXd cj4(6), cc4(6), tj4(6), tc4(6);
                            get_joint_Position(cj4);
                            lining_motion_test(0.0, 0.0, -0.07, cj4, cc4, tj4, tc4, velocityPercent_joint_test);
                            while (!g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }
                            sleep(1);

                            VectorXd cj5(6), cc5(6), tj5(6), tc5(6);
                            get_joint_Position(cj5);
                            lining_motion_test(0.0, 0.0, 0.07, cj5, cc5, tj5, tc5, velocityPercent_joint_test);
                            while (!g_general_6s->get_angle_deque().empty())
                            {
                                usleep(50000);
                            }

                            // 回复：关键结果
                            char reply[256];
                            snprintf(reply, sizeof(reply),
                                     "PICK OK shape=%s pixel(%.1f %.1f) deltaXY(%.5f %.5f)\n",
                                     material_detect::shapeName(det.shape), det.pu, det.pv, det.dx, det.dy);
                            send(client_sock, reply, strlen(reply), 0);
                        }
                    }
                    else
                    {
                        const char *msg = "ERROR: ROBOT IS MOVING\n";
                        send(client_sock, msg, strlen(msg), 0);
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }


            else if (command == "MOVEJ") // 关节运动： MOVEJ J1...J6
            {
                if (PowerStatus)
                {
                    if (g_general_6s->get_angle_deque().empty())
                    {
                        double j1, j2, j3, j4, j5, j6;
                        if (ss >> j1 >> j2 >> j3 >> j4 >> j5 >> j6)
                        {
                            VectorXd joint_angles_degree_offset(6);
                            VectorXd position_joint(6);         // 初始关节位置
                            VectorXd target_point_joint(6);     // 目标关节位置
                            VectorXd target_point_cartesian(6); // 目标直角坐标

                            joint_angles_degree_offset << j1, j2, j3, j4, j5, j6;

                            get_joint_Position(position_joint);
                            joint_motion_test(joint_angles_degree_offset, position_joint, target_point_joint, target_point_cartesian, velocityPercent_joint_test);

                            char reply[100];
                            sprintf(reply, "MOVEJ Executing -> %.1f %.1f %.1f %.1f %.1f %.1f\n", j1, j2, j3, j4, j5, j6);
                            send(client_sock, reply, strlen(reply), 0);
                            check_angle_queue_empty();
                        }
                        else
                        {
                            const char *msg = "Error: MOVEJ requires 6 arguments\n";
                            send(client_sock, msg, strlen(msg), 0);
                        }
                    }
                }
                else
                {
                    const char *msg = "Error: Robot NOT Enabled\n";
                    send(client_sock, msg, strlen(msg), 0);
                }
            }
            else if (command == "GETPOS")
            {
                VectorXd current_joint(6);
                MatrixXd trans_matrix;

                get_joint_Position(current_joint);
                g_general_6s->calc_forward_kin(current_joint, trans_matrix);

                char reply[256];
                sprintf(reply, "STATEJ %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f\n",
                        current_joint(0), current_joint(1), current_joint(2),
                        current_joint(3), current_joint(4), current_joint(5),
                        trans_matrix(0, 3), trans_matrix(1, 3), trans_matrix(2, 3));
                send(client_sock, reply, strlen(reply), 0);
            }
            else if (command == "IS_MOVING")
            {
                bool is_moving = !g_general_6s->get_angle_deque().empty();
                char reply[32];
                sprintf(reply, "%d\n", is_moving ? 1 : 0);
                send(client_sock, reply, strlen(reply), 0);
            }
            else if (command == "SPEED")
            {
                ss >> velocityPercent_joint_test;
                velocityPercent_joint_test = 100 - velocityPercent_joint_test;
            }

            // usleep(1000);
        }
    }

    close(server_fd);
}

int main(int argc, char *argv[])
{
    // Camera init (optional): keep camera ready for START command
    material_detect::g_camera.init();

    g_general_6s = new General_6S();
    printf("g_general_6s %p\n", g_general_6s);
    std::thread t_EC(StartEC);
    t_EC.detach();

    std::thread t_TCP(TCP_server);
    t_TCP.detach();

    sleep(15);

    general_init();

    if (!PowerStatus)
        NeedPowerOn = 1;
    while (!PowerStatus)
    {
        sleep(1);
    }
    NeedPowerOn = 1;
    sleep(5);

    // test_robot_move_demo();

    while (1)
    {
        sleep(1);
    }

    return 0;
}

