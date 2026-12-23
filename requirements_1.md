实验 运动控制器的EtherCAT通讯与单多轴同步插补运动控制
# 1.	实验目的
1)	通过本例学习、编程与操作，能够初步掌握运动控制器与单轴伺服通讯的连接方式；
2)	理解轴参数设置部分的内容及常用的轴参数类型及作用；
3)	能够初步掌握常见轴控编程指令的用法；
4)	掌握如何使用Ethercat总线在线扫描伺服轴及轴节点设置方法；
5)	掌握CSP控制方式的应用场景。
6)	掌握机器人与上位机的软硬件连接
7)	学习机器人参数配置和多轴运动程序编写
8)	学习获取和分析机器人运动过程中数据

# 2.	实验器材
1)	TRIO运动控制器，1台；
2)	网线1根；
3)	埃斯顿机器人伺服轴1根。

# 3.	实验任务
1)	完成Ethercat在线扫描伺服轴；
2)	正确的对运动控制实验台6个伺服系统进行线路的连接，使之构成一个完整的EtherCAT网络
3)	完成程序编写及调试，完成单轴、多轴运动控制，使用CSP控制模式。

伺服驱动系统是运动执行机构的重要动力系统，随着电子技术及通讯技术的快速发展，基于EtherCAT总线控制的伺服出现在越来越多的工业自动化应用现场，本实验主要以TRIO运动控制器来介绍埃斯顿机器人总线伺服的应用。组成伺服驱动控制的最小系统是由运动控制器驱动单轴伺服构成的。

## 单轴控制工艺：
1)	控制器初始化EC总线，扫描伺服轴；
2)	控制伺服轴的模式为CSP模式；
3)	对选定的伺服轴使能，启动，使其正转45度。转动角度和方向可以自行设置，但要注意埃斯顿机器人各轴位置限制范围和避免机器人碰撞。
## 机器人位置限制范围如下：
	关节1	关节2	关节3	关节4	关节5	关节6
位置限制范围（deg）	±360°	±360°	±160°	±360°	±360°	±360°

## 硬件实现：
1)	连接好TRIO控制器、伺服驱动器及伺服电机外围电路，检查电路正确与否，上电，使控制单元能够正常工作；
2)	使用网线连接TRIO运动控制器，正确连接、识别TRIO运动控制器及伺服轴。
## 编程实现：
1)	连接至机器人，EC初始化测试、在线扫描伺服轴；
2)	运行测试程序，调试程序，使之符合要求。

# 4.	实验步骤
 
## 【准备】
进入埃斯顿控制器系统，将机器人末端工具卸载下来，将机器人运动至蜡烛位，即6个关节坐标为（0,0,0,0,0,0），如下图所示
 ![alt text](assets/screenshots/image-5.png)

## 1.	硬件连接：
上位机共六个网线接口选择一个进行接入
 ![alt text](assets/screenshots/image-6.png)

控制柜进行如下连接（将左下角红框的线拔下接到右上角红框位置）：

  ![alt text](assets/screenshots/image-7.png)
  ![alt text](assets/screenshots/image-8.png)


## 2. 软件环境：
修改配置文件，文件位于工控机上/etc/sysconfig/ethercat 
 
![alt text](assets/screenshots/image-9.png)

1) 设置REBIND_NICS。寻找 EtherCAT 网络接口，填写在MASTER0_DEVICE对应位置。打开终端，输入lspci指令，再输入ifconfig指令
 
 ![alt text](assets/screenshots/image-10.png)
 ![alt text](assets/screenshots/image-11.png)



2) 填写MASTER0_DEVICE的 MAC 地址，找到和工控机网线插口号对应的enpNs0 (N=1或者2或者3……或者6,)，将其对应的MAC地址填入MASTER0_DEVICE。

3) 修改DEVICE_MODULES，设置为：DEVICE_MODULES="igb" 


配置后如下图（此图为示例，需要填写的参数以自己工控机查到的参数为准）：
 ![alt text](assets/screenshots/image-12.png)


4) 连接验证 
 ![alt text](assets/screenshots/image-13.png)
可以看到MT-MSR1616A已经连接，说明伺服系统进行线路的连接。

# 5.	实验关键程序介绍
## 1、ECI初始化程序
int StartEC()
{
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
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
    printf("*Success to configuring slave PDOs*\n");

    if (ecrt_domain_reg_pdo_entry_list(domain1, domain1_regs))
    {
        fprintf(stderr, "PDO entry registration failed!\n");
        exit(EXIT_FAILURE);
    }

    // configure SYNC signals for this slave
    for (int i = 0; i < num_; i++)
    {
        ecrt_slave_config_dc(sc[i], 0x0300, PERIOD_NS, PERIOD_NS/2, 0, 0);
    }

    printf("Activating master...\n");
    if (ecrt_master_activate(master))
        return -1;

    if (!(domain1_pd = ecrt_domain_data(domain1))) {
        return -1;
    }

    struct sched_param param = {};
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);

    printf("Using priority %i.", param.sched_priority);
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
        perror("sched_setscheduler failed");
    }

    printf("Starting cyclic function.\n");
    cyclic_task();
}

## 2、确定单圈编码器值
 ![alt text](assets/screenshots/image-14.png)

【注意】修改程序后要点“保存”，然后才能运行新的程序。
当机械臂在上图位置时（注意：如果机器人此时不在该位置，需要用示教器将其运动到此位置后再进行下一步操作。），编译运行test.out。根据print_current_pos(motor_pa.encoder)函数输出结果确定单圈编码器值，填入。（填写pos_offset_inc的值）

motor_pa.encoder.singleTurnEncoder[0] = 0;  // 第1个轴的单圈编码器值
motor_pa.encoder.singleTurnEncoder[1] = 0;
motor_pa.encoder.singleTurnEncoder[2] = 0;
motor_pa.encoder.singleTurnEncoder[3] = 0;
motor_pa.encoder.singleTurnEncoder[4] = 0;
motor_pa.encoder.singleTurnEncoder[5] = 0;

## 3、选择多轴和输入机器人运动的角度，确定各关节转动方向
    【注意：】joint_angles_degree_offset1<< 0, 0, 0, 0, 0, 0;这个是输入每个轴相对转动角度的位置。可以在设置好方向后用此测试

void test_robot_move_demo()函数
依次小范围转动各轴，通过改变：
    motor_pa.encoder.direction[0] = 1;// 这六个值只可能是正/负一
    motor_pa.encoder.direction[1] = 1;
    motor_pa.encoder.direction[2] = 1;
    motor_pa.encoder.direction[3] = 1;
    motor_pa.encoder.direction[4] = 1;
motor_pa.encoder.direction[5] = 1;
将关节角转向设置为逆时针为正。
## 4、计算关节插补函数（具体计算过程见文件general_6s.cpp)
    g_general_6s->move_joint_interp(target_point_joint_test,
        origin_point_joint_test, vel_current_joint_test, acc_current_joint_test, Ts_joint_test, velPerc_joint_test,
        accPerc_joint_test, decPerc_joint_test, jerkPerc_joint_test, trajectory_joint_test);

## 5、启动机器人，并控制机器人按计算得到的轨迹运动
    if (!PowerStatus) ///判断使能状态
        NeedPowerOn=1;            ///开启使能
    g_general_6s->set_angle_deque(trajectory_joint_test); ///设置运动轨迹
    sleep(5);
    double cur_angle_double[6];
    while (PowerStatus )
    {
        for (int i = 0; i < 6; i++)
        {
            cur_angle_double[i] = g_general_6s->getActPositionAngle(i); 
            
        }
        printf("joint_move_test %lf %lf %lf %lf %lf %lf \n", cur_angle_double[0], cur_angle_double[1], cur_angle_double[2], cur_angle_double[3], cur_angle_double[4], cur_angle_double[5]);
        if (g_general_6s->get_angle_deque().empty() && PowerStatus) ///判断运动状态
            NeedPowerOff=1; 
        sleep(1);
}







六．思考扩展题
1、 多轴运动程序的设计步骤是什么？
2、 每个机器人的singleTurnEncoder（编码器记录值）为什么不一样？该如何配置？















七．附录
教程：
当伺服系统成功进行线路的连接时：
代码部分需要修改main.cpp、general_6s.cpp(如果代码文件夹里面只有main3.cpp请重命名)。
修改完代码之后，由于CPP在Ubuntu里面不是可以直接执行的语言，所以要先编译生成可执行文件：
在文件夹内点击鼠标右键→"在终端中打开"。然后输入编译指令
如果终端内显示有warning或者无输出，等一会就成功生成test.out文件，即证明修改完的代码没有语法错误。如果出现error的字样，表示代码报错。
编译成功后，输入执行指令运行程序：
重要安全提醒：
运行前确认急停按钮在可触及范围内
运行时人员保持安全距离，远离机械臂工作区域
随时准备按下急停按钮应对异常情况



