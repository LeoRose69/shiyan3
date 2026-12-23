实验 机器人直角坐标空间运动控制
# 一．实验目的
1. 熟悉TRIO控制器库函数设计的目的；
2. 掌握库函数的使用；
3. 掌握机器人法兰盘坐标系与工具坐标系的创建。

# 二．实验任务
1. 设计库函数程序，使程序更加的简洁；
2. 正确的设置机器人法兰盘坐标系与工具坐标系。
3. 完成程序编写及调试，实现机器人直线运动。

# 三．实验原理
## 1. 库函数设计
    为了更方便的使用功能程序，可以引入一个库函数功能，把每一个需要调用的功能程序封装在函数中，使用起来更加的方便，程序整体看起来也更加的简洁明了。
### FUNCTION：
    用户定义的函数驻留在函数库中，供Motion Coordinator多任务系统中的任何BASIC程序使用。函数必须至少具有名称并以ENDFUNC关键字结束。函数的内容可以采用任何BASIC命令，只要它们在所需的函数操作的上下文中工作。
### 格式	
    FUNCTION name([param1 AS type[, param2 AS type[, param3 AS type …. ]]])
### 参数	
    param1	要传递给函数的第一个可选参数
	param2	如果需要，第二个参数
	param3	如果需要，第三个参数
	paramN	最多可传递16个参数
### 示例	
FUNCTION hdinit(a1 AS INTEGER,a2 AS INTEGER,a3 AS INTEGER,a4 AS INTEGER)
### 说明	
    FUNCTION只能在函数库中使用。与标准程序文件相比，BASIC库文件支持较小的命令子集。例如，BASIC库文件中不支持GOSUB和GOTO。
    库函数可以具有对其他库函数的嵌套层次结构，最大深度为5级，可以遍历此层次结构的最大参数数量为200个。
## 2. 坐标系功能
### 工具坐标系
    工具坐标系是用来定义工具中心点的位置和工具姿态的坐标系，工具中心点（Tool Center Point，TCP）是机器人系统的真正控制点。初始化未定义时，工具坐标系默认位于连接法兰中心处。安装机器人作业工具后，实际真正用于作业的TCP一般将发生变化，变为工具末端的中心。这时需要标定机器人的工具坐标系，使得机器人控制点与TCP重合，以方便控制。

    TOOL_OFFSET指令用于设置机器人的工具坐标系，默认的TOOL_OFFSET初始状态为世界坐标系原点。如果要禁用TOOL_OFFSET，选择TOOL_OFFSET（0）。
    TOOL_OFFSET指令需要在定义了FRAME_GROUP后才能使用。如果未定义FRAME_GROUP，则将生成运行时错误。

格式	TOOL_OFFSET(identity, x_offset, y_offset, z_offset)
参数	identity	
    0 =设置为世界坐标系的默认组
    1至31 =用户定义的刀具补偿的标识号。
	x_offset	从世界坐标系原点到用户坐标系原点的x轴偏移
	y_offset	从世界坐标系原点到用户坐标系原点的y轴偏移
	z_offset	从世界坐标系原点到用户坐标系原点的z轴偏移

示例
	TOOL_OFFSET(1, 20, 30, 300)

说明
	工具坐标原点在x方向上具有20mm的偏移，在y方向上具有30mm的偏移并且在z方向上具有300mm的偏移

# 四．实验步骤
## 【注意】
请先将机器人运动函数注释掉，通过代码输出机器人运动轨迹，确认轨迹无误后再执行机器人运动。

首先注意DH的建立，注意关节转动的正负方向要和下图中的建立方法一致（即实验一的坐标系方向），即，motor_pa.encoder.direction的值可能需要修改。
 
![alt text](assets/screenshots/image-15.png)

埃斯顿机器人程序包含1个BASIC程序，2个库文件。分别为机器人运动控制程序“main.cpp”、机器人库文件“general_6s.cpp”和“axis.cpp”

## STEP1：埃斯顿机器人库文件编写——“general_6s.cpp”
【注意：用“实验二正逆解”文件夹当中的general_6s-new.cpp文件内容，不是实验一中的general_6s.cpp的内容】
埃斯顿机器人库文件“general_6s.cpp”主要包含了5个函数：机器人正运动学求解、机器人逆运动学求解、关节运动插补计算、直线运动插补计算、五次多项式求解，具体程序代码如下： （提示：general_6s里面有求出八组正逆解的函数，搜索solve即可查看，可做参考）

### 1、机器人正运动学求解代码：
```cpp
void General_6S::calc_forward_kin(const VectorXd& posACS, MatrixXd& transMatrix)
{
    VectorXd q(6);
//此处补全正解函数。注意：需要自行写DH参数，使用general_6s-new.cpp文件内容中的DH_JXB中的DH参数  
}
```
### 2、机器人逆运动学求解部分代码：
```cpp
//solve for theta1
   void General_6S::calc_inverse_kin(const MatrixXd& transMatrix, const VectorXd& posLast, VectorXd& posACS)
{
    if (transMatrix.rows() != 4 || transMatrix.cols() != 4 || posLast.size() != 6 || posACS.size() != 6) {
        return;
    }

    // 1. 提取 XYZ 和 RPY (作为 CRinversekine 的输入)
    double x = transMatrix(0, 3);
    double y = transMatrix(1, 3);
    double z = transMatrix(2, 3);

    // 计算欧拉角 (ZYX顺序对应 Gamma, Beta, Alpha)
    double gamma = atan2(transMatrix(1, 0), transMatrix(0, 0));
    double beta = atan2(-transMatrix(2, 0), sqrt(pow(transMatrix(2, 1), 2) + pow(transMatrix(2, 2), 2)));
    double alpha = atan2(transMatrix(2, 1), transMatrix(2, 2));

    VectorXd arm_goal_input(6);
arm_goal_input << x, y, z, gamma, beta, alpha;
//此处补全逆解函数


    // 2. 调用移植过来的解析解算法
    
    // 3. 选解策略 
    // 必须包含特定的安全约束和权重，否则容易选错解

    // 准备上一时刻的角度 (转弧度)
  
        // 跳过无效行 (全0行)
        

        // 这里的逻辑是优先考虑 1, 4, 5, 6 轴的变动最小化，且极度不希望 1 轴大幅转动
        

    // 4. 如果找不到满足约束的解，执行保底策略 (找最近的，忽略约束)

    // 5. 将结果转回角度制
    // 实在无解，保持上一时刻位置

```
### 3、关节运动插补计算代码如下：

```cpp
VectorXd posInterp(n);//用于暂存各轴某周期的插补点位置
    VectorXd pLast(n);
    pLast = deg2rad(originPoint);
        //(1)加速段插补 [ 第 0 ~ N1 点]
       

        //(2)匀速段插补 [ 第 (N1+1) ~ (N1+N2) 点]
        //生成链表
       

        //(3)减速段插补 [ 第 (N1+N2+1) ~ (N1+N2+N3) 点]
        //计算五次多项式系数

```
### 4、直线运动插补计算代码如下：
```cpp
//计算路径长度
    double displacement = sqrt(pow((targetPoint[0]-originPoint[0]), 2)+pow(
            (targetPoint[1]-originPoint[1]), 2)+pow((targetPoint[2]
            -originPoint[2]), 2));
    std::deque<double> rlst;
    std::deque<double> rlstMcs;
    std::deque<double> rlstAcs;
    double maxVelAcs,maxAccAcs,maxDecelAcs,displacementAcs;

    if (displacement > 0.2)
    {
        
        std::cout<< "display>0.2**********************************************";
            if (sqrt(maxAccper * displacement) < (0.98 * maxVelper))
            {
                for (int i=0;i<1000;i++)
                {
                    maxVelper = 0.98 * maxVelper;
                    maxAccper = 0.98 * maxAccper;
                    maxDecelper = 0.98 * maxDecelper;
                    if (sqrt(maxAccper * displacement) >= maxVelper)
                    {
                        break;
                    }
                }
            }
        calc_Interp_5_1_5(0, 1, Ts, maxVelper/displacement, maxAccper/displacement,
                maxDecelper/displacement, maxJerk/displacement, rlstMcs, velCurrent / displacement, accCurrent / displacement);
        calc_inverse_kin(rpy_2_tr(targetPoint),originACS,targetACS);
        displacementAcs = fabs(targetACS[0] - originACS[0]);
        axisNum = 0;
        for (int ai=1; ai!=n; ++ai) //2-n轴
        {
            if (displacementAcs < fabs(targetACS[ai] - originACS[ai]))
            {
                displacementAcs = fabs(targetACS[ai] - originACS[ai]);
                axisNum = ai;
            }
        }

        if (displacementAcs < 0.0001 )
        {
            return;
        }
        else
        {
            
            maxVelAcs = motor_param.RatedVel_rpm[axisNum];
            maxAccAcs = motor_param.maxAcc[axisNum] * motor_param.RatedVel_rpm[axisNum];
            maxDecelAcs = motor_param.maxDecel[axisNum] * motor_param.RatedVel_rpm[axisNum];

            if (sqrt(maxAccAcs * displacementAcs) < maxVelAcs)
            {
                maxVelAcs = sqrt(maxAccAcs * displacementAcs);
            }
        }
        calc_Interp_5_1_5(0, 1, Ts, maxVelAcs/displacementAcs, maxAccAcs/displacementAcs,
                maxDecelAcs/displacementAcs, maxJerk/displacementAcs, rlstAcs, velCurrent / displacement, accCurrent / displacement );
        rlst = rlstAcs;
    }
```    
### 5、五次多项式求解
```cpp
//第六步：轨迹插补，其中：用五次多项式对加速段和减速段进行插补
        seq.clear();
        double posInterp =0;//用于暂存轴某周期的插补点位置

            //(1)加速段插补 [ 第 0 ~ N1 点]
           

            //(2)匀速段插补 [ 第 (N1+1) ~ (N1+N2) 点]
            

            //(3)减速段插补 [ 第 (N1+N2+1) ~ (N1+N2+N3) 点]
            
}
```
## STEP2：埃斯顿机器人库文件编写——“axis.cpp”
埃斯顿机器人库文件“axis.cpp”主要包含了3个函数：关节角度序列的设置、添加和删除；角度值与编码器值相互转化；设置编码器参数。具体程序代码如下：
### 1、关节角度序列的设置、添加和删除
```cpp
void Axis::add_angle_deque(std::deque<double>& deque)
{
    for (auto i : deque) {
        angle_deque.push_back(i);
    }
}

void Axis::set_angle_deque(std::deque<double>& deque)
{
    angle_deque = deque;
}
int Axis::set_target_pos_to_servo(int i)
{

    double temp_pos;
    int temp_inc;
        temp_pos = angle_deque.front();
        angle_deque.pop_front();
        angleToInc(temp_pos,temp_inc,i);
    return temp_inc;
}
```
### 2、角度值与编码器值相互转化
```cpp
void Axis::incToAngle(signed int inc,double& angle,int i)
{
    angle = ( ( ((double)inc) * 360 / (1 << encoder_param.encoderResolution[i]) - encoder_param.singleTurnEncoder[i]) / encoder_param.reducRatio[i] / encoder_param.direction[i]);
}
/*  角度值转编码器inc值  */
void Axis::angleToInc(double angle, signed int& inc,int i)
{
    inc = (angle * encoder_param.direction[i] * encoder_param.reducRatio[i] + encoder_param.singleTurnEncoder[i] + encoder_param.deviation[i]) * (1 << encoder_param.encoderResolution[i]) / 360.0;
}
```
### 3、设置编码器参数
```cpp
void Axis::set_param(Encoder_Param param, Motor_Param param_set, DH_param param_DH_set, Decare_Para param_Decare_set)
{
    for(int i = 0;i < 6;i++)
    {
        motor_param.RatedVel_rpm[i] = param_set.RatedVel_rpm[i];
        motor_param.RatedVel[i] = param_set.RatedVel[i];
        motor_param.DeRatedVel[i] = param_set.DeRatedVel[i];
        motor_param.maxAcc[i] = param_set.maxAcc[i];
        motor_param.maxDecel[i] = param_set.maxDecel[i];
        motor_param.maxRotSpeed[i] = param_set.maxRotSpeed[i];
        encoder_param.direction[i] = param.direction[i];
        encoder_param.reducRatio[i] = param.reducRatio[i];
        encoder_param.encoderResolution[i] = param.encoderResolution[i];
        encoder_param.singleTurnEncoder[i] = param.singleTurnEncoder[i];
        encoder_param.deviation[i] = param.deviation[i];
        dh.alpha[i] = param_DH_set.alpha[i];
        dh.d[i] = param_DH_set.d[i];
        dh.a[i] = param_DH_set.a[i];
        dh.theta[i] = param_DH_set.theta[i];
        decare.maxvel = param_Decare_set.maxvel;
        decare.maxacc = param_Decare_set.maxacc;
        decare.maxdec = param_Decare_set.maxdec;
        decare.maxjerk = param_Decare_set.maxjerk;
    }
}
```
## STEP3：机器人运动控制程序
### 1、机器人模型参数设置

  0, 0, 0, 0,   //顺序： alpha, a, d, theta.offset
  -M_PI / 2, 0, 0, -M_PI / 2,
  0, 0.425, 0, 0,
  0, 0.330, 0.191, M_PI / 2,
  M_PI / 2, 0, 0.164, 0,
  -M_PI / 2, 0, 0.1665, 0;

### 2、启动机器人运动控制
```cpp
int main(int argc, char* argv[])
{
    start_controller();
    return 0;
}
int start_controller()
{
    ///初始化robot指针
    g_general_6s = new General_6S();
    printf("g_general_6s %p\n", g_general_6s);
    std::thread a(StartEC);
    a.detach();
    sleep(30);
    test_robot_func();
    return 0;
}
```

# 五、思考扩展题
 1、 机器人为什么要创建工具坐标系？
 2、 库函数的设计有什么优点？


# 六、注意事项
在运行这个实验之前，一定要确定自己的机械臂转动方向均为DH建立的方向，零点均已标定正确。DH参数也已经正确设置。
运行前确认急停按钮在可触及范围内
运行时人员保持安全距离，远离机械臂工作区域
先将机器人运动函数注释掉，通过代码输出机器人运动轨迹，确认轨迹无误后再执行机器人运动。
随时准备按下急停按钮应对异常情况


