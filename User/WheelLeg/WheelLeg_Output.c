/**
 * @file    WheelLeg_Output.c[底盘发送电机电流]
 * @brief   LQR控制下传入期望力矩和腿长数据(Feedback和Target)和VMC数据，自动完成关节电机和轮毂电机的电流发送(耗时1ms)
 * @details 关节电机到达限幅：关机两电机等比例限幅，保证虚拟力正确
 *          
 */
#include "WheelLeg_Output.h"
#include "Motor_DAMIAO_Driver.h"
#include "Motor_DJI_Driver.h"

#include "Remote_Control.h"
#include "Communicate.h"
#include "RoboControl.h"
#include <math.h>

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//内部定义

//单腿的重力补偿100N
//整机质量M*9.8,重约200N
float Gravity_Comp = 100.0f;
float Soft_landing_Comp_F = 160.0f;//离地检测落地缓冲力(恒力):向下缓冲力:120N - 100N(原重力+PID限幅)= 60N

WheelLeg_Output_StructTypedef WheelLeg_Output_Struct;

// 仅由底盘任务更新，1 表示 S2 中档选择 RL；实际输出仍受使能和帧时效保护。
volatile uint8_t RL_Control_Enable = 0;
#define RL_CONTROL_TIMEOUT_MS 100U
#define RL_WHEEL_KP 0.10f  // Nm/(rad/s)，轮端速度环初值
#define RL_WHEEL_LIMIT_NM 5.0f

static uint8_t OutputEnabled(uint8_t rl)
{
    return Remote_Control_Struct.If_Remote_Connect && RoboControl_Struct.Robo_Enable &&
           (Remote_Control_Struct.S1 == SW_Mid || Remote_Control_Struct.S1 == SW_Up) &&
           Remote_Control_Struct.S2 == (rl ? SW_Mid : SW_Down) &&
           Chassis_State != Chassis_OFF && Chassis_State != Chassis_OFF_Slow;
}

static uint8_t RL_FeedbackOnline(void)
{
    return Motor.Joint1.If_Online && Motor.Joint2.If_Online &&
           Motor.Joint3.If_Online && Motor.Joint4.If_Online &&
           Motor.Wheel_Motor1.If_Online && Motor.Wheel_Motor2.If_Online;
}

static float RL_Clamp(float value, float limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

// 左右腿独立的串级 P 环，沿用现有腿长、摆角环比例增益及输出限幅。
static void RL_LegOutput(Chassis_Leg_StructTypedef *leg, const RL_LegTarget *target,
                         float *force, float *torque)
{
    float length = target->Length_Target;
    if (length > Leg_Length_Max) length = Leg_Length_Max;
    if (length < Leg_Length_Min) length = Leg_Length_Min;
    float speed = RL_Clamp(30.0f * (length - leg->Length_Feedback), 3.0f);
    float error = remainderf(target->Angle_Target - leg->Angle_Feedback, 360.0f);
    float rate = RL_Clamp(80.0f * error, 150.0f);
    leg->Link_Output = Gravity_Comp + RL_Clamp(80.0f * (speed - leg->Length_Speed), 50.0f);
    *force = leg->Link_Output + leg->GasSpring_Output;
    *torque = RL_Clamp(0.1f * (rate - leg->Total_Angle_Speed), 30.0f);
}

static float RL_WheelCurrent(float target, float rpm)
{
    // 发包时两个轮端速度均取反，下发时恢复到电机方向。
    float speed = rpm * (6.0f * Angle2Radain / Motor_3508_Reduction);
    return RL_Clamp(RL_WHEEL_KP * (-target - speed), RL_WHEEL_LIMIT_NM)
           * WheelLeg_Wheel_Output_Current2Torque;
}

static int8_t OutputZero(void)
{
    WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13 = 0.0f;
    WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24 = 0.0f;
    WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13 = 0.0f;
    WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24 = 0.0f;
    WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = 0.0f;
    WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = 0.0f;
    WheelLeg_Output_Struct.Leg_Length_PID.I_Output = 0.0f;

    WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.I_Output = 0.0f;
    WheelLeg_Output_Struct.Leg_Left.Leg_Angle_PID.I_Output = 0.0f;
    WheelLeg_Output_Struct.Leg_Left.Leg_Angle_Speed_PID.I_Output = 0.0f;

    WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.I_Output = 0.0f;
    WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID.I_Output = 0.0f;
    WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID.I_Output = 0.0f;

    WheelLeg_Output_Motor_Send_Current(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    return 0;
}
//发送关节电机力矩(关节1:左前 关节2:左后 关节3:右前 关节4:右后)

//按比例限幅一对关节电机力矩
static void WheelLeg_Output_LimitPair(float *back_nm,float *front_nm,float limit_nm);
//PID计算
static void Wheel_Output_PID_calculation(Chassis_Control_StructTypedef *Chassis_Control);
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

// //输入数据
// WheelLeg_Output_InputDate_StructTypedef WheelLeg_Output_InputDate_Struct;

/**
 * @brief ===| PID控制的初始化 |===
 **/
void WheelLeg_Output_Init(void)
{
    //腿摆角位置环PID
	PID_Init(&WheelLeg_Output_Struct.Leg_Left.Leg_Angle_PID,    80.0f,  0.0f,  	150.0f, 0.0f, 	0.0f,  	150.0f);
	PID_Init(&WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID,   80.0f,  0.0f,  	150.0f, 0.0f, 	0.0f,  	150.0f);
	//腿摆角速度环PID
	PID_Init(&WheelLeg_Output_Struct.Leg_Left.Leg_Angle_Speed_PID,  0.1f, 	0.0f,  	0.0f,   0.15f, 	0.0f,  	30.0f);
	PID_Init(&WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID, 0.1f, 	0.0f,  	0.0f,   0.15f, 	0.0f,  	30.0f);
	//腿长位置环PID
	PID_Init(&WheelLeg_Output_Struct.Leg_Length_PID,   30.0f, 	0.0f, 	450.0f, 	0.0f, 	0.0f, 	3.0f);
	//腿长速度环PID
	PID_Init(&WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID, 80.0f, 0.0f, 	0.0f, 	20.0f, 20.0f, 50.0f);
	PID_Init(&WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID,80.0f, 0.0f, 	0.0f, 	20.0f, 20.0f, 50.0f);
    //Roll轴横滚角补偿PID
	PID_Init(&WheelLeg_Output_Struct.Leg_Roll_PID,      30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 120.0f);//Roll轴角速度°/s
	PID_Init(&WheelLeg_Output_Struct.Leg_Roll_Speed_PID, 1.0f, 0.0f, 0.0f, 0.5f, 0.0f, 150.0f);

    WheelLeg_Output_Motor_Send_Current(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    osDelay(5);
    WheelLeg_Output_Motor_Send_Current(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    osDelay(5);
    WheelLeg_Output_Motor_Send_Current(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}


/**
 * @brief ===| 电机电流输出 |===
 * 
 * @attention 本函数内部有1ms阻塞(等待修改fdcan接线后去掉)
 * @attention 未考虑轮电机的限速
 * 
 * @note 参数注意：
 * @note 裁判主控一侧为车头，灯条一侧为车尾，以车为参考，左手边为左腿
 * @note 腿在相对机体垂直、竖直向下时腿总摆角为0°+N*360°
 * @note 左腿从左看逆时针为正方向(力和摆角都是)
 * @note 右腿从右看逆时针为正方向(力和摆角都是)
 * @note 沿杆的力伸腿方向为正方向
 * 
 * @note 注意Jt_Left和Jt_Right矩阵的正确
 * @note 关节电机对应关系:关节1(左腿车头)、关节2(左腿车尾)、关节3(右腿车头)、关节4(右腿车尾)
 * @note //VMC:虚拟腿力/力矩经Jt映射成关节电机力矩(Jt行0为后关节，行1为前关节)
 * @note WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13  = Chassis_Control->Leg_Left.Jt[0][0]  * Leg_Left_Link_F  + Chassis_Control->Leg_Left.Jt[0][1]  * Leg_Left_Angle_Torque;
 * @note WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24  = Chassis_Control->Leg_Left.Jt[1][0]  * Leg_Left_Link_F  + Chassis_Control->Leg_Left.Jt[1][1]  * Leg_Left_Angle_Torque;
 * @note WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24 = Chassis_Control->Leg_Right.Jt[0][0] * Leg_Right_Link_F + Chassis_Control->Leg_Right.Jt[0][1] * Leg_Right_Angle_Torque;
 * @note WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13 = Chassis_Control->Leg_Right.Jt[1][0] * Leg_Right_Link_F + Chassis_Control->Leg_Right.Jt[1][1] * Leg_Right_Angle_Torque;
 * 
 * @note 说明：
 * @note Chassis_State==0:关节电机和轮电机电流全部输出0，函数直接返回0
 * @note Chassis_State==1:摆角串级PID生效；腿长串级PID生效
 * @note Chassis_State==2:摆角串级PID不生效，摆角力矩只保留Angle_Torque_NM_Add前馈；腿长串级PID仍然生效
 * @note 虚拟力/力矩经Jt映射成关节电机力矩，每条腿的两个关节按相同比例限幅(WheelLeg_Joint_Output_Torque_Limit_NM)，保证虚拟力方向不变
 * @note Chassis_Control->Leg_Left.Jt/Jt_Right为VMC转置雅可比，直接完成[沿杆的力,摆角力矩]到[后关节,前关节]电机力矩的映射，方向、极性已包含在Jt中，本函数不再乘方向系数
 * 
 * @note 使用：
 * @note 先调用WheelLeg_Output_Init完成PID初始化
 * @note 放在底盘控制周期的最后，传入本周期解算出的雅可比、状态量和期望虚拟力/力矩
 * @note 关节电机实际输出力矩已由本函数限幅,期望虚拟力/力矩 = Add前馈 + K_PID_Control_Weight × PID输出
 * 
 * @param Chassis_State------------------------0:失能，1:失能且需要PID控制摆角，2:失能且不需要PID控制摆角
 * @param Chassis_Control->Leg_Left.LQR_Link_Torque_Target[0]----------------左腿沿杆的力(伸腿方向为正方向)
 * @param Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1]---------左腿摆角方向的力矩
 * @param Chassis_Control->Leg_Right.LQR_Link_Torque_Target[0]---------------右腿沿杆的力(伸腿方向为正方向)
 * @param Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1]--------右腿摆角方向的力矩
 * @param Chassis_Control->Leg_Left.Length_Target--------------------左腿目标腿长(m)
 * @param Chassis_Control->Leg_Left.Length_Feedback------------------左腿当前腿长反馈(m)
 * @param Chassis_Control->Leg_Left.Length_Speed------------左腿当前腿长速度反馈(m/s)
 * @param Chassis_Control->Leg_Left.Total_Angle_Target----------左腿目标总摆角(°)
 * @param Chassis_Control->Leg_Left.Total_Angle_Feedback--------左腿当前总摆角反馈(°)
 * @param Chassis_Control->Leg_Left.Total_Angle_Speed--左腿当前总摆角速度反馈(°/s)
 * @param Chassis_Control->Leg_Right.Length_Target-------------------右腿目标腿长(m)
 * @param Chassis_Control->Leg_Right.Length_Feedback-----------------右腿当前腿长反馈(m)
 * @param Chassis_Control->Leg_Right.Length_Speed-----------右腿当前腿长速度反馈(m/s)
 * @param Chassis_Control->Leg_Right.Total_Angle_Target---------右腿目标总摆角(°)
 * @param Chassis_Control->Leg_Right.Total_Angle_Feedback-------右腿当前总摆角反馈(°)
 * @param Chassis_Control->Leg_Right.Total_Angle_Speed-右腿当前总摆角速度反馈(°/s)
 * @param K_PID_Control_Weight-----------------腿长腿摆角PID计算输出的权重系数(Output=PID输出*系数+Add)
 * @param Chassis_Control->Leg_Left.Jt------------------------------左腿VMC转置雅可比[2][2]
 * @param Chassis_Control->Leg_Right.Jt-----------------------------右腿VMC转置雅可比[2][2]
 * @param Chassis_Control->Leg_Left.Wheel_Torque--------------------左轮电机扭矩
 * @param Chassis_Control->Leg_Right.Wheel_Torque-------------------右轮电机扭矩
 * 
 * @return 1：输出电流
 * @return 0：输出0
 **/
int8_t WheelLeg_Output(Chassis_Control_StructTypedef *Chassis_Control)
{
    static uint8_t armed; // 0 未接管，1 等待切换后的新帧，2 已接管
    static uint32_t entered;
    RL_Control_Enable = Remote_Control_Struct.S2 == SW_Mid;
    const uint8_t rl = RL_Control_Enable;
    RL_ControlTarget target;
    if (!OutputEnabled(rl)) {
        armed = 0;
        return OutputZero();
    }
    if (!rl) armed = 0;
    if (rl) {
        if (!RL_FeedbackOnline()) {
            armed = 0;
            return OutputZero();
        }
        if (!armed) {
            entered = HAL_GetTick();
            armed = 1;
        }
        // 切换、重新使能后须收到新帧。超时不回退到另一控制器。
        if (!RL_GetControlTarget(&target) ||
            (armed == 1 && (int32_t)(target.Received_Tick - entered) <= 0) ||
            HAL_GetTick() - target.Received_Tick >= RL_CONTROL_TIMEOUT_MS) {
            if (armed == 2) armed = 0;
            return OutputZero();
        }
        armed = 2;
    }

    float K_PID_Control_Weight = 1.0f;
	
    //赋个值
    WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = 0.0f;
    WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = 0.0f;

    //虚拟腿期望力/力矩(沿杆的力、摆角力矩)
    float Leg_Left_Link_F = 0.0f;
    float Leg_Left_Angle_Torque = 0.0f;
    float Leg_Right_Link_F = 0.0f;
    float Leg_Right_Angle_Torque = 0.0f;

    if (rl) 
    {
        RL_LegOutput(&Chassis_Control->Leg_Left, &target.Leg_Left,
                     &Leg_Left_Link_F, &Leg_Left_Angle_Torque);
        RL_LegOutput(&Chassis_Control->Leg_Right, &target.Leg_Right,
                     &Leg_Right_Link_F, &Leg_Right_Angle_Torque);
        WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque =
            RL_WheelCurrent(target.Wheel_Velocity[0], Motor.Wheel_Motor1.Speed_RPM);
        WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque =
            RL_WheelCurrent(target.Wheel_Velocity[1], Motor.Wheel_Motor2.Speed_RPM);
    } 
    else 
    {
        Wheel_Output_PID_calculation(Chassis_Control);

        //期望虚拟力/力矩 = Add前馈 + K*PID输出(K_PID_Control_Weight用于PID权重)
        //使能
        if(Chassis_State == Chassis_FOLLOW
        || Chassis_State == Chassis_SPIN
        //上台阶准备态(Up_Step_Flag = 1):与Chassis_FOLLOW运控完全一致
        || (Chassis_State == Chassis_UpStep
        &&  Chassis_Control->WheelLeg_Control_Flag.Up_Step_Flag   != 2))
        {
            //离地
            if(Chassis_Control->WheelLeg_Control_Flag.Off_ground_Flag == 1)
            {
                Leg_Left_Link_F = Chassis_Control->Leg_Left.GasSpring_Output + Soft_landing_Comp_F
                                + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Link_F= Chassis_Control->Leg_Right.GasSpring_Output + Soft_landing_Comp_F
                                + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Left_Angle_Torque  = Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1];
                Leg_Right_Angle_Torque = Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1];

                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = 0;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = 0;
            }
            //正常
            else
            {
                Leg_Left_Link_F = Chassis_Control->Leg_Left.GasSpring_Output- WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Output + Gravity_Comp
                                + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Link_F= Chassis_Control->Leg_Right.GasSpring_Output + WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Output + Gravity_Comp
                                + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Left_Angle_Torque  = Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1];
                Leg_Right_Angle_Torque = Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1];

                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = Chassis_Control->Leg_Left.LQR_Wheel_Torque_Target*WheelLeg_Wheel_Output_Current2Torque;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = Chassis_Control->Leg_Right.LQR_Wheel_Torque_Target*WheelLeg_Wheel_Output_Current2Torque;
            }

        }
        //功能函数
        else if(Chassis_State == Chassis_Jump)
        {
            switch (Chassis_Control->WheelLeg_Control_Flag.Chassis_Jump_FLag)
            {
            case 0:
            case 1:
            //正常
                Leg_Left_Link_F = Chassis_Control->Leg_Left.GasSpring_Output- WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Output + Gravity_Comp
                                + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Link_F= Chassis_Control->Leg_Right.GasSpring_Output + WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Output + Gravity_Comp
                                + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Left_Angle_Torque  = Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1];
                Leg_Right_Angle_Torque = Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1];

                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = Chassis_Control->Leg_Left.LQR_Wheel_Torque_Target*WheelLeg_Wheel_Output_Current2Torque;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = Chassis_Control->Leg_Right.LQR_Wheel_Torque_Target*WheelLeg_Wheel_Output_Current2Torque;
                break;
            case 2:
            //蹬腿跳跃
                Leg_Left_Link_F = Chassis_Control->Leg_Left.GasSpring_Output
                                + Chassis_Control->Leg_Left.LQR_Link_Torque_Target[0];
                Leg_Right_Link_F= Chassis_Control->Leg_Right.GasSpring_Output
                                + Chassis_Control->Leg_Right.LQR_Link_Torque_Target[0];
                Leg_Left_Angle_Torque  = Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1];
                Leg_Right_Angle_Torque = Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1];

                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = Chassis_Control->Leg_Left.LQR_Wheel_Torque_Target*WheelLeg_Wheel_Output_Current2Torque;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = Chassis_Control->Leg_Right.LQR_Wheel_Torque_Target*WheelLeg_Wheel_Output_Current2Torque;
                break;
            case 3:
            //空中收腿(LQR仅保留控制摆角的控制量,轮电机输出0)
                Leg_Left_Link_F = Chassis_Control->Leg_Left.GasSpring_Output
                                + Chassis_Control->Leg_Left.LQR_Link_Torque_Target[0]
                                + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Link_F= Chassis_Control->Leg_Right.GasSpring_Output
                                + Chassis_Control->Leg_Right.LQR_Link_Torque_Target[0]
                                + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Left_Angle_Torque  = Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1];
                Leg_Right_Angle_Torque = Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1];

                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = 0.0f;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = 0.0f;
                break;
            case 4:
            //落地缓冲(空中伸腿，落地缓冲)
                Leg_Left_Link_F = Chassis_Control->Leg_Left.GasSpring_Output + Soft_landing_Comp_F
                                + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Link_F= Chassis_Control->Leg_Right.GasSpring_Output + Soft_landing_Comp_F
                                + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Left_Angle_Torque  = Chassis_Control->Leg_Left.LQR_Link_Torque_Target[1];
                Leg_Right_Angle_Torque = Chassis_Control->Leg_Right.LQR_Link_Torque_Target[1];

                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque = 0;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = 0;
                break;
            default:
                //错误不输出
                break;
            }
        }
        //翻倒自起
        else if(Chassis_State == Chassis_Recover
        || Chassis_State == Chassis_RESET_Slow
        || Chassis_State == Chassis_OFF_Slow)
        {
            //PID摆角输出
            Leg_Left_Angle_Torque  = WheelLeg_Output_Struct.Leg_Left.Leg_Angle_Speed_PID.Output * K_PID_Control_Weight;
            Leg_Right_Angle_Torque = WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID.Output * K_PID_Control_Weight;
            //PID腿长控制
            if(!(Chassis_State == Chassis_Recover||(Chassis_State == Chassis_RESET_Slow&&Chassis_Control->WheelLeg_Control_Flag.Chassis_RESET_Slow_FLag == 2)))
            {
                Leg_Left_Link_F        = WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight + Chassis_Control->Leg_Left.GasSpring_Output;
                Leg_Right_Link_F       = WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight+ Chassis_Control->Leg_Right.GasSpring_Output;
            }
        }
        //上台阶(Up_Step_Flag = 1的准备态在上面与Chassis_FOLLOW同分支处理)
        else if(Chassis_State == Chassis_UpStep)
        {
            if(Chassis_Control->WheelLeg_Control_Flag.Up_Step_Flag == 2)
            {
                //磕到台阶后:摆角由PID摆到 Chassis_Up_Step_Angle_Target(目标由Chassis_Up_Step_Fun给定)
                Leg_Left_Angle_Torque  = WheelLeg_Output_Struct.Leg_Left.Leg_Angle_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Angle_Torque = WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID.Output * K_PID_Control_Weight;

                //收腿:腿长PID把腿收到最短(Leg_Length_Min)
                Leg_Left_Link_F  = Chassis_Control->Leg_Left.GasSpring_Output
                                 + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
                Leg_Right_Link_F = Chassis_Control->Leg_Right.GasSpring_Output
                                 + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;

                //轮电机不输出:顶住台阶,防止轮子继续转把车往回推
                WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque  = 0.0f;
                WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque = 0.0f;
            }
        }
        //记录本周期实际输出的虚拟沿杆力(N,伸腿方向为正),供离地检测等使用
        Chassis_Control->Leg_Left.Link_Output  =Gravity_Comp + WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
        Chassis_Control->Leg_Right.Link_Output = Gravity_Comp + WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output * K_PID_Control_Weight;
    }
    Chassis_Control->Leg_Left.Torque_Output  = Leg_Left_Angle_Torque;
    Chassis_Control->Leg_Right.Torque_Output = Leg_Right_Angle_Torque;

    //VMC:虚拟腿力/力矩经Jt映射成关节电机力矩(Jt行0为后关节，行1为前关节)
    WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13  = Chassis_Control->Leg_Left.Jt[0][0]  * Leg_Left_Link_F  + Chassis_Control->Leg_Left.Jt[0][1]  * Leg_Left_Angle_Torque;
    WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24  = Chassis_Control->Leg_Left.Jt[1][0]  * Leg_Left_Link_F  + Chassis_Control->Leg_Left.Jt[1][1]  * Leg_Left_Angle_Torque;
    WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24 = Chassis_Control->Leg_Right.Jt[0][0] * Leg_Right_Link_F + Chassis_Control->Leg_Right.Jt[0][1] * Leg_Right_Angle_Torque;
    WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13 = Chassis_Control->Leg_Right.Jt[1][0] * Leg_Right_Link_F + Chassis_Control->Leg_Right.Jt[1][1] * Leg_Right_Angle_Torque;

    //每条腿的两个关节按相同比例限幅，保证虚拟力方向不变
    WheelLeg_Output_LimitPair(&WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24, &WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13, WheelLeg_Joint_Output_Torque_Limit_NM);
    WheelLeg_Output_LimitPair(&WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24, &WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13, WheelLeg_Joint_Output_Torque_Limit_NM);

    // VOFA_JustFloat_AddValue(4,Leg_Right_Link_F);
    // VOFA_JustFloat_AddValue(5,Leg_Right_Angle_Torque);
    // VOFA_JustFloat_AddValue(6,Leg_Left_Link_F);
    // VOFA_JustFloat_AddValue(7,Leg_Left_Angle_Torque);
    // VOFA_JustFloat_AddValue(8,WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID.Feedback);
    // VOFA_JustFloat_AddValue(9,WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID.Target);
    // VOFA_JustFloat_AddValue(10,WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID.Feedback);
    // VOFA_JustFloat_AddValue(11,WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID.Target);
    // VOFA_JustFloat_AddValue(12,WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Feedback);
    // VOFA_JustFloat_AddValue(13,WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Target);
	
    // VOFA_JustFloat_AddValue(4,WheelLeg_Output_Struct.Leg_Length_PID.Feedback);
    // VOFA_JustFloat_AddValue(5,WheelLeg_Output_Struct.Leg_Length_PID.Target);
    // VOFA_JustFloat_AddValue(6,WheelLeg_Output_Struct.Leg_Length_PID.Output);
    // VOFA_JustFloat_AddValue(7,WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Feedback);
    // VOFA_JustFloat_AddValue(8,WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Target);
    // VOFA_JustFloat_AddValue(9,WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID.Output);
    // VOFA_JustFloat_AddValue(10,Chassis_Control_Struct.Leg_Right.Length_Feedback);
	// VOFA_JustFloat_AddValue(11,WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque);
	// VOFA_JustFloat_AddValue(12,WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque);
    // VOFA_JustFloat_AddValue(4,WheelLeg_Output_Struct.Leg_Length_PID.Feedback);
    // VOFA_JustFloat_AddValue(4,WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13);
    // VOFA_JustFloat_AddValue(5,WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24);
    // VOFA_JustFloat_AddValue(6,WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque);
    // VOFA_JustFloat_AddValue(7,WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13);
    // VOFA_JustFloat_AddValue(8,WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24);
    // VOFA_JustFloat_AddValue(9,WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque);
    // VOFA_JustFloat_AddValue(1,WheelLeg_Output_Struct.Leg_Roll_PID.Feedback);
    // VOFA_JustFloat_AddValue(2,WheelLeg_Output_Struct.Leg_Roll_PID.Target);
    // VOFA_JustFloat_AddValue(3,WheelLeg_Output_Struct.Leg_Roll_PID.Output);
    // VOFA_JustFloat_AddValue(4,WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Feedback);
    // VOFA_JustFloat_AddValue(5,WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Target);
    // VOFA_JustFloat_AddValue(6,WheelLeg_Output_Struct.Leg_Roll_Speed_PID.Output);
    //失能:关节电机和轮电机电流全部输出0
    // 发送前再次核对开关，防止本周期内切换后输出上一模式的力矩。
    if (Remote_Control_Struct.S1 == SW_Down||
        !OutputEnabled(rl) ||
        (rl && (!RL_FeedbackOnline() || HAL_GetTick() - target.Received_Tick >= RL_CONTROL_TIMEOUT_MS)) ||
        !isfinite(WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13) ||
        !isfinite(WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24) ||
        !isfinite(WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13) ||
        !isfinite(WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24) ||
        !isfinite(WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque) ||
        !isfinite(WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque)) {
        armed = 0;
        return OutputZero();
    }
    WheelLeg_Output_Motor_Send_Current(WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque13,
                                       WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque24,
                                       WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque13,
                                       WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque24,
                                       WheelLeg_Output_Struct.Leg_Left.Motor_Send_Torque,
                                       WheelLeg_Output_Struct.Leg_Right.Motor_Send_Torque);
    
    
    

    return 1;
}

//按比例限幅一对关节电机力矩
static void WheelLeg_Output_LimitPair(float *back_nm,float *front_nm,float limit_nm)
{
//比较最大值
    //关节电机绝对值
    float back_abs;
    float front_abs;
    float max_abs;
    

    back_abs = fabsf(*back_nm);
    front_abs = fabsf(*front_nm);

    max_abs = back_abs;

    if(front_abs > max_abs)
    {
        max_abs = front_abs;
    }

    //没超过限制，不处理
    if(max_abs <= limit_nm)
    {
        return;
    }

//超过限幅，两个关节按相同比例缩小
    float scale;
    scale = limit_nm / max_abs;

    *back_nm *= scale;
    *front_nm *= scale;
}

/**
 * @brief 发送电机电流，有1ms阻塞(等待修改fdcan接线后去掉)
 * 
 * @note 灯条一侧为车尾
 * @param Joint1 左前
 * @param Joint2 左后
 * @param Joint3 右前
 * @param Joint4 右后
 * @param Wheel_Left 
 * @param Wheel_Right 
 */
void WheelLeg_Output_Motor_Send_Current
(const float Joint1, 
const float Joint2, 
const float Joint3, 
const float Joint4, 
const float Wheel_Left,
const float Wheel_Right)
{
    Motor_DM_CMD_MIT(&Chassis_JointMotor1_CAN, Chassis_JointMotor1_Send_CAN_ID, 0, 0, 0, 0, Joint1);
    Motor_DM_CMD_MIT(&Chassis_JointMotor2_CAN, Chassis_JointMotor2_Send_CAN_ID, 0, 0, 0, 0, Joint2);
    Motor_DM_CMD_MIT(&Chassis_JointMotor3_CAN, Chassis_JointMotor3_Send_CAN_ID, 0, 0, 0, 0, Joint3);
    Motor_DM_CMD_MIT(&Chassis_JointMotor4_CAN, Chassis_JointMotor4_Send_CAN_ID, 0, 0, 0, 0, Joint4);
    Motor_DJI_SendCurrent(&Chassis_DriverMotor_CAN,Chassis_DriverMotor_Send_CAN_ID,0,0,Wheel_Left,Wheel_Right);
}

/**
 * @brief PID计算
 * 
 * @note 根据Chassis_State判断是否需要计算(好歹节约了一点性能)
 * @note 在不需要计算相应的PID时清零积分项
 * 
 * @param Chassis_Control 
 */
static void Wheel_Output_PID_calculation(Chassis_Control_StructTypedef *Chassis_Control)
{
    
    //腿长串级PID:位置外环输出目标腿长速度，速度内环输出虚拟腿力
    PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Length_PID, Chassis_Control->Chassis_Control.Leg_Length_Target,  Chassis_Control->Chassis_Control.Leg_Length_Feebback);
    PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Left.Leg_Length_Speed_PID,  WheelLeg_Output_Struct.Leg_Length_PID.Output,  Chassis_Control->Leg_Left.Length_Speed);
    PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Right.Leg_Length_Speed_PID, WheelLeg_Output_Struct.Leg_Length_PID.Output, Chassis_Control->Leg_Right.Length_Speed);
    
    PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Roll_PID,  0,  Chassis_Control->Chassis_Control.Roll);
    PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Roll_Speed_PID, WheelLeg_Output_Struct.Leg_Roll_PID.Output, Chassis_Control->Chassis_Control.Roll_dot);

    //摆角串级PID:位置外环输出目标摆角速度，速度内环输出虚拟摆角力矩(不需要PID控制摆角时不生效)
    if(Chassis_State == Chassis_Recover
    || Chassis_State == Chassis_RESET_Slow
    || Chassis_State == Chassis_OFF_Slow
    //上台阶磕台阶后(Up_Step_Flag = 2)由PID控制摆角
    || (Chassis_State == Chassis_UpStep
    &&  Chassis_Control->WheelLeg_Control_Flag.Up_Step_Flag   == 2))
    {
        PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Left.Leg_Angle_PID,        Chassis_Control->Leg_Left.Total_Angle_Target,          Chassis_Control->Leg_Left.Total_Angle_Feedback);
        PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Left.Leg_Angle_Speed_PID,  WheelLeg_Output_Struct.Leg_Left.Leg_Angle_PID.Output,  Chassis_Control->Leg_Left.Total_Angle_Speed);
        PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID,       Chassis_Control->Leg_Right.Total_Angle_Target,         Chassis_Control->Leg_Right.Total_Angle_Feedback);
        PID_Position_Calculate(&WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID, WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID.Output, Chassis_Control->Leg_Right.Total_Angle_Speed);
    }
    else
    {
        WheelLeg_Output_Struct.Leg_Left.Leg_Angle_PID.I_Output = 0.0f;
        WheelLeg_Output_Struct.Leg_Left.Leg_Angle_Speed_PID.I_Output = 0.0f;
        WheelLeg_Output_Struct.Leg_Right.Leg_Angle_PID.I_Output = 0.0f;
        WheelLeg_Output_Struct.Leg_Right.Leg_Angle_Speed_PID.I_Output = 0.0f;
    }
}
