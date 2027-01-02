//========================================================
//                      Commnuicate[双板通信]
//      双板通信的发送和解包
//      当前有；云台Vx,Vy,Wz,YawErr，以及一些状态标志位
//========================================================

#include "Communicate.h"
#include "Function.h"
#include "RoboControl.h"
#include "INS.h"
#include "Shoot.h"
#include "SuperCap_Driver.h"
#include "Vofa.h"
#include "Aim.h"
#include "Remote_Control.h"
#include "INS_Chassis_Data.h"
#include "USB_Driver.h"
#include "usbd_cdc_if.h"
#include <stddef.h>
#include <string.h>
#include <math.h>

/*===| 通信错误看门狗---如果10ms内没有收到双板通信数据，则重置底盘状态 |===*/
extern uint8_t IF_Chassis_Online;

Double_Board_Up_to_Down_TypedefStruct Double_Board_Up_to_Down;
Remote_Pack1_TypedefStruct Remote_Pack1;
Remote_Pack2_TypedefStruct Remote_Pack2;

Double_Board_Down_to_UP_Referee_TypedefStruct Double_Board_Down_to_UP_Referee;
Double_Board_Down_to_UP_TypedefStruct Double_Board_Down_to_UP;


// 收发共用 Joint1..4 零位，单位为度。
static const float RL_ZeroDeg[4] = {-20.293151f, 28.439973f, 20.944273f, -26.168064f};

// packages.hpp，小端。收发帧共享 8 字节帧头。
typedef struct {
    uint16_t sync;
    uint8_t version, id;
    uint16_t payload_size, sequence;
} RL_Header;

typedef struct {
    float leg_position[4];    // 左链轮、右链轮、左曲柄、右曲柄，rad
    float wheel_velocity[2];  // 左轮、右轮，rad/s，前进左正右负
} RL_ControlPacket;

typedef struct { RL_Header header; RL_ControlPacket payload; } RL_ControlFrame;

_Static_assert(sizeof(RL_ControlPacket) == 24 && offsetof(RL_ControlPacket, wheel_velocity) == 16 &&
               sizeof(RL_ControlFrame) == 32 && offsetof(RL_ControlFrame, payload) == 8 &&
               offsetof(RL_Header, sequence) == 6, "RL control layout");

static volatile RL_ControlFrame rl_pending;
static volatile uint32_t rl_tick;
static volatile uint8_t rl_ready;
static volatile RL_ControlTarget rl_target;
static volatile uint8_t rl_valid;

// CDC 中断只组帧。匹配同步字、版本、ID 和小端载荷长度，保留跨回调的半帧。
void RL_ReceiveBytes(const uint8_t *data, uint32_t len)
{
    static const uint8_t header[] = {0xA5, 0x5A, 1, 0x21, sizeof(RL_ControlPacket), 0};
    static RL_ControlFrame frame;
    static size_t used;
    uint8_t *bytes = (uint8_t *)&frame;
    while (len--) {
        uint8_t b = *data++;
        if (used < sizeof(header) && b != header[used]) {
            used = 0;
            if (b != header[0]) continue;
        }
        bytes[used++] = b;
        if (used != sizeof(frame)) continue;
        used = 0;

        // IEEE 754 指数全 1 表示 NaN/Inf，避免在 USB 中断执行浮点运算。
        size_t i;
        for (i = offsetof(RL_ControlFrame, payload); i < sizeof(frame); i += sizeof(float)) {
            uint32_t bits;
            memcpy(&bits, bytes + i, sizeof(bits));
            if ((bits & 0x7f800000u) == 0x7f800000u) break;
        }
        if (i != sizeof(frame)) continue;
        rl_pending = frame; // 多帧同时到达时保留最新命令
        rl_tick = HAL_GetTick();
        rl_ready = 1;
    }
}

// WheelLeg_Kinematics.c 的 L5=0 等长双支链：虚拟腿沿两上杆的角平分线。
// a 为半夹角，取原正解的外侧交点，排除两肘重合的奇异位形。
static uint8_t RL_SolveLeg(float joint14, float joint23, RL_LegTarget *leg)
{
    const float up = 0.21f, down = 0.25f;
    const float a = (180.0f + joint14 - joint23) * 0.00872664626f;
    float s = sinf(a);
    if (fabsf(s) < 1e-5f) return 0;
    float direction = s > 0.0f ? 1.0f : -1.0f;
    leg->Length_Target = direction * up * cosf(a) + sqrtf(down * down - up * up * s * s);
    leg->Angle_Target = Caculate_Included_Angle(0.0f, 0.5f * (joint14 + joint23) + (s < 0 ? 180.0f : 0.0f));
    return 1;
}

static void RL_UpdateTarget(void)
{
    if (!rl_ready) return;
    RL_ControlTarget next = {0};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    RL_ControlFrame frame = rl_pending;
    next.Received_Tick = rl_tick;
    rl_ready = 0;
    __set_PRIMASK(mask);

    // 模型曲柄相对大腿，按同向 1:1 还原机身系电机角（Joint1~4）。
    const float *pos = frame.payload.leg_position;
    float joint[4] = {pos[0], pos[0] + pos[2], pos[1], pos[1] + pos[3]};
    for (int i = 0; i < 4; ++i) {
        if (!isfinite(joint[i])) return;
        joint[i] = RL_ZeroDeg[i] + remainderf(joint[i], 6.283185307f) * 57.29577951f;
    }
    if (!RL_SolveLeg(joint[0], joint[1], &next.Leg_Left) ||
        !RL_SolveLeg(joint[3], joint[2], &next.Leg_Right)) return;
    next.Sequence = frame.header.sequence;
    memcpy(next.Wheel_Velocity, frame.payload.wheel_velocity, sizeof(next.Wheel_Velocity));

    mask = __get_PRIMASK();
    __disable_irq();
    rl_target = next;
    rl_valid = 1;
    __set_PRIMASK(mask);
}

uint8_t RL_GetControlTarget(RL_ControlTarget *out)
{
    if (!out || !rl_valid) return 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = rl_target;
    __set_PRIMASK(mask);
    return 1;
}

/**
 * @brief 强化学习电机零点转换
 *
 * @param Motor 电机结构体
 * @param Joint_Angle 输出适配强化学习的电机角度
 */
void Joint_RL_Zero(Motor_StructTypedef *Motor,float Joint_Angle[4])
{
    // 仅转换零点，按 Joint1~4 输出角度（度），正方向保持不变。
    Joint_Angle[0] = Motor->Joint1.Total_Angle - RL_ZeroDeg[0];
    Joint_Angle[1] = Motor->Joint2.Total_Angle - RL_ZeroDeg[1];
    Joint_Angle[2] = Motor->Joint3.Total_Angle - RL_ZeroDeg[2];
    Joint_Angle[3] = Motor->Joint4.Total_Angle - RL_ZeroDeg[3];
}



typedef struct {
    float angular_velocity[3], gravity[3], yaw;
} RL_BodyImu;

typedef struct {
    // 左右链轮、左右曲柄、左右轮、云台 yaw/pitch
    float joint_pos[8];  // rad，相对默认位，曲柄为相对角
    float joint_vel[8];  // rad/s
} RL_JointFeedback;

typedef struct {
    RL_BodyImu imu;
    RL_JointFeedback joints;
} RL_Feedback;

typedef struct __attribute__((packed)) {
    float vy, vx, wz;
    uint8_t mode;
    float height;
    uint8_t jump;
} RL_Remote;

typedef struct {
    int64_t request_id;
    float body_lowest_peak_height;
    float landing_height;
} RL_JumpRequest;

typedef struct { RL_Header header; RL_Feedback payload; } RL_FeedbackFrame;
typedef struct { RL_Header header; RL_JumpRequest payload; } RL_JumpFrame;
typedef struct __attribute__((packed)) { RL_Header header; RL_Remote payload; } RL_RemoteFrame;

_Static_assert(sizeof(RL_JointFeedback) == 64 && offsetof(RL_JointFeedback, joint_vel) == 32 &&
               sizeof(RL_Header) == 8 && sizeof(RL_FeedbackFrame) == 100 &&
               sizeof(RL_Feedback) == 92 && offsetof(RL_Feedback, joints) == 28, "RL feedback layout");
_Static_assert(sizeof(RL_RemoteFrame) == 26 && offsetof(RL_Remote, height) == 13 &&
               offsetof(RL_Remote, jump) == 17, "RL remote layout");
_Static_assert(sizeof(RL_JumpFrame) == 24 && offsetof(RL_JumpFrame, payload) == 8 &&
               offsetof(RL_JumpRequest, body_lowest_peak_height) == 8 &&
               offsetof(RL_JumpRequest, landing_height) == 12, "RL jump layout");

extern USBD_HandleTypeDef hUsbDeviceHS;

static uint8_t RL_TxReady(void)
{
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
    return hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState;
}

static RL_Header RL_MakeHeader(uint8_t id, uint16_t size)
{
    static uint16_t sequence;
    return (RL_Header){0x5AA5, 1, id, size, sequence++};
}

// Jump_Level 1~3，单位 m。暂用蹬伸腿长代替机身最低点峰值，待实测标定。
typedef struct {
    float peak, landing;
} RL_JumpHeight;

static const RL_JumpHeight rl_jump_levels[] = {
    {0.18f, 0.0f},
    {0.24f, 0.0f},
    {0.35f, 0.0f}
};

static RL_JumpRequest rl_request;
static uint8_t rl_jumping;

// 每次进入跳跃状态仅生成一次请求。独立保存载荷，USB 忙时也能锁存档位。
static void RL_UpdateJump(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint8_t jumping = Chassis_State == Chassis_Jump;
    const uint8_t enabled = Remote_Control_Struct.If_Remote_Connect && RoboControl_Struct.Robo_Enable;
    const uint8_t level = RoboControl_Struct.Jump_Level;
    __set_PRIMASK(mask);

    static uint8_t entered;
    if (!jumping) {
        entered = 0;
        rl_jumping = 0;
        return;
    }
    if (!enabled) rl_jumping = 0;
    if (entered) return;
    entered = 1;
    if (!enabled) return;
    const size_t index = (level >= 1 && level <= sizeof(rl_jump_levels) / sizeof(rl_jump_levels[0]))
                         ? level - 1 : 0;
    ++rl_request.request_id;
    rl_request.body_lowest_peak_height = rl_jump_levels[index].peak;
    rl_request.landing_height = rl_jump_levels[index].landing;
    rl_jumping = 1;
}

void RL_JumpRequest_Pack_(void)
{
    static RL_JumpFrame frame;
    if (!rl_jumping || !RL_TxReady()) return;
    frame.header = RL_MakeHeader(0x02, sizeof(frame.payload));
    frame.payload = rl_request;
    USB_Send((uint8_t *)&frame, sizeof(frame));
}


void RL_Remote_Pack_(void)
{
    static RL_RemoteFrame frame;
    if (!RL_TxReady()) return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const Chassis_State_EnumTypedef state = Chassis_State;
    const uint8_t enabled = Remote_Control_Struct.If_Remote_Connect && RoboControl_Struct.Robo_Enable;
    const float right = RoboControl_Struct.Robo_Target_Vx;
    const float forward = RoboControl_Struct.Robo_Target_Vy;
    const float spin = RoboControl_Struct.Robo_Target_Wz;
    const float length = RoboControl_Struct.Leg_Length;
    const float side = Remote_Control_Struct.RC_Side;
    const float stick = Remote_Control_Struct.RC_Right_X;
    __set_PRIMASK(mask);

    // 复用 RoboControl 的档位、限幅和滤波结果，保留云台系，避免重复旋转。
    const uint8_t active = enabled && (state == Chassis_FOLLOW || state == Chassis_SPIN ||
                                       state == Chassis_UpStep || state == Chassis_Jump);
    frame.header = RL_MakeHeader(0x01, sizeof(frame.payload));
    frame.payload.vy = (active && state != Chassis_Jump && fabsf(side) < 0.7f) ? -right : 0.0f;
    frame.payload.vx = active ? forward : 0.0f;
    frame.payload.mode = active && state == Chassis_SPIN;
    frame.payload.wz = frame.payload.mode ? spin : 0.0f;
    float h = active ? (length - 0.29f) / 0.06f : 0.0f;
    frame.payload.height = h > 1.0f ? 1.0f : (h < -1.0f ? -1.0f : h);

    frame.payload.jump = active && side < -0.7f && stick > 0.8f; // 仅手柄按键电平
    USB_Send((uint8_t *)&frame, sizeof(frame));
}

// 上板偏航误差为中位减编码器，俯仰为世界系整度值。模型 +Y 俯仰向下为正。
static void RL_GimbalFeedback(RL_JointFeedback *j, float yaw_err, float pitch_abs,
                              float body_pitch, float body_roll, uint32_t now)
{
    static uint8_t initialized;
    static float previous, total, reference[2], velocity[2];
    static uint32_t tick;
    const float rad = 0.01745329252f;
    const float yaw = -yaw_err;
    total = initialized ? total + Caculate_Included_Angle(previous, yaw) : yaw;
    previous = yaw;
    const float tilt = body_pitch * cosf(yaw * rad) - body_roll * sinf(yaw * rad);
    j->joint_pos[6] = total * rad;
    j->joint_pos[7] = (tilt - pitch_abs) * rad;

    // 每约 10 ms 差分一次；首次及长时间中断后重建速度基准。
    const uint32_t dt = now - tick;
    if (!initialized || dt >= 10U) {
        for (int i = 0; i < 2; ++i) {
            const float pos = j->joint_pos[6+i];
            velocity[i] = initialized && dt <= 100U ? (pos - reference[i]) * (1000.0f / dt) : 0.0f;
            reference[i] = pos;
        }
        initialized = 1;
        tick = now;
    }
    j->joint_vel[6] = velocity[0];
    j->joint_vel[7] = velocity[1];
}

// 单任务调用。CDC 异步发送，传输完成前不可覆盖上一帧。
void RL_Pack_(void)
{
    static RL_FeedbackFrame frame;
    const float rad = 0.01745329252f;
    if (!RL_TxReady()) return;

    // 只在复制最新反馈时屏蔽中断，三角运算和发送放在临界区外。
    static Motor_StructTypedef sample;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const INS_Chassis_Data_StructTypedef body = INS_Chassis_Data;
    const float yaw_err = RoboControl_Struct.Yaw_Err;
    const float pitch_abs = Double_Board_Up_to_Down.Gimbal_Pitch;
    sample.Joint1 = Motor.Joint1;
    sample.Joint2 = Motor.Joint2;
    sample.Joint3 = Motor.Joint3;
    sample.Joint4 = Motor.Joint4;
    sample.Wheel_Motor1 = Motor.Wheel_Motor1;
    sample.Wheel_Motor2 = Motor.Wheel_Motor2;
    __set_PRIMASK(mask);

    frame.header = RL_MakeHeader(0x20, sizeof(frame.payload));

    // 车体 x 前、y 左、z 上。底盘反馈为右侧抬起、车头抬起为正。
    frame.payload.imu.angular_velocity[0] = -body.Roll_Speed * rad;
    frame.payload.imu.angular_velocity[1] = -body.Pitch_dot * rad;
    frame.payload.imu.angular_velocity[2] = body.Yaw_Speed;
    frame.payload.imu.yaw = body.Yaw * rad;
    float q[4];
    const float down[3] = {0, 0, -1};
    // 工程的 EularAngleToQuaternion 参数顺序为 Z、X、Y（度）。
    EularAngleToQuaternion(body.Yaw, -body.Roll, -body.Pitch, q);
    EarthFrameToBodyFrame(down, frame.payload.imu.gravity, q);

    RL_JointFeedback *j = &frame.payload.joints;
    // 达妙 MIT 驱动的 Speed_RPM 实际单位为度/秒。
    float angle[4];
    Joint_RL_Zero(&sample, angle);
    // 链轮保留连续角；曲柄相对同侧大腿，按上位机约定折回 ±π。
    j->joint_pos[0] = angle[0] * rad;
    j->joint_pos[1] = angle[2] * rad;
    j->joint_pos[2] = remainderf((angle[1] - angle[0]) * rad, 6.283185307f);
    j->joint_pos[3] = remainderf((angle[3] - angle[2]) * rad, 6.283185307f);
    j->joint_vel[0] = sample.Joint1.Speed_RPM * rad;
    j->joint_vel[1] = sample.Joint3.Speed_RPM * rad;
    j->joint_vel[2] = (sample.Joint2.Speed_RPM - sample.Joint1.Speed_RPM) * rad;
    j->joint_vel[3] = (sample.Joint4.Speed_RPM - sample.Joint3.Speed_RPM) * rad;

    // DJI 转子反馈折算到轮端，前进左正右负。
    const Motor_Data_StructTypeDef *wheels[] = {&sample.Wheel_Motor1, &sample.Wheel_Motor2};
    for (int i = 0; i < 2; ++i) {
        j->joint_pos[4+i] = -wheels[i]->Total_Angle * rad / Motor_3508_Reduction;
        j->joint_vel[4+i] = -wheels[i]->Speed_RPM * (6.0f * rad / Motor_3508_Reduction);
    }

    RL_GimbalFeedback(j, yaw_err, pitch_abs, body.Pitch, body.Roll, HAL_GetTick());
    USB_Send((uint8_t *)&frame, sizeof(frame));
}

void RL_Send_Pack_1000Hz(void)
{
    RL_UpdateTarget();
    RL_UpdateJump();
    RL_Pack_();
}

/**
 * @brief 通信任务
 */
void Communicate_Task(void *argument)
{
    for(;;)
    {
		Joint_SuperCap_Send_Control_Data();
		RL_UpdateTarget();
		RL_UpdateJump();
		RL_Pack_();
		osDelay(1);
		//Chassis_SuperCap_Send_Control_Data();
		RL_UpdateTarget();
		RL_UpdateJump();
		RL_Pack_();
		osDelay(1);
		Chassis_Send_Referee_Unpack();
		RL_UpdateTarget();
		RL_UpdateJump();
		RL_Pack_();
		osDelay(1);
		Chassis_Send_Func_Data();
		RL_UpdateTarget();
		RL_UpdateJump();
		if (rl_jumping) RL_JumpRequest_Pack_();
		else RL_Pack_();
		osDelay(1);
		RL_UpdateTarget();
		RL_UpdateJump();
		RL_Remote_Pack_();
		osDelay(1);
    }  
}

void Chassis_Receive_attitude_Pack(uint8_t *Data)
{
    IF_Chassis_Online = 1;
    
    memcpy(&Double_Board_Up_to_Down, Data, sizeof(Double_Board_Up_to_Down_TypedefStruct));

    RoboControl_Struct.Yaw_Err                         = Double_Board_Up_to_Down.Yaw_Errx100               /  100.0f   ;
    // INS_Data_Gimbal.YawTotalAngle                      = Double_Board_Up_to_Down.Gimbal_Yaw_TotalAnglex100 /  100.0f   ;                                                                                            
    Aim_DOuble_up_to_down_Struct.Aim_If_Allow_Shoot    = Double_Board_Up_to_Down.Aim_If_Allow_Shoot                    ;
    RoboControl_Struct.Shoot_State                     = Double_Board_Up_to_Down.Shoot_State;
    RoboControl_Struct.Gimbal_State                    = Double_Board_Up_to_Down.Gimbal_State;
	
	Motor.Shoot_Fric_First_Left.Speed_RPM				= Double_Board_Up_to_Down.Fric1_Speed ;
	Motor.Shoot_Fric_First_Right.Speed_RPM 				= Double_Board_Up_to_Down.Fric2_Speed ;
    
    // INS_Data_Gimbal.Pitch                              = Double_Board_Up_to_Down.Gimbal_Pitch;

	Aim_Send_Struct.operator_yaw_offset			   = Double_Board_Up_to_Down.operator_yaw_offsetx10   / 10.0f;
	Aim_Send_Struct.operator_pitch_offset		   = Double_Board_Up_to_Down.operator_pitch_offsetx10 / 10.0f;
}

void Chassis_Receive_Remote_Pack1(uint8_t *Data)
{
	Remote_Control_Struct.Remote_GetData_Ticker = 0;
	IF_Chassis_Online = 1;
    Remote_Control_Struct.If_Remote_Data_New = 1;

	memcpy(&Remote_Control_Last_Struct, &Remote_Control_Struct, sizeof(Remote_Control_StructTypeDef));
	memcpy(&Remote_Pack1, Data, sizeof(Remote_Pack1_TypedefStruct));

	// Remote_Last.Right_X				=Remote.Right_X				;
	// Remote_Last.Right_Y				=Remote.Right_Y				;
	// Remote_Last.Left_X				=Remote.Left_X				;
	// Remote_Last.Left_Y				=Remote.Left_Y				;
	// Remote_Last.Wheel				=Remote.Wheel				;
	// Remote_Last.If_Remote_Connect	=Remote.If_Remote_Connect	;
	// Remote_Last.Mode				=Remote.Mode				;
	// Remote_Last.Pause				=Remote.Pause				;
	// Remote_Last.Custom_L			=Remote.Custom_L			;
	// Remote_Last.Custom_R			=Remote.Custom_R			;
	// Remote_Last.Trigger				=Remote.Trigger				;
	
	// Remote.Right_X				= Remote_Pack1.Right_X	/127.0f		;					
	// Remote.Right_Y				= Remote_Pack1.Right_Y	/127.0f		;			
	// Remote.Left_X				= Remote_Pack1.Left_X	/127.0f		;			
	// Remote.Left_Y				= Remote_Pack1.Left_Y	/127.0f		;					
	// Remote.Wheel				= Remote_Pack1.Wheel	/127.0f		;				
	// Remote.If_Remote_Connect	= Remote_Pack1.If_Remote_Connect	;
	// Remote.Mode					= Remote_Pack1.Mode					;
	// Remote.Pause				= Remote_Pack1.Pause				;
	// Remote.Custom_L				= Remote_Pack1.Custom_L				;
	// Remote.Custom_R				= Remote_Pack1.Custom_R				;
	// Remote.Trigger				= Remote_Pack1.Trigger				;


	Remote_Control_Struct.RC_Right_X		= Remote_Pack1.RC_Right_X/127.0f;
	Remote_Control_Struct.RC_Right_Y		= Remote_Pack1.RC_Right_Y/127.0f;
	Remote_Control_Struct.RC_Left_X			= Remote_Pack1.RC_Left_X/127.0f;
	Remote_Control_Struct.RC_Left_Y			= Remote_Pack1.RC_Left_Y/127.0f;
	Remote_Control_Struct.RC_Side			= Remote_Pack1.RC_Side/127.0f;
	Remote_Control_Struct.If_Remote_Connect	= Remote_Pack1.If_Remote_Connect;
	Remote_Control_Struct.S1				= Remote_Pack1.S1;
	Remote_Control_Struct.S2				= Remote_Pack1.S2;
}

void Chassis_Receive_Remote_Pack2(uint8_t *Data)
{
	// Remote.Remote_GetData_Ticker = 0;
	// IF_Chassis_Online = 1;

	// memcpy(&Remote_Pack2, Data, sizeof(Remote_Pack2_TypedefStruct));

	// Remote_Last.Mouse_Vx                =    Remote.Mouse_Vx        ;
	// Remote_Last.Mouse_Vy                =    Remote.Mouse_Vy        ;
	// Remote_Last.Mouse_Vz                =    Remote.Mouse_Vz        ;
	// Remote_Last.Mouse_L                 =    Remote.Mouse_L         ;
	// Remote_Last.Mouse_M                 =    Remote.Mouse_M         ;
	// Remote_Last.Mouse_R                 =    Remote.Mouse_R         ;
	// Remote_Last.Keyboard_W              =    Remote.Keyboard_W      ;
	// Remote_Last.Keyboard_A              =    Remote.Keyboard_A      ;
	// Remote_Last.Keyboard_S              =    Remote.Keyboard_S      ;
	// Remote_Last.Keyboard_D              =    Remote.Keyboard_D      ;
	// Remote_Last.Keyboard_Q              =    Remote.Keyboard_Q      ;
	// Remote_Last.Keyboard_E              =    Remote.Keyboard_E      ;
	// Remote_Last.Keyboard_Shift          =    Remote.Keyboard_Shift  ;
	// Remote_Last.Keyboard_Ctrl           =    Remote.Keyboard_Ctrl   ;
	// Remote_Last.Keyboard_R              =    Remote.Keyboard_R      ;
	// Remote_Last.Keyboard_F              =    Remote.Keyboard_F      ;
	// Remote_Last.Keyboard_G              =    Remote.Keyboard_G      ;
	// Remote_Last.Keyboard_Z              =    Remote.Keyboard_Z      ;
	// Remote_Last.Keyboard_X              =    Remote.Keyboard_X      ;
	// Remote_Last.Keyboard_C              =    Remote.Keyboard_C      ;
	// Remote_Last.Keyboard_V              =    Remote.Keyboard_V      ;
	// Remote_Last.Keyboard_B              =    Remote.Keyboard_B      ;
	
	// Remote.Mouse_Vx				= Remote_Pack2.Mouse_Vx	/127.0f		;
	// Remote.Mouse_Vy				= Remote_Pack2.Mouse_Vy	/127.0f		;
	// Remote.Mouse_Vz				= Remote_Pack2.Mouse_Vz	/127.0f		;
	// Remote.Mouse_L				= Remote_Pack2.Mouse_L				;
	// Remote.Mouse_M				= Remote_Pack2.Mouse_M				;
	// Remote.Mouse_R				= Remote_Pack2.Mouse_R				;
	// Remote.Keyboard_W			= Remote_Pack2.Keyboard_W			;
	// Remote.Keyboard_A			= Remote_Pack2.Keyboard_A			;
	// Remote.Keyboard_S			= Remote_Pack2.Keyboard_S			;
	// Remote.Keyboard_D			= Remote_Pack2.Keyboard_D			;
	// Remote.Keyboard_Q			= Remote_Pack2.Keyboard_Q			;
	// Remote.Keyboard_E			= Remote_Pack2.Keyboard_E			;
	// Remote.Keyboard_Shift		= Remote_Pack2.Keyboard_Shift		;
	// Remote.Keyboard_Ctrl		= Remote_Pack2.Keyboard_Ctrl		;
	// Remote.Keyboard_R			= Remote_Pack2.Keyboard_R			;
	// Remote.Keyboard_F			= Remote_Pack2.Keyboard_F			;
	// Remote.Keyboard_G			= Remote_Pack2.Keyboard_G			;
	// Remote.Keyboard_Z			= Remote_Pack2.Keyboard_Z			;
	// Remote.Keyboard_X			= Remote_Pack2.Keyboard_X			;
	// Remote.Keyboard_C			= Remote_Pack2.Keyboard_C			;
	// Remote.Keyboard_V			= Remote_Pack2.Keyboard_V			;
	// Remote.Keyboard_B			= Remote_Pack2.Keyboard_B			;
}

void Chassis_Send_Referee_Unpack(void)
{
    Double_Board_Down_to_UP_Referee.Shoot_Qmax     = Robo_State.shooter_barrel_heat_limit;
    Double_Board_Down_to_UP_Referee.Shoot_Qnow     = Robo_PowerHeatData.shooter_17mm_barrel_heat;
    Double_Board_Down_to_UP_Referee.robot_id   = Robo_State.robot_id;
	Double_Board_Down_to_UP_Referee.initial_speedx100 = Robo_ShootData.initial_speed * 100;
	CAN_Send_Data_STD(&hfdcan3, 0x53, (uint8_t *)&Double_Board_Down_to_UP_Referee);
}

void Chassis_Send_Func_Data(void)
{
	if(Chassis_State == Chassis_OFF
	|| Chassis_State == Chassis_Recover
	|| Chassis_State == Chassis_RESET
	|| Chassis_State == Chassis_RESET_Slow)
	{
		Double_Board_Down_to_UP.Recover_from_ground_Flag = 1;
	}
	else
	{
		Double_Board_Down_to_UP.Recover_from_ground_Flag = 0;
	}
    Double_Board_Down_to_UP.Chassis_Odometer_Vxx100    = Chassis_Control_Struct.Chassis_Control.Chassis_Speed_Feedback*arm_cos_f32(RoboControl_Struct.Yaw_Err * Angle2Radain) * 100.0f;
    Double_Board_Down_to_UP.Chassis_Odometer_Vyx100    = Chassis_Control_Struct.Chassis_Control.Chassis_Speed_Feedback*arm_sin_f32(RoboControl_Struct.Yaw_Err * Angle2Radain) * 100.0f;
	Double_Board_Down_to_UP.null1 = 0;
	Double_Board_Down_to_UP.null2 = 0;
	CAN_Send_Data_STD(&hfdcan3, 0x54, (uint8_t *)&Double_Board_Down_to_UP);
}
