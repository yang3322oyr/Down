#ifndef __Communicate__
#define __Communicate__

#include "main.h"

typedef __PACKED_STRUCT
{
//    uint8_t Robo_Enable:2;
//    uint8_t Gimbal_State:2;
//    uint8_t Shoot_State:2;
//    uint8_t Null:2;
//    int16_t Pitch_Targetx100;
//    
//    float Yaw_Target;
//    float Volecity_Fdb;
        
    uint16_t Shoot_Qmax;
    uint16_t Shoot_Qnow;    
    
    uint16_t robot_id;
    uint16_t initial_speedx100;
    
} Double_Board_Down_to_UP_Referee_TypedefStruct;

typedef __PACKED_STRUCT
{
    uint8_t Recover_from_ground_Flag;
    
    int16_t Chassis_Odometer_Vxx100;
    int16_t Chassis_Odometer_Vyx100;
    
    uint8_t null1;
    uint16_t null2;
    
} Double_Board_Down_to_UP_TypedefStruct;

typedef __PACKED_STRUCT
{
	//4字节
    int16_t Yaw_Errx100;
    int16_t Gimbal_Yaw_TotalAnglex100;

	//12位
    uint32_t Aim_If_Allow_Shoot       : 1;
    uint32_t Shoot_State              : 3;
    uint32_t Gimbal_State             : 2;
    uint32_t Fric1_Speed              : 3;
    uint32_t Fric2_Speed              : 3;

	//20位
    int32_t Gimbal_Pitch              : 6;
    int32_t operator_yaw_offsetx10    : 7;
    int32_t operator_pitch_offsetx10  : 7;

} Double_Board_Up_to_Down_TypedefStruct;
//typedef __packed struct
//{
//    int16_t Yaw_Errx100;
//    int16_t Gimbal_Yaw_TotalAnglex100;
//    
//    uint8_t Aim_If_Allow_Shoot:1;
//    uint8_t Shoot_Frequency:5;
//    uint8_t Shoot_State:4;
//    uint8_t Gimbal_State:4;
//    
//    int8_t Gimbal_Pitch:8;
//    uint8_t Fric1_Speed:5;
//    uint8_t Fric2_Speed:5;
//	
//}Double_Board_Up_to_Down_TypedefStruct;

typedef __PACKED_STRUCT
{
	// int8_t Right_X;
	// int8_t Right_Y;
	// int8_t Left_X;
	// int8_t Left_Y;
	// int8_t Wheel;
	// uint8_t If_Remote_Connect:1;
	// uint8_t Mode:2;
	// uint8_t Pause:1;
	// uint8_t Custom_L:1;
	// uint8_t Custom_R:1;
	// uint8_t Trigger:1;
	// uint8_t null1:1;
	// uint8_t null2;

	uint8_t If_Remote_Connect;
    int8_t RC_Right_X;
	int8_t RC_Right_Y;
	int8_t RC_Left_X;
	int8_t RC_Left_Y;
	int8_t RC_Side;
	uint8_t S1;
	uint8_t S2;
} Remote_Pack1_TypedefStruct;

typedef __PACKED_STRUCT
{
	int8_t  Mouse_Vx;
    int8_t  Mouse_Vy;
    int8_t  Mouse_Vz;
    uint8_t Mouse_L:1;
    uint8_t Mouse_M:1;
    uint8_t Mouse_R:1;
    uint8_t null1:5;
    uint8_t Keyboard_W:1;
    uint8_t Keyboard_A:1;
    uint8_t Keyboard_S:1;
    uint8_t Keyboard_D:1;
    uint8_t Keyboard_Q:1;
    uint8_t Keyboard_E:1;
	uint8_t Keyboard_Shift:1;
	uint8_t Keyboard_Ctrl:1;
    uint8_t Keyboard_R:1;
    uint8_t Keyboard_F:1;
    uint8_t Keyboard_G:1;
    uint8_t Keyboard_Z:1;
    uint8_t Keyboard_X:1;
    uint8_t Keyboard_C:1;
    uint8_t Keyboard_V:1;
    uint8_t Keyboard_B:1;
	uint16_t null2;
} Remote_Pack2_TypedefStruct;

typedef struct {
    float Length_Target;  // m
    float Angle_Target;   // 度，车体系，与 Angle_Feedback 同号（后摆左正右负）
} RL_LegTarget;

typedef struct {
    RL_LegTarget Leg_Left, Leg_Right;
    float Wheel_Velocity[2];  // 左、右，rad/s，保留协议轴向
    uint32_t Received_Tick;   // HAL_GetTick()，使用前由控制端判断时效
    uint16_t Sequence;
} RL_ControlTarget;

void RL_Pack_(void);
void RL_Remote_Pack_(void);
void RL_JumpRequest_Pack_(void);
void RL_ReceiveBytes(const uint8_t *data, uint32_t len);
uint8_t RL_GetControlTarget(RL_ControlTarget *out); // 尚无有效目标时返回 0

void Chassis_Receive_attitude_Pack(uint8_t *Data);
void Chassis_Receive_Remote_Pack1(uint8_t *Data);
void Chassis_Receive_Remote_Pack2(uint8_t *Data);

void Chassis_Send_Referee_Unpack(void);
void Chassis_Send_Func_Data(void);

#endif
