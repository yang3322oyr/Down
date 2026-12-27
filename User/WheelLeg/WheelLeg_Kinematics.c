/**
 * @file    WheelLeg_Kinematics.c[底盘运动学解算]
 * @brief   轮腿底盘五连杆运动学解算及低延迟滤波
 * @details 通过电机角度解算得到观察腿摆角和腿长，再做无过冲的自适应平滑
 */
#include "WheelLeg_Kinematics.h"
#include "Chassis.h"
#include "Motor_Driver.h"
#include "arm_math.h"  // CMSIS-DSP 库


/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

//上下连杆的长度
#define WheelLeg_Up_Lengh       0.21f
#define WheelLeg_Down_Lengh     0.25f

//中间连杆的长度 等于0 约等于4连杆
#define WheelLeg_Mid_Distance   0.0f

WheelLeg_Kinematics_StructTypedef wheelLeg_kinematics_Struct={0};

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// 低延迟抗过冲滤波
/**
 * 原三状态(位置-速度-加速度)卡尔曼在位置量测下极点阻尼比约0.5, 无论Q/R如何缩放,
 * 阶跃响应都有约30%过冲和振铃. 2026-12-27实测手动屈伸时, 腿长滤波值比原始运动学
 * 极值多冲约10mm, 腿摆角多冲约0.21deg, 速度多冲约0.55m/s和15deg/s; 机器人失能
 * 起立时这些虚假的过冲会造成误判断和反向修正. 因此位置与速度分开处理:
 *
 * 1) 位置(长度/摆角): One Euro自适应一阶低通.
 *    静止时用很低的截止频率(0.1Hz)压住编码器量化抖动; 原始位置与估计出现误差时,
 *    截止频率随误差变化率自适应升高, 大动作时接近直通. 每次输出都是旧估计与当前
 *    原始位置的凸组合(alpha在[0,1]), 所以不会像预测型卡尔曼那样越过真实极值,
 *    也没有状态振铃和积分饱和.
 *
 * 2) 速度: 电机CAN反馈的解析速度延迟低, 只做0.5ms一阶低通(1kHz下相位滞后约0.5ms).
 *    实测静止时解析角速度量化噪声有 +/-0.63~1.9deg/s, 腿长速度约 +/-2.7~5.5mm/s,
 *    因此使用带回差的零速门限: 静止时输出严格为0, 超过开门的真实运动立即通过;
 *    门限仅作用在接近量化噪声底的微小速度上.
 *    2026-12-27起立震动实测: 普通回差在振荡过零时切断速度反馈(起立窗口内腿长
 *    33.8%/摆角12.2%的采样被置零, 0.8s内分别切换58/34次), 每次重新越过开门
 *    门限才恢复, 等效于周期性丢失阻尼. 现在释放前必须连续低于回零门限40ms,
 *    短时过零持续保留速度反馈; 静止后仍会归零, 且不改变运动带宽和相位延迟.
 *
 * 位置参数先由2026-12-27 17:02~17:04 XR实测数据离线回放整定, 再在实机复测.
 */
typedef struct
{
    float x;             // 位置估计
    float dx;            // 原始位置与估计的误差变化率(Hz域低通后)
    float min_cutoff_hz; // 静止时的最低截止频率, Hz
    float beta;          // 速度自适应增益, Hz/(位置单位/s)
    float d_cutoff_hz;   // 误差变化率的低通截止频率, Hz
    uint8_t Init;        // 首次更新标志, 用第一帧量测直接初始化
} AdaptiveLowPass_t;

typedef struct
{
    float v;             // 原始解析速度的平滑值
    float tau_s;         // 一阶低通时间常数, s
    float on_threshold;  // 从静止进入有速状态的门限(绝对值)
    float off_threshold; // 回零门限(绝对值), 必须不大于on_threshold
    float release_dwell_s; // 低于off_threshold必须持续的时间, 防止过零切断阻尼
    float quiet_time_s;  // 本次连续低于回零门限的累计时间
    uint8_t active;      // 回差门限状态: 1=有速, 0=零速
    uint8_t Init;        // 首次更新标志
} GatedVelocityFilter_t;

/*===| 左右腿腿长L0、总摆角A0 的位置/速度滤波器 |===*/
static AdaptiveLowPass_t L_L0_APF, R_L0_APF; // 左右腿腿长位置
static AdaptiveLowPass_t L_A0_APF, R_A0_APF; // 左右腿总摆角位置
static GatedVelocityFilter_t L_L0_VEL, R_L0_VEL; // 左右腿腿长速度
static GatedVelocityFilter_t L_A0_VEL, R_A0_VEL; // 左右腿总摆角速度

// 位置滤波参数(单位与对应位置量相同):
//   min_cutoff_hz: 静止时截止频率越低, 静态压缩越强, 太小会让缓慢的真实偏移收敛慢
//   beta: 位置误差每增大1单位/s, 截止频率提高的Hz数; 越大动态越及时
//   d_cutoff_hz: 误差变化率的低通截止频率; 越大越早识别真实大动作
#define L0_APF_MIN_CUTOFF_HZ  0.1f
#define L0_APF_BETA           300.0f // Hz/(m/s), 兼顾3um级静态抖动与亚毫米动态误差
#define L0_APF_D_CUTOFF_HZ    200.0f
#define A0_APF_MIN_CUTOFF_HZ  0.1f
#define A0_APF_BETA           20.0f  // Hz/(deg/s), 兼顾0.001deg级静态抖动与低动态误差
#define A0_APF_D_CUTOFF_HZ    200.0f

// 速度滤波参数:
//   解析速度的噪声底随腿长/摆角的量化单位不同, 门限必须分别整定, 不能共用一套数值
#define L0_VEL_TAU_S          0.0005f // 0.5ms
#define A0_VEL_TAU_S          0.0005f // 0.5ms
#define L0_VEL_ON_THRESHOLD   0.010f  // m/s, 高于静止实测最大噪声约5.5mm/s, 留余量给右腿
#define L0_VEL_OFF_THRESHOLD  0.005f  // m/s
#define A0_VEL_ON_THRESHOLD   3.0f    // deg/s, 高于静止实测最大噪声约1.9deg/s, 留余量给右腿
#define A0_VEL_OFF_THRESHOLD  1.5f    // deg/s
#define L0_VEL_RELEASE_DWELL_S 0.040f // 40ms, 覆盖18Hz腿长振荡及1Hz摆动的过零时间
#define A0_VEL_RELEASE_DWELL_S 0.040f

static uint8_t WheelLeg_DataIsFinite(float value)
{
    return (value == value) && (value > -1.0e30f) && (value < 1.0e30f);
}

static float AdaptiveLowPass_Alpha(float cutoff_hz, float dt)
{
    // 一阶低通离散化: alpha = 1 - exp(-2*pi*fc*dt) 的有理近似, 对任意dt保持[0,1)
    float r = 6.28318530718f * cutoff_hz * dt;
    return r / (1.0f + r);
}

static void AdaptiveLowPass_Init(AdaptiveLowPass_t *filter, float min_cutoff_hz, float beta, float d_cutoff_hz)
{
    filter->x = 0.0f;
    filter->dx = 0.0f;
    filter->min_cutoff_hz = min_cutoff_hz;
    filter->beta = beta;
    filter->d_cutoff_hz = d_cutoff_hz;
    filter->Init = 0;
}

static void GatedVelocityFilter_Init(GatedVelocityFilter_t *filter, float tau_s, float on_threshold,
                                      float off_threshold, float release_dwell_s)
{
    filter->v = 0.0f;
    filter->tau_s = tau_s;
    filter->on_threshold = on_threshold;
    filter->off_threshold = off_threshold;
    filter->release_dwell_s = release_dwell_s;
    filter->quiet_time_s = 0.0f;
    filter->active = 0;
    filter->Init = 0;
}

/**
 * @brief One Euro自适应低通更新
 * @note 返回值为旧估计与z的凸组合, 不会超过原始位置的范围; 输出无相位振铃
 */
static float AdaptiveLowPass_Update(AdaptiveLowPass_t *filter, float z, float dt)
{
    float error, error_rate, alpha;
    float cutoff_hz;

    if (filter == NULL)
        return z;
    if (!WheelLeg_DataIsFinite(z) || !(dt >= 1.0e-5f) || dt > 0.1f)
        return filter->x;

    if (filter->Init == 0)
    {
        // 第一帧直接跟踪原始位置, 不经历从0开始的长瞬态
        filter->x = z;
        filter->dx = 0.0f;
        filter->Init = 1;
        return filter->x;
    }

    // 位置误差变化率: 真实快速运动时变大, 量化抖动时很小
    error = z - filter->x;
    error_rate = error / dt;
    if (!WheelLeg_DataIsFinite(error_rate))
        return filter->x;
    filter->dx += AdaptiveLowPass_Alpha(filter->d_cutoff_hz, dt) * (error_rate - filter->dx);
    if (!WheelLeg_DataIsFinite(filter->dx))
    {
        filter->dx = 0.0f;
        return filter->x;
    }

    cutoff_hz = filter->min_cutoff_hz + filter->beta * fabsf(filter->dx);
    if (!(cutoff_hz > 0.0f) || cutoff_hz > 1.0e6f)
        cutoff_hz = (cutoff_hz > 0.0f) ? 1.0e6f : filter->min_cutoff_hz;
    alpha = AdaptiveLowPass_Alpha(cutoff_hz, dt);
    filter->x += alpha * error;
    return filter->x;
}

/**
 * @brief 带零速回差和释放延时的一阶低通速度更新
 * @note 只对解析速度做平滑. 有速状态下必须持续低于回零门限release_dwell_s才关断,
 *       避免控制振荡过零时周期性地把速度反馈切成0. 真实静止后输出仍严格为0.
 */
static float GatedVelocityFilter_Update(GatedVelocityFilter_t *filter, float z, float dt)
{
    float alpha, magnitude;

    if (filter == NULL)
        return 0.0f;
    if (!WheelLeg_DataIsFinite(z) || !(dt >= 1.0e-5f) || dt > 0.1f)
        return filter->active ? filter->v : 0.0f;

    if (filter->Init == 0)
    {
        filter->v = z;
        filter->Init = 1;
    }
    alpha = 1.0f - expf(-dt / filter->tau_s);
    filter->v += alpha * (z - filter->v);

    magnitude = fabsf(filter->v);
    if (filter->active == 0)
    {
        filter->quiet_time_s = 0.0f;
        if (magnitude > filter->on_threshold)
            filter->active = 1;
        else
            return 0.0f;
    }
    else if (magnitude < filter->off_threshold)
    {
        // 过零/换向时短暂低于回零门限仍保留反馈; 真静止并持续满释放时间才归零
        filter->quiet_time_s += dt;
        if (filter->quiet_time_s >= filter->release_dwell_s)
        {
            filter->active = 0;
            filter->quiet_time_s = 0.0f;
            return 0.0f;
        }
    }
    else
        filter->quiet_time_s = 0.0f;
    return filter->v;
}

/**
 * @brief ===| 运动学解算初始化 |===
 *
 * @note 必须在 WheelLeg_Kinematics_Update 之前调用一次
 */
void WheelLeg_Kinematics_Init(void)
{
    AdaptiveLowPass_Init(&L_L0_APF, L0_APF_MIN_CUTOFF_HZ, L0_APF_BETA, L0_APF_D_CUTOFF_HZ);
    AdaptiveLowPass_Init(&R_L0_APF, L0_APF_MIN_CUTOFF_HZ, L0_APF_BETA, L0_APF_D_CUTOFF_HZ);
    AdaptiveLowPass_Init(&L_A0_APF, A0_APF_MIN_CUTOFF_HZ, A0_APF_BETA, A0_APF_D_CUTOFF_HZ);
    AdaptiveLowPass_Init(&R_A0_APF, A0_APF_MIN_CUTOFF_HZ, A0_APF_BETA, A0_APF_D_CUTOFF_HZ);

    GatedVelocityFilter_Init(&L_L0_VEL, L0_VEL_TAU_S, L0_VEL_ON_THRESHOLD, L0_VEL_OFF_THRESHOLD, L0_VEL_RELEASE_DWELL_S);
    GatedVelocityFilter_Init(&R_L0_VEL, L0_VEL_TAU_S, L0_VEL_ON_THRESHOLD, L0_VEL_OFF_THRESHOLD, L0_VEL_RELEASE_DWELL_S);
    GatedVelocityFilter_Init(&L_A0_VEL, A0_VEL_TAU_S, A0_VEL_ON_THRESHOLD, A0_VEL_OFF_THRESHOLD, A0_VEL_RELEASE_DWELL_S);
    GatedVelocityFilter_Init(&R_A0_VEL, A0_VEL_TAU_S, A0_VEL_ON_THRESHOLD, A0_VEL_OFF_THRESHOLD, A0_VEL_RELEASE_DWELL_S);
}

/**
 * @brief 用无过冲位置滤波、带零速回差的速度滤波更新单腿反馈
 */
static void Leg_State_Filter_Update(Chassis_Leg_StructTypedef *Leg_Date,
                                   AdaptiveLowPass_t *L0_filter, AdaptiveLowPass_t *A0_filter,
                                   GatedVelocityFilter_t *L0_velocity_filter,
                                   GatedVelocityFilter_t *A0_velocity_filter, float dt)
{
    float length_filtered = AdaptiveLowPass_Update(L0_filter, Leg_Date->Length_Feedback, dt);
    float angle_filtered  = AdaptiveLowPass_Update(A0_filter, Leg_Date->Total_Angle_Feedback, dt);
    float length_speed    = GatedVelocityFilter_Update(L0_velocity_filter, Leg_Date->Length_Speed, dt);
    float angle_speed     = GatedVelocityFilter_Update(A0_velocity_filter, Leg_Date->Total_Angle_Speed, dt);

    Leg_Date->Length_Feedback      = length_filtered;
    Leg_Date->Length_Speed         = length_speed;
    Leg_Date->Total_Angle_Feedback = angle_filtered;
    Leg_Date->Total_Angle_Speed    = angle_speed;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief ===|虚拟腿正运动学解算(位置 + 速度)|===
 * 
 * @note Joint_Angle是电机角度(-180~180°)；Joint_Angle_Speed与对应角度同号，单位°/s
 * 
 * @param Leg_Date 
 * @param Joint_Angle_14 左腿：关节1(左腿车头)角度；右腿：关节4(右腿车尾)角度，°
 * @param Joint_Angle_23 左腿：关节2(左腿车尾)角度；右腿：关节3(右腿车头)角度
 * @param Joint_Angle_Speed_14 左腿：关节1(左腿车头)角速度；右腿：关节4(右腿车尾)角速度，°/s
 * @param Joint_Angle_Speed_23 左腿：关节2(左腿车尾)角速度；右腿：关节3(右腿车头)角速度，°/s
 */
float Length_Speed = 0;
float lenght_last = 0;
float Angle_Speed__ = 0.0;
float Angle_last = 0;

static void WheelLeg_ForwardKinematics(WheelLeg_LegKinematics_StructTypedef *Leg_Date, const float Joint_Angle_14,const float Joint_Angle_23,const float Joint_Angle_Speed_14,const float Joint_Angle_Speed_23)
{
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
	//哈工程正运动学解算
	float Xb,Yb;
	float Xd,Yd;
	float Xc,Yc;
	float Xc_Dot,Yc_Dot;
	
	const float L5=WheelLeg_Mid_Distance;
    const float L1=WheelLeg_Up_Lengh;
    const float L2=WheelLeg_Down_Lengh;

	float A0,B0,C0,lBD;
	float PHI0,PHI1,PHI2,PHI3,PHI4; //弧度制
	float phi1,phi4;		        //角度制
    // float phi2,phi3;
	float L0;
	float phi0;
	float dPHI1,dPHI4,dPHI0,dL0;
	float sin12,sin23,sin34;
	float rx,ry;
	
	// if(Leg_Date->Leg_RL_State == Leg_L)
	// {
	// 	phi1 = Motor.Chassis_Joint1.Total_Angle + 180.0f;
	// 	phi4 = Motor.Chassis_Joint2.Total_Angle;
	// }
	// else if(Leg_Date->Leg_RL_State == Leg_R)
	// {
	// 	phi1 = Motor.Chassis_Joint4.Total_Angle + 180.0f;
	// 	phi4 = Motor.Chassis_Joint3.Total_Angle;
	// }

    //范围：[0,2PI)
    phi1 = Joint_Angle_14 + 180.0f;

    if(Joint_Angle_23 < 0.0f)
    {
        phi4 = Joint_Angle_23 + 360.0f;
    }
    else
    {
        phi4 = Joint_Angle_23;
    }

	PHI1 = phi1 * Angle2Radain;
	PHI4 = phi4 * Angle2Radain;
	
	Xb = L1*arm_cos_f32(PHI1);
	Yb = L1*arm_sin_f32(PHI1);
	Xd = L1*arm_cos_f32(PHI4) + L5;
	Yd = L1*arm_sin_f32(PHI4);
	
	lBD=sqrt((Xd-Xb)*(Xd-Xb)+(Yd-Yb)*(Yd-Yb));
	A0=2*L2*(Xd-Xb);
	B0=2*L2*(Yd-Yb);
	C0=L2*L2+lBD*lBD-L2*L2;
	
	PHI2=2*atan2f((B0+sqrtf(A0*A0+B0*B0-C0*C0)),(A0+C0));
	PHI3=atan2f(Yb-Yd+L2*arm_sin_f32(PHI2),Xb-Xd+L2*arm_cos_f32(PHI2));
	
	Xc=Xb+L2*arm_cos_f32(PHI2);
	Yc=Yb+L2*arm_sin_f32(PHI2);

	L0=sqrt((Xc-L5/2)*(Xc-L5/2)+Yc*Yc);
	PHI0=atan2f(Yc,(Xc-L5/2));
	phi0=PHI0*Radain2Angle;
	


	//Feedback数据赋值
	Leg_Date->Length_Feedback_No_kalman = L0;
	Leg_Date->Angle_Feedback_No_kalman = Caculate_Included_Angle(90.0f,phi0);

	/*===| 由关节角速度解析求虚拟腿速度 |===*/
	// 输入角速度与对应角度同号，° /s -> rad/s
	dPHI1 = Joint_Angle_Speed_14 * Angle2Radain;
	dPHI4 = Joint_Angle_Speed_23 * Angle2Radain;

	// C = B + L2*u(PHI2) = D + L2*u(PHI3)，对 B、D 的位置约束求时间导数：
	// [Xc_Dot; Yc_Dot] = [J00 J01; J10 J11] * [dPHI1; dPHI4]
	sin12 = arm_sin_f32(PHI1 - PHI2);
	sin23 = arm_sin_f32(PHI2 - PHI3);
	sin34 = arm_sin_f32(PHI3 - PHI4);

	Xc_Dot = L1 * (sin12 * arm_sin_f32(PHI3) * dPHI1
	             + sin34 * arm_sin_f32(PHI2) * dPHI4) / sin23;
	Yc_Dot = -L1 * (sin12 * arm_cos_f32(PHI3) * dPHI1
	              + sin34 * arm_cos_f32(PHI2) * dPHI4) / sin23;

	// 虚拟腿向量 r = C - O = (rx, ry)，O 为 AE 中点且固定
	rx = Xc - L5*0.5f;
	ry = Yc;
	// L0 = |r|，PHI0 = atan2(ry, rx)
	dL0 = (rx*Xc_Dot + ry*Yc_Dot) / L0;
	dPHI0 = (rx*Yc_Dot - ry*Xc_Dot) / (L0*L0);

	Leg_Date->Length_Speed_Feedback_No_kalman = dL0;                  // m/s
	Leg_Date->Angle_Speed_Feedback_No_kalman = dPHI0 * Radain2Angle; // °/s
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
	//哈工程VMC
	// float d_phi1_L, d_phi4_L;
	// float dxc_L   , dyc_L;

	// float J[2][2] ={0};
	// float Jt[2][2]={0};
	// float JT[2][2]={0};
	
	// d_phi1_L=Motor.Chassis_Joint1.Speed_RPM *2.0f*PI/60.0f;//角速度
	// d_phi4_L=Motor.Chassis_Joint2.Speed_RPM *2.0f*PI/60.0f;//角速度

	// /*===| 计算雅各比矩阵J |===*/
	// J[0][0]= (L1*arm_sin_f32(PHI1-PHI2)*arm_sin_f32(PHI3)) / (arm_sin_f32(PHI2-PHI3));
	// J[0][1]= (L1*arm_sin_f32(PHI3-PHI4)*arm_sin_f32(PHI2)) / (arm_sin_f32(PHI2-PHI3));
	// J[1][0]=-(L1*arm_sin_f32(PHI1-PHI2)*arm_cos_f32(PHI3)) / (arm_sin_f32(PHI2-PHI3));
	// J[1][1]=-(L1*arm_sin_f32(PHI3-PHI4)*arm_cos_f32(PHI2)) / (arm_sin_f32(PHI2-PHI3));
	/*===| 计算矩阵Jᵀ*R*M |===*/
	Leg_Date->Jt[0][0]=(L1*arm_sin_f32(PHI0-PHI3)*arm_sin_f32(PHI1-PHI2)) / (arm_sin_f32(PHI3-PHI2));
	Leg_Date->Jt[0][1]=(L1*arm_cos_f32(PHI0-PHI3)*arm_sin_f32(PHI1-PHI2)) / (L0*arm_sin_f32(PHI3-PHI2));
	Leg_Date->Jt[1][0]=(L1*arm_sin_f32(PHI0-PHI2)*arm_sin_f32(PHI3-PHI4)) / (arm_sin_f32(PHI3-PHI2));
	Leg_Date->Jt[1][1]=(L1*arm_cos_f32(PHI0-PHI2)*arm_sin_f32(PHI3-PHI4)) / (L0*arm_sin_f32(PHI3-PHI2));
	
	// /*===| 速度映射部分 |===*/
	// dxc_L=J[0][0]*d_phi1_L + J[0][1]*d_phi4_L;
	// dyc_L=J[1][0]*d_phi1_L + J[1][1]*d_phi4_L;
}

/**
 * @brief 滤波前数据赋值
 * 
 * @param Chassis_Leg_Date 
 * @param LegKinematics_Leg_Date 
 */
static void WheelLeg_Kinematics_Assign(Chassis_Leg_StructTypedef *Chassis_Leg_Date,WheelLeg_LegKinematics_StructTypedef LegKinematics_Leg_Date, float Dt)
{
    (void)Dt; // 速度已由关节角速度解析求得，保留参数以兼容现有调用
    //Last数据赋值
	Chassis_Leg_Date->Length_Last = Chassis_Leg_Date->Length_Feedback;
	Chassis_Leg_Date->Angle_Last =  Chassis_Leg_Date->Angle_Feedback;
	Chassis_Leg_Date->Total_Angle_Last =  Chassis_Leg_Date->Total_Angle_Feedback;
	//Feedback数据赋值
	Chassis_Leg_Date->Length_Feedback = LegKinematics_Leg_Date.Length_Feedback_No_kalman;
	Chassis_Leg_Date->Angle_Feedback  = LegKinematics_Leg_Date.Angle_Feedback_No_kalman;
	//计算总角度值
    if      (Chassis_Leg_Date->Angle_Feedback -  Chassis_Leg_Date->Angle_Last >  180.0f)  Chassis_Leg_Date->Angle_Round--;
    else if (Chassis_Leg_Date->Angle_Feedback -  Chassis_Leg_Date->Angle_Last < -180.0f)  Chassis_Leg_Date->Angle_Round++;
    Chassis_Leg_Date->Total_Angle_Feedback = 360.0f * Chassis_Leg_Date->Angle_Round + Chassis_Leg_Date->Angle_Feedback;
    //计算速度：由关节角速度经雅可比矩阵直接映射，不再对位置做差分
    Chassis_Leg_Date->Total_Angle_Speed = LegKinematics_Leg_Date.Angle_Speed_Feedback_No_kalman;
    Chassis_Leg_Date->Length_Speed = LegKinematics_Leg_Date.Length_Speed_Feedback_No_kalman;
    if(Chassis_Leg_Date->Leg_LR == Leg_L)
    {
        Length_Speed = (LegKinematics_Leg_Date.Length_Feedback_No_kalman - lenght_last)/Dt;
        lenght_last = LegKinematics_Leg_Date.Length_Feedback_No_kalman;
        Angle_Speed__ = (LegKinematics_Leg_Date.Angle_Feedback_No_kalman - Angle_last)/Dt;
        Angle_last = LegKinematics_Leg_Date.Angle_Feedback_No_kalman;
    }

    //雅可比矩阵
    Chassis_Leg_Date->Jt[0][0] = LegKinematics_Leg_Date.Jt[0][0];
    Chassis_Leg_Date->Jt[0][1] = LegKinematics_Leg_Date.Jt[0][1];
    Chassis_Leg_Date->Jt[1][0] = LegKinematics_Leg_Date.Jt[1][0];
    Chassis_Leg_Date->Jt[1][1] = LegKinematics_Leg_Date.Jt[1][1];
}

//运动学数据更新
void WheelLeg_Kinematics_Update(Chassis_Control_StructTypedef *Chassis_Control_Struct)
{
    // 达妙反馈 Speed_RPM 已在 Motor_DAMIAO_Driver.c 中换算为 °/s，可直接传入
    if(Motor.Joint1.Date_New == 1&&Motor.Joint2.Date_New == 1)
    {   
        wheelLeg_kinematics_Struct.Left.Dt = DWT_GetDeltaT(&wheelLeg_kinematics_Struct.Left.Dt_Count);
        if(wheelLeg_kinematics_Struct.Left.Dt>0.1f) wheelLeg_kinematics_Struct.Left.Dt=0.001;
        Motor.Joint1.Date_New = 0;
        Motor.Joint2.Date_New = 0;
        //运动学结束算
        WheelLeg_ForwardKinematics(&wheelLeg_kinematics_Struct.Left,
                                   Motor.Joint1.Angle, Motor.Joint2.Angle,
                                   Motor.Joint1.Speed_RPM, Motor.Joint2.Speed_RPM);

        //滤波前数据赋值
        WheelLeg_Kinematics_Assign(&Chassis_Control_Struct->Leg_Left, wheelLeg_kinematics_Struct.Left, wheelLeg_kinematics_Struct.Left.Dt);
        // 仅在收到新的原始位置、速度后滤波, 防止无新数据时重复更新滤波器状态
        Leg_State_Filter_Update(&Chassis_Control_Struct->Leg_Left,
                                &L_L0_APF, &L_A0_APF, &L_L0_VEL, &L_A0_VEL,
                                wheelLeg_kinematics_Struct.Left.Dt);
    }
    if(Motor.Joint3.Date_New == 1&&Motor.Joint4.Date_New == 1)
    {
        wheelLeg_kinematics_Struct.Right.Dt = DWT_GetDeltaT(&wheelLeg_kinematics_Struct.Right.Dt_Count);
        if(wheelLeg_kinematics_Struct.Right.Dt>0.1f) wheelLeg_kinematics_Struct.Right.Dt=0.001;
        Motor.Joint3.Date_New = 0;
        Motor.Joint4.Date_New = 0;
        //运动学结束算
        WheelLeg_ForwardKinematics(&wheelLeg_kinematics_Struct.Right,
                                   Motor.Joint4.Angle, Motor.Joint3.Angle,
                                   Motor.Joint4.Speed_RPM, Motor.Joint3.Speed_RPM);

        //滤波前数据赋值
        WheelLeg_Kinematics_Assign(&Chassis_Control_Struct->Leg_Right,wheelLeg_kinematics_Struct.Right, wheelLeg_kinematics_Struct.Right.Dt);
        // 仅在收到新的原始位置、速度后滤波
        Leg_State_Filter_Update(&Chassis_Control_Struct->Leg_Right,
                                &R_L0_APF, &R_A0_APF, &R_L0_VEL, &R_A0_VEL,
                                wheelLeg_kinematics_Struct.Right.Dt);
    }
	
	//底盘状态数据计算
	Chassis_Control_Struct->Chassis_Control.Leg_Length_Feebback = (Chassis_Control_Struct->Leg_Left.Length_Feedback + Chassis_Control_Struct->Leg_Right.Length_Feedback)*0.5;

}
