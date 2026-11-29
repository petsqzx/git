#ifndef PID_H
#define PID_H
// 个人文件

// 提供文件
#include "main.h"


//内膜IMC整定pid参数

/**************************************************************
                      Yaw轴开环传递函数
                              1
                 H(s) = -------------------
                          419.46*S + 3834.3
													
  0.002384
  ---------
  s + 9.141
	
/**************************************************************
                      Yaw轴开环传递函数
                              1
                 H(s) = -------------------
                          277.5*S + 779.6
													
  0.003603
  ---------
  s + 2.809


速度环PI参数设计：
                 设定截止频率Wc
                 Kp = 419.46*Wc
                 Ki = 3834.3*Wc
角度环PD参数设计：
                 Kd = Kp/Wc
**************************************************************/
#define PID_Ts             0.002f    //2ms,pid计算里面包含了，暂时不需要
#define Wc_Speed_Loop      20   //rad/s  带宽 60/6.28 约等 10Hz
#define Kp_Speed_Loop      419.46f * Wc_Speed_Loop
#define Ki_Speed_Loop      3834.3f * Wc_Speed_Loop    //离散Ki需要乘以Ts
#define Kp_Angle_Loop      0.3f     //Kp任意设置，唯一要调节的参数是Gain_Angle_Loop
#define Kd_Angle_Loop      (Kp_Angle_Loop/(Wc_Speed_Loop/2))      //离散Kd需要除以Ts
#define Gain_Angle_Loop    0.5f

#define Wc_pitch            10
#define kp_speed_pitch      Wc_pitch*277.5f
#define ki_speed_pitch      Wc_pitch*779.6f

/*PID参数*/
typedef struct
{
	/* PID参数项 */
	float kp, ki, kd;

	/* 积分项 */
	float I_Start; // 积分分离阈值：|err| < I_Start 才允许积分
	float interr;
	float IntMax;

	/* 滑膜项 */
	float smc_k;
	float phi;

	/* 输出项 */
	float Kp_Out, Ki_Out, Kd_Out, SMC_Out;
	float PID_Out;
	float OutMax;

	/* 死区项 */
	float DeadMax;

	/* 微分滤波项 */
	float d_state; // D 项内部滤波状态
	float d_alpha; // D 项低通系数 0~1，越小越平滑
	float d_filtered_prev; // 保存上一次滤波后的结果 (初始化必须为 0.0f)


	/* 其他项 */
	float prev_measure;
	float err;
	float err_last;

	/* 时间项 */
	uint32_t last_tim_us;
	float dt_s;
} PID;
typedef struct
{
	PID X;
	PID Y;
	PID R;
} PID_Param;

void PID_Apply_Cfg(PID *target, const PID *cfg);
void PID_Init(PID *Pid, float KP, float KI, float KD, float INTMAX, float I_Start, float OUTMAX, float DEAD);
void PID_Base_E(PID *Pid, float SetValue, float CurValue);
void PID_SMC_E(PID *Pid, float SetValue, float CurValue);
void PID_DOM_E(PID *Pid, float SetValue, float CurValue);
void PID_Angle_E(PID *Pid, float SetValue, float CurValue);
void Clear_PID(PID *Pid);

extern PID DJ_PID[2];

#endif
