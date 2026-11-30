// 个人文件
#include "PID.h"
#include "filter.h"
#include "BSP_CAN.h"
#include "BSP_Math.h"
#include "BSP_Time.h"

//#include "BSP_Time.h"

// 提供文件
#include "string.h"
#include "cmsis_os2.h"

PID DJ_PID[2];

/**
 * @brief 应用PID配置
 * @details 将配置应用到目标PID结构体
 * @param target 目标PID结构体指针
 */
void PID_Apply_Cfg(PID *target, const PID *cfg)
{
	if (target == NULL || cfg == NULL)
		return;
	// PID参数
	target->kp = cfg->kp;
	target->ki = cfg->ki;
	target->kd = cfg->kd;
	// 积分项
	target->IntMax = cfg->IntMax;
	target->I_Start = cfg->I_Start;
	// 滑膜项
	target->smc_k = cfg->smc_k;
	target->phi = cfg->phi;
	// 输出项
	target->OutMax = cfg->OutMax;
	target->DeadMax = cfg->DeadMax;
}

/**
 * @brief PID初始化
 * @param Pid PID结构体指针
 * @param KP 比例增益
 * @param KI 积分增益
 * @param KD 微分增益
 * @param INTMAX 积分上限
 * @param I_Start 积分分离阈值
 * @param OUTMAX 输出上限
 * @param DEAD 死区
 */
void PID_Init(PID *Pid, float KP, float KI, float KD, float INTMAX, float I_Start, float OUTMAX, float DEAD)
{
	if (Pid == NULL)
		return;
	memset(Pid, 0, sizeof(PID));
	Pid->kp = KP;
	Pid->ki = KI;
	Pid->kd = KD;

	Pid->I_Start = I_Start;
	Pid->IntMax = INTMAX;

	Pid->d_alpha = 0.90f;
	Pid->d_state = 0.0f;

	Pid->OutMax = OUTMAX;
	Pid->DeadMax = DEAD;

	Pid->prev_measure = 0.0f;
	Pid->d_filtered_prev = 0.0f;

	Pid->dt_s = 0.0f;
}

/**
 * @brief 基础式PID计算
 * @details 基础式PID计算，包含比例、积分、微分项
 * @param Pid PID结构体指针
 * @param SetValue 设定值
 * @param CurValue 当前值
 */
void PID_Base_E(PID *Pid, float SetValue, float CurValue)
{
	// 计算时间
	Pid->dt_s = GetTime_dt_s(&Pid->last_tim_us);
	// 误差
	Pid->err = SetValue - CurValue;
	Pid->err = Dead(Pid->err, Pid->DeadMax);
	// 积分分离
	if (fabsf(Pid->err) < Pid->I_Start)
		Pid->interr += Pid->err * Pid->dt_s;
	else
		Pid->interr *= 0.8;

	Pid->interr = Clamp(Pid->interr, -Pid->IntMax, Pid->IntMax);
	Pid->Kp_Out = Pid->kp * Pid->err;
	Pid->Ki_Out = Pid->ki * Pid->interr;
	Pid->Kd_Out = Pid->kd * (Pid->err - Pid->err_last) / Pid->dt_s;
	Pid->PID_Out = Pid->Kp_Out + Pid->Ki_Out + Pid->Kd_Out;
	// 输出限幅
	Pid->PID_Out = Clamp(Pid->PID_Out, -Pid->OutMax, Pid->OutMax);
	// 更新
	Pid->err_last = Pid->err;
}

/**
 * @brief 滑膜式PID计算
 * @details 滑膜式PID计算，包含比例、积分、微分项和滑膜控制项
 * @param Pid PID结构体指针
 * @param SetValue 设定值
 * @param CurValue 当前值
 */
void PID_SMC_E(PID *Pid, float SetValue, float CurValue)
{
	// 计算时间
	Pid->dt_s = GetTime_dt_s(&Pid->last_tim_us);
	// 误差
	Pid->err = SetValue - CurValue;
	Pid->err = Dead(Pid->err, Pid->DeadMax);

	// 积分分离
	if (fabsf(Pid->err) < Pid->I_Start)
		Pid->interr += Pid->err * Pid->dt_s;
	else
		Pid->interr *= 0.8;
	Pid->interr = Clamp(Pid->interr, -Pid->IntMax, Pid->IntMax);

	// D 项：对测量值微分先行+ 一阶低通滤波，避免 setpoint 跳变导致 derivative kick
	float measure_dot = (CurValue - Pid->prev_measure) / Pid->dt_s;
	Pid->d_state = FILTER_LowPassUpdate(Pid->d_state, measure_dot, Pid->d_alpha);
	Pid->prev_measure = CurValue;

	Pid->SMC_Out = Pid->smc_k * sat(Pid->err, Pid->phi);
	Pid->Kp_Out = Pid->kp * Pid->err;
	Pid->Ki_Out = Pid->ki * Pid->interr;
	Pid->Kd_Out = -Pid->kd * Pid->d_state;
	Pid->PID_Out = Pid->Kp_Out + Pid->Ki_Out + Pid->Kd_Out + Pid->SMC_Out;
	// 输出限幅
	Pid->PID_Out = Clamp(Pid->PID_Out, -Pid->OutMax, Pid->OutMax);
	// 更新
	Pid->err_last = Pid->err;
}

/**
 * @brief 串级PID计算
 * @details 串级PID计算，包含比例、积分、微分项、kd项一阶滤波
 * @param Pid PID结构体指针
 * @param SetValue 设定值
 * @param CurValue 当前值
 */
void PID_DOM_E(PID *Pid, float SetValue, float CurValue)
{
	// 计算时间
	Pid->dt_s = GetTime_dt_s(&Pid->last_tim_us);
	// 误差
	Pid->err = SetValue - CurValue;
	Pid->err = Dead(Pid->err, Pid->DeadMax);
	// 积分分离
	if (fabsf(Pid->err) < Pid->I_Start)
		Pid->interr += Pid->err * Pid->dt_s;
	else
		Pid->interr *= 0.8;

	Pid->interr = Clamp(Pid->interr, -Pid->IntMax, Pid->IntMax);
	// 微分先行+一阶低通滤
	float measure_dot = Wrap_pi_deg(CurValue - Pid->prev_measure) / Pid->dt_s;
	Pid->d_state = FILTER_LowPassUpdate(Pid->d_state, measure_dot, Pid->d_alpha);
	Pid->prev_measure = CurValue;
	// PID计算
	Pid->Kp_Out = Pid->kp * Pid->err;
	Pid->Ki_Out = Pid->ki * Pid->interr;
	Pid->Kd_Out = -Pid->kd * Pid->d_state;
	Pid->PID_Out = Pid->Kp_Out + Pid->Ki_Out + Pid->Kd_Out;
	// 输出限幅
	Pid->PID_Out = Clamp(Pid->PID_Out, -Pid->OutMax, Pid->OutMax);
	// 更新
	Pid->err_last = Pid->err;
}

/**
 * @brief 角度PID计算
 * @details 角度PID计算，包含比例、积分、微分项
 * @param Pid PID结构体指针
 * @param SetValue 设定值
 * @param CurValue 当前值
 */
void PID_Angle_E(PID *Pid, float SetValue, float CurValue)
{
	// 1. 计算时间 (加入强制安全保护)
	Pid->dt_s = GetTime_dt_s(&Pid->last_tim_us);
	if (Pid->dt_s < 0.0005f) Pid->dt_s = 0.0005f; // 强制最小 0.5ms，防止除零爆炸
	if (Pid->dt_s > 0.05f)   Pid->dt_s = 0.05f;   // 限制最大 50ms，防止周期过大

	// 2. 误差+最小角
	Pid->err = Wrap_pi_deg(SetValue - CurValue);
	Pid->err = Dead(Pid->err, Pid->DeadMax);
	
	// 3. 积分分离
	if (fabsf(Pid->err) < Pid->I_Start)
		Pid->interr += Pid->err * Pid->dt_s;
	else
		Pid->interr *= 0.8;

	Pid->interr = Clamp(Pid->interr, -Pid->IntMax, Pid->IntMax);
	
	// 4. 微分先行
	float measure_dot = Wrap_pi_deg(CurValue - Pid->prev_measure) / Pid->dt_s;
	Pid->prev_measure = CurValue;
	
	// 5. 一阶低通滤波 (使用结构体保存的历史变量)
	// 角度环的 d_alpha 是历史值权重，调用时转换成新值权重
	float measure_dot_filtered = FILTER_LowPassUpdate(
	    Pid->d_filtered_prev, measure_dot, 1.0f - Pid->d_alpha);
	Pid->d_filtered_prev = measure_dot_filtered; // 保存历史状态
	
	// 6. PID计算
	Pid->Kp_Out = Pid->kp * Pid->err;
	Pid->Ki_Out = Pid->ki * Pid->interr;
	Pid->Kd_Out = -Pid->kd * measure_dot_filtered; // <--- 这里改成滤波后的变量！
	
	Pid->PID_Out = Pid->Kp_Out + Pid->Ki_Out + Pid->Kd_Out;
	
	// 7. 输出限幅
	Pid->PID_Out = Clamp(Pid->PID_Out, -Pid->OutMax, Pid->OutMax);
	
	// 8. 更新
	Pid->err_last = Pid->err;
}

/**
 * @brief  清理PID
 * @details  清理PID
 * @param Pid PID结构体指针
 */
void Clear_PID(PID *Pid)
{
	Pid->interr = 0.0f;
	Pid->d_state = 0.0f;
	Pid->prev_measure = 0.0f;
	Pid->err = 0.0f;
	Pid->err_last = 0.0f;
	Pid->PID_Out = 0.0f;
	Pid->d_filtered_prev=0.0f;
	Pid->last_tim_us = GetTime_us_32();
}
