// 个人文件
#include "DJI.h"
//#include "BSP_Time.h"
#include "BSP_CAN.h"
#include "BSP_Math.h"
// 提供文件
#include "string.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

// 函数声明
bool DJI_Init(DJI_Motor *motor, FDCAN_HandleTypeDef *hfdcan, DJI_MotorType type, uint8_t motor_id);
void DJI_Rx(DJI_Motor *motor, uint16_t rx_id, uint8_t *rxdata);
void DJI_Fill(DJI_Motor *motor, float data);
HAL_StatusTypeDef DJI_Tx(FDCAN_HandleTypeDef *hfdcan, uint16_t identifier);
void DJI_Check(DJI_Motor *motor);

static DJI_TxData DJI_Data[3] = {
	{.data = {{0}}},
	{.data = {{0}}},
	{.data = {{0}}}};
// 函数接口
DJI_Fun_t DJI_Fun = {
	.DJI_Init = DJI_Init,
	.DJI_Rx = DJI_Rx,
	.DJI_Fill = DJI_Fill,
	.DJI_Tx = DJI_Tx,
	.DJI_Check = DJI_Check,
};
/* ------------------------------ 函数定义 ------------------------------ */

// /**
//  * @brief 观测电机数据
//  * @param DJMotor 电机参数结构体指针
//  * @param q_meas 测量角度
//  * @param dt 时间间隔
//  */
// void DJI_ObserverUpdate(DJI_Motor *motor, float q_meas, float dt)
// {
// 	const float dt2 = dt * dt;
// 	/*
// 	 * A(dt) =
// 	 * [1, dt, dt²/2]
// 	 * [0,  1,    dt]
// 	 * [0,  0,     1]
// 	 *
// 	 * 当前为纯运动学观测器，没有已知控制输入，B = 0。
// 	 */
// 	const float q_pred = motor->q_est + dt * motor->dq_est + 0.5f * dt2 * motor->ddq_est;
// 	const float dq_pred = motor->dq_est + dt * motor->ddq_est;
// 	const float ddq_pred = motor->ddq_est;
// 	const float innovation = q_meas - q_pred;

// 	const float denominator = 1.0f + motor->kp * dt;

// 	if (!isfinite(denominator) || denominator <= 0.0f)
// 	{
// 		return;
// 	}

// 	const float lq = motor->kp * dt / denominator;
// 	const float ldq = motor->ki * dt / denominator;
// 	const float lddq = motor->ka * dt / denominator;

// 	const float q_next = q_pred + lq * innovation;
// 	const float dq_next = dq_pred + ldq * innovation;
// 	const float ddq_next = ddq_pred + lddq * innovation;
// 	if (!isfinite(q_next) || !isfinite(dq_next) || !isfinite(ddq_next))
// 	{
// 		return;
// 	}
// 	motor->q_est = q_next;
// 	motor->dq_est = dq_next;
// 	motor->ddq_est = ddq_next;
// }

/**
 * @brief 观测电机数据
 * @param DJMotor 电机参数结构体指针
 * @param q_meas 测量角度，rad
 * @param dt 时间间隔,s
 */
void DJI_ObserverUpdate(DJI_Motor *motor, float q_meas, float dt)
{
	// DJI.c 是 C 文件；在此保存各电机的 Kalman 协方差，不改变 DJI_Motor 布局。
	//P、估计误差协方差
	static struct
	{
		DJI_Motor *motor;
		float P[3][3];
	} filters[16];
	if (motor == NULL || !isfinite(q_meas))
	{
		return;
	}

	int slot = -1;
	int vacant = -1;
	for (int i = 0; i < 16; ++i)
	{
		if (filters[i].motor == motor)
		{
			slot = i;
			break;
		}
		if (vacant < 0 && filters[i].motor == NULL)
		{
			vacant = i;
		}
	}
	if (slot < 0)
	{
		if (vacant < 0)
		{
			return;
		}
		slot = vacant;
		filters[slot].motor = motor;
	}
	float (*P)[3] = filters[slot].P;
	if (!motor->feedback.received || !isfinite(dt) || dt > 0.05f)
	{
		motor->observer.q_est = q_meas;
		motor->observer.dq_est = 0.0f;
		motor->observer.ddq_est = 0.0f;
		memset(P, 0, sizeof(filters[slot].P));
		P[0][0] = 1e-6f;
		P[1][1] = 100.0f;
		P[2][2] = 10000.0f;
		return;
	}
	if (dt <= 0.0f)
	{
		return;
	}

	// x = [角度, 角速度, 角加速度]；只使用角度作为测量值。
	const float dt2 = dt * dt;
	const float A[3][3] = {
		{1.0f, dt, 0.5f * dt2},
		{0.0f, 1.0f, dt},
		{0.0f, 0.0f, 1.0f}};
	const float x_pred[3] = {
		motor->observer.q_est + dt * motor->observer.dq_est + 0.5f * dt2 * motor->observer.ddq_est,
		motor->observer.dq_est + dt * motor->observer.ddq_est,
		motor->observer.ddq_est};
	float AP[3][3] = {{0.0f}};
	float P_pred[3][3] = {{0.0f}};
	for (int i = 0; i < 3; ++i)
	{
		for (int j = 0; j < 3; ++j)
		{
			for (int k = 0; k < 3; ++k)
			{
				AP[i][j] += A[i][k] * P[k][j];
			}
		}
	}
	for (int i = 0; i < 3; ++i)
	{
		for (int j = 0; j < 3; ++j)
		{
			for (int k = 0; k < 3; ++k)
			{
				P_pred[i][j] += AP[i][k] * A[j][k];
			}
		}
	}
	// 与 JointObserver 的 1 ms 过程/测量噪声量级一致。
	const float noise_scale = dt / 0.001f;
	P_pred[0][0] += 1e-10f * noise_scale;
	P_pred[1][1] += 1e-3f * noise_scale;
	P_pred[2][2] += 1e-1f * noise_scale;
	const float R = 1e-6f;
	const float S = P_pred[0][0] + R;
	if (!isfinite(S) || S <= 0.0f)
	{
		return;
	}
	const float K[3] = {P_pred[0][0] / S, P_pred[1][0] / S, P_pred[2][0] / S};
	const float innovation = q_meas - x_pred[0];
	const float x_next[3] = {
		x_pred[0] + K[0] * innovation,
		x_pred[1] + K[1] * innovation,
		x_pred[2] + K[2] * innovation};

	// Joseph 形式更新协方差，减少浮点舍入造成的非对称和负方差。
	float P_next[3][3];
	for (int i = 0; i < 3; ++i)
	{
		for (int j = 0; j < 3; ++j)
		{
			P_next[i][j] = P_pred[i][j] - K[i] * P_pred[0][j] - P_pred[i][0] * K[j] + K[i] * S * K[j];
			if (!isfinite(P_next[i][j]))
			{
				return;
			}
		}
		if (!isfinite(x_next[i]) || P_next[i][i] < 0.0f)
		{
			return;
		}
	}
	motor->observer.q_est = x_next[0];
	motor->observer.dq_est = x_next[1];
	motor->observer.ddq_est = x_next[2];
	memcpy(P, P_next, sizeof(P_next));
}

/* ------------------------------ 基础函数 ------------------------------ */

/**
 * @brief 获取电机CAN ID
 * @param Type 电机类型
 * @param MotorID 电机ID(1~8)
 * @return 电机CAN ID
 */
static uint16_t DJI_CanID_Cal(DJI_MotorType type, uint8_t MotorID)
{
	if (type == M2006 || type == M3508)
		return 0x200 + MotorID;
	else if (type == GM6020)
		return 0X204 + MotorID;
	else
		return 0;
}

static uint16_t DJI_Identifier_Cal(DJI_MotorType type, uint8_t MotorID)
{
	if (type == M2006 || type == M3508)
	{
		if (MotorID >= 1 && MotorID <= 4)
			return 0X200;
		else if (MotorID >= 5 && MotorID <= 8)
			return 0X1FF;
		else
			return 0;
	}
	else if (type == GM6020)
	{
		if (MotorID >= 1 && MotorID <= 4)
			return 0X1FE;
		else if (MotorID >= 5 && MotorID <= 7)
			return 0X2FE;
		else
			return 0;
	}
	else
		return 0;
}
/**
 * @brief 初始化电机参数
 * @param Param 电机参数结构体指针
 * @param Type 电机类型
 * @param MotorID 电机ID(1~8)
 */
bool DJI_Init(DJI_Motor *motor, FDCAN_HandleTypeDef *hfdcan, DJI_MotorType type, uint8_t motor_id)
{
    uint16_t identifier = DJI_Identifier_Cal(type, motor_id);
    if (motor == NULL || hfdcan == NULL || identifier == 0U) return false;
    memset(motor, 0, sizeof(*motor));
	// 初始化参数
	motor->type = type;
	motor->motor_id = motor_id;
	motor->hfdcan = hfdcan;
	motor->identifier = identifier;
	motor->can_id = DJI_CanID_Cal(type, motor_id);

	// observer init
	// float wn = 155.5;
	// motor->observer.kp = 3.0f * wn;
	// motor->observer.ki = 3.0f * wn * wn;
	// motor->observer.ka = wn * wn * wn;

	motor->observer.q_est = 0.0f;
	motor->observer.dq_est = 0.0f;
	motor->observer.ddq_est = 0.0f;
    return true;
}

/**
 * @brief 填充DJI数据
 * @param buf 缓冲区
 * @param data 数据
 * @param motorID 电机ID
 */
static void DJI_Data_Fill(uint8_t buf[8], float data, uint8_t motorID)
{
	uint8_t idx = ((motorID - 1) % 4) * 2;
	buf[idx] = ((int16_t)data >> 8) & 0xFF;
	buf[idx + 1] = ((int16_t)data) & 0xFF;
}

/**
 * @brief 填充电机数据
 * @param motor 电机参数结构体指针
 * @param data 填充数据
 */
void DJI_Fill(DJI_Motor *motor, float data)
{
	if (motor == NULL)
		return;

	float tx_data = data;

    //GM6020 按指令类型统一限幅，包含 PID 与前馈叠加后的输出
    if (motor->type == GM6020)
    {
        if (motor->identifier == DJI_Id_0X1FF ||
            motor->identifier == DJI_Id_0X2FF)
        {
            tx_data = Clamp(tx_data, -GM6020_MAX_V, GM6020_MAX_V);
        }
        else
        {
            tx_data = Clamp(tx_data, -GM6020_MAX_I, GM6020_MAX_I);
        }
    }

	// 离线保护
    DJI_FeedBack feedback;
    if (!DJI_GetFeedback(motor, &feedback) || !feedback.online)
		tx_data = 0.0f;

#if (DJI_CAN1_ENABLED == 1)
	if (motor->hfdcan == &hfdcan1)
	{
		if (motor->identifier == DJI_Id_0X200)
			DJI_Data_Fill(DJI_Data[0].data[0], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X1FF)
			DJI_Data_Fill(DJI_Data[0].data[1], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X2FF)
			DJI_Data_Fill(DJI_Data[0].data[2], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X1FE)
			DJI_Data_Fill(DJI_Data[0].data[3], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X2FE)
			DJI_Data_Fill(DJI_Data[0].data[4], tx_data, motor->motor_id);
	}
#endif
#if (DJI_CAN2_ENABLED == 1)
	if (motor->hfdcan == &hfdcan2)
	{
		if (motor->identifier == DJI_Id_0X200)
			DJI_Data_Fill(DJI_Data[1].data[0], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X1FF)
			DJI_Data_Fill(DJI_Data[1].data[1], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X2FF)
			DJI_Data_Fill(DJI_Data[1].data[2], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X1FE)
			DJI_Data_Fill(DJI_Data[1].data[3], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X2FE)
			DJI_Data_Fill(DJI_Data[1].data[4], tx_data, motor->motor_id);
	}
#endif
#if (DJI_CAN3_ENABLED == 1)
	if (motor->hfdcan == &hfdcan3)
	{
		if (motor->identifier == DJI_Id_0X200)
			DJI_Data_Fill(DJI_Data[2].data[0], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X1FF)
			DJI_Data_Fill(DJI_Data[2].data[1], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X2FF)
			DJI_Data_Fill(DJI_Data[2].data[2], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X1FE)
			DJI_Data_Fill(DJI_Data[2].data[3], tx_data, motor->motor_id);
		else if (motor->identifier == DJI_Id_0X2FE)
			DJI_Data_Fill(DJI_Data[2].data[4], tx_data, motor->motor_id);
	}
#endif
}

/**
 * @brief 发送电机数据
 * @param hfdcan CAN句柄
 * @param identifier 标识符
 */
HAL_StatusTypeDef DJI_Tx(FDCAN_HandleTypeDef *hfdcan, uint16_t identifier)
{
	int8_t can_index = -1;
#if (DJI_CAN1_ENABLED == 1)
	if (hfdcan == &hfdcan1)
		can_index = 0;
#endif
#if (DJI_CAN2_ENABLED == 1)
	if (hfdcan == &hfdcan2)
		can_index = 1;
#endif
#if (DJI_CAN3_ENABLED == 1)
	if (hfdcan == &hfdcan3)
		can_index = 2;
#endif
	if (can_index < 0)
		return HAL_ERROR;
	uint8_t data_index = 0;
	if (identifier == DJI_Id_0X200)
		data_index = 0;
	else if (identifier == DJI_Id_0X1FF)
		data_index = 1;
	else if (identifier == DJI_Id_0X2FF)
		data_index = 2;
	else if (identifier == DJI_Id_0X1FE)
		data_index = 3;
	else if (identifier == DJI_Id_0X2FE)
		data_index = 4;
	else
		return HAL_ERROR;

    return BSP_CAN_SendStd(hfdcan, identifier, DJI_Data[can_index].data[data_index], 8U);
}

/**
 * @brief 读取电机数据
 * @param motor 电机参数结构体指针
 * @param rx_id 接收到的CAN ID
 * @param rxdata 接收到的数据
 */
void DJI_Rx(DJI_Motor *motor, uint16_t rx_id, uint8_t *rxdata)
{
	if (rx_id == motor->can_id)
	{
		motor->feedback.angle = (int16_t)(rxdata[0] << 8 | rxdata[1]);	 // 读取角度
		motor->feedback.rpm = (int16_t)(rxdata[2] << 8 | rxdata[3]);	 // 读取速度
		motor->feedback.current = (int16_t)(rxdata[4] << 8 | rxdata[5]); // 读取电流
		motor->feedback.temp = (int8_t)(rxdata[6]);						 // 读取温度(2006无相关回传)

		motor->feedback.cal_omega = (float)motor->feedback.rpm * 2.0f * 3.1415926f / 60.0f; // 计算角速度(rad/s)
		// 多圈解算
		if ((motor->feedback.angle - motor->feedback.angle_last) > 4095)
			motor->feedback.laps--;
		else if ((motor->feedback.angle - motor->feedback.angle_last) < -4095)
			motor->feedback.laps++;
		motor->feedback.angle_single = (float)motor->feedback.angle * 360.0f / 8192.0f;						 // 单圈角度(0~360)
		motor->feedback.angle_multi = (float)(motor->feedback.laps * 360.0f + motor->feedback.angle_single); // 多圈角度(0~360)
		motor->feedback.angle_last = motor->feedback.angle;

        uint32_t now_ms = HAL_GetTick();
        uint32_t elapsed_ms = now_ms - motor->feedback.last_rx_ms;
        DJI_ObserverUpdate(motor, motor->feedback.angle_multi * DEG2RAD, (float)elapsed_ms * 0.001f);
        motor->feedback.last_rx_ms = now_ms;
        motor->feedback.received = true;
	}
}

/**
 * @brief 检查电机在线状态
 * @param motor 电机参数结构体指针
 */
void DJI_Check(DJI_Motor *motor)
{
    DJI_FeedBack feedback;
    if (motor == NULL) return;

    taskENTER_CRITICAL();
    motor->online = DJI_GetFeedback(motor, &feedback) && feedback.online;
    motor->feedback.online = motor->online != 0U;
    taskEXIT_CRITICAL();
}

/** @brief 在任务临界区内复制反馈，首帧前及超时后均判为离线。 */
bool DJI_GetFeedback(const DJI_Motor *motor, DJI_FeedBack *feedback)
{
    if (motor == NULL || motor->hfdcan == NULL || feedback == NULL) return false;
    taskENTER_CRITICAL();
    *feedback = motor->feedback;
    feedback->online = feedback->received &&
        (uint32_t)(HAL_GetTick() - feedback->last_rx_ms) < DJI_OFFLINE_MS;
    taskEXIT_CRITICAL();
    return true;
}
