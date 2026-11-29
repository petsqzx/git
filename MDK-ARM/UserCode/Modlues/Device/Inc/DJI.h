#ifndef DJ_MOTOR_H
#define DJ_MOTOR_H
#include "main.h"
#include <stdbool.h>

#include "BSP_CAN_Config.h"

// can配置情况确认(手动开关)
#define DJI_CAN1_ENABLED BSP_CAN1_ENABLED
#define DJI_CAN2_ENABLED BSP_CAN2_ENABLED
#define DJI_CAN3_ENABLED BSP_CAN3_ENABLED
#define DJI_OFFLINE_MS 200U
// 电机最大电流
#define M2006_MAX_I 10000
#define M3508_MAX_I 16384
#define GM6020_MAX_I 16384    //电流指令上限（需电机固件支持电流控制）
#define GM6020_MAX_V 25000    //电压指令上限

/*观测器*/
typedef struct
{
	float kp, ki, ka; // observer parameterss
	float q_est;       //角度,rad
	float dq_est;      //角速度,rad/s
	float ddq_est;     //角加速度,rad/s2
} DJI_Observer;

/*电机属性*/
typedef enum
{
	M2006 = 2006,
	M3508 = 3508,
	GM6020 = 6020
} DJI_MotorType;
typedef struct
{
	int16_t rpm;    //原始rpm速度
	float cal_omega; // 角速度(rad/s),rpm解算，精度低
	int16_t current;   //原始电流
	int8_t temp;      //原始温度
	int16_t angle;   //原始编码值0~8191
	int16_t angle_last;
	int16_t laps;		// 多圈计数
	float angle_single; // 单圈角度(0~360)
	float angle_multi;	// 多圈角度(0~360)

    uint32_t last_rx_ms;
    bool received;
    bool online;
} DJI_FeedBack;
typedef struct
{
	/* ==========基本属性========== */
	// 电机属性
	DJI_MotorType type;
	FDCAN_HandleTypeDef *hfdcan;
	uint8_t motor_id;
	uint16_t can_id;
	uint16_t identifier;
	// 电机反馈
	DJI_FeedBack feedback;
	// 在线与时间
	uint8_t online;

	/* ==========添加内容========== */
	// 观测器
	DJI_Observer observer;
} DJI_Motor;

/*发送报文标识符*/
typedef enum
{
	DJI_Id_0X200 = 0X200,
	DJI_Id_0X1FF = 0X1FF,
	DJI_Id_0X2FF = 0X2FF,
	DJI_Id_0X1FE = 0X1FE,     //GM6020 电流指令
	DJI_Id_0X2FE = 0X2FE,     //GM6020 电流指令
} DJI_Identifier;

/*发送缓冲5帧*8字节 */
typedef struct
{
	uint8_t data[5][8]; // 数据
} DJI_TxData;

typedef struct
{
    bool (*DJI_Init)(DJI_Motor *motor, FDCAN_HandleTypeDef *hfdcan, DJI_MotorType type, uint8_t motor_id);
	void (*DJI_Rx)(DJI_Motor *motor, uint16_t rx_id, uint8_t *rxdata);
	void (*DJI_Fill)(DJI_Motor *motor, float data);
    HAL_StatusTypeDef (*DJI_Tx)(FDCAN_HandleTypeDef *hfdcan, uint16_t identifier);
	void (*DJI_Check)(DJI_Motor *motor);
} DJI_Fun_t;
extern DJI_Fun_t DJI_Fun;
/** @brief 在任务中读取一致的反馈快照，并计算在线状态。 */
bool DJI_GetFeedback(const DJI_Motor *motor, DJI_FeedBack *feedback);
#endif

