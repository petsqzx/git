#ifndef CANMANAGE_H
#define CANMANAGE_H

#include "BSP_CAN.h"
#include "DJI.h"
#include "dm.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 兼容配置 ======================== */

//各设备所挂载CAN总线绑定
#define Chassis_Can (&hfdcan1)
#define Shoot_Gimbal_Can (&hfdcan2)
#define Communication_Can (&hfdcan3)

/* ======================== 数据结构 ======================== */

#define CANMANAGE_MOTOR_MAX_COUNT 32U
#define CANMANAGE_DM_MAX_COUNT 8U

//各电机ID及发送标识符
typedef enum
{
    //底盘CAN-ID
    Chassis_DJI_Identi = 0x200U,
    Chassis_DJI_FL = 1U,
    Chassis_DJI_BL = 2U,
    Chassis_DJI_BR = 3U,
    Chassis_DJI_FR = 4U,
    //发射机构CAN-ID
    Shoot_DJI_Identi = 0x200U,
    Shoot_Fric_L = 1U,
    Shoot_Fric_R = 2U,
    // Shoot_Fric_L2 = 1U,        //add_dji
    // Shoot_Fric_R2 = 2U,
    Shoot_Supply = 3U,
    //云台CAN-ID
    Gimbal_DJI_Yaw_Identi = 0x2FFU, //yaw 电压控制
    Gimbal_DJI_Pitch_Identi = 0x1FEU,
    Gimbal_DJI_Yaw = 5U,
    Gimbal_DJI_Pitch = 2U
} CAN_TX_RX_ID;

/*
电机类型	       电机拨码 ID	      发送帧 ID（DJI_Tx 第二参数）	   反馈帧 ID（can_id，接收用）
M2006 / M3508	  1, 2, 3, 4	         0x200	                       0x201 ~ 0x204
M2006 / M3508	  5, 6, 7, 8	         0x1FF	                       0x205 ~ 0x208
GM6020	          1, 2, 3, 4	         0x1FE	                       0x205 ~ 0x208
GM6020	          5, 6, 7	             0x2FE	                       0x209 ~ 0x20B
*/

/* ======================== 公共函数 ======================== */

/**
 * @brief 注册一个 DJI 电机反馈对象
 * @param motor 电机对象指针
 * @return 注册成功返回 true，否则返回 false
 */
bool CANMANAGE_RegisterMotor(DJI_Motor *motor);

/**
 * @brief 注册达妙实例，重复注册同一指针成功，总线内重复反馈 ID 返回 false。
 * @note 初始化后、CAN 启动前注册；实例须长期有效，注册后配置不可修改。
 *       CANMANAGE_Reset 也须在接收停止后调用，会同时清空 DJI 和达妙注册表。
 */
bool CANMANAGE_RegisterDM(DM_Motor_t *motor);

/**
 * @brief 移除全部已注册的电机对象
 */
void CANMANAGE_Reset(void);

/**
 * @brief 处理一个来自指定 FDCAN 总线的接收帧
 * @param hfdcan FDCAN 句柄
 * @param can_id 接收帧 ID
 * @param rx_data 接收数据
 */
void CANMANAGE_HandleRxFrame(FDCAN_HandleTypeDef *hfdcan, uint32_t can_id, const uint8_t *rx_data);

#ifdef __cplusplus
}
#endif

#endif /* CANMANAGE_H */
