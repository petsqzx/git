#ifndef DM_H
#define DM_H

#include "fdcan.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 可配置参数 ======================== */

#define DM_STATUS_DISABLED 0U
#define DM_STATUS_ENABLED 1U
#define DM_DEFAULT_OFFLINE_MS 100U

/* ======================== 数据结构 ======================== */

typedef struct
{
    float position_max_rad; //位置协议量程
    float velocity_max_radps; //速度协议量程
    float torque_max_n_m; //力矩协议量程
} DM_Limits_t;     //调试上位机中查询设置

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    uint16_t motor_id; //MIT 控制 ID，1~0x7FF
    uint16_t master_id; //反馈 ID，0~0x7FF，总线内唯一
    uint32_t offline_ms; //离线阈值，必须大于零
    DM_Limits_t limits; //必须与电机固件配置一致
} DM_Config_t;

typedef struct
{
    float position_rad;
    float velocity_radps;
    float kp;
    float kd;
    float torque_n_m;
} DM_MIT_Command_t;

typedef struct
{
    float position_rad;
    float velocity_radps;
    float torque_n_m;
    uint8_t temperature_mos_c;
    uint8_t temperature_coil_c;
    uint8_t status;
    uint8_t motor_id_low; //反馈只携带电机 ID 低四位
    uint32_t last_rx_ms;
    uint32_t rx_count; //有效反馈计数，用于确认命令后的新反馈
    bool received;
    bool online;
} DM_Feedback_t;

typedef struct
{
    DM_Config_t config; //初始化后不可直接修改，实例不得在注册期间重新初始化
    DM_Feedback_t feedback; //模块维护，任务通过 DM_GetFeedback 读取
	  DM_MIT_Command_t command;
    bool initialized;
} DM_Motor_t;

/* ======================== 函数声明 ======================== */

/** @brief 在 CAN 启动和注册前初始化实例；不发送报文，不修改电机模式。 */
bool DM_Init(DM_Motor_t *motor, const DM_Config_t *config);
/** @brief 发送 MIT 模式使能；HAL_OK 仅表示提交发送成功，须检查反馈确认。 */
HAL_StatusTypeDef DM_Enable(const DM_Motor_t *motor);
/** @brief 发送失能，撤去主动保持力；须由任务停止后续目标发送。 */
HAL_StatusTypeDef DM_Disable(const DM_Motor_t *motor);
/** @brief 发送清错命令；故障原因须先排除，不自动重试。 */
HAL_StatusTypeDef DM_ClearError(const DM_Motor_t *motor);
/**
 * @brief 发送 MIT 目标，使用电机输出轴 rad、rad/s、N·m 单位。
 * @param command 有限目标值，Kp 范围 0~500，Kd 范围 0~5。
 * @return HAL_OK 表示入队成功；越量程返回 HAL_ERROR，队列满返回 HAL_BUSY。
 * @note 不自动判断使能或机械限位，由唯一控制任务负责；无隐式减速比换算。
 */
HAL_StatusTypeDef DM_SendMIT(const DM_Motor_t *motor, const DM_MIT_Command_t *command);
/** @brief 接收中断入口；调用方须已确认标准数据帧且长度为 8，now_ms 使用 HAL_GetTick。 */
void DM_Rx(DM_Motor_t *motor, uint16_t id, const uint8_t *data, uint8_t len, uint32_t now_ms);
/**
 * @brief 在任务临界区内更新实例在线状态，并复制一致的反馈。
 * @return 实例和参数有效时返回 true；是否收到反馈请检查 received。
 * @note 仅任务调用；CAN 接收中断必须能被 FreeRTOS 临界区屏蔽。
 */
bool DM_GetFeedback(DM_Motor_t *motor, DM_Feedback_t *feedback);
/** @brief 在任务中判断是否收到有效且未超时的反馈；故障状态仍可能在线。 */
bool DM_IsOnline(DM_Motor_t *motor);

#ifdef __cplusplus
}
#endif
#endif /* DM_H */
