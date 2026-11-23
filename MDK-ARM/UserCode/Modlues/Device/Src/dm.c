#include "dm.h"
#include "BSP_CAN.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* ======================== 内部函数 ======================== */

/** @brief 判断协议量程是否合法。 */
static bool DM_ValidLimit(float value)
{
    return isfinite(value) && value > 0.0f;
}

/** @brief 将对称量程编码为无符号整数。 */
static uint32_t DM_Encode(float value, float limit, uint32_t max_raw)
{
    float raw = (value / limit * 0.5f + 0.5f) * (float)max_raw;
    return (uint32_t)(raw + 0.5f);
}

/** @brief 发送 MIT 特殊命令。 */
static HAL_StatusTypeDef DM_SendOpcode(const DM_Motor_t *motor, uint8_t opcode)
{
    uint8_t data[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0U};
    if (motor == NULL || !motor->initialized) return HAL_ERROR;
    data[7] = opcode;
    return BSP_CAN_SendStd(motor->config.hfdcan, motor->config.motor_id, data, 8U);
}

/* ======================== 公开函数实现 ======================== */

/** @brief 校验并复制配置，清空反馈；调用前须保证接收中断不会访问实例。 */
bool DM_Init(DM_Motor_t *motor, const DM_Config_t *config)
{
    DM_Config_t copy;
    if (motor == NULL || config == NULL) return false;
    if (config->hfdcan == NULL || config->motor_id == 0U ||
        config->motor_id > 0x7FFU || config->master_id > 0x7FFU ||
        config->motor_id == config->master_id || config->offline_ms == 0U ||
        !DM_ValidLimit(config->limits.position_max_rad) ||
        !DM_ValidLimit(config->limits.velocity_max_radps) ||
        !DM_ValidLimit(config->limits.torque_max_n_m)) return false;
    copy = *config;
    memset(motor, 0, sizeof(*motor));
    motor->config = copy;
    motor->initialized = true;
    return true;
}

/** @brief 提交使能命令，不等待反馈。 */
HAL_StatusTypeDef DM_Enable(const DM_Motor_t *motor)
{
    return DM_SendOpcode(motor, 0xFCU);
}

/** @brief 提交失能命令，不自动停止应用层发送。 */
HAL_StatusTypeDef DM_Disable(const DM_Motor_t *motor)
{
    return DM_SendOpcode(motor, 0xFDU);
}

/** @brief 提交清错命令，不自动重新使能。 */
HAL_StatusTypeDef DM_ClearError(const DM_Motor_t *motor)
{
    return DM_SendOpcode(motor, 0xFBU);
}

/** @brief 校验目标并打包 MIT 的 16/12/12/12/12 位字段。 */
HAL_StatusTypeDef DM_SendMIT(const DM_Motor_t *motor, const DM_MIT_Command_t *command)
{
    uint8_t data[8];
    uint32_t p, v, kp, kd, t;
    const DM_Limits_t *limits;
    if (motor == NULL || !motor->initialized || command == NULL) return HAL_ERROR;
    limits = &motor->config.limits;
    if (!isfinite(command->position_rad) || !isfinite(command->velocity_radps) ||
        !isfinite(command->torque_n_m) || !isfinite(command->kp) || !isfinite(command->kd) ||
        fabsf(command->position_rad) > limits->position_max_rad ||
        fabsf(command->velocity_radps) > limits->velocity_max_radps ||
        fabsf(command->torque_n_m) > limits->torque_max_n_m ||
        command->kp < 0.0f || command->kp > 500.0f ||
        command->kd < 0.0f || command->kd > 5.0f) return HAL_ERROR;
    p = DM_Encode(command->position_rad, limits->position_max_rad, 65535U);
    v = DM_Encode(command->velocity_radps, limits->velocity_max_radps, 4095U);
    kp = (uint32_t)(command->kp / 500.0f * 4095.0f + 0.5f);
    kd = (uint32_t)(command->kd / 5.0f * 4095.0f + 0.5f);
    t = DM_Encode(command->torque_n_m, limits->torque_max_n_m, 4095U);
    data[0] = (uint8_t)(p >> 8U);
    data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4U);
    data[3] = (uint8_t)((v << 4U) | (kp >> 8U));
    data[4] = (uint8_t)kp;
    data[5] = (uint8_t)(kd >> 4U);
    data[6] = (uint8_t)((kd << 4U) | (t >> 8U));
    data[7] = (uint8_t)t;
    return BSP_CAN_SendStd(motor->config.hfdcan, motor->config.motor_id, data, 8U);
}

/** @brief 解析匹配的反馈，记录在线状态和接收计数。 */
void DM_Rx(DM_Motor_t *motor, uint16_t id, const uint8_t *data, uint8_t len, uint32_t now_ms)
{
    DM_Feedback_t feedback = {0};
    const DM_Limits_t *limits;
    uint32_t p, v, t;
    if (motor == NULL || !motor->initialized || data == NULL || len != 8U) return;
    if (id != motor->config.master_id ||
        (data[0] & 0x0FU) != (motor->config.motor_id & 0x0FU)) return;
    limits = &motor->config.limits;
    p = ((uint32_t)data[1] << 8U) | data[2];
    v = ((uint32_t)data[3] << 4U) | (data[4] >> 4U);
    t = ((uint32_t)(data[4] & 0x0FU) << 8U) | data[5];
    feedback.position_rad = ((float)p / 65535.0f * 2.0f - 1.0f) * limits->position_max_rad;
    feedback.velocity_radps = ((float)v / 4095.0f * 2.0f - 1.0f) * limits->velocity_max_radps;
    feedback.torque_n_m = ((float)t / 4095.0f * 2.0f - 1.0f) * limits->torque_max_n_m;
    feedback.status = data[0] >> 4U;
    feedback.motor_id_low = data[0] & 0x0FU;
    feedback.temperature_mos_c = data[6];
    feedback.temperature_coil_c = data[7];
    feedback.last_rx_ms = now_ms;
    feedback.received = true;
    feedback.online = true;
    feedback.rx_count = motor->feedback.rx_count + 1U;
    motor->feedback = feedback;
}

/** @brief 更新实例在线状态并读取反馈快照，时间差支持节拍回绕。 */
bool DM_GetFeedback(DM_Motor_t *motor, DM_Feedback_t *feedback)
{
    if (motor == NULL || !motor->initialized || feedback == NULL) return false;
    taskENTER_CRITICAL();
    motor->feedback.online = motor->feedback.received &&
        (uint32_t)(HAL_GetTick() - motor->feedback.last_rx_ms) < motor->config.offline_ms;
    *feedback = motor->feedback;
    taskEXIT_CRITICAL();
    return true;
}

/** @brief 判断有效反馈是否仍在离线阈值内。 */
bool DM_IsOnline(DM_Motor_t *motor)
{
    DM_Feedback_t feedback = {0};
    return DM_GetFeedback(motor, &feedback) && feedback.online;
}
