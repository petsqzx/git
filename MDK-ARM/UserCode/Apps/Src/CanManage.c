#include "CanManage.h"


/* ======================== 私有变量 ======================== */

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    DJI_Motor *motor;
} CANMANAGE_MotorBinding_t;

static CANMANAGE_MotorBinding_t motor_bindings[CANMANAGE_MOTOR_MAX_COUNT] = {0};
static DM_Motor_t *dm_motors[CANMANAGE_DM_MAX_COUNT] = {0};

/* ======================== 私有函数 ======================== */

static void CANMANAGE_DispatchFrame(FDCAN_HandleTypeDef *hfdcan,
                                    uint32_t can_id,
                                    const uint8_t *rx_data)
{
    for (uint32_t index = 0U; index < CANMANAGE_MOTOR_MAX_COUNT; index++)
    {
        CANMANAGE_MotorBinding_t *binding = &motor_bindings[index];

        if (binding->motor == NULL || binding->hfdcan != hfdcan)
        {
            continue;
        }

        if (binding->motor->can_id == (uint16_t)can_id)
        {
            DJI_Fun.DJI_Rx(binding->motor, (uint16_t)can_id, (uint8_t *)rx_data);
        }
    }
}


/** @brief 有界排空接收 FIFO，校验实际帧格式后分发，缓冲区兼容最大 DLC。 */
static void CANMANAGE_ReadFifo(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
    FDCAN_RxHeaderTypeDef header = {0};
    uint8_t data[64] = {0};
    uint32_t pending = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo);
    while (pending > 0U)
    {
        pending--;
        if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &header, data) != HAL_OK) return;
        if (header.IdType != FDCAN_STANDARD_ID ||
            header.RxFrameType != FDCAN_DATA_FRAME ||
            header.FDFormat != FDCAN_CLASSIC_CAN ||
            header.DataLength != FDCAN_DLC_BYTES_8) continue;
        CANMANAGE_HandleRxFrame(hfdcan, header.Identifier, data);
    }
}

/* ======================== 公共函数 ======================== */

bool CANMANAGE_RegisterMotor(DJI_Motor *motor)
{
    if (motor == NULL || motor->hfdcan == NULL)
    {
        return false;
    }

    for (uint32_t index = 0U; index < CANMANAGE_MOTOR_MAX_COUNT; index++)
    {
        if (motor_bindings[index].motor == motor)
        {
            return true;
        }
        if (motor_bindings[index].motor != NULL &&
            motor_bindings[index].hfdcan == motor->hfdcan &&
            motor_bindings[index].motor->can_id == motor->can_id) return false;
    }

    for (uint32_t index = 0U; index < CANMANAGE_DM_MAX_COUNT; index++)
    {
        if (dm_motors[index] != NULL &&
            dm_motors[index]->config.hfdcan == motor->hfdcan &&
            dm_motors[index]->config.master_id == motor->can_id) return false;
    }

    for (uint32_t index = 0U; index < CANMANAGE_MOTOR_MAX_COUNT; index++)
    {
        if (motor_bindings[index].motor == NULL)
        {
            motor_bindings[index].hfdcan = motor->hfdcan;
            motor_bindings[index].motor = motor;
            return true;
        }
    }

    return false;
}

void CANMANAGE_Reset(void)
{
    for (uint32_t index = 0U; index < CANMANAGE_MOTOR_MAX_COUNT; index++)
    {
        motor_bindings[index].hfdcan = NULL;
        motor_bindings[index].motor = NULL;
    }
    for (uint32_t index = 0U; index < CANMANAGE_DM_MAX_COUNT; index++)
    {
        dm_motors[index] = NULL;
    }
}

void CANMANAGE_HandleRxFrame(FDCAN_HandleTypeDef *hfdcan,
                             uint32_t can_id,
                             const uint8_t *rx_data)
{
    if (hfdcan == NULL || rx_data == NULL || can_id > 0x7FFU)
    {
        return;
    }

    CANMANAGE_DispatchFrame(hfdcan, can_id, rx_data);
    for (uint32_t index = 0U; index < CANMANAGE_DM_MAX_COUNT; index++)
    {
        DM_Motor_t *motor = dm_motors[index];
        if (motor != NULL && motor->config.hfdcan == hfdcan &&
            motor->config.master_id == can_id)
        {
            DM_Rx(motor, (uint16_t)can_id, rx_data, 8U, HAL_GetTick());
        }
    }
}

/* ======================== HAL 回调 ======================== */

/**
 * @brief FDCAN FIFO0 接收中断回调
 * @param hfdcan FDCAN 句柄
 * @param rx_fifo0_its 中断标志
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its)
{
    (void)rx_fifo0_its;
    CANMANAGE_ReadFifo(hfdcan, FDCAN_RX_FIFO0);
}

/**
 * @brief FDCAN FIFO1 接收中断回调
 * @param hfdcan FDCAN 句柄
 * @param rx_fifo1_its 中断标志
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo1_its)
{
    (void)rx_fifo1_its;
    CANMANAGE_ReadFifo(hfdcan, FDCAN_RX_FIFO1);
}

/** @brief 在接收中断启动前登记达妙电机，检查重复反馈 ID。 */
bool CANMANAGE_RegisterDM(DM_Motor_t *motor)
{
    if (motor == NULL || !motor->initialized || motor->config.hfdcan == NULL) return false;
    for (uint32_t index = 0U; index < CANMANAGE_MOTOR_MAX_COUNT; index++)
    {
        if (motor_bindings[index].motor != NULL &&
            motor_bindings[index].hfdcan == motor->config.hfdcan &&
            motor_bindings[index].motor->can_id == motor->config.master_id) return false;
    }
    for (uint32_t index = 0U; index < CANMANAGE_DM_MAX_COUNT; index++)
    {
        if (dm_motors[index] == motor) return true;
        if (dm_motors[index] != NULL &&
            dm_motors[index]->config.hfdcan == motor->config.hfdcan &&
            dm_motors[index]->config.master_id == motor->config.master_id) return false;
    }
    for (uint32_t index = 0U; index < CANMANAGE_DM_MAX_COUNT; index++)
    {
        if (dm_motors[index] == NULL)
        {
            dm_motors[index] = motor;
            return true;
        }
    }
    return false;
}
