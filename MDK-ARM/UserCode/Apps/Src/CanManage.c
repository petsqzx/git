#include "CanManage.h"
#include "dm_motor.h"
#include "dm_control.h"
/* ======================== 私有变量 ======================== */

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    DJI_Motor *motor;
} CANMANAGE_MotorBinding_t;

static CANMANAGE_MotorBinding_t motor_bindings[CANMANAGE_MOTOR_MAX_COUNT] = {0};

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


static void CANMANAGE_ReadFifo(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
    FDCAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[8] = {0};

    if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &rx_header, rx_data) != HAL_OK)
    {
        return;
    }

    CANMANAGE_HandleRxFrame(hfdcan, rx_header.Identifier, rx_data);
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
