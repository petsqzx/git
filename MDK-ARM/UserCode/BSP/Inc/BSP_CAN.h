#ifndef BSP_CAN_H
#define BSP_CAN_H
#include "main.h"
#include "fdcan.h"
#include "BSP_CAN_Config.h"

// FDCAN_RECOVERY_ERROR_FLAGS 错误标志宏
#define FDCAN_RECOVERY_ERROR_FLAGS (FDCAN_FLAG_RAM_ACCESS_FAILURE |     \
                                    FDCAN_FLAG_ERROR_LOGGING_OVERFLOW | \
                                    FDCAN_FLAG_ERROR_PASSIVE |          \
                                    FDCAN_FLAG_ERROR_WARNING |          \
                                    FDCAN_FLAG_BUS_OFF |                \
                                    FDCAN_FLAG_RAM_WATCHDOG |           \
                                    FDCAN_FLAG_ARB_PROTOCOL_ERROR |     \
                                    FDCAN_FLAG_DATA_PROTOCOL_ERROR |    \
                                    FDCAN_FLAG_RESERVED_ADDRESS_ACCESS)

// FDCAN恢复中断宏
#define FDCAN_RECOVERY_IT (FDCAN_IT_RAM_ACCESS_FAILURE |     \
                           FDCAN_IT_ERROR_LOGGING_OVERFLOW | \
                           FDCAN_IT_ERROR_PASSIVE |          \
                           FDCAN_IT_ERROR_WARNING |          \
                           FDCAN_IT_BUS_OFF |                \
                           FDCAN_IT_RAM_WATCHDOG |           \
                           FDCAN_IT_ARB_PROTOCOL_ERROR |     \
                           FDCAN_IT_DATA_PROTOCOL_ERROR |    \
                           FDCAN_IT_RESERVED_ADDRESS_ACCESS)

typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    uint8_t std_filters_configured;   // 是否配过标准帧过滤器
    uint8_t ext_filters_configured;   // 是否配过扩展帧过滤器
} FDCAN_Manager;

/* =============================== 配置过滤器与启动 =============================== */
void AddFilter__STD(FDCAN_HandleTypeDef *hfdcan, uint8_t filterindex, uint8_t mode, uint32_t ID1, uint32_t ID2, uint32_t FIFO);
void AddFilter_EXT(FDCAN_HandleTypeDef *hfdcan, uint8_t filterindex, uint8_t mode, uint32_t ID1, uint32_t ID2, uint32_t FIFO);
void FDCAN_Start(void);
HAL_StatusTypeDef BSP_CAN_StartChannel(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef BSP_CAN_StartSelected(uint32_t channel_mask);
void All_FDCAN_Init_and_Start(void);

/* =============================== FDCAN发送 =============================== */
void FDCAN_Tx(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TxData, uint32_t length);
void FDCAN_ETx(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TxData, uint32_t length);
void FDCAN_FD_Tx(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TxData, uint32_t length);

/**
 * @brief 提交经典 CAN 标准数据帧，长度 0~8 字节。
 * @return HAL_OK 表示入队成功，HAL_BUSY 表示队列满，其余为错误。
 * @note 同一总线发送由单一任务负责，或由调用方串行化；不等待总线发送完成。
 */
HAL_StatusTypeDef BSP_CAN_SendStd(FDCAN_HandleTypeDef *hfdcan,
                                 uint16_t can_id, const uint8_t *data, uint8_t len);

#endif
