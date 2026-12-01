#include "vision_link.h"
#include "BSP_UART.h"
#include "filter.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

VISION_PROTOCOL_Data_t vision_data;

/* ======================== 私有变量 ======================== */

static VISION_PROTOCOL_Parser_t vision_parser;
static VISION_AngleFilter_t target_yaw_filter;
static VISION_AngleFilter_t target_pitch_filter;
static VISION_AngleFilter_t feedback_yaw_filter;
static VISION_AngleFilter_t feedback_pitch_filter;

/* ======================== 内部函数 ======================== */

/** @brief 对单路视觉角度做一阶低通，首个有效值直接采用 */
static float VISION_FilterAngle(VISION_AngleFilter_t *filter, float input_deg, float alpha)
{
    if (!isfinite(input_deg)) return filter->value_deg;

    if (!filter->initialized)
    {
        filter->value_deg = input_deg;
        filter->initialized = true;
        return input_deg;
    }

    filter->value_deg = FILTER_LowPassUpdate(filter->value_deg, input_deg, alpha);
    return filter->value_deg;
}

/* ======================== 公开函数 ======================== */

/** @brief 初始化视觉解析器并开启 USART3 循环 DMA 接收 */
bool VISION_LinkInit(void)
{
    VISION_PROTOCOL_Init(&vision_parser, NULL, NULL);
    Uart_Init_DMA(&huart3); //整个启动过程中仅初始化一次
    return Uart_Get(&huart3) != NULL &&
           huart3.RxState == HAL_UART_STATE_BUSY_RX;                //usart缓冲区指针分配成功 + usart3串口正在接受状态
}

/** @brief 读取本轮已缓存的串口数据，收到完整新帧时更新视觉快照 */
void VISION_LinkPoll(void)
{
    uint8_t rx_data[64];
    size_t decoded_count = 0U;
    uint16_t remaining = Uart_Available(&huart3);

    //只读取本次进入时已经存在的数据，避免持续输入占用任务过久
    while (remaining > 0U)
    {
        uint16_t request = remaining > sizeof(rx_data)
                           ? (uint16_t)sizeof(rx_data) : remaining;
        uint16_t received = Uart_Read(&huart3, rx_data, request);
        if (received == 0U) break;

        decoded_count += VISION_PROTOCOL_Feed(&vision_parser, rx_data, received, HAL_GetTick());
        remaining = (uint16_t)(remaining - received);
    }

    uint32_t now_ms = HAL_GetTick();
    VISION_PROTOCOL_CheckTimeout(&vision_parser, now_ms);
    if (decoded_count == 0U) return;

    VISION_PROTOCOL_Data_t sample;
    if (!VISION_PROTOCOL_GetData(&vision_parser, now_ms, &sample)) return;

    sample.target_yaw_deg = VISION_FilterAngle(
        &target_yaw_filter, sample.target_yaw_deg, 0.1f);              
    sample.target_pitch_deg = VISION_FilterAngle(
        &target_pitch_filter, sample.target_pitch_deg, 0.1f);
    sample.feedback_yaw_deg = VISION_FilterAngle(
        &feedback_yaw_filter, sample.feedback_yaw_deg, 0.9f);
    sample.feedback_pitch_deg = VISION_FilterAngle(
        &feedback_pitch_filter, sample.feedback_pitch_deg, 0.9f);

    //一次发布完整数据，避免云台任务读到更新了一半的数据
    taskENTER_CRITICAL();
    vision_data = sample;
    taskEXIT_CRITICAL();
}
