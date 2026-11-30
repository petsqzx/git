#ifndef VISION_LINK_H
#define VISION_LINK_H

#include "vision_protocol.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct
{
    float value_deg;  //上次滤波结果
    bool initialized; //是否收到首个有效角度
} VISION_AngleFilter_t;

extern VISION_PROTOCOL_Data_t vision_data; //视觉接收快照，由接收模块更新

/**
 * @brief 初始化视觉解析器并开启 USART3 循环 DMA 接收
 * @return 接收链路启动成功返回 true
 */
bool VISION_LinkInit(void);

/**
 * @brief 读取本轮已缓存的串口数据，收到完整新帧时更新视觉快照
 * @note 由数据任务在初始化成功后轮询调用
 */
void VISION_LinkPoll(void);

#ifdef __cplusplus
}
#endif

#endif /* VISION_LINK_H */
