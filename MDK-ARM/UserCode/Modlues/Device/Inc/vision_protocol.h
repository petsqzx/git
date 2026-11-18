#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* ======================== 可配置参数 ======================== */

#define VISION_PROTOCOL_MAX_FRAME_SIZE 31U //7 字节头 + 22 字节载荷 + 2 字节 CRC

/* ======================== 数据结构 ======================== */

/** @brief 最近一次合包数据；角度保留旧字段名，数值不转换单位或符号 */
typedef struct
{
    float target_yaw_deg;          //副本 vx 原始值
    float target_pitch_deg;        //副本 vy 原始值
    float aim_valid;               //副本 w 原始值
    uint8_t fire_valid;            //开火许可原始字节
    uint8_t fire_trigger;          //开火触发原始字节
    float feedback_yaw_deg;        //副本 feedback_yaw 原始值
    float feedback_pitch_deg;      //副本 feedback_pitch 原始值
} VISION_PROTOCOL_Data_t;

/** @brief 字节流解析状态，同一实例须在同一执行上下文中访问 */
typedef struct
{
    uint8_t buffer[VISION_PROTOCOL_MAX_FRAME_SIZE]; //待解析字节
    uint16_t buffered_size;                        //当前缓存长度
    VISION_PROTOCOL_Data_t data;                   //最近一次接收结果
} VISION_PROTOCOL_Parser_t;

/* ======================== 函数声明 ======================== */

/**
 * @brief 清空解析状态和接收结果
 * @note 保留三个实参的调用形式；后两个参数必须传 NULL，不再支持回调
 */
void VISION_PROTOCOL_Init(VISION_PROTOCOL_Parser_t *parser,
                          const void *reserved_callback, void *reserved_context);

/**
 * @brief 输入字节流，支持拆包、粘包和错误后重新同步
 * @param now_ms 兼容现有调用的参数，当前不使用时间信息
 * @return 本次成功解析的合包数量
 */
size_t VISION_PROTOCOL_Feed(VISION_PROTOCOL_Parser_t *parser,
                           const uint8_t *data, size_t size, uint32_t now_ms);

/** @brief 兼容现有任务的空操作，不按时间清除残帧 */
void VISION_PROTOCOL_CheckTimeout(VISION_PROTOCOL_Parser_t *parser, uint32_t now_ms);

/**
 * @brief 读取最近接收结果，不按时间失效；now_ms 仅用于兼容现有调用
 * @return 参数有效返回 true，aim_valid、fire_valid 为发送端载荷值，不表示本地收包状态
 * @note 通信中断后保留最近数据及许可，重新初始化才清零
 */
bool VISION_PROTOCOL_GetData(const VISION_PROTOCOL_Parser_t *parser,
                            uint32_t now_ms, VISION_PROTOCOL_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif /* VISION_PROTOCOL_H */
