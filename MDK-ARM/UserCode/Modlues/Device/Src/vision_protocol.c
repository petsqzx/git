#include "vision_protocol.h"
#include <float.h>
#include <string.h>

/* ======================== 内部参数 ======================== */

#define VISION_PROTOCOL_SOF                 0xA5U
#define VISION_PROTOCOL_CMD_AIM             0x0200U
#define VISION_PROTOCOL_HEADER_SIZE         7U          //载荷前的头部长度，单位字节：帧头 1 + 长度 2 + 序号 1 + CRC8 1 + 命令号 2
#define VISION_PROTOCOL_CRC_SIZE            2U          //帧尾 CRC16 长度，单位字节；低字节在前
#define VISION_PROTOCOL_PACK_PAYLOAD_SIZE   22U         //合包载荷长度，单位字节：5 个 float32 + 2 个开火字段，不含对齐填充

#if FLT_RADIX != 2 || FLT_MANT_DIG != 24 || FLT_MAX_EXP != 128
#error "VISION_PROTOCOL requires IEEE 754 binary32 float"
#endif

typedef char VISION_PROTOCOL_FloatSizeCheck_t[(sizeof(float) == 4U) ? 1 : -1];

/* ======================== 内部函数 ======================== */

/** @brief 解码小端 uint16，避免未对齐访问 */
static uint16_t VISION_PROTOCOL_ReadU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

/** @brief 原样读取小端 float32，包括 NaN 和 Inf 位模式 */
static void VISION_PROTOCOL_ReadFloat(const uint8_t *data, float *value)
{
    uint32_t bits = (uint32_t)data[0] |
                    ((uint32_t)data[1] << 8U) |
                    ((uint32_t)data[2] << 16U) |
                    ((uint32_t)data[3] << 24U);

    memcpy(value, &bits, sizeof(*value));
}

/** @brief RoboMaster CRC8，初值 FF，反射多项式 8C，无最终异或 */
static uint8_t VISION_PROTOCOL_Crc8(const uint8_t *data, uint16_t size)
{
    uint8_t crc = 0xFFU;

    for (uint16_t index = 0U; index < size; index++)
    {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = (uint8_t)((crc >> 1U) ^ ((crc & 1U) != 0U ? 0x8CU : 0U));
        }
    }
    return crc;
}

/** @brief RoboMaster CRC16，初值 FFFF，反射多项式 8408，无最终异或 */
static uint16_t VISION_PROTOCOL_Crc16(const uint8_t *data, uint16_t size)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t index = 0U; index < size; index++)
    {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = (uint16_t)((crc >> 1U) ^ ((crc & 1U) != 0U ? 0x8408U : 0U));
        }
    }
    return crc;
}

/** @brief 移除缓冲区前部字节，保留后续可能的帧头 */
static void VISION_PROTOCOL_Remove(VISION_PROTOCOL_Parser_t *parser, uint16_t size)
{
    parser->buffered_size = (uint16_t)(parser->buffered_size - size);
    memmove(parser->buffer, &parser->buffer[size], parser->buffered_size);
}

/** @brief 将通过校验的载荷直接写入接收结果，不进行单位或符号转换 */
static void VISION_PROTOCOL_Decode(VISION_PROTOCOL_Parser_t *parser)
{
    const uint8_t *payload = &parser->buffer[VISION_PROTOCOL_HEADER_SIZE];
    VISION_PROTOCOL_Data_t *data = &parser->data;

    VISION_PROTOCOL_ReadFloat(&payload[0], &data->target_yaw_deg);
    VISION_PROTOCOL_ReadFloat(&payload[4], &data->target_pitch_deg);
    VISION_PROTOCOL_ReadFloat(&payload[8], &data->aim_valid);
    data->fire_valid = payload[12];
    data->fire_trigger = payload[13];
    VISION_PROTOCOL_ReadFloat(&payload[14], &data->feedback_yaw_deg);
    VISION_PROTOCOL_ReadFloat(&payload[18], &data->feedback_pitch_deg);
}

/** @brief 尝试解析缓冲区，损坏帧逐字节滑动重新同步 */
static size_t VISION_PROTOCOL_Process(VISION_PROTOCOL_Parser_t *parser)
{
    size_t decoded_count = 0U;

    while (parser->buffered_size != 0U)
    {
        if (parser->buffer[0] != VISION_PROTOCOL_SOF)
        {
            VISION_PROTOCOL_Remove(parser, 1U);
            continue;
        }
        if (parser->buffered_size < 5U) break;

        if (VISION_PROTOCOL_Crc8(parser->buffer, 4U) != parser->buffer[4])
        {
            VISION_PROTOCOL_Remove(parser, 1U);
            continue;
        }

        uint16_t payload_size = VISION_PROTOCOL_ReadU16(&parser->buffer[1]);
        if (payload_size != VISION_PROTOCOL_PACK_PAYLOAD_SIZE)
        {
            VISION_PROTOCOL_Remove(parser, 1U);
            continue;
        }
        if (parser->buffered_size < VISION_PROTOCOL_HEADER_SIZE) break;

        uint16_t command_id = VISION_PROTOCOL_ReadU16(&parser->buffer[5]);
        if (command_id != VISION_PROTOCOL_CMD_AIM)
        {
            VISION_PROTOCOL_Remove(parser, 1U);
            continue;
        }

        uint16_t frame_size = (uint16_t)(VISION_PROTOCOL_HEADER_SIZE + payload_size +
                                         VISION_PROTOCOL_CRC_SIZE);
        if (parser->buffered_size < frame_size) break;

        if (VISION_PROTOCOL_Crc16(parser->buffer, (uint16_t)(frame_size - 2U)) !=
            VISION_PROTOCOL_ReadU16(&parser->buffer[frame_size - 2U]))
        {
            VISION_PROTOCOL_Remove(parser, 1U);
            continue;
        }

        VISION_PROTOCOL_Decode(parser);
        VISION_PROTOCOL_Remove(parser, frame_size);
        decoded_count++;
    }
    return decoded_count;
}

/* ======================== 公开函数 ======================== */

/** @brief 初始化解析状态和接收结果 */
void VISION_PROTOCOL_Init(VISION_PROTOCOL_Parser_t *parser,
                          const void *reserved_callback,
                          void *reserved_context)
{
    if (parser == NULL) return;

    memset(parser, 0, sizeof(*parser));
    (void)reserved_callback;
    (void)reserved_context;
}

/** @brief 保留调用接口，与副本一致，不按时间清除残帧 */
void VISION_PROTOCOL_CheckTimeout(VISION_PROTOCOL_Parser_t *parser, uint32_t now_ms)
{
    (void)parser;
    (void)now_ms;
}

/** @brief 按字节推进解析器，每次输入可包含任意数量的帧 */
size_t VISION_PROTOCOL_Feed(VISION_PROTOCOL_Parser_t *parser,
                            const uint8_t *data, size_t size, uint32_t now_ms)
{
    size_t decoded_count = 0U;

    if (parser == NULL || (data == NULL && size != 0U)) return 0U;

    (void)now_ms;
    for (size_t index = 0U; index < size; index++)
    {
        //正常解析最多保留 30 字节；额外检查避免缓冲区越界
        if (parser->buffered_size >= VISION_PROTOCOL_MAX_FRAME_SIZE)
        {
            VISION_PROTOCOL_Remove(parser, 1U);
        }
        parser->buffer[parser->buffered_size++] = data[index];
        decoded_count += VISION_PROTOCOL_Process(parser);
    }
    return decoded_count;
}

/** @brief 返回最近一次合包数据，与副本一致，不按时间失效 */
bool VISION_PROTOCOL_GetData(const VISION_PROTOCOL_Parser_t *parser,
                            uint32_t now_ms, VISION_PROTOCOL_Data_t *data)
{
    (void)now_ms;

    if (parser == NULL || data == NULL) return false;

    *data = parser->data;
    return true;
}
