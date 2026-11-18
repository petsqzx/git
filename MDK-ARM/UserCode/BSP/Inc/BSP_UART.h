#ifndef BSP_UART_H
#define BSP_UART_H
#include "usart.h"

#define UART_MAX_NUM 4
#define UART_RX_DMA_SIZE 384
#define UART_RX_BUF_SIZE 384
#define UART_TX_BUF_SIZE 384

/* =============================== DMA串口收发 =============================== */
typedef struct
{
    UART_HandleTypeDef *huart;

    uint8_t rx_dma[UART_RX_DMA_SIZE]; // DMA接收缓冲区
    volatile uint16_t rx_pos;         // 上次搬走的位置,范围[0, UART_RX_DMA_SIZE]，不取模

    uint8_t rx_buf[UART_RX_BUF_SIZE]; // 软件接收缓冲区
    volatile uint16_t rx_head;        // 中断侧写
    volatile uint16_t rx_tail;        // 任务侧读

    uint8_t tx_buf[UART_TX_BUF_SIZE]; // 软件发送缓冲区
    volatile uint16_t tx_busy;        // 发送忙标志
} Uart_t;

Uart_t *Uart_Get(UART_HandleTypeDef *huart);
void Uart_Init_DMA(UART_HandleTypeDef *huart);
int Uart_Send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len);
uint16_t Uart_Available(UART_HandleTypeDef *huart);
uint16_t Uart_Read(UART_HandleTypeDef *huart, uint8_t *buf, uint16_t len);
uint16_t Uart_Peek(UART_HandleTypeDef *huart, uint16_t offset, uint8_t *buf, uint16_t len);
void Uart_Discard(UART_HandleTypeDef *huart, uint16_t len);

/* =============================== 固定帧头帧尾接收（无 CRC） =============================== */

#define UART_FRAME_BUF_SIZE 128 // 单帧最大长度(含帧头、CRC、帧尾)
#define UART_FRAME_PAT_MAX 4    // 帧头/帧尾最多字节数
#define UART_FRAME_TIMEOUT 20   // 半帧超时(ms)：进帧后超过该时间没有新字节就复位
#define UART_FRAME_CRC_LEN 2U   // CRC16 字段长度
typedef struct
{
    // 配置选项
    UART_HandleTypeDef *huart;        // 串口(调用前先 Uart_Init)
    uint8_t head[UART_FRAME_PAT_MAX]; // 帧头
    uint8_t tail[UART_FRAME_PAT_MAX]; // 帧尾
    uint8_t head_len;                 // 帧头字节数
    uint8_t tail_len;                 // 帧尾字节数
    uint16_t timeout_ms;              // 半帧超时(ms)，Init 后可按需改
    // 状态变量
    uint16_t idx;                    // 0 = 还没进帧；否则为已收帧长(含帧头帧尾)
    uint8_t win[UART_FRAME_PAT_MAX]; // 匹配窗口：找帧头时装帧头，收帧时装帧尾
    uint8_t fill;                    // 窗口已填充字节数
    uint32_t last_tick;              // 最近收到字节的时刻
    uint32_t frame_cnt;              // 成功帧计数(调试用)
    uint32_t drop_cnt;               // 丢弃帧计数(超时/超长，调试用)
} Uart_HeadTailRx_t;

void Uart_HeadTailRx_Init(Uart_HeadTailRx_t *rx, UART_HandleTypeDef *huart,
                          const uint8_t *header, uint8_t head_len,
                          const uint8_t *tail, uint8_t tail_len);
uint16_t Uart_HeadTailRx_Poll(Uart_HeadTailRx_t *rx, uint8_t *buf);

/* =============================== 固定帧头 + 固定帧长 + 帧尾 CRC 接收 =============================== */
/* 帧格式：帧头 + 数据 + CRC16(低字节在前)，CRC 覆盖帧头至 CRC 前的全部字节 */
typedef enum
{
    UART_CRC_CCITT = 0,      // 初值 0x0000，LSB-first
    UART_CRC_CCITT_FALSE,    // 初值 0xFFFF，MSB-first
    UART_CRC_MODBUS,         // 初值 0xFFFF，反射多项式 0xA001
    UART_CRC_SUM,            // 字节累加和
    UART_CRC_CCITT_REFLECTED // 初值 0xFFFF，反射多项式 0x8408（DJI CRC16）
} Uart_CrcType;
typedef struct
{
    // 配置选项
    UART_HandleTypeDef *huart;
    uint8_t head[UART_FRAME_PAT_MAX]; // 帧头
    uint8_t head_len;                 // 帧头字节数
    uint16_t frame_len;               // 固定帧长(含帧头和 CRC)
    uint16_t timeout_ms;              // 半帧超时(ms)
    // 状态变量
    uint16_t idx;                    // 0 = 还没进帧；否则为已收帧长
    uint8_t win[UART_FRAME_PAT_MAX]; // 找帧头时的匹配窗口
    uint8_t fill;                    // 窗口已填充字节数
    uint32_t last_tick;              // 最近收到字节的时刻
    uint32_t frame_cnt;              // CRC 校验通过的帧数
    uint32_t drop_cnt;               // 超时丢弃次数
    uint32_t crc_err_cnt;            // CRC 校验失败或类型非法的次数
} Uart_HeadTailCrcRx_t;

void Uart_HeadTailCrcRx_Init(Uart_HeadTailCrcRx_t *rx, UART_HandleTypeDef *huart,
                             const uint8_t *header, uint8_t head_len,
                             uint16_t frame_len);
/* 返回 0 表示无完整帧或 CRC 校验失败 */
uint16_t Uart_HeadTailCrcRx_Poll(Uart_HeadTailCrcRx_t *rx, uint8_t *buf,
                                 Uart_CrcType crc_type);

/* =============================== VOFA发送 =============================== */
uint8_t Vofa_Printf(UART_HandleTypeDef *huart, const char *format, ...);
int8_t Vofa_SendFloat(UART_HandleTypeDef *huart, float data[], uint16_t data_num);

#endif
