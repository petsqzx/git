// 个人文件
#include "BSP_UART.h"

#include "BSP_Math.h"

// 提供文件
#include "stdio.h"
#include "string.h"
#include "stdarg.h"

/*
Author: ZQH
内容：串口DMA收发模块
1. Uart_Init()		初始化串口模块，启动DMA接收
2. Uart_Send()		向串口发送数据
3. Uart_Available()	获取串口接收缓冲区中可读取的字节数
4. Uart_Read()		从串口接收缓冲区读取数据

5. Vofa_Printf()	格式化字符串发送
6. Vofa_SendFloat()	发送浮点数组

7. Uart_HeadTailRx_Init()	初始化固定帧头帧尾接收(一个串口一个实例)
8. Uart_HeadTailRx_Poll()	轮询组帧，返回整帧长度并写入 buf；0 = 没有完整帧
9. Uart_HeadTailCrcRx_Init()	初始化固定帧头+固定帧长+帧尾CRC接收
10. Uart_HeadTailCrcRx_Poll()	轮询固定长度帧并校验CRC；0 = 无完整帧或校验失败
*/

/*
说明：
初始化：Uart_Init(&huart);
收整帧：Uart_HeadTailRx_Init() 一次 + Uart_HeadTailRx_Poll() 每周期一次
收CRC帧：Uart_HeadTailCrcRx_Init() 一次 + Uart_HeadTailCrcRx_Poll(..., UART_CRC_CCITT_FALSE) 每周期一次
收裸字节：Uart_Available() + Uart_Read()；
发送：Uart_Send()；
调试：Vofa_Printf()/Vofa_SendFloat()
*/

/* =============================== 串口初始化 =============================== */

/*串口模块*/
Uart_t uarts[UART_MAX_NUM];

#define BSP_UART_VISION_RX_DMA_SIZE 128U //USART3 与副本保持相同接收长度

/** @brief 启动接收，USART3 使用普通 DMA 并关闭半传输中断 */
static HAL_StatusTypeDef BSP_UART_StartReceive(Uart_t *uart)
{
    uint16_t size = uart->huart->Instance == USART3
                    ? BSP_UART_VISION_RX_DMA_SIZE : UART_RX_DMA_SIZE;
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(uart->huart,
                                                          uart->rx_dma, size);

    if (status == HAL_OK && uart->huart->Instance == USART3)
    {
        __HAL_DMA_DISABLE_IT(uart->huart->hdmarx, DMA_IT_HT);
    }
    return status;
}


/**
 * @brief 获取串口结构体指针
 * @param huart 串口句柄
 * @return 串口结构体指针，若未找到则返回NULL
 */
Uart_t *Uart_Get(UART_HandleTypeDef *huart)
{
	uint32_t i;
	for (i = 0; i < UART_MAX_NUM; i++)
	{
		if (uarts[i].huart == huart)
			return &uarts[i];
	}
	return NULL;
}

/**
 * @brief 初始化串口模块
 * @param huart 串口句柄
 */
void Uart_Init_DMA(UART_HandleTypeDef *huart)
{
	Uart_t *u = Uart_Get(huart);
	uint32_t i;
	// 新串口填入
	if (u == NULL)
	{
		for (i = 0; i < UART_MAX_NUM; i++)
		{
			if (uarts[i].huart == NULL)
			{
				u = &uarts[i];
				memset(u, 0, sizeof(*u));
				u->huart = huart;
				break;
			}
		}
	}
	// 启动DMA接收
	if (u != NULL)
	{
		(void)BSP_UART_StartReceive(u);
	}
}

/* =============================== 串口发送 =============================== */

/**
 * @brief 向串口发送数据
 * @param huart 串口句柄
 * @param data 要发送的数据
 * @param len 要发送的字节数
 * @return 0表示成功，-1表示失败
 */
int Uart_Send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len)
{
	Uart_t *u = Uart_Get(huart);
	if (u == NULL || data == NULL || len == 0 || len > UART_TX_BUF_SIZE)
		return -1;
	if (u->tx_busy)
		return -1;
	u->tx_busy = 1;

	memcpy(u->tx_buf, data, len);
	if (HAL_UART_Transmit_DMA(huart, u->tx_buf, len) != HAL_OK)
	{
		u->tx_busy = 0;
		return -1;
	}
	return 0;
}

/**
 * @brief UART发送完成回调函数
 * @param huart 串口句柄
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	Uart_t *u = Uart_Get(huart);
	if (u != NULL)
		u->tx_busy = 0;
}

/* =============================== 串口接收 =============================== */

/**
 * @brief 获取串口接收缓冲区中可读取的字节数
 * @param huart 串口句柄
 * @return 可读取的字节数
 */
uint16_t Uart_Available(UART_HandleTypeDef *huart)
{
	Uart_t *u = Uart_Get(huart);
	if (u == NULL)
		return 0;
	// 返回可读取字节数
	return (uint16_t)((u->rx_head - u->rx_tail + UART_RX_BUF_SIZE) % UART_RX_BUF_SIZE);
}

/**
 * @brief 从串口接收缓冲区读取数据
 * @param huart 串口句柄
 * @param buf 接收缓冲区
 * @param len 要读取的字节数
 * @return 实际读取的字节数
 */
uint16_t Uart_Read(UART_HandleTypeDef *huart, uint8_t *buf, uint16_t len)
{
	Uart_t *u = Uart_Get(huart);
	uint16_t n = 0;

	if (u == 0 || buf == NULL)
		return 0;
	while (n < len && u->rx_tail != u->rx_head)
	{
		buf[n] = u->rx_buf[u->rx_tail];
		n++;
		u->rx_tail = (uint16_t)((u->rx_tail + 1) % UART_RX_BUF_SIZE);
	}
	return n;
}

/**
 * @brief 从串口接收缓冲区预览数据，不移动读指针
 * @param huart 串口句柄
 * @param offset 偏移量，从当前读指针开始计算
 * @param buf 接收缓冲区
 * @param len 要预览的字节数
 */
uint16_t Uart_Peek(UART_HandleTypeDef *huart, uint16_t offset, uint8_t *buf, uint16_t len)
{
	Uart_t *u = Uart_Get(huart);
	uint16_t available;
	uint16_t n = 0;
	if (u == NULL || buf == NULL)
		return 0;
	available = Uart_Available(huart);
	if (offset >= available)
		return 0;
	if (len > available - offset)
		len = available - offset;
	while (n < len)
	{
		buf[n] = u->rx_buf[(u->rx_tail + offset + n) % UART_RX_BUF_SIZE];
		n++;
	}
	return n;
}

/**
 * @brief 丢弃串口接收缓冲区中的数据，推进读指针
 * @param huart 串口句柄
 * @param len 要丢弃的字节数
 */
void Uart_Discard(UART_HandleTypeDef *huart, uint16_t len)
{
	Uart_t *u = Uart_Get(huart);
	uint16_t available;
	if (u == NULL)
		return;
	available = Uart_Available(huart);
	if (len > available)
		len = available;
	u->rx_tail = (uint16_t)((u->rx_tail + len) % UART_RX_BUF_SIZE);
}

/**
 * @brief 向串口接收缓冲区推送数据
 * @param u 串口结构体指针
 * @param data 要推送的数据
 * @param len 要推送的字节数
 */
static void Uart_RxPush(Uart_t *u, const uint8_t *data, uint16_t len)
{
	while (len > 0)
	{
		u->rx_buf[u->rx_head] = *data;
		data++;
		len--;
		u->rx_head = (uint16_t)((u->rx_head + 1) % UART_RX_BUF_SIZE);
	}
}

/**
 * @brief UART接收事件回调函数
 * @param huart 串口句柄
 * @param Size 接收到的数据长度
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	Uart_t *u = Uart_Get(huart);
    if (u == NULL) return;

    if (huart->Instance == USART3)
    {
        //普通 DMA 每次从缓冲区起点接收，Size 是本次长度，不作位置差分
        if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;
        if (Size > BSP_UART_VISION_RX_DMA_SIZE) Size = BSP_UART_VISION_RX_DMA_SIZE;
        Uart_RxPush(u, u->rx_dma, Size);
        u->rx_pos = 0U;
        (void)BSP_UART_StartReceive(u);
        return;
    }

	if (Size == u->rx_pos)
		return;
	if (Size > u->rx_pos)
	{
		Uart_RxPush(u, &u->rx_dma[u->rx_pos], Size - u->rx_pos);
	}
	else
	{
		Uart_RxPush(u, &u->rx_dma[u->rx_pos], UART_RX_DMA_SIZE - u->rx_pos);
		Uart_RxPush(u, u->rx_dma, Size);
	}
	u->rx_pos = Size;
}

/* =============================== 固定帧头帧尾接收 =============================== */

/**
 * @brief 初始化固定帧头帧尾接收上下文
 * @param rx 接收上下文指针
 * @param huart 串口句柄
 * @param header 帧头
 * @param head_len 帧头长度
 * @param tail 帧尾
 * @param tail_len 帧尾长度
 */
void Uart_HeadTailRx_Init(Uart_HeadTailRx_t *rx, UART_HandleTypeDef *huart,
						  const uint8_t *header, uint8_t head_len,
						  const uint8_t *tail, uint8_t tail_len)
{
	uint8_t head_tmp[UART_FRAME_PAT_MAX];
	uint8_t tail_tmp[UART_FRAME_PAT_MAX];

	if (rx == NULL)
		return;
	if (huart == NULL || header == NULL || tail == NULL ||
		head_len == 0U || head_len > UART_FRAME_PAT_MAX ||
		tail_len == 0U || tail_len > UART_FRAME_PAT_MAX ||
		(uint16_t)head_len + tail_len > UART_FRAME_BUF_SIZE)
	{
		memset(rx, 0, sizeof(*rx)); // 参数不合法：清空，Poll 会直接返回 0
		return;
	}
	// 先拷到局部数组：header/tail 允许就指向 rx 自己的成员
	memcpy(head_tmp, header, head_len);
	memcpy(tail_tmp, tail, tail_len);

	memset(rx, 0, sizeof(*rx));
	rx->huart = huart;
	rx->head_len = head_len;
	rx->tail_len = tail_len;
	memcpy(rx->head, head_tmp, head_len);
	memcpy(rx->tail, tail_tmp, tail_len);
	rx->timeout_ms = UART_FRAME_TIMEOUT;
	rx->last_tick = HAL_GetTick();
}

/**
 * @brief 轮询固定帧头帧尾接收上下文，尝试从串口接收缓冲区读取完整帧
 * @param rx 接收上下文指针
 * @param buf 接收缓冲区，必须大于等于 UART_FRAME_BUF_SIZE
 * @return 成功接收到完整帧时返回帧长度(含帧头帧尾)，否则返回 0
 */
uint16_t Uart_HeadTailRx_Poll(Uart_HeadTailRx_t *rx, uint8_t *buf)
{
	uint8_t b;
	uint8_t i;
	uint8_t got = 0U;
	uint8_t pat_len;
	const uint8_t *pat;

	if (rx == NULL || buf == NULL || rx->huart == NULL ||
		rx->head_len == 0U || rx->tail_len == 0U)
		return 0U;

	// 半帧超时：进了帧但长时间没有新字节，丢掉重新找帧头
	if (rx->idx != 0U && (HAL_GetTick() - rx->last_tick) > rx->timeout_ms)
	{
		rx->idx = 0U;
		rx->fill = 0U;
		rx->drop_cnt++;
	}
	// 逐字节处理，字节来源是 BSP 的软件接收缓冲区
	while (Uart_Read(rx->huart, &b, 1U) == 1U)
	{
		got = 1U;
		if (rx->idx == 0U) // 找帧头
		{
			pat = rx->head;
			pat_len = rx->head_len;
		}
		else if (rx->idx < UART_FRAME_BUF_SIZE) // 收帧中
		{
			pat = rx->tail;
			pat_len = rx->tail_len;
			buf[rx->idx++] = b; // 数据、帧尾统一进 buf
		}
		else // 超长：丢帧重新找帧头
		{
			rx->idx = 0U;
			rx->fill = 0U;
			rx->drop_cnt++;
			continue;
		}
		// 移位窗口保存最近 pat_len 个字节，凑满再比对(先比末字节，不中就跳过整串比较)
		for (i = 0U; i + 1U < pat_len; i++)
			rx->win[i] = rx->win[i + 1U];
		rx->win[pat_len - 1U] = b;
		if (rx->fill < pat_len)
			rx->fill++;

		if (rx->fill >= pat_len && b == pat[pat_len - 1U] &&
			memcmp(rx->win, pat, pat_len) == 0)
		{
			if (rx->idx == 0U) // 命中帧头：帧头进 buf，进入收帧状态
			{
				memcpy(buf, rx->win, rx->head_len);
				rx->idx = rx->head_len;
				rx->fill = 0U; // 窗口改用于帧尾
			}
			else // 命中帧尾：整帧完成
			{
				uint16_t len = rx->idx;

				rx->idx = 0U;
				rx->fill = 0U;
				rx->frame_cnt++;
				rx->last_tick = HAL_GetTick();
				return len;
			}
		}
	}
	if (got != 0U)
		rx->last_tick = HAL_GetTick(); // 一个周期只读一次时间
	return 0U;
}

/* =============================== 固定帧头 + 固定帧长 + 帧尾 CRC 接收 =============================== */

/**
 * @brief 按指定 CRC 类型计算校验值
 * @param data 数据缓冲区
 * @param len 数据长度
 * @param type CRC 类型
 * @param crc 计算得到的校验值
 * @return 1 表示类型有效并计算成功，0 表示类型无效
 */
static uint8_t Uart_Crc16Calc(uint8_t *data, uint16_t len,
							  Uart_CrcType type, uint16_t *crc)
{
	if (crc == NULL)
		return 0U;

	switch (type)
	{
	case UART_CRC_CCITT:
		*crc = CRC16_CCITT_Table(data, len);
		break;
	case UART_CRC_CCITT_FALSE:
		*crc = CRC16_CCITT_FALSE(data, len);
		break;
	case UART_CRC_MODBUS:
		*crc = CRC16_MODBUS_Table(data, len);
		break;
	case UART_CRC_SUM:
		*crc = CRC16_SUM(data, len);
		break;
	case UART_CRC_CCITT_REFLECTED:
		*crc = crc16_DJI_ccitt(data, len);
		break;
	default:
		return 0U;
	}
	return 1U;
}

/**
 * @brief 初始化固定帧头+固定帧长+帧尾CRC接收上下文
 * @param rx 接收上下文指针
 * @param huart 串口句柄
 * @param header 帧头
 * @param head_len 帧头长度
 * @param frame_len 固定帧长(含帧头和 CRC)
 */
void Uart_HeadTailCrcRx_Init(Uart_HeadTailCrcRx_t *rx, UART_HandleTypeDef *huart,
							 const uint8_t *header, uint8_t head_len,
							 uint16_t frame_len)
{
	uint8_t head_tmp[UART_FRAME_PAT_MAX];

	if (rx == NULL)
		return;

	if (huart == NULL || header == NULL ||
		head_len == 0U || head_len > UART_FRAME_PAT_MAX ||
		frame_len < (uint16_t)head_len + 1U + UART_FRAME_CRC_LEN ||
		frame_len > UART_FRAME_BUF_SIZE)
	{
		memset(rx, 0, sizeof(*rx));
		return;
	}

	// 先保存帧头，允许 header 指向 rx->head
	memcpy(head_tmp, header, head_len);

	memset(rx, 0, sizeof(*rx));
	rx->huart = huart;
	rx->head_len = head_len;
	rx->frame_len = frame_len;
	memcpy(rx->head, head_tmp, head_len);
	rx->timeout_ms = UART_FRAME_TIMEOUT;
	rx->last_tick = HAL_GetTick();
}

/**
 * @brief 轮询固定帧头+固定帧长+帧尾CRC接收，校验通过后返回整帧长度
 * @param rx 接收上下文指针
 * @param buf 接收缓冲区，必须大于等于 UART_FRAME_BUF_SIZE
 * @param crc_type CRC 类型
 * @return 校验通过时返回整帧长度(含帧头和 CRC)，否则返回 0
 */
uint16_t Uart_HeadTailCrcRx_Poll(Uart_HeadTailCrcRx_t *rx, uint8_t *buf,
								 Uart_CrcType crc_type)
{
	uint8_t b;
	uint8_t i;
	uint8_t got = 0U;
	uint16_t crc_pos;
	uint16_t crc_rx;
	uint16_t crc_calc;

	if (rx == NULL || buf == NULL || rx->huart == NULL ||
		rx->head_len == 0U || rx->frame_len == 0U)
		return 0U;

	// 半帧超时：进了帧但长时间没有新字节，丢掉重新找帧头
	if (rx->idx != 0U && (HAL_GetTick() - rx->last_tick) > rx->timeout_ms)
	{
		rx->idx = 0U;
		rx->fill = 0U;
		rx->drop_cnt++;
	}

	// 逐字节处理，字节来源是 BSP 的软件接收缓冲区
	while (Uart_Read(rx->huart, &b, 1U) == 1U)
	{
		got = 1U;
		if (rx->idx == 0U) // 找帧头
		{
			for (i = 0U; i + 1U < rx->head_len; i++)
				rx->win[i] = rx->win[i + 1U];
			rx->win[rx->head_len - 1U] = b;
			if (rx->fill < rx->head_len)
				rx->fill++;

			if (rx->fill >= rx->head_len &&
				b == rx->head[rx->head_len - 1U] &&
				memcmp(rx->win, rx->head, rx->head_len) == 0)
			{
				memcpy(buf, rx->win, rx->head_len);
				rx->idx = rx->head_len;
				rx->fill = 0U;
			}
		}
		else // 收固定长度帧
		{
			buf[rx->idx++] = b;
			if (rx->idx >= rx->frame_len)
			{
				uint16_t len = rx->frame_len;

				crc_pos = (uint16_t)(len - UART_FRAME_CRC_LEN);
				crc_rx = (uint16_t)buf[crc_pos] |
						 ((uint16_t)buf[crc_pos + 1U] << 8);

				rx->idx = 0U;
				rx->fill = 0U;

				if (Uart_Crc16Calc(buf, crc_pos, crc_type, &crc_calc) != 0U &&
					crc_rx == crc_calc)
				{
					rx->frame_cnt++;
					rx->last_tick = HAL_GetTick();
					return len;
				}

				rx->crc_err_cnt++;
			}
		}
	}

	if (got != 0U)
		rx->last_tick = HAL_GetTick(); // 一个周期只读一次时间
	return 0U;
}

/* =============================== 串口错误处理 =============================== */

/**
 * @brief UART错误回调函数
 * @param huart 串口句柄
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	Uart_t *u = Uart_Get(huart);
	if (u == NULL)
		return;
	// TX的DMA出错，TxCplt不会调用，需要手动释放标志位
	if ((huart->ErrorCode & HAL_UART_ERROR_DMA) != 0U)
		u->tx_busy = 0;
	// 重新启动DMA接收
    if (huart->Instance == USART3)
    {
        if (HAL_UART_AbortReceive(huart) != HAL_OK) return;
    }
	__HAL_UART_CLEAR_OREFLAG(huart);
	huart->ErrorCode = HAL_UART_ERROR_NONE;
	u->rx_pos = 0;
	(void)BSP_UART_StartReceive(u);
}

/* =============================== VOFA+ 发送 =============================== */

/**
 * @brief 格式化字符串发送
 * @param huart 串口句柄
 * @param format 格式化字符串
 * @param ... 可变参数
 * @return 0表示成功，1表示串口忙，2表示缓冲区不足
 */
uint8_t Vofa_Printf(UART_HandleTypeDef *huart, const char *format, ...)
{
	Uart_t *u = Uart_Get(huart);
	if (u == NULL || u->tx_busy)
		return 1;

	// 格式化字符串
	va_list args;
	va_start(args, format);
	int len = vsnprintf((char *)u->tx_buf, sizeof(u->tx_buf), format, args);
	va_end(args);

	// 检查长度是否超出缓冲区
	if (len <= 0 || (uint32_t)len >= UART_TX_BUF_SIZE)
		return 2;

	// 设置忙标志
	u->tx_busy = 1;
	HAL_UART_Transmit_DMA(huart, u->tx_buf, (uint16_t)len);
	return 0;
}

/**
 * @brief 发送浮点数组，数据包尾部添加特定标志
 * @param huart 串口句柄
 * @param data 浮点数组
 * @param data_num 浮点数组长度
 * @return 0表示成功，1表示串口忙，-1表示数据长度超出缓冲区
 */
static const unsigned char JUSTFLOAT_TAIL[4] = {0x00, 0x00, 0x80, 0x7f};
int8_t Vofa_SendFloat(UART_HandleTypeDef *huart, float data[], uint16_t data_num)
{
	Uart_t *u = Uart_Get(huart);
	// 检查是否正在发送
	if (u == NULL || u->tx_busy)
		return 1;

	uint16_t data_len = data_num * 4;  // float数组数据长度
	uint16_t total_len = data_len + 4; // 总长度，包含帧尾
	if (total_len > UART_TX_BUF_SIZE)
		return -1;

	// 构建数据包
	memcpy(u->tx_buf, data, data_len);
	memcpy(u->tx_buf + data_len, JUSTFLOAT_TAIL, 4);
	u->tx_busy = 1;
	HAL_UART_Transmit_DMA(huart, u->tx_buf, total_len);
	return 0;
}
