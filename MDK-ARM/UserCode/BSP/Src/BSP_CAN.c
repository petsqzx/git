// 个人文件
#include "BSP_CAN.h"
// 提供文件

// 结构体定义
static FDCAN_Manager can_manager[3] = {{&hfdcan1, 0, 0}, {&hfdcan2, 0, 0}, {&hfdcan3, 0, 0}};

static int8_t BSP_CAN_GetIndex(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1)
        return 0;
    if (hfdcan == &hfdcan2)
        return 1;
    if (hfdcan == &hfdcan3)
        return 2;
    return -1;
}


/* =============================== 配置过滤器与启动 =============================== */

/**
 * @brief 添加标准帧过滤器
 * @param hfdcan FDCAN句柄
 * @param filterindex 过滤器索引
 * @param mode 过滤器模式
 * @param ID1 过滤器ID1
 * @param ID2 过滤器ID2
 * @param FIFO 过滤器FIFO选择
 */
void AddFilter__STD(FDCAN_HandleTypeDef *hfdcan, uint8_t filterindex, uint8_t mode, uint32_t ID1, uint32_t ID2, uint32_t FIFO)
{
	FDCAN_FilterTypeDef Filter = {0};
	Filter.IdType = FDCAN_STANDARD_ID; // 标准帧
	Filter.FilterIndex = filterindex;  // 过滤器0
	Filter.FilterType = mode;
	Filter.FilterConfig = FIFO;				 // 过滤到FIFOx
	Filter.FilterID1 = ID1;					 // 过滤ID
	Filter.FilterID2 = ID2;					 // 掩码ID
	HAL_FDCAN_ConfigFilter(hfdcan, &Filter); // 配置过滤器
	// 记录配置状态
	int i = 0;
	if (hfdcan == &hfdcan1)
		i = 0;
	else if (hfdcan == &hfdcan2)
		i = 1;
	else if (hfdcan == &hfdcan3)
		i = 2;
	can_manager[i].std_filters_configured = 1;
	// 这里不启动FDCAN！
}

/**
 * @brief 添加扩展帧过滤器
 * @param hfdcan FDCAN句柄
 * @param filterindex 过滤器索引
 * @param mode 过滤器模式
 * @param ID1 过滤器ID1
 * @param ID2 过滤器ID2
 * @param FIFO 过滤器FIFO选择
 */
void AddFilter_EXT(FDCAN_HandleTypeDef *hfdcan, uint8_t filterindex, uint8_t mode, uint32_t ID1, uint32_t ID2, uint32_t FIFO)
{
	FDCAN_FilterTypeDef Filter = {0};
	Filter.IdType = FDCAN_EXTENDED_ID;
	Filter.FilterIndex = filterindex; // 使用不同的过滤器索引
	Filter.FilterType = mode;
	Filter.FilterConfig = FIFO;
	Filter.FilterID1 = ID1;
	Filter.FilterID2 = ID2;
	HAL_FDCAN_ConfigFilter(hfdcan, &Filter);
	// 记录配置状态
	int i = 0;
	if (hfdcan == &hfdcan1)
		i = 0;
	else if (hfdcan == &hfdcan2)
		i = 1;
	else if (hfdcan == &hfdcan3)
		i = 2;
	can_manager[i].ext_filters_configured = 1;
	// 这里也不启动FDCAN！
}

/**
 * @brief 启动FDCAN函数，配置全局过滤器并启动FDCAN
 * @details 该函数会根据can_manager数组中的配置情况，自动配置全局过滤器
 */
void FDCAN_Start(void)
{
	for (int i = 0; i < 3; i++)
	{
		if (can_manager[i].hfdcan == NULL)
			continue; // 跳过NULL
		// 配置全局过滤器
		// 拒绝所有远程帧，非匹配帧进入FIFO
		HAL_FDCAN_ConfigGlobalFilter(can_manager[i].hfdcan,
									 FDCAN_REJECT,	// 拒绝非匹配标准帧
									 FDCAN_REJECT,	// 拒绝非匹配扩展帧
									 FDCAN_REJECT,	// 拒绝远程帧
									 FDCAN_REJECT); // 拒绝远程帧
		// 根据配置激活相应中断
		uint32_t interrupt_flags = FDCAN_RECOVERY_IT;

		if (can_manager[i].std_filters_configured)
		{
			interrupt_flags |= FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
		}
		if (can_manager[i].ext_filters_configured)
		{
			interrupt_flags |= FDCAN_IT_RX_FIFO1_NEW_MESSAGE;
		}
		HAL_FDCAN_ActivateNotification(can_manager[i].hfdcan, interrupt_flags, 0);
		// 启动FDCAN（每个fdcan只调用一次）
		HAL_FDCAN_Start(can_manager[i].hfdcan);
	}
}

/**
 * @brief 初始化并启动所有FDCAN
 * @details 该函数会根据can_manager数组中的配置情况，自动配置全局过滤器并启动FDCAN,ID1、ID2都为0x00不过滤
 * @note 在调用此函数前，请确保已经配置了所需的过滤器
 */
HAL_StatusTypeDef BSP_CAN_StartChannel(FDCAN_HandleTypeDef *hfdcan)
{
    int8_t index = BSP_CAN_GetIndex(hfdcan);

    if (index < 0)
        return HAL_ERROR;

    if (can_manager[index].std_filters_configured == 0U)
    {
        AddFilter__STD(hfdcan, 0U, FDCAN_FILTER_MASK, 0x00U, 0x00U, FDCAN_FILTER_TO_RXFIFO0);
    }

#if (BSP_CAN1_ENABLED == 0U)
    if (index == 0)
        return HAL_ERROR;
#endif
#if (BSP_CAN2_ENABLED == 0U)
    if (index == 1)
        return HAL_ERROR;
#endif
#if (BSP_CAN3_ENABLED == 0U)
    if (index == 2)
        return HAL_ERROR;
#endif

    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT) != HAL_OK)
    {
        return HAL_ERROR;
    }

    if (HAL_FDCAN_ActivateNotification(hfdcan,
                                       FDCAN_RECOVERY_IT | FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                       0U) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_FDCAN_Start(hfdcan);
}

HAL_StatusTypeDef BSP_CAN_StartSelected(uint32_t channel_mask)
{
    HAL_StatusTypeDef status = HAL_OK;

#if (BSP_CAN1_ENABLED == 1U)
    if ((channel_mask & BSP_CAN_CHANNEL_1) != 0U)
    {
        AddFilter__STD(&hfdcan1, 0U, FDCAN_FILTER_MASK, 0x00U, 0x00U, FDCAN_FILTER_TO_RXFIFO0);
        status = BSP_CAN_StartChannel(&hfdcan1);
        if (status != HAL_OK)
            return status;
    }
#endif
#if (BSP_CAN2_ENABLED == 1U)
    if ((channel_mask & BSP_CAN_CHANNEL_2) != 0U)
    {
        AddFilter__STD(&hfdcan2, 0U, FDCAN_FILTER_MASK, 0x00U, 0x00U, FDCAN_FILTER_TO_RXFIFO0);
        status = BSP_CAN_StartChannel(&hfdcan2);
        if (status != HAL_OK)
            return status;
    }
#endif
#if (BSP_CAN3_ENABLED == 1U)
    if ((channel_mask & BSP_CAN_CHANNEL_3) != 0U)
    {
        AddFilter__STD(&hfdcan3, 0U, FDCAN_FILTER_MASK, 0x00U, 0x00U, FDCAN_FILTER_TO_RXFIFO0);
        status = BSP_CAN_StartChannel(&hfdcan3);
        if (status != HAL_OK)
            return status;
    }
#endif

    return status;
}

void All_FDCAN_Init_and_Start(void)
{
    (void)BSP_CAN_StartSelected(BSP_CAN_CHANNEL_1 | BSP_CAN_CHANNEL_2 | BSP_CAN_CHANNEL_3);
}
/* =============================== FDCAN发送 =============================== */

/**
 * @brief 获取FDCAN数据长度码（DLC）对应的实际数据长度
 * @param length 实际数据长度（字节）
 * @return 对应的DLC值
 */
static uint32_t FDCAN_GetDLC(uint8_t length)
{
	if (length <= 8)
		return length << 16 >> 16; // 0~8: DLC=0~8
	else if (length <= 12)
		return 9;
	else if (length <= 16)
		return 10;
	else if (length <= 20)
		return 11;
	else if (length <= 24)
		return 12;
	else if (length <= 32)
		return 13;
	else if (length <= 48)
		return 14;
	else
		return 15; // 64字节
}

/**
 * @brief FDCAN经典帧发送函数
 * @param hfdcan FDCAN句柄
 * @param ID 发送数据ID
 * @param TxData 发送数据指针
 * @param length 发送数据长度
 */
void FDCAN_Tx(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TxData, uint32_t length)
{
	if (hfdcan == NULL || TxData == NULL)
		return; // （避免空指针访问）
	FDCAN_TxHeaderTypeDef Tx = {0};
	Tx.IdType = FDCAN_STANDARD_ID;				// 标准帧11位
	Tx.TxFrameType = FDCAN_DATA_FRAME;			// 数据帧
	Tx.BitRateSwitch = FDCAN_BRS_OFF;			// 不使用位速率切换
	Tx.FDFormat = FDCAN_CLASSIC_CAN;			// 经典CAN
	Tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS; // 不使用事件FIFO
	Tx.MessageMarker = 0;
	Tx.ErrorStateIndicator = 0; // classic CAN不使用
	Tx.DataLength = length;		// 数据长度
	Tx.Identifier = ID;			// 发送数据ID

	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx, TxData); // 发送数据
}

/**
 * @brief FDCAN扩展帧发送函数
 * @param hfdcan FDCAN句柄
 * @param ID 发送数据ID
 * @param TxData 发送数据指针
 * @param length 发送数据长度
 */
void FDCAN_ETx(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TxData, uint32_t length)
{
	if (hfdcan == NULL || TxData == NULL)
		return; // 避免空指针访问
	FDCAN_TxHeaderTypeDef Tx = {0};
	Tx.IdType = FDCAN_EXTENDED_ID;				// 扩展帧29位ID
	Tx.TxFrameType = FDCAN_DATA_FRAME;			// 数据帧
	Tx.BitRateSwitch = FDCAN_BRS_OFF;			// 不使用位速率切换
	Tx.FDFormat = FDCAN_CLASSIC_CAN;			// 经典CAN
	Tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS; // 不使用事件FIFO
	Tx.MessageMarker = 0;						// 消息标记
	Tx.ErrorStateIndicator = 0;					// classic CAN不使用
	Tx.DataLength = length;						// 数据长度
	Tx.Identifier = ID;							// 发送数据ID（29位）

	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx, TxData); // 发送数据
}

/**
 * @brief FDCAN_FD模式发送函数
 * @param hfdcan FDCAN句柄
 * @param ID 发送数据ID
 * @param TxData 发送数据指针
 * @param length 发送数据长度
 */
void FDCAN_FD_Tx(FDCAN_HandleTypeDef *hfdcan, uint32_t ID, uint8_t *TxData, uint32_t length)
{
	if (hfdcan == NULL || TxData == NULL)
		return; // （避免空指针访问）
	FDCAN_TxHeaderTypeDef Tx = {0};
	Tx.IdType = FDCAN_STANDARD_ID;				// 标准帧11位
	Tx.TxFrameType = FDCAN_DATA_FRAME;			// 数据帧
	Tx.BitRateSwitch = FDCAN_BRS_ON;			// 使用位速率切换
	Tx.FDFormat = FDCAN_FD_CAN;					// FDCAN
	Tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS; // 不使用事件FIFO
	Tx.MessageMarker = 0;
	Tx.ErrorStateIndicator = 0; // classic CAN不使用
	// 根据数据长度设置FDCAN_DLC
	Tx.DataLength = FDCAN_GetDLC(length); // FDCAN模式数据长度
	Tx.Identifier = ID;					  // 发送数据ID

	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &Tx, TxData); // 发送数据
}

/* =============================== FDCAN错误处理 =============================== */

/**
 * @brief 清除FDCAN错误并尝试恢复
 * @param hfdcan FDCAN句柄
 * @return None
 */
static void FDCAN_ClearErrorAndRecover(FDCAN_HandleTypeDef *hfdcan)
{
	FDCAN_ProtocolStatusTypeDef protocol_status = {0};
	uint32_t error_flags;

	if (hfdcan == NULL)
	{
		return;
	}

	error_flags = hfdcan->Instance->IR & FDCAN_RECOVERY_ERROR_FLAGS;
	if (error_flags != 0U)
	{
		__HAL_FDCAN_CLEAR_FLAG(hfdcan, error_flags);
	}

	(void)HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status);

	hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;

	if ((protocol_status.BusOff != 0U) || (hfdcan->State == HAL_FDCAN_STATE_ERROR))
	{
		if (hfdcan->State == HAL_FDCAN_STATE_BUSY)
		{
			(void)HAL_FDCAN_Stop(hfdcan);
		}

		if (hfdcan->State == HAL_FDCAN_STATE_READY)
		{
			hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;

			if (HAL_FDCAN_Start(hfdcan) == HAL_OK)
			{
				(void)HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_RECOVERY_IT, 0U);
			}
		}
	}
}

/**
 * @brief FDCAN错误回调函数
 * @param hfdcan FDCAN句柄
 * @return None
 */
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
	FDCAN_ClearErrorAndRecover(hfdcan);
}

/**
 * @brief FDCAN错误状态回调函数
 * @param hfdcan FDCAN句柄
 * @param ErrorStatusITs 错误状态中断标志
 * @return None
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
	(void)ErrorStatusITs;
	FDCAN_ClearErrorAndRecover(hfdcan);
}






/** @brief 校验参数并提交标准数据帧，保留旧 FDCAN_Tx 接口供 DJI 使用。 */
HAL_StatusTypeDef BSP_CAN_SendStd(FDCAN_HandleTypeDef *hfdcan,
                                 uint16_t can_id, const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t payload[8] = {0};
    static const uint32_t dlc[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
    };
    if (hfdcan == NULL || can_id > 0x7FFU || len > 8U ||
        (len > 0U && data == NULL)) return HAL_ERROR;
    if (hfdcan->State != HAL_FDCAN_STATE_BUSY) return HAL_ERROR;
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U) return HAL_BUSY;
    for (uint8_t index = 0U; index < len; index++) payload[index] = data[index];
    header.Identifier = can_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc[len];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, payload);
}
