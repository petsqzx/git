// 个人文件
#include "Remote.h"
#include "BSP_Math.h"
#include "IMU.h"
#include "BSP_Time.h"
// 提供文件
#include "string.h"

#ifdef __KeyMouse
// 函数声明
void VT13_UartRx_Init(UART_HandleTypeDef *huart);
bool VT13_Update(void);
void VT13_Check(void);
void KeyAction_Update(KeyMouse *keymouse, const VT13_Data *vt13);
_Bool get_press(KeyList_t key_index);
_Bool get_click(KeyList_t key_index);
_Bool get_long_press(KeyList_t key_index);

// 结构体定义
KeyMouse keymouse = {0};
VT13_Data vt13 = {0};
Uart_HeadTailCrcRx_t vt13_rx = {
    .huart = &huart3,
    .head = {0xA9, 0x53},
    .head_len = 2,
    .frame_len = VT13_BUF_SIZE,
    .timeout_ms = 20,
};
VT13_Fun_t vt13_fun = {
    .Init = VT13_UartRx_Init,
    .Update = VT13_Update,
    .Check = VT13_Check,
    .get_press = get_press,
    .get_click = get_click,
    .get_long_press = get_long_press,
};

/* =============================== 设备行为 =============================== */

/**
 * @brief 更新键鼠状态
 * @param keymouse 键鼠结构体指针
 * @param vt13 VT13数据结构体指针
 */
void KeyAction_Update(KeyMouse *keymouse, const VT13_Data *vt13)
{
    if (keymouse == NULL || vt13 == NULL)
        return;

    // VT13离线时清除所有按键状态，避免保持旧事件
    if (vt13->offlineflag != 0U)
    {
        memset(keymouse, 0, sizeof(*keymouse));
        return;
    }

    // 键鼠按下标志
    uint32_t keypress =
        (uint32_t)vt13->keyBoard.key_code |
        ((uint32_t)vt13->mouse.m_Left << 16U) |
        ((uint32_t)vt13->mouse.m_Right << 17U) |
        ((uint32_t)vt13->mouse.m_Middle << 18U) |
        ((uint32_t)vt13->rc.stop_but << 19U) |
        ((uint32_t)vt13->rc.l_but << 20U) |
        ((uint32_t)vt13->rc.r_but << 21U) |
        ((uint32_t)vt13->rc.trigger << 22U);

    uint32_t press_flag = 0U;
    uint32_t click_flag = 0U;
    uint32_t long_press_flag = 0U;

    // 更新按键状态
    for (uint8_t i = 0; i < KEY_AMOUNT; i++)
    {
        uint32_t key_mask = UINT32_C(1) << i;

        if ((keypress & key_mask) != 0U)
        {
            if (keymouse->PressTime[i] < UINT8_MAX)
            {
                keymouse->PressTime[i]++;
            }
            if (keymouse->PressTime[i] >= KEYMOUSE_CLICK_THRESHOLD)
            {
                press_flag |= key_mask;
            }
            if (keymouse->PressTime[i] >= KEYMOUSE_LONG_PRESS_THRESHOLD)
            {
                long_press_flag |= key_mask;
            }
        }
        else
        {
            if (keymouse->PressTime[i] >= KEYMOUSE_CLICK_THRESHOLD &&
                keymouse->PressTime[i] < KEYMOUSE_LONG_PRESS_THRESHOLD)
            {
                click_flag |= key_mask;
            }
            keymouse->PressTime[i] = 0U;
        }
    }
    keymouse->Held_flag = keypress;
    keymouse->Press_Flag = press_flag;
    keymouse->Click_Press_Flag = click_flag;
    keymouse->Long_Press_Flag = long_press_flag;
}

/* =============================== VT13数据收发解析 =============================== */

/**
 * @brief 解析VT13数据帧
 * @param out VT13数据结构体指针
 * @param frame VT13数据帧
 * @return 1:解析成功 0:解析失败
 */
static uint8_t VT13_Parse(VT13_Data *out, const uint8_t *frame)
{
    if (out == NULL || frame == NULL ||
        frame[0] != 0xA9U || frame[1] != 0x53U)
        return 0U;

    // 保留原始帧，便于调试
    memcpy(out->VT13_Buf, frame, VT13_BUF_SIZE);

    // 4 个 11 位摇杆通道，原始中心值 1024
    out->rc.ch0 = (int16_t)(GetBits(frame, 16U, 11U) - 1024U);
    out->rc.ch1 = (int16_t)(GetBits(frame, 27U, 11U) - 1024U);
    out->rc.ch2 = (int16_t)(GetBits(frame, 38U, 11U) - 1024U);
    out->rc.ch3 = (int16_t)(GetBits(frame, 49U, 11U) - 1024U);

    out->rc.gear = (uint8_t)GetBits(frame, 60U, 2U);
    out->rc.stop_but = GetBits(frame, 62U, 1U) != 0U;
    out->rc.l_but = GetBits(frame, 63U, 1U) != 0U;
    out->rc.r_but = GetBits(frame, 64U, 1U) != 0U;

    // 拨轮原始中心值 1024
    out->rc.ch4_DW = (int16_t)(GetBits(frame, 65U, 11U) - 1024U);
    out->rc.trigger = GetBits(frame, 76U, 1U) != 0U;

    // 鼠标三轴为有符号 16 位
    out->mouse.x = (int16_t)(uint16_t)GetBits(frame, 80U, 16U);
    out->mouse.y = (int16_t)(uint16_t)GetBits(frame, 96U, 16U);
    out->mouse.z = (int16_t)(uint16_t)GetBits(frame, 112U, 16U);

    out->mouse.m_Left = GetBits(frame, 128U, 2U) != 0U;
    out->mouse.m_Right = GetBits(frame, 130U, 2U) != 0U;
    out->mouse.m_Middle = GetBits(frame, 132U, 2U) != 0U;

    // 16 位键盘位图，bit0~bit15 对应 W~B
    out->keyBoard.key_code = (uint16_t)GetBits(frame, 136U, 16U);

    return 1U;
}

/**
 * @brief 初始化VT13串口接收
 * @param huart 串口句柄
 */
void VT13_UartRx_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
        return;
    memset(&vt13, 0, sizeof(vt13));
    Uart_Init_DMA(huart);
    Uart_HeadTailCrcRx_Init(&vt13_rx, huart,
                            vt13_rx.head,
                            vt13_rx.head_len,
                            VT13_BUF_SIZE);
}

/**
 * @brief VT13数据范围检查
 * @param data VT13数据
 * @return true 表示数据范围正常
 */
static bool VT13_DataCheck(const VT13_Data *data)
{
    if (data == NULL)
        return false;

    if (data->rc.ch0 < -660 || data->rc.ch0 > 660)
        return false;
    if (data->rc.ch1 < -660 || data->rc.ch1 > 660)
        return false;
    if (data->rc.ch2 < -660 || data->rc.ch2 > 660)
        return false;
    if (data->rc.ch3 < -660 || data->rc.ch3 > 660)
        return false;
    if (data->rc.ch4_DW < -660 || data->rc.ch4_DW > 660)
        return false;
    if (data->rc.gear > 2U)
        return false;

    return true;
}

/**
 * @brief 更新VT13数据结构体
 * @param vt13 VT13数据结构体指针
 * @return true: 更新成功 false: 更新失败
 */
static uint32_t last_crc_err_cnt;
static uint32_t last_frame_cnt;

volatile uint16_t vt13_crc_calc_0_19;
volatile uint16_t vt13_crc_calc_1_19;
volatile uint16_t vt13_crc_calc_2_19;
volatile uint16_t vt13_crc_rx_le;
volatile uint16_t vt13_crc_rx_be;
volatile uint32_t vt13_crc_err_snapshot;

bool VT13_Update(void)
{
    // 接收数据
    uint16_t len;
    len = Uart_HeadTailCrcRx_Poll(&vt13_rx,
                                  vt13.VT13_Buf,
                                  UART_CRC_CCITT_REFLECTED);
    if (len != VT13_BUF_SIZE)
        return 0U;
    if (VT13_Parse(&vt13, vt13.VT13_Buf) == 0U)
        return 0U;
    // 处理数据范围检查
    if (VT13_DataCheck(&vt13) == 0U)
        return 0U;
    vt13.infoUpdateFrame++; // 信息更新帧计数
    vt13.offlineflag = 0U;  // 在线
    // 处理数据
    KeyAction_Update(&keymouse, &vt13);
    return true;
}

/**
 * @brief 检查VT13是否离线
 * @param vt13 VT13数据结构体指针
 */
void VT13_Check(void)
{
    if (vt13.infoUpdateFrame < 1U)
    {
        vt13.offlineflag = 1U;
        memset(&keymouse, 0, sizeof(keymouse));
    }
    else
        vt13.offlineflag = 0U;

    vt13.infoUpdateFrame = 0U;
}

/**
 * @brief 获取指定按键的行为状态
 * @param key_index 按键索引
 */

_Bool get_press(KeyList_t key_index)
{
    if (key_index >= KEY_AMOUNT)
        return false;

    return (keymouse.Press_Flag &
            (UINT32_C(1) << (uint32_t)key_index)) != 0U;
}

_Bool get_click(KeyList_t key_index)
{
    if (key_index >= KEY_AMOUNT)
        return false;

    return (keymouse.Click_Press_Flag &
            (UINT32_C(1) << (uint32_t)key_index)) != 0U;
}

_Bool get_long_press(KeyList_t key_index)
{
    if (key_index >= KEY_AMOUNT)
        return false;

    return (keymouse.Long_Press_Flag &
            (UINT32_C(1) << (uint32_t)key_index)) != 0U;
}

#endif

/* =============================== 临时手柄处理 =============================== */

#ifdef __Handler
Handler handler = {0};
Uart_HeadTailRx_t imu_handler_rx = {
    .huart = &huart8,
    .head = {0xAA},
    .tail = {0xCC},
    .head_len = 1,
    .tail_len = 1,
    .timeout_ms = 20,
};

/**
 * @brief 解析统一帧中的手柄部分（偏移 46~66）
 * @param handler 手柄数据结构体指针
 * @param frame 完整统一帧
 * @param len 数据帧长度
 */
void Remote_Handler_Update(Handler *handler, const uint8_t *frame, uint16_t len)
{
    if (handler == NULL || frame == NULL || len != UNIFIED_FRAME_LEN)
        return;
    if (frame[0] != IMU_FRAME_HEAD ||
        frame[45] != UNIFIED_FRAME_MID ||
        frame[67] != UNIFIED_FRAME_TAIL)
        return;

    const uint8_t *g = &frame[46];

    handler->ch[0] = (int16_t)(int8_t)g[0]; // left_x
    handler->ch[1] = (int16_t)(int8_t)g[1]; // left_y
    handler->ch[2] = (int16_t)(int8_t)g[2]; // right_x
    handler->ch[3] = (int16_t)(int8_t)g[3]; // right_y

    handler->LT = g[4];
    handler->RT = g[5];

    handler->A = g[6] != 0;
    handler->B = g[7] != 0;
    handler->X = g[8] != 0;
    handler->Y = g[9] != 0;
    handler->LB = g[10] != 0;
    handler->RB = g[11] != 0;

    handler->L3 = g[12] != 0;
    handler->R3 = g[13] != 0;

    handler->back = g[14] != 0;
    handler->start = g[15] != 0;
    handler->guide = g[16] != 0;

    handler->Up = g[17] != 0;
    handler->Down = g[18] != 0;
    handler->Left = g[19] != 0;
    handler->Right = g[20] != 0;

    handler->online = 1;
}

// void RemoteUpdate_Handler(RemoteData *remote, Handler *handler)
// {
//     // 离线保护
//     if (handler->online == 0)
//     {
//         memset(remote, 0, sizeof(RemoteData));
//         return;
//     }

//     // 发射控制
//     Math_Cnt fire_cnt, stop_cnt;
//     if (handler->LT && remote->enable_flag && remote->robotmode != 0) // 假设 LT 键用于发射子弹
//     {
//         fire_cnt.cur_cnt++;
//         if (remote->continuous_fire == 0) // 单发
//         {
//             if (fire_cnt.cur_cnt >= 20)
//             {
//                 remote->bullet_need = 1;
//                 remote->continuous_fire = 1;
//                 fire_cnt.cur_cnt = 0;
//             }
//         }
//         else if (remote->continuous_fire == 1)
//         {
//             // 再按住 150ms 后进入连发
//             if (fire_cnt.cur_cnt >= 150)
//             {
//                 remote->continuous_fire = 2;
//                 fire_cnt.cur_cnt = 0;
//             }
//         }
//         else
//         {
//             // 上一发被供弹消费后，每40ms再请求一发
//             if (fire_cnt.cur_cnt >= 40)
//             {
//                 remote->bullet_need++;
//                 fire_cnt.cur_cnt = 0;
//             }
//         }
//     }
//     else
//     {
//         remote->continuous_fire = 0;
//         remote->bullet_need = 0;
//         fire_cnt.cur_cnt = 0;
//     }

//     // 旋转控制
//     if (handler->LB && (remote->robotmode == 2 || remote->robotmode == 3))
//         remote->wz = 1.0;
//     else if (handler->RB && (remote->robotmode == 2 || remote->robotmode == 3))
//         remote->wz = -1.0;
//     else
//         remote->wz = 0;

//     // 自瞄设置
//     if (handler->RT)
//         remote->aimbot = 1; // 开启自瞄
//     else
//         remote->aimbot = 0; // 关闭自瞄

//     // 设置操作模式
//     if (handler->back)
//     {
//         remote->robotmode = 0;   // 失能模式
//         remote->enable_flag = 0; // 失能标志
//     }
//     if (handler->start)
//         remote->enable_flag = 1; // 使能标志

//     if (remote->enable_flag)
//     {
//         if (handler->A)
//             remote->robotmode = 1; // 跟随模式
//         if (handler->B)
//             remote->robotmode = 2; // 不跟随模式
//         if (handler->X)
//             remote->robotmode = 3; // 手动模式
//         if (handler->Left)
//             remote->robotmode = 4; // 逆时针小陀螺模式
//         if (handler->Right)
//             remote->robotmode = 5; // 顺时针小陀螺模式
//     }
//     else
//     {
//         remote->robotmode = 0; // 失能模式
//     }

//     // 设置移动模式和云台模式
//     switch (remote->robotmode)
//     {
//     case 0: // 失能模式
//         remote->chassis_mode = 0;
//         remote->gimbal_mode = 0;
//         break;
//     case 1: // 跟随模式
//         remote->chassis_mode = 1;
//         remote->gimbal_mode = 1;
//         break;
//     case 2: // 不跟随模式
//         remote->chassis_mode = 3;
//         remote->gimbal_mode = 1;
//         break;
//     case 3: // 手动模式
//         remote->chassis_mode = 3;
//         remote->gimbal_mode = 2;
//         break;
//     case 4: // 逆时针小陀螺模式
//         remote->chassis_mode = 2;
//         remote->gimbal_mode = 1;
//         remote->spin_dir = 1;
//         break;
//     case 5: // 顺时针小陀螺模式
//         remote->chassis_mode = 2;
//         remote->gimbal_mode = 1;
//         remote->spin_dir = 0;
//         break;
//     }

//     // 数值映射
//     remote->vx = (float)handler->ch[1] / 128.0f * 2.0f;
//     remote->vy = -(float)handler->ch[0] / 128.0f * 2.0f;
//     remote->d_yaw = -(float)handler->ch[2] / 128.0f * 0.08f;
//     remote->d_pitch = -(float)handler->ch[3] / 128.0f * 0.05f;
//     if (remote->chassis_mode == 3)
//         remote->wz = (float)handler->ch[2] / 128.0f * 2.0f;
// }

#endif
