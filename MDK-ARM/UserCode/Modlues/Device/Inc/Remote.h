#ifndef REMOTE_H
#define REMOTE_H
// 个人文件
#include "BSP_UART.h"

// 提供文件
#include "main.h"
#include "stdbool.h"

#define __Handler // 启用定义

#define __KeyMouse // 启用定义

#define VT13_KEY_AMOUNT 23 // vt13可传输按键数量
#define VT13_BUF_SIZE 21   // 接收端VT13数据包长度

#ifdef __KeyMouse
/* =============================== VT13 设备 =============================== */
#define KEYMOUSE_CLICK_THRESHOLD 20       // 键鼠单击阈值
#define KEYMOUSE_LONG_PRESS_THRESHOLD 150 // 键鼠长按阈值
typedef enum
{
    CLICK = 0,
    PRESS,
    LONG_PRESS
} KeyAction; // 鼠标键盘（键）事件类型
typedef struct
{
    uint32_t Held_flag;                 // 当前实际按下的按键
    uint32_t Press_Flag;                // 键鼠按下标志(按bit位表示按键)
    uint32_t Click_Press_Flag;          // 键鼠单击标志
    uint32_t Long_Press_Flag;           // 键鼠长按标志
    uint8_t PressTime[VT13_KEY_AMOUNT]; // 键鼠按下持续时间
} KeyMouse;                             // 键鼠状态
typedef enum
{
    // keyboard
    KEY_W = 0,
    KEY_S = 1,
    KEY_A,
    KEY_D,
    KEY_SHIFT,
    KEY_CTRL,
    KEY_Q,
    KEY_E,
    KEY_R,
    KEY_F,
    KEY_G,
    KEY_Z,
    KEY_X,
    KEY_C,
    KEY_V,
    KEY_B,
    // mouse
    MOUSE_LEFT,
    MOUSE_RIGHT,
    MOUSE_MIDDLE,
    // rc
    STOP_BUT,
    L_BUT,
    R_BUT,
    TRIGGER,
    // mount
    KEY_AMOUNT,
} KeyList_t; // 检查按键列表
typedef struct
{
    uint8_t VT13_Buf[VT13_BUF_SIZE];
    struct __attribute__((packed))
    {
        int16_t ch0;      // 右摇杆水平，中心 1024
        int16_t ch1;      // 右摇杆竖直，中心 1024
        int16_t ch2;      // 左摇杆竖直，中心 1024
        int16_t ch3;      // 左摇杆水平，中心 1024
        uint8_t gear;     // 档位
        uint8_t stop_but; // 停止按键
        uint8_t l_but;    // 自定义左按键
        uint8_t r_but;    // 自定义右按键
        uint8_t trigger;  // 扳机按键
        int16_t ch4_DW;   // 拨轮，中心 1024
    } rc;                 // 遥控器接收到的原始值。
    struct __attribute__((packed))
    {
        int16_t x;
        int16_t y;
        int16_t z;

        uint8_t m_Left;
        uint8_t m_Right;
        uint8_t m_Middle;
    } mouse;
    union
    {
        uint16_t key_code;
        struct __attribute__((packed))
        { // 位域的使用
            bool press_W : 1;
            bool press_S : 1;
            bool press_A : 1;
            bool press_D : 1;

            bool press_Shift : 1;
            bool press_Ctrl : 1;
            bool press_Q : 1;
            bool press_E : 1;

            bool press_R : 1;
            bool press_F : 1;
            bool press_G : 1;
            bool press_Z : 1;

            bool press_X : 1;
            bool press_C : 1;
            bool press_V : 1;
            bool press_B : 1;
        } Key_Code;
    } keyBoard;
    uint16_t infoUpdateFrame; // 信息更新帧计数
    uint8_t offlineflag;      // 遥控器离线标志，0:在线 1:离线
} VT13_Data;                  // VT13数据结构体

/* =============================== VT13 模块函数表 =============================== */

typedef struct
{
    void (*Init)(UART_HandleTypeDef *huart);
    _Bool (*Update)(void);
    void (*Check)(void);
    _Bool (*get_press)(KeyList_t key_index);
    _Bool (*get_click)(KeyList_t key_index);
    _Bool (*get_long_press)(KeyList_t key_index);
} VT13_Fun_t;

extern VT13_Data vt13;
extern VT13_Fun_t vt13_fun;
extern KeyMouse keymouse;
#endif

#ifdef __Handler
typedef struct
{
    int16_t ch[4];                 // ch0: 左摇杆X, ch1: 左摇杆Y, ch2: 右摇杆X, ch3: 右摇杆Y
    uint8_t X, Y, A, B;            // 按键，映射ABXY
    uint8_t Up, Down, Left, Right; // 十字键，映射十字键
    uint8_t LT, RT, LB, RB;        // 扳机肩键，映射LB/RB/LT/RT
    uint8_t L3, R3;                // 左右摇杆按下
    uint8_t back, start, guide;    // 菜单 / 返回 / Guide
    uint8_t online;                // 手柄在线标志
} Handler;                         // 手柄

extern Handler handler;
extern Uart_HeadTailRx_t imu_handler_rx;
void Remote_Handler_Update(Handler *handler, const uint8_t *frame, uint16_t len);
// void RemoteUpdate_Handler(RemoteData *remote, Handler *handler);
#endif

#endif
