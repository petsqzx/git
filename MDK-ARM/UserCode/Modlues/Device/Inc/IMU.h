#ifndef IMU_H
#define IMU_H
// 个人文件
#include "BSP_UART.h"

// 统一帧(IMU+手柄)：
// 0xAA + 9×float32(wx,wy,wz,ax,ay,az,roll,pitch,yaw) + uint64时间戳(us)
// + 0xBB + 21字节手柄数据 + 0xCC，共 68 字节
#define IMU_FRAME_HEAD 0xAAU
#define UNIFIED_FRAME_MID 0xBBU
#define UNIFIED_FRAME_TAIL 0xCCU
#define UNIFIED_FRAME_LEN 68U

// 旋转角度(装配的轴绕世界系旋转的角度，右手定则，单位：度)
// 利用该角度将数据旋转到世界系下，IMU坐标系为右手坐标系，X轴指向前方，Y轴指向左方，Z轴指向上方
#define IMU_ROTATE_PITCH 180.0f // 绕Y轴旋转
#define IMU_ROTATE_ROLL 0.0f  // 绕X轴旋转
#define IMU_ROTATE_YAW 0.0f   // 绕Z轴旋转

/**
 * @brief IMU数据结构体
 */
typedef struct
{
    uint8_t buf[UART_FRAME_BUF_SIZE]; // 串口原始帧(直接传给 Uart_HeadTailRx_Poll)
    float roll, pitch, yaw;           // 欧拉角，单位deg
    float wx, wy, wz;                 // 角速度
    float ax, ay, az;                 // 线加速度
    uint64_t timestamp;               // 时间戳(微秒)
} IMU_Data;

uint8_t IMU_Data_Parse(IMU_Data *imu, const uint8_t *frame, uint16_t len); // 解IMU部分，成功返回 1

extern IMU_Data imu;
#endif
