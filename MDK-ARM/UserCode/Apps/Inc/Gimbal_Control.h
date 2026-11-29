#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include "PID.h"
#include "DJI.h"
#include "IMU.h"
#include "BSP_Math.h"
#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 可配置参数 ======================== */

#define GIMBAL_PITCH_MIN_DEG       (-16.0039f) //抬头限位
#define GIMBAL_PITCH_MAX_DEG       (14.8203f)  //低头限位
//#define GIMBAL_YAW_CENTER_ECD      (6844)      //yaw机械零点编码器值，绝对编码器
//1280
#define GIMBAL_YAW_CENTER_ECD      (6800)      //add_vision
#define GIMBAL_PITCH_CENTER_ECD    (1319)      //pitch机械零点编码器值
#define GIMBAL_YAW_DIRECTION        (1)         //yaw方向
#define GIMBAL_PITCH_DIRECTION      (1)         //pitch方向
#define GIMBAL_ENCODER_RESOLUTION  (8192.0f)   //电机编码器一圈计数
#define GIMBAL_ANGLE_MAX_OUTPUT    ((float)GM6020_MAX_I)  //电机输出电流指令限幅

/* ----------------------前馈补偿参数------------------*/
//输出按电流指令使用；原拟合系数保留，切换模式后需重新标定
//pitch选择拟合函数
#define GIMBAL_FT_PITCH    1          //一阶傅里叶
#define GIMBAL_L1_PITCH    0          //一阶线性
//pitch\一阶傅里叶重力前馈补偿
#define GIMBAL_PITCH_Gfd_FT_a          (0.1f)     //sin乘参
#define GIMBAL_PITCH_Gfd_FT_b          (0.1f)     //cos乘参
#define GIMBAL_PITCH_Gfd_FT_c          (0.1f)     //加参
#define GIMBAL_PITCH_Gfd_FT_max        (5000.0f)  //一阶傅里叶重力补偿输出最大值
//pitch\一阶线性函数重力前馈补偿
#define GIMBAL_PITCH_Gfd_L1_k          (-192.3f)  //乘参
#define GIMBAL_PITCH_Gfd_L1_b          (1467.0f)  //加参
#define GIMBAL_PITCH_Gfd_L1_max        (5000.0f)  //一阶线性函数重力补偿输出最大值

//yaw\阻力补偿
#define GIMBAL_YAW_3D_L1_a             (0.0239f)  //角度乘参
#define GIMBAL_YAW_3D_L1_b             (-595.3978f)  //转速乘参
#define GIMBAL_YAW_3D_L1_c             (29841.0f)  //加参
#define GIMBAL_YAW_3D_L1_max           (5000.0f)  //阻力补偿输出最大值

/* ======================== 数据结构 ======================== */

typedef enum
{
    GIMBAL_MODE_OFF = 0,            //云台失能
    GIMBAL_MODE_NORMAL,             //云台正常模式
    GIMBAL_MODE_MANUAL,             //云台手动锁中模式
    GIMBAL_MODE_AUTO_AIM,           //云台自瞄模式
} GIMBAL_Mode_t;

//输入目标值快照
typedef struct
{
    GIMBAL_Mode_t mode;
    float yaw_delta;                 //普通模式每周期yaw增量，单位deg；锁中模式忽略
    float pitch_delta;               //普通/锁中模式每周期pitch增量，单位deg
    float yaw_target;                //自瞄模式yaw目标，单位deg
    float pitch_target;              //自瞄模式pitch目标，单位deg
    uint8_t auto_aim;                //普通模式下是否切换自瞄
} GIMBAL_Command_t;

typedef struct
{
    DJI_Motor yaw;
    DJI_Motor pitch;
} GIMBAL_Motors_t;

typedef struct
{
    PID yaw_position;
    PID pitch_position;
    PID yaw_speed;
    PID pitch_speed;
} GIMBAL_Pid_t;

//编码器反馈数据
typedef struct
{
    float yaw;                      //单位deg
    float pitch;
    float gyro_yaw;                 //单位rad/s
    float gyro_pitch;
    uint16_t yaw_center_ecd;           //yaw机械零点编码值
    uint16_t pitch_center_ecd;         //pitch机械零点编码值
} GIMBAL_Axis_t;

//IMU反馈数据，角度单位deg，角速度单位看imu反馈
typedef struct
{
    float roll;
    float pitch;
    float yaw;
    float gyro_x;
    float gyro_y;
    float gyro_z;
} GIMBAL_Imu_t;

//世界坐标系数据
typedef struct
{
    float gyro_yaw_measurement;           //世界系的yaw角速度
    float gyro_pitch_measurement;         //世界系的pitch角速度
    float yaw_projection;                 //云台 Z 轴在世界 Z 轴上的投影
    float pitch_projection;               //云台 Y 轴在世界 Y 轴上的投影
} GIMBAL_WorldData_t;

//底盘坐标系数据
typedef struct
{
    float roll;
    float pitch;
    float yaw;
} GIMBAL_ChassisData_t;

//云台pitch机械限位
typedef struct
{
    float mechanical_min;         //物理限位，相对于底盘
    float mechanical_max;
    float pitch_min;              //世界系角度限位
    float pitch_max;
} GIMBAL_Limit_t;


//云台控制目标角度
typedef struct
{
    float yaw;
    float pitch;
} GIMBAL_Target_t;

typedef struct
{
    volatile GIMBAL_Command_t cmd;       //外部指令，调试器可直接修改
    GIMBAL_Motors_t motors;
    GIMBAL_Pid_t pid;
    GIMBAL_Axis_t axis;
    GIMBAL_Imu_t imu;
    GIMBAL_Target_t target;
    GIMBAL_Mode_t mode;
    GIMBAL_Mode_t last_mode;
    GIMBAL_WorldData_t world_data;
    GIMBAL_ChassisData_t chassis_data;
    GIMBAL_Limit_t limit;
    uint8_t online;
} GIMBAL_Control_t;

typedef struct
{
    void (*init)(GIMBAL_Control_t *gimbal);
    void (*update)(GIMBAL_Control_t *gimbal, const IMU_Data *imu);
    void (*check_online)(GIMBAL_Control_t *gimbal);
} GIMBAL_Api_t;

/* ======================== 函数声明 ======================== */


void GIMBAL_Init(GIMBAL_Control_t *gimbal);

void GIMBAL_Update(GIMBAL_Control_t *gimbal, const IMU_Data *imu);

void GIMBAL_CheckOnline(GIMBAL_Control_t *gimbal);

float GIMBAL_PitchFeedForwardCalculate(float pitch);
float GIMBAL_PitchFeedForwardCalculateUp(float pitch);
float GIMBAL_PitchFeedForwardCalculateDown(float pitch);

float GIMBAL_YawFeedForwardCalculate(float angle_deg,float target_rpm);



extern GIMBAL_Control_t gimbal;
extern GIMBAL_Api_t gimbal_api;

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_CONTROL_H */
