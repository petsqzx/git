#ifndef SHOOT_CONTROL_H
#define SHOOT_CONTROL_H

#include "DJI.h"
#include "PID.h"
#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 可配置参数 ======================== */

//摩擦轮参数（M3508）
#define SHOOT_FLYWHEEL_MAX_RPM         9152.0f                                 //摩擦轮最大速度(单位：rpm)
#define SHOOT_FLYWHEEL_MAX_CURRENT     16384.0f                                //摩擦轮最大电流
#define SHOOT_FLYWHEEL_DIRECTION       {1, -1}                                 //摩擦轮电机方向
#define SHOOT_FLYWHEEL_LOW_RPM         2000.0f                                 //低速摩擦轮转速(可以测试用)
#define SHOOT_FLYWHEEL_HIGH_RPM        5000.0f                                 //高速摩擦轮转速(可以测试用)
#define SHOOT_FLYWHEEL_RPM_OFFSETS     {0.0f, 0.0f, 0.0f, 0.0f, 0.0f}          //摩擦轮转速偏移量(每档转速单独调整)
//供弹电机参数（M2006）
#define SHOOT_FEEDER_DIRECTION         (-1)                                       //拨盘方向
#define SHOOT_FEEDER_MAX_RPM           18000.0f                                //电机侧最大速度
#define SHOOT_FEEDER_MAX_CURRENT       10000.0f                                //最大电流
#define SHOOT_JAM_CURRENT              3000.0f                                 //过流保护电流
#define SHOOT_JAM_RPM                  1000.0f                                 //过流保护速度下限检测
#define SHOOT_FEEDER_GEAR_RATIO        132                                     //减速比(转子到拨盘)
#define SHOOT_FEED_DEG_PER_SHOT        36.0f                                   //每发转动角度(单位：度;拨盘侧多圈角度;正负号表示拨盘转动方向)   360°/齿轮数
#define SHOOT_FEED_READY_DEG           300.0f                                  //到位容忍角度(单位：度;电机侧多圈角度)
#define SHOOT_FEED_READY_RPM           500.0f                                  //到位容忍速度(单位：rpm)
#define SHOOT_JAM_THRESHOLD            5000                                     //卡弹判定时间(单位：ms)
#define SHOOT_BATCH_LIMIT              1                                       //分批发射时每批的数量上限
#define SHOOT_JAM_TICK_STEP            1                                       //到位时间步进长度，由运行周期决定,1ms
#define SHOOT_FEEDER_REVERSE_RPM       5000.0f                                 //电机侧退弹速度(单位：rpm)

/* ======================== 数据结构 ======================== */

//摩擦轮转速档位，与供弹及发射策略独立
typedef enum
{
    SHOOT_FLYWHEEL_OFF = 0,         //摩擦轮失能
    SHOOT_FLYWHEEL_LOW,             //低速模式
    SHOOT_FLYWHEEL_HIGH,            //高速模式
    SHOOT_FLYWHEEL_AUTO,            //自动模式
} SHOOT_FlywheelMode_t;

//供弹机构工作模式
typedef enum
{
    SHOOT_FEEDER_OFF = 0,                //供弹失能
    SHOOT_FEEDER_RUN,                    //供弹运行中
    SHOOT_FEEDER_RECOVER,                //堵转恢复模式
    SHOOT_FEEDER_REVERSE,                //外部持续反转模式
} SHOOT_FeederMode_t;

//速度设定与运行目标
typedef struct
{
    int8_t shot_speed_mps;                     //自动档位选用的弹速，单位 m/s   ，15（默认）、18、22、30
    float flywheel_rpm;                        //摩擦轮目标速度
} SHOOT_Speed_t;

//正常供弹模式内部的拨弹状态
typedef enum
{
    SHOOT_FEED_IDLE,                     //空闲：等待/判断需求
    SHOOT_FEED_ADVANCE,                  //运行：正在拨弹
    SHOOT_FEED_BACKOFF,                  //退弹：卡弹后反转脱困
} SHOOT_FeedState_t;

//发射请求的执行策略，不控制摩擦轮档位
typedef enum
{
    SHOOT_FIRE_STOP = 0,                 //停止发射
    SHOOT_FIRE_BATCH = 1,                //分批执行，每批不超过 SHOOT_BATCH_LIMIT（单发）
    SHOOT_FIRE_CONTINUOUS = 2,           //连续追加目标，仍需外部增加数量（连发）
} SHOOT_FireMode_t;

//外部输入，运行中仅 add_shots 会被控制器消费清零
typedef struct
{
    uint8_t enabled;                           //机构独立使能，0：失能，1：使能
    SHOOT_FlywheelMode_t flywheel_mode;        //摩擦轮指令模式
    SHOOT_FeederMode_t feeder_mode;            //供弹指令模式
    SHOOT_FireMode_t fire_mode;                //发射模式（停止、单发、连发），连发仍需追加数量
    uint16_t add_shots;                        //新增数量，消费后清零；停止或失能时丢弃
    uint8_t use_direct_rpm;                    //0：按档位，1：直接指定转速
    float flywheel_rpm;                        //摩擦轮指定转速，单位 rpm，仍需使能模式
    int8_t shot_speed_mps;                     //自动模式弹速档位，单位 m/s
} SHOOT_Command_t;

typedef struct
{
    SHOOT_FeedState_t state;                   //装载器状态
    SHOOT_FireMode_t fire_mode;                //发射模式
    uint16_t requested_shots;                  //发射需求计数
    uint16_t completed_shots;                  //发射计数
    float target_rpm;                          //供弹电机目标速度
    float angle_deg;                           //供弹电机当前角度，电机侧多圈角度
    float start_deg;                           //供弹电机起始角度，电机侧多圈角度
    float target_deg;                          //供弹电机目标角度，电机侧多圈角度
    uint16_t batch_shots;                      //当前发射批次数量
    uint16_t batch_completed;                  //当前发射批次完成数量
    uint8_t jam_level;                         //堵转等级：0 正常，1 退让，2 恢复，3 故障锁定
    uint16_t recovery_ticks;                   //重启计时，属于当前机构实例
    uint32_t jam_ticks;                        //卡弹计时
} SHOOT_Feed_t;

typedef struct
{
    //电机参数
    DJI_Motor flywheel_left;                   //左摩擦轮电机
    DJI_Motor flywheel_right;                  //右摩擦轮电机
    // DJI_Motor flywheel_left2;       //add_dji
    // DJI_Motor flywheel_rigth2;
    DJI_Motor feeder;                          //拨盘供弹电机
} SHOOT_Motors_t;

typedef struct
{
    //摩擦轮
    PID flywheel_left;
    PID flywheel_right;
    // PID flywheel_left2;           //add_dji
    // PID flywheel_right2;
    //供弹电机
    PID feeder_pos;
    PID feeder_speed;
} SHOOT_Pid_t;

typedef struct
{
    //外部指令
    volatile SHOOT_Command_t cmd;              //外部指令，支持调试器修改；不保证多任务同步
    SHOOT_Motors_t motors;
    //电机PID参数
    SHOOT_Pid_t pid;
    //发射速度
    SHOOT_Speed_t speed;
    //装载器
    SHOOT_Feed_t feed;
    //摩擦轮模式
    SHOOT_FlywheelMode_t flywheel_mode;
    //供弹模式
    SHOOT_FeederMode_t feeder_mode;
    //在线状态
    uint8_t online;
} SHOOT_Control_t;

typedef struct
{
    void (*init)(SHOOT_Control_t *shoot);
    void (*update)(SHOOT_Control_t *shoot);
    void (*check_online)(SHOOT_Control_t *shoot);
} SHOOT_Api_t;

/* ======================== 函数声明 ======================== */


void SHOOT_Init(SHOOT_Control_t *shoot);

void SHOOT_Update(SHOOT_Control_t *shoot);

void SHOOT_CheckOnline(SHOOT_Control_t *shoot);

extern SHOOT_Control_t shoot;
extern SHOOT_Api_t shoot_api;

#ifdef __cplusplus
}
#endif

#endif /* SHOOT_CONTROL_H */
