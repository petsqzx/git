// 个人文件
#include "BSP_CAN.h"
#include "BSP_UART.h"
#include "Shoot_Task.h"
#include "Shoot_Control.h"
#include "BSP_Time.h"
// 提供文件
#include "cmsis_os2.h"
#include <stdint.h>

static osThreadId_t ShootHandle;
void Shoot_Task(void *argument);

/**
 * @brief 创建发射任务
 */
uint8_t Shoot_TaskCreate(void)
{
    shoot_api.init(&shoot);
   // if(BSP_CAN_StartSelected(BSP_CAN_CHANNEL_2)!=HAL_OK) return 0U;         //fdcan2发射云台只用开一次
    const osThreadAttr_t Shoot_attributes = {
        .name = "Shoot",
        .stack_size = 256 * 4,
        .priority = (osPriority_t) osPriorityAboveNormal,
    };
    ShootHandle = osThreadNew(Shoot_Task, NULL, &Shoot_attributes);
    if(ShootHandle==NULL) return 0U;
    return 1U;
}

void Shoot_Task(void *argument)
{
    (void)argument;

#if SHOOT_DEBUG_MAMUAL_CMD
//调试使用，不接入遥控器和键鼠
  shoot.cmd.enabled      = 0U;         // 使能
  shoot.cmd.flywheel_mode = SHOOT_FLYWHEEL_LOW;  // 摩擦轮低速（安全）
  shoot.cmd.feeder_mode   = SHOOT_FEEDER_RUN;    // 供弹运行
  shoot.cmd.fire_mode     = SHOOT_FIRE_BATCH;    // 单发
  shoot.cmd.add_shots     = 0U;        // 先不加弹
  shoot.cmd.use_direct_rpm = 1U;       //0：按档位，1：直接指定转速
  shoot.cmd.flywheel_rpm = 15.0f;             //摩擦轮指定转速，单位 rpm
  shoot.cmd.shot_speed_mps = 15;
#endif

  for (;;)
  {
    Tim_Updata();
    shoot_api.check_online(&shoot);
	  shoot_api.update(&shoot);
    
    osDelay(1);
  }
}


// //外部输入，运行中仅 add_shots 会被控制器消费清零
// typedef struct
// {
//     uint8_t enabled;                           //机构独立使能，0：失能，1：使能
//     SHOOT_FlywheelMode_t flywheel_mode;        //摩擦轮指令模式
//     SHOOT_FeederMode_t feeder_mode;            //供弹指令模式
//     SHOOT_FireMode_t fire_mode;                //发射模式（停止、单发、连发），连发仍需追加数量
//     uint16_t add_shots;                        //新增数量，消费后清零；停止或失能时丢弃
//     uint8_t use_direct_rpm;                    //0：按档位，1：直接指定转速
//     float flywheel_rpm;                        //摩擦轮指定转速，单位 rpm，仍需使能模式
//     int8_t shot_speed_mps;                     //自动模式弹速档位，单位 m/s
// } SHOOT_Command_t;
