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
    //if(BSP_CAN_StartSelected(BSP_CAN_CHANNEL_2)!=HAL_OK) return 0U;         //fdcan2发射云台只用开一次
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


