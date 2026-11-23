// 个人文件
#include "BSP_CAN.h"
#include "BSP_UART.h"
#include "BSP_CAN.h"
#include "CanManage.h"
#include "motor_test.h"
#include "BSP_Time.h"
#include "dm.h"
// 提供文件
#include "cmsis_os2.h"
#include <stdint.h>

static void DJI_Motor_DebugVofa(const DJI_Motor *motor);
static void DM_Motor_DebugVofa(DM_Motor_t *motor);

static osThreadId_t TestHandle;

void Test_Task(void *argument);
/**
 * @brief 创建测试任务，目前测试电机
 */
uint8_t Test_TaskCreate(void)
{
//	Motor_QuickTest_Init();
    if (!Motor_DMTest_Init()) return 0U;
  if(BSP_CAN_StartSelected(BSP_CAN_CHANNEL_2)!=HAL_OK) return 0U;
  const osThreadAttr_t Test_attributes = {
    .name = "Test",
    .stack_size = 128 * 4,
    .priority = (osPriority_t) osPriorityNormal,
  };
  TestHandle = osThreadNew(Test_Task,NULL,&Test_attributes);
  if(TestHandle==NULL) return 0U;
  return 1U;
}

void Test_Task(void *argument)
{
  (void)argument;

  Uart_Init_DMA(&huart3);
  for (;;)
  {

    Tim_Updata();
 //   Motor_QuickTest_Loop();
    
    Motor_DMTest_Command(&test_dm);
    DM_Motor_DebugVofa(&test_dm);
    //DJI_Motor_DebugVofa(&test_motor1);
    osDelay(1);
    // 用调试器看 test_motor.online / feedback.rpm / feedback.angle
  }
}


/** @brief 每10ms发送一次VOFA调试数据，在本周期控制后调用 */
static void DJI_Motor_DebugVofa(const DJI_Motor *motor)
{
    static uint32_t last_vofa_tick;
    uint32_t vofa_tick = HAL_GetTick();
    if ((uint32_t)(vofa_tick - last_vofa_tick) >= 10U)
    {
        last_vofa_tick = vofa_tick;

        DJI_FeedBack feedback;
        if (!DJI_GetFeedback(motor, &feedback)) return;
        float data[4] = {
            feedback.cal_omega,
            (float)feedback.rpm,
            (float)feedback.angle,
            (float)feedback.current
        };

        
        Vofa_SendFloat(&huart3, data, 4U);
    }
}


/** @brief 每10ms发送一次VOFA调试数据，在本周期控制后调用 */
static void DM_Motor_DebugVofa(DM_Motor_t *motor)
{
    static uint32_t last_vofa_tick;
    uint32_t vofa_tick = HAL_GetTick();
    if ((uint32_t)(vofa_tick - last_vofa_tick) >= 10U)
    {
        last_vofa_tick = vofa_tick;

        DM_Feedback_t feedback;
        if (!DM_GetFeedback(motor, &feedback)) return;
        float data[4] = {
            feedback.position_rad,
            feedback.velocity_radps,
            feedback.torque_n_m,
            (float)feedback.online
        };

        
        Vofa_SendFloat(&huart3, data, 4U);
    }
}

