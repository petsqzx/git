// 个人文件
#include "Data_Task.h"
#include "BSP_UART.h"
#include "task_config.h"
#include "IMU.h"
#include "usart.h"
#include "BSP_Time.h"
#include "Gimbal_control.h"
#include "cmsis_os2.h"
//#include "Remote.h"
//#include "DevicesMonitor.h"
//#include "JudgeSystem.h"
//#include "Ctrl_Cmds.h"
// 提供文件

/* ======================== 函数声明 ======================== */
void Data_Task(void *argument);
static void DATA_DebugVofa(const GIMBAL_Control_t *control, const IMU_Data *imu_data);


/* ======================== 私有变量 ======================== */
uint8_t imu_handler_buf[UART_FRAME_BUF_SIZE];
static osThreadId_t DataHandle;


/**
 * @brief 创建接受数据任务
 */
uint8_t Data_TaskCreate(void)
{
    const osThreadAttr_t Data_attributes = {
        .name = "Data",
        .stack_size = 256 * 4,
        .priority = (osPriority_t) osPriorityLow,
    };
    DataHandle = osThreadNew(Data_Task, NULL, &Data_attributes);
    if(DataHandle==NULL) return 0U;
    return 1U;
}


void Data_Task(void *argument)
{
    (void)argument;

    if (!VISION_LinkInit())
    {
        //初始化失败：在此上报故障并结束本任务，避免使用未启动的接收链路
        osThreadExit();
        return;
    }
   // 图传
   //vt13_fun.Init(&huart4);
   // 裁判系统
   // JudgeSystem_Fun.JudgeSystem_Init(&huart4);
   // 设备监控
   //DevicesMonitor_Fun.Devices_Init();
   // 陀螺仪
    //   Uart_Init_DMA(&huart8);
    //   Uart_HeadTailRx_Init(&imu_handler_rx, &huart8, imu_handler_rx.head, imu_handler_rx.head_len, imu_handler_rx.tail, imu_handler_rx.tail_len);

   for (;;)
   {
       Tim_Updata();
       VISION_LinkPoll();
    
//       // 陀螺仪/手柄数据读取与解包
//        uint16_t len_imu_handler = Uart_HeadTailRx_Poll(&imu_handler_rx, imu_handler_buf);
//        if (len_imu_handler == UNIFIED_FRAME_LEN)
//        {
//            IMU_Data_Parse(&imu, imu_handler_buf, len_imu_handler);
//       //     Remote_Handler_Update(&handler, imu_handler_buf, len_imu_handler);
//        }

       // RemoteUpdate_Handler(&remote_data, &handler);

    //    图传数据读取与解包
    //    vt13_fun.Update();
    //    裁判系统接收端回传读取与解包
    //    JudgeSystem_Fun.JudgeSystem_Update();
    //    控制cmd更新
    //    Ctrl_Cmds_Fun.Ctrl_Cmds_Update(&ctrl);
    //    设备监控
    //    DevicesMonitor_Fun.Devices_Check();
				//DATA_DebugVofa(&gimbal,&imu);                       //add_vision
				
       osDelay(1);
   }
}







/* ======================== 内部函数 ======================== */

/** @brief 发送一次VOFA调试数据，在本周期控制后调用 */
static void DATA_DebugVofa(const GIMBAL_Control_t *control, const IMU_Data *imu_data)
{
    //每10ms发送一次
    // static uint32_t last_vofa_tick;
    // uint32_t vofa_tick = HAL_GetTick();
    // if ((uint32_t)(vofa_tick - last_vofa_tick) >= 10U)
    // {
//        last_vofa_tick = vofa_tick;
        
        float data[8] = {
            (float)-vision_data.target_pitch_deg,
            (float)-vision_data.feedback_pitch_deg,
            (float)control->motors.pitch.feedback.current,
            (float)control->pid.pitch_position.PID_Out,
			      (float)-vision_data.target_yaw_deg ,
            (float)-vision_data.feedback_yaw_deg,
            (float)control->motors.yaw.feedback.current,
            (float)control->pid.yaw_speed.PID_Out
        };
        Vofa_SendFloat(&huart3, data, 8U);
   // }
}