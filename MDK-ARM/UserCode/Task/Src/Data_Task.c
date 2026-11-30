// 个人文件
#include "Data_Task.h"
#include "BSP_UART.h"
#include "task_config.h"
#include "IMU.h"
#include "vision_protocol.h"
#include "BSP_UART.h"
#include "usart.h"
#include "BSP_Time.h"
#include "Gimbal_control.h"
//#include "Remote.h"
//#include "DevicesMonitor.h"
//#include "JudgeSystem.h"
//#include "Ctrl_Cmds.h"
// 提供文件
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

/* ======================== 可配置参数 ======================== */

#define VISION_TARGET_FILTER_ALPHA     0.1f //目标角新值权重
#define VISION_FEEDBACK_FILTER_ALPHA   0.9f //反馈角新值权重

uint8_t imu_handler_buf[UART_FRAME_BUF_SIZE];
/* ======================== 私有变量 ======================== */

typedef struct
{
    float value_deg;  //上次滤波结果
    bool initialized; //是否收到首个有效角度
} VISION_AngleFilter_t;

static VISION_PROTOCOL_Parser_t vision_parser;
static VISION_AngleFilter_t target_yaw_filter;
static VISION_AngleFilter_t target_pitch_filter;
static VISION_AngleFilter_t feedback_yaw_filter;
static VISION_AngleFilter_t feedback_pitch_filter;
VISION_PROTOCOL_Data_t vision_data;

static osThreadId_t DataHandle;


static bool VISION_LinkInit(void);
static void VISION_LinkPoll(void);
void Data_Task(void *argument);
static void GIMBAL_DebugVofa1(const GIMBAL_Control_t *control, const IMU_Data *imu_data);

/**
 * @brief 创建接受数据任务
 */
uint8_t Data_TaskCreate(void)
{
    //heartbeat = HAL_GetTick();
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
       VISION_LinkPoll();      //在此使用 vision_data，或通过 RTOS 消息队列发布快照
    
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
				//GIMBAL_DebugVofa1(&gimbal,&imu);                       //add_vision
				
       osDelay(1);
   }
}







/* ======================== 内部函数 ======================== */

/** @brief 初始化视觉解析器并开启 USART1 循环 DMA 接收 */
static bool VISION_LinkInit(void)
{
    VISION_PROTOCOL_Init(&vision_parser, NULL, NULL);
    Uart_Init_DMA(&huart3); //整个启动过程中仅初始化一次
    return Uart_Get(&huart3) != NULL &&
           huart3.RxState == HAL_UART_STATE_BUSY_RX;
}

/** @brief 对单路视觉角度做一阶低通，首个有效值直接采用 */
static float VISION_FilterAngle(VISION_AngleFilter_t *filter, float input_deg, float alpha)
{
    if (!isfinite(input_deg)) return filter->value_deg;

    if (!filter->initialized)
    {
        filter->value_deg = input_deg;
        filter->initialized = true;
        return input_deg;
    }

    filter->value_deg += alpha * (input_deg - filter->value_deg);
    return filter->value_deg;
}

/** @brief 有界读取本周期已缓存数据，并更新视觉快照 */
static void VISION_LinkPoll(void)
{
    uint8_t rx_data[64];
    size_t decoded_count = 0U;
    uint16_t remaining = Uart_Available(&huart3);

    //只读取本次进入时已经存在的数据，避免持续输入占用任务过久
    while (remaining > 0U)
    {
        uint16_t request = remaining > sizeof(rx_data)
                           ? (uint16_t)sizeof(rx_data) : remaining;
        uint16_t received = Uart_Read(&huart3, rx_data, request);
        if (received == 0U) break;

        decoded_count += VISION_PROTOCOL_Feed(&vision_parser, rx_data, received, HAL_GetTick());
        remaining = (uint16_t)(remaining - received);
    }

    uint32_t now_ms = HAL_GetTick();
    VISION_PROTOCOL_CheckTimeout(&vision_parser, now_ms);
    if (decoded_count == 0U) return;

    VISION_PROTOCOL_Data_t sample;
    if (!VISION_PROTOCOL_GetData(&vision_parser, now_ms, &sample)) return;

    sample.target_yaw_deg = VISION_FilterAngle(
        &target_yaw_filter, sample.target_yaw_deg, VISION_TARGET_FILTER_ALPHA);
    sample.target_pitch_deg = VISION_FilterAngle(
        &target_pitch_filter, sample.target_pitch_deg, VISION_TARGET_FILTER_ALPHA);
    sample.feedback_yaw_deg = VISION_FilterAngle(
        &feedback_yaw_filter, sample.feedback_yaw_deg, VISION_FEEDBACK_FILTER_ALPHA);
    sample.feedback_pitch_deg = VISION_FilterAngle(
        &feedback_pitch_filter, sample.feedback_pitch_deg, VISION_FEEDBACK_FILTER_ALPHA);

    //一次发布完整数据，避免云台任务读到更新了一半的数据
    taskENTER_CRITICAL();
    vision_data = sample;
    taskEXIT_CRITICAL();
}

/** @brief 发送一次VOFA调试数据，在本周期控制后调用 */
static void GIMBAL_DebugVofa1(const GIMBAL_Control_t *control, const IMU_Data *imu_data)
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