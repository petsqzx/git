// 个人文件
#include "Gimbal_Task.h"
#include "IMU.h"
#include "BSP_CAN.h"
#include "BSP_Time.h"
#include "BSP_Math.h"
#include "Gimbal_Control.h"
// 提供文件
#include "cmsis_os2.h"
#include "math.h"
#include <stdbool.h>

static void GIMBAL_DebugSingleMotor(GIMBAL_Control_t *control, float pitch_target_rpm, float pitch_target_deg, float yaw_target_rpm, float yaw_target_deg);
static void GIMBAL_DebugVofa(const GIMBAL_Control_t *control, const IMU_Data *imu_data);
static float GIMBAL_CalculateYawFeedforward(float angle_deg, float target_rpm);

static osThreadId_t GimbalHandle;

void Gimbal_Task(void *argument);

#if GIMBAL_DEBUG_SINGLE_MOTOR
//pitch测试
static volatile float pitch_test_deg = 0.0f; //单电机模式的编码器目标角度
static volatile float pitch_test_rpm = 10.0f;
static volatile float pitch_test_V = 0.0f;
static volatile float pitch_fdfor;
static volatile float pitch_output;
//yaw测试
static volatile float yaw_test_deg = 0.0f; //单电机模式的编码器目标角度
static volatile float yaw_test_rpm = 30.0f;
static volatile float yaw_test_V = 0.0f;
static volatile float yaw_fdfor;
static volatile float yaw_output;

static volatile float sin_target_output;
#endif


/**
 * @brief 创建云台任务
 */
uint8_t Gimbal_TaskCreate(void)
{
    gimbal_api.init(&gimbal);
    if(BSP_CAN_StartSelected(BSP_CAN_CHANNEL_2)!=HAL_OK) return 0U;
    const osThreadAttr_t Gimbal_attributes = {
        .name = "Gimbal",
        .stack_size = 256 * 4,
        .priority = (osPriority_t) osPriorityNormal,
    };
    GimbalHandle = osThreadNew(Gimbal_Task, NULL, &Gimbal_attributes);
    if(GimbalHandle==NULL) return 0U;
    return 1U;
}


/** @brief 云台任务入口 */
void Gimbal_Task(void *argument)
{
    (void)argument;
#if GIMBAL_DEBUG
   // uint32_t last_wake_time = osKernelGetTickCount();
#endif
#if GIMBAL_DEBUG_VOFA
    Uart_Init_DMA(&huart3);                //add_vision
#endif
    for (;;)
    {
        Tim_Updata();
        gimbal_api.check_online(&gimbal);

#if GIMBAL_DEBUG_TRACK_WAVA
        sin_target_output = GIMBAL_WaveStep();            //输出波形change
#endif

#if GIMBAL_DEBUG_SINGLE_MOTOR
#if GIMBAL_DEBUG_TRACK_WAVA
        GIMBAL_DebugSingleMotor(&gimbal,pitch_test_rpm,pitch_test_deg,yaw_test_rpm,yaw_test_deg);
#else
        GIMBAL_DebugSingleMotor(&gimbal,pitch_test_rpm,pitch_test_deg,yaw_test_rpm,yaw_test_deg);
        
#endif
#else
#if GIMBAL_DEBUG_TRACK_WAVA
        //世界系绝对目标由AUTO_AIM接口消费，不自动切换模式。
        if (gimbal.cmd.mode == GIMBAL_MODE_AUTO_AIM ||
            (gimbal.cmd.mode == GIMBAL_MODE_NORMAL && gimbal.cmd.auto_aim != 0U))
            gimbal.cmd.pitch_target = sin_target_output;
#endif
        gimbal_api.update(&gimbal, &imu);
#endif

#if GIMBAL_DEBUG_VOFA
        GIMBAL_DebugVofa(&gimbal, &imu);
#endif

#if GIMBAL_DEBUG
//        //2ms绝对周期任务
//        last_wake_time += 2U;
//        if (osDelayUntil(last_wake_time) != osOK)
//        {
//            //此处增加超期计数
//            last_wake_time = osKernelGetTickCount() + 2U;
//            (void)osDelayUntil(last_wake_time);
//        }
			osDelay(1);    //add_vision
#endif
#if !GIMBAL_DEBUG
        osDelay(1);
#endif
    }
}


/* ======================== 内部函数 ======================== */


#if GIMBAL_DEBUG_SINGLE_MOTOR
/**
 * @brief 执行pitch单电机串级PID调试，yaw输出零
 * @param control 云台对象
 * @param target 编码器目标角度，单位deg/电机rpm转速
 */
static void GIMBAL_DebugSingleMotor(GIMBAL_Control_t *control, float pitch_target_rpm, float pitch_target_deg, float yaw_target_rpm, float yaw_target_deg)
{
    /*================pitch调试赋值区====================*/
    control->axis.pitch = Wrap_pi_deg(
        GIMBAL_PITCH_DIRECTION *
        ((float)control->motors.pitch.feedback.angle - control->axis.pitch_center_ecd) /
        GIMBAL_ENCODER_RESOLUTION * 360.0f); 
//pitch目标角度/速度
    control->target.pitch = pitch_target_deg;       //pitch目标角度设置
    control->target.pitch = Clamp(control->target.pitch, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
    //control->target.pitch = pitch_target_rpm * RPM2RADS;     //pitch目标角速度设置
	//control->target.pitch = Clamp(control->target.pitch, 2.0f , 2.0f);      //pitch角速度限幅		

     /*================yaw调试赋值区====================*/
	control->axis.yaw = Wrap_pi_deg(
        GIMBAL_YAW_DIRECTION *
        ((float)control->motors.yaw.feedback.angle - control->axis.yaw_center_ecd) /
        GIMBAL_ENCODER_RESOLUTION * 360.0f);       
//yaw目标角度/速度
    //control->target.yaw = yaw_target_deg;           //yaw目标角度设置
	control->target.yaw = yaw_target_rpm * RPM2RADS;    //yaw目标角速度设置
	//control->target.pitch = Clamp(control->target.pitch, 2.0f , 2.0f);      //yaw角速度限幅		

    if ( control->motors.pitch.online && control->motors.yaw.online)
    {
        /*================pitch调试赋值区====================*/
        PID_Angle_E(&control->pid.pitch_position, control->target.pitch, control->axis.pitch);
        //PID_Base_E(&control->pid.pitch_speed, control->pid.pitch_position.PID_Out,control->motors.pitch.observer.dq_est);
        
        pitch_fdfor = GIMBAL_PitchFeedForwardCalculateDown(control->axis.pitch);
        pitch_output = control->pid.pitch_position.PID_Out + pitch_fdfor;
			 // pitch_output =  pitch_fdfor;
		pitch_output = Clamp(pitch_output, -GM6020_MAX_V, GM6020_MAX_V);
      
         /*================yaw调试赋值区====================*/
     //  PID_Angle_E(&control->pid.yaw_position,control->target.yaw,control->axis.yaw);
     //  PID_DOM_E(&control->pid.yaw_speed,control->pid.yaw_position.PID_Out,control->motors.yaw.observer.dq_est);
        PID_Base_E(&control->pid.yaw_speed ,control->target.yaw,control->motors.yaw.observer.dq_est);

     //  yaw_fdfor = GIMBAL_YawFeedForwardCalculate(control->axis.yaw,yaw_target_rpm);
		    yaw_output = control->pid.yaw_speed.PID_Out;
        yaw_output = Clamp(yaw_output, -GM6020_MAX_V, GM6020_MAX_V);

        DJI_Fun.DJI_Fill(&control->motors.yaw, 0.0f);
		DJI_Fun.DJI_Fill(&control->motors.pitch, pitch_output);
    }
    else
    {
        Clear_PID(&control->pid.pitch_position);
        Clear_PID(&control->pid.pitch_speed);
		Clear_PID(&control->pid.yaw_position);
        Clear_PID(&control->pid.yaw_speed);
        //初始化微分历史，避免从零测量值突然切入。
        control->pid.pitch_position.prev_measure = control->axis.pitch;
        control->pid.pitch_speed.prev_measure = control->motors.pitch.observer.dq_est;
				control->pid.yaw_position.prev_measure = control->axis.yaw;
        control->pid.yaw_speed.prev_measure = control->motors.yaw.observer.dq_est;
			
        DJI_Fun.DJI_Fill(&control->motors.pitch, 0.0f);
		DJI_Fun.DJI_Fill(&control->motors.yaw, 0.0f);
    }
    DJI_Fun.DJI_Tx(control->motors.yaw.hfdcan, control->motors.yaw.identifier);
    DJI_Fun.DJI_Tx(control->motors.pitch.hfdcan, control->motors.pitch.identifier);
}
#endif

#if GIMBAL_DEBUG_VOFA
/** @brief 发送一次VOFA调试数据，在本周期控制后调用 */
static void GIMBAL_DebugVofa(const GIMBAL_Control_t *control, const IMU_Data *imu_data)
{
    //每10ms发送一次
    // static uint32_t last_vofa_tick;
    // uint32_t vofa_tick = HAL_GetTick();
    // if ((uint32_t)(vofa_tick - last_vofa_tick) >= 10U)
    // {
//        last_vofa_tick = vofa_tick;
        
        float data[8] = {
            (float)pitch_test_deg,
            (float)control->axis.pitch,
            (float)control->motors.pitch.feedback.current,
            (float)pitch_output,
			      (float)control->target.yaw *RADS2RPM,
            (float)vision_data.feedback_yaw_deg,
            (float)yaw_output,
            (float)control->axis.yaw
        };
        Vofa_SendFloat(&huart3, data, 8U);
   // }
}
#endif



/**
 * @brief 计算 yaw 正向运动的电压前馈指令
 * @param angle_deg yaw 相对角度，单位 deg，与采样时零点及方向一致
 * @param target_rpm yaw 目标转速，单位 rpm，仅适用于正向运动
 * @return 电压前馈指令；参数非法或目标非正向时返回零
 */
static float GIMBAL_CalculateYawFeedforward(float angle_deg,
                                          float target_rpm)
{
    if (!isfinite(angle_deg) || !isfinite(target_rpm))
    {
        return 0.0f;
    }

    if (target_rpm <= 0.0f)
    {
        return 0.0f;
    }

    float angle_rad = angle_deg * 0.01745329252f;

    float output = 2068.694f
                 - 525.757f * cosf(angle_rad)
                 - 210.474f * sinf(angle_rad)
                 - 124.995f * cosf(2.0f * angle_rad)
                 - 133.186f * sinf(2.0f * angle_rad)
                 + 174.922f * target_rpm;

    output = Clamp(output,-15000,15000);
    return output;
}


// static float GIMBAL_Resistfd2(float angle_deg,float target_rads)
// {
// 	if (!isfinite(angle_deg) || !isfinite(target_rads))
//     {
//         return 0.0f;
//     }

//     if (target_rads <= 0.0f)
//     {
//         return 0.0f;
//     }
		
// 		//float output = 29841.0f + 0.0239f*angle_deg - 595.3978f*target_rads;
// 		float output = 34410.0f + 0.007439f*angle_deg - 686.6f*target_rads;
// 		output = Clamp(output,-15000,15000);
// 		return output;	
// }