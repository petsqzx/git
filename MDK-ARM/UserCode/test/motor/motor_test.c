#include "motor_test.h"
#include "CanManage.h"
#include "DJI.h"
#include "dm.h"

DJI_Motor test_motor1;
DM_Motor_t test_dm;

/* ======================== 私有变量 ======================== */

typedef enum
{
    DM_TEST_IDLE = 0U,      //等待手动使能
    DM_TEST_STARTING,       //等待使能反馈
    DM_TEST_RUNNING,        //周期发送目标
    DM_TEST_STOPPING        //等待退出使能的反馈
} DM_TestState_t;

static volatile bool dm_test_enable = false; //调试器写入运行请求
static volatile DM_TestState_t dm_test_state = DM_TEST_STOPPING;
static volatile float dm_set_pos = 0.0f;
static volatile float dm_set_v = 0.0f;
static volatile float dm_set_torque = 0.0f;
static volatile float dm_set_kp = 0.0f; //默认零力矩，位置保持时由调试器设置
static volatile float dm_set_kd = 0.0f;
static bool dm_test_registered = false;
static bool dm_disable_submitted = false;
static uint32_t dm_start_ms;
static uint32_t dm_last_disable_ms;
static uint32_t dm_command_rx_count;

/* ======================== 内部函数 ======================== */

/** @brief 清除运行请求，下一次停机处理立即尝试发送失能。 */
static void Motor_DMTest_Stop(void)
{
    dm_test_enable = false;
    dm_test_state = DM_TEST_STOPPING;
    dm_disable_submitted = false;
    dm_last_disable_ms = HAL_GetTick() - DM_TEST_DISABLE_INTERVAL_MS;
}

/** @brief 周期提交失能，成功提交后等待新反馈确认退出使能。 */
static void Motor_DMTest_UpdateStop(DM_Motor_t *motor, const DM_Feedback_t *feedback)
{
    uint32_t now_ms = HAL_GetTick();
    dm_test_enable = false;
    if (dm_disable_submitted && feedback->online &&
        feedback->rx_count != dm_command_rx_count && feedback->status != DM_STATUS_ENABLED)
    {
        dm_test_state = DM_TEST_IDLE;
        return;
    }

    if ((uint32_t)(now_ms - dm_last_disable_ms) < DM_TEST_DISABLE_INTERVAL_MS) return;
    dm_last_disable_ms = now_ms;
    if (DM_Disable(motor) == HAL_OK && !dm_disable_submitted)
    {
        dm_command_rx_count = feedback->rx_count;
        dm_disable_submitted = true;
    }
}

/* ======================== 公开函数实现 ======================== */

bool Motor_QuickTest_Init(void)
{
    return DJI_Fun.DJI_Init(&test_motor1, &hfdcan2, M2006, 3U) &&
           CANMANAGE_RegisterMotor(&test_motor1);
}

void Motor_QuickTest_Loop(void)   // 每 1~10ms 调一次
{
    DJI_FeedBack feedback;

    if (DJI_GetFeedback(&test_motor1, &feedback) && feedback.online)
    {
        // 给定电流值/电压值
        DJI_Fun.DJI_Fill(&test_motor1, 500.0f);
    }
    else
    {
        // 离线：Fill 里本来就会强制 0，这里显式置 0 更清楚
        DJI_Fun.DJI_Fill(&test_motor1, 0.0f);
    }
    DJI_Fun.DJI_Tx(&hfdcan2, 0x200);   // ← 与电机 ID 对应
}


/*
电机类型	       电机拨码 ID	      发送帧 ID（DJI_Tx 第二参数）	   反馈帧 ID（can_id，接收用）
M2006 / M3508	  1, 2, 3, 4	         0x200	                       0x201 ~ 0x204
M2006 / M3508	  5, 6, 7, 8	         0x1FF	                       0x205 ~ 0x208
GM6020	          1, 2, 3, 4	         0x1FF	                       0x205 ~ 0x208
GM6020	          5, 6, 7	             0x2FF	                       0x209 ~ 0x20B
*/


#if 0           //主程序里测试调用单个电机
BSP_CANStartSelected(BSP_CAN_CHANNEL_1);
Motor_QuickTest_Init();
while (1) {
    Motor_QuickTest_Loop();
    HAL_Delay(10);
    // 用调试器看 test_motor.online / feedback.rpm / feedback.angle
}

#endif


/* ======================== 达妙测试接口 ======================== */

/**
 * @brief 初始化并注册达妙测试电机，使用 CAN2、MIT 模式、控制 ID 1、反馈 ID 0x00。
 * @return true 表示初始化和注册成功，false 表示配置或注册失败。
 * @note CAN2 启动前调用一次，不启动总线、不发送使能；协议量程须与实际电机一致。
 */
bool Motor_DMTest_Init(void)
{
    const DM_Config_t config = {
        .hfdcan = &hfdcan2,
        .motor_id = 0x01U,
        .master_id = 0x00U,
        .offline_ms = DM_DEFAULT_OFFLINE_MS,
        .limits = {
            .position_max_rad = 12.5f,
            .velocity_max_radps = 30.0f,
            .torque_max_n_m = 10.0f,
        },
    };

    if (hfdcan2.State != HAL_FDCAN_STATE_READY)
    {
        return false;
    }

    if (!test_dm.initialized && !DM_Init(&test_dm, &config))
    {
        return false;
    }

    dm_test_registered = CANMANAGE_RegisterDM(&test_dm);
    Motor_DMTest_Stop(); //任务开始后先失能，处理 MCU 复位前遗留的使能状态
    return dm_test_registered;
}

/**
 * @brief 在任务中提交一次使能，等待新反馈确认后才发送控制目标。
 * @return HAL_OK 表示入队成功，HAL_BUSY 表示状态未就绪或发送队列满。
 */
HAL_StatusTypeDef Motor_DMTest_Start(void)
{
    DM_Feedback_t feedback = {0};
    if (!dm_test_registered || !DM_GetFeedback(&test_dm, &feedback)) return HAL_ERROR;
    if (!dm_test_enable || dm_test_state != DM_TEST_IDLE) return HAL_BUSY;

    dm_command_rx_count = feedback.rx_count;
    dm_start_ms = HAL_GetTick();
    HAL_StatusTypeDef status = DM_Enable(&test_dm);
    if (status != HAL_OK)
    {
        Motor_DMTest_Stop();
        return status;
    }

    dm_test_state = DM_TEST_STARTING;
    return HAL_OK;
}

/** @brief 根据手动请求处理使能、启动确认、周期控制及失能确认。 */
void Motor_DMTest_Command(DM_Motor_t *motor)
{
    DM_Feedback_t feedback = {0};
    if (motor != &test_dm || !dm_test_registered || !DM_GetFeedback(motor, &feedback)) return;

    if (dm_test_state == DM_TEST_STOPPING)
    {
        Motor_DMTest_UpdateStop(motor, &feedback);
        return;
    }

    if (dm_test_state == DM_TEST_IDLE)
    {
        if (feedback.online && feedback.status == DM_STATUS_ENABLED)
        {
            Motor_DMTest_Stop();
            Motor_DMTest_UpdateStop(motor, &feedback);
            return;
        }
        if (dm_test_enable) (void)Motor_DMTest_Start();
        return;
    }

    if (!dm_test_enable)
    {
        Motor_DMTest_Stop();
        Motor_DMTest_UpdateStop(motor, &feedback);
        return;
    }

    if (dm_test_state == DM_TEST_STARTING)
    {
        if ((uint32_t)(HAL_GetTick() - dm_start_ms) >= DM_TEST_START_TIMEOUT_MS ||
            (feedback.online && feedback.rx_count != dm_command_rx_count &&
             feedback.status != DM_STATUS_DISABLED && feedback.status != DM_STATUS_ENABLED))
        {
            Motor_DMTest_Stop();
            Motor_DMTest_UpdateStop(motor, &feedback);
            return;
        }
        if (!feedback.online || feedback.rx_count == dm_command_rx_count ||
            feedback.status != DM_STATUS_ENABLED) return;

        dm_set_pos = feedback.position_rad; //启用位置增益时从当前反馈位置开始保持
        dm_test_state = DM_TEST_RUNNING;
    }

    if (!feedback.online || feedback.status != DM_STATUS_ENABLED)
    {
        Motor_DMTest_Stop();
        Motor_DMTest_UpdateStop(motor, &feedback);
        return;
    }

    motor->command.position_rad = dm_set_pos;
    motor->command.velocity_radps = dm_set_v;
    motor->command.torque_n_m = dm_set_torque;
    motor->command.kp = dm_set_kp;
    motor->command.kd = dm_set_kd;

    if (DM_SendMIT(motor, &motor->command) != HAL_OK)
    {
        Motor_DMTest_Stop();
        Motor_DMTest_UpdateStop(motor, &feedback);
    }
}
