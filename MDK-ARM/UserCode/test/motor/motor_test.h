#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include "DJI.h"
#include "BSP_CAN.h"
#include "dm.h"
#include "stdbool.h"


#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 可配置参数 ======================== */

#define DM_TEST_START_TIMEOUT_MS 500U
#define DM_TEST_DISABLE_INTERVAL_MS 100U

//#define MOTOR_TEST 1       //选择是否开启单电机调试


extern DJI_Motor test_motor1;
extern DM_Motor_t test_dm;

bool Motor_QuickTest_Init(void);
void Motor_QuickTest_Loop(void);
bool Motor_DMTest_Init(void);
/** @brief 任务内提交一次使能并进入确认阶段，须先设置运行请求。 */
HAL_StatusTypeDef Motor_DMTest_Start(void);
void Motor_DMTest_Command(DM_Motor_t *motor);

#ifdef __cplusplus
}
#endif

#endif 
