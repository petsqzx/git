#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include "DJI.h"
#include "BSP_CAN.h"


#ifdef __cplusplus
extern "C" {
#endif

//#define MOTOR_TEST 1       //选择是否开启单电机调试


extern DJI_Motor test_motor1;

void Motor_QuickTest_Init(void);
void Motor_QuickTest_Loop(void);

#ifdef __cplusplus
}
#endif

#endif 
