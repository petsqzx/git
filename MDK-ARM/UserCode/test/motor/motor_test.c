#include "motor_test.h"
#include "CanManage.h"
#include "DJI.h"

DJI_Motor test_motor1;

void Motor_QuickTest_Init(void)
{
    DJI_Fun.DJI_Init(&test_motor1, &hfdcan2, M2006, 3);
    CANMANAGE_RegisterMotor(&test_motor1);
}

void Motor_QuickTest_Loop(void)   // 每 1~10ms 调一次
{
    DJI_Fun.DJI_Check(&test_motor1);

    if (test_motor1.online)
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

