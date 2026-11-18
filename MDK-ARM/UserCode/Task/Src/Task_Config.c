#include "Task_Config.h"
#include "freertos.h"
#include "cmsis_os.h"
#include "main.h"
#include "shoot_task.h"
#include "gimbal_task.h"
#include "test_task.h"
#include "Data_Task.h"

uint8_t App_TaskCreate(void)
{
    if (osKernelGetState() != osKernelReady) return 0U;

    if (DBG_ENABLE_MASK & DBG_TASK_DATA)
        if(!Data_TaskCreate()) return 0U;
    if (DBG_ENABLE_MASK & DBG_TASK_SHOOT)
        if(!Shoot_TaskCreate()) return 0U;
//    if (DBG_ENABLE_MASK & DBG_TASK_CHASSIS)
//        if(!Chassis_TaskCreate()) return 0U;
    if (DBG_ENABLE_MASK & DBG_TASK_GIMBAL)
        if(!Gimbal_TaskCreate()) return 0U;
    if (DBG_ENABLE_MASK & DBG_TASK_TEST)
        if(!Test_TaskCreate()) return 0U;
    return 1U;
}


