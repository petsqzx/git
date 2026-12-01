#ifndef __GIMBAL_TASK_H__
#define __GIMBAL_TASK_H__   

//个人文件
#include "Task_Config.h"

//提供文件
#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern  "C" {
#endif


#ifndef GIMBAL_DEBUG
#define GIMBAL_DEBUG 0   //one:Debug; zero:Release
#endif

#define GIMBAL_DEBUG_VOFA                    (1 && 1)
#define GIMBAL_DEBUG_TRACK_WAVA              (1 && GIMBAL_DEBUG)
#define GIMBAL_DEBUG_SINGLE_MOTOR            (1 && GIMBAL_DEBUG)
#define GIMBAL_DEBUG_SMOOTH                  (1)


uint8_t Gimbal_TaskCreate(void);

#ifdef __cplusplus
}
#endif
#endif
