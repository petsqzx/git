#ifndef __GIMBAL_TASK_H__
#define __GIMBAL_TASK_H__   


#include "Task_Config.h"
#include <stdint.h>
#include "main.h"

#ifndef GIMBAL_DEBUG
#define GIMBAL_DEBUG 1   //one:Debug; zero:Release
#endif

#define GIMBAL_DEBUG_VOFA                    (1 && GIMBAL_DEBUG)
#define GIMBAL_DEBUG_TRACK_WAVA               (1 && GIMBAL_DEBUG)
#define GIMBAL_DEBUG_SINGLE_MOTOR            (1 && GIMBAL_DEBUG)
#define GIMBAL_DEBUG_SMOOTH                  (1 && GIMBAL_DEBUG)

//#define GIMBAL_WAVA_LINE_SIN  (0 && GIMBAL_DEBUG_TRACK_WAVA)
//#define GIMBAL_WAVA_HZ_SIN    (0 && GIMBAL_DEBUG_TRACK_WAVA)
//#define GIMBAL_WAVA_SQUARE    (1 && GIMBAL_DEBUG_TRACK_WAVA)
//#define GIMBAL_WAVA_TRAPEZOID (0 && GIMBAL_DEBUG_TRACK_WAVA)

typedef struct
{
    float time_us, amplitude, frequency, task_period;
} Generate_Sin;

uint8_t Gimbal_TaskCreate(void);

#endif
