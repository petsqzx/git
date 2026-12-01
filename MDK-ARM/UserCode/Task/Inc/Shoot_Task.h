#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H
// 个人文件
#include "shoot_control.h"

// 提供文件
#include <stdint.h>
#include "main.h"

#ifdef __cplusplus
extern  "C" {
#endif


#ifndef SHOOT_DEBUG
#define SHOOT_DEBUG 1 //one:Debug; zero:Release
#endif

#define SHOOT_DEBUG_MAMUAL_CMD               (1 && SHOOT_DEBUG)                   //调试指令
#define SHOOT_DEBUG_ONLY_FEEDER              (0 && SHOOT_DEBUG_MAMUAL_CMD)       //仅调试供弹盘
#define NO_REVERSE                           (0)

uint8_t Shoot_TaskCreate(void);



#ifdef __cplusplus
}
#endif
#endif