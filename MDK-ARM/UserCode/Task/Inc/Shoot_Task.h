#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H
// 个人文件
#include "shoot_control.h"

// 提供文件
#include "main.h"
#include <stdint.h>

#ifndef SHOOT_DEBUG
#define SHOOT_DEBUG 1 //one:Debug; zero:Release
#endif

#define SHOOT_DEBUG_MAMUAL_CMD               (1 && SHOOT_DEBUG)

#define SHOOT_DEBUG_ONLY_FEEDER              (0 && SHOOT_DEBUG_MAMUAL_CMD)

uint8_t Shoot_TaskCreate(void);

#endif