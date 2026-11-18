#ifndef DATA_TASK_H
#define DATA_TASK_H
// 个人文件


// 提供文件
#include "main.h"
#include "vision_protocol.h"
#include <stdint.h>

extern VISION_PROTOCOL_Data_t vision_data;

uint8_t Data_TaskCreate(void);

#endif