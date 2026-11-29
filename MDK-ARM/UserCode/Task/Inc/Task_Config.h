#ifndef TASK_CONFIG_H
#define TASK_CONFIG_H
// 个人文件
#include "test_task.h"
#include "shoot_task.h"
#include "data_task.h"
//#include "chassis_task.h"

// 提供文件
#include "main.h"


#ifdef __cplusplus
extern  "C" {
#endif


/* 调试时只改这一行，重新编译即可 */
//注意：没有fdcan通道启动没有互斥处理，不要同时启动同一fdcanx
#define DBG_ENABLE_MASK  (DBG_TASK_DATA|DBG_TASK_GIMBAL)   

/* 调试掩码：每个任务一位，按需打开 */
#define DBG_TASK_DATA       (1U << 0)
#define DBG_TASK_SHOOT      (1U << 1)
#define DBG_TASK_CHASSIS    (1U << 2)
#define DBG_TASK_GIMBAL     (1U << 3)
#define DBG_TASK_TEST       (1U << 4)


#ifdef __cplusplus
}
#endif
#endif

