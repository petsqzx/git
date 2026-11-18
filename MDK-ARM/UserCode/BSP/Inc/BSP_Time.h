#ifndef BSP_TIME_H
#define BSP_TIME_H

// 个人文件
#include "main.h"

typedef struct
{
    uint32_t now_tim_us;  // 当前时间(us)
    uint32_t last_tim_us; // 上一次时间(us)
    uint32_t dt_us;       // 时间间隔(us)
    float dt_s;           // 时间间隔(s)
} Get_dt;

void Tim_Updata(void);
uint32_t GetTime_us_32(void);
float GetTime_dt_s(uint32_t *last_tim_us);

extern volatile float t_ms, t_s;
#endif
