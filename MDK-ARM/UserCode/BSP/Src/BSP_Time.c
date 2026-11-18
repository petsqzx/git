// 个人文件
#include "BSP_Time.h"
#include "BSP_Math.h"

// 提供文件
#include "cmsis_os2.h"

/*
Author: ZQH
内容：定时器CNT计时，需要配置定时器
1. Tim_Updata()		更新计时器，计算时间
2. GetTime_us_32()	获取当前时间(us)，32位，溢出时间约为 71 分钟，仅用作时间间隔计算时无害
3. GetTime_dt_s()	获取时间间隔(s)
*/
volatile float t_ms = 0, t_s = 0;
static uint16_t tim_last_cnt = 0;
static volatile uint64_t t_us_total = 0;

/**
 * @brief 更新计时器，计算时间
 * @note 该函数应在定时器中断中调用
 */
void Tim_Updata(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t now_cnt = (uint16_t)TIM3->CNT;             /* TIM3 是 16 位 */
    uint16_t diff = (uint16_t)(now_cnt - tim_last_cnt); /* 自动处理回绕 */
    tim_last_cnt = now_cnt;
    t_us_total += diff;
    uint64_t us = t_us_total;
    __set_PRIMASK(primask);
    // 计算时间
    t_ms = us * 0.001;
    t_s = us * 0.000001;
}

/**
 * @brief 获取当前时间(us)，32位，溢出时间约为 71 分钟，仅用作时间间隔计算时无害
 * @return 当前时间(us)
 */
uint32_t GetTime_us_32(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t t = (uint32_t)t_us_total; // 每70分钟，被截断的32位就要溢出清零
    __set_PRIMASK(primask);
    return t;
}

/**
 * @brief 获取时间间隔(s)
 * @param last_tim_us 上一次时间(us)
 * @return 时间间隔(s)
 */
float GetTime_dt_s(uint32_t *last_tim_us)
{
    uint32_t now_tim_us = GetTime_us_32();
    uint32_t dt_us = now_tim_us - *last_tim_us;
    *last_tim_us = now_tim_us;
    dt_us = Clamp(dt_us, 500, 50000);
    float dt_s = dt_us * 1e-6f;
    return dt_s;
}
