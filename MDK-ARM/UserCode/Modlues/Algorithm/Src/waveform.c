#include "waveform.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* ======================== 私有参数 ======================== */

#define WAVEFORM_SIN_PERIOD_RAD     (6.283185307f)
#define WAVEFORM_SWEEP_PERIOD_RAD   (2.0f * 3.1415926f)

/* ======================== 公开函数 ======================== */

/**
 * @brief 生成 Pitch 正弦目标
 * @return 当前目标角度，单位 deg
 */
float WAVEFORM_GenerateSin(void)
{
    static uint32_t last_tick;
    static float phase_rad;

    uint32_t now_tick = HAL_GetTick();
    float dt_s = (uint32_t)(now_tick - last_tick) * 0.001f;
    last_tick = now_tick;

    //角速度为 2πf，输出为 A·sin(φ)，用 fmodf 将相位折回一周。
    phase_rad = fmodf(phase_rad + WAVEFORM_SIN_PERIOD_RAD * WAVEFORM_SIN_FREQUENCY_HZ * dt_s,
                      WAVEFORM_SIN_PERIOD_RAD);
    return WAVEFORM_SIN_AMPLITUDE_DEG * sinf(phase_rad);
}

/**
 * @brief 生成线性扫频正弦波，扫频结束后从起始频率继续
 * @return 当前电压目标值
 */
float WAVEFORM_GenerateSweep(void)
{
    static bool initialized;
    static uint32_t last_tick;
    static float sweep_time_s;  //累计扫频时间，单位 s
    static float phase_rad;

    uint32_t now_tick = HAL_GetTick();

    if (!initialized)
    {
        last_tick = now_tick;
        initialized = true;
    }

    float dt_s = (uint32_t)(now_tick - last_tick) * 0.001f;
    last_tick = now_tick;
    sweep_time_s += dt_s;

    //完成一轮扫频后将扫频时间归零，继续累加相位。
    if (sweep_time_s > WAVEFORM_SWEEP_DURATION_S)
    {
        sweep_time_s = 0.0f;
    }

    //计算瞬时频率，按 f(t) = f_start + (f_end - f_start) * (t / T) 线性变化。
    float current_hz = WAVEFORM_SWEEP_START_HZ +
                       (WAVEFORM_SWEEP_END_HZ - WAVEFORM_SWEEP_START_HZ) *
                       (sweep_time_s / WAVEFORM_SWEEP_DURATION_S);
    //变频信号的相位是角频率的积分，这里按实际采样间隔累加 2πf·dt。
    phase_rad += WAVEFORM_SWEEP_PERIOD_RAD * current_hz * dt_s;

    //相位超过一周时减去 2π，避免持续累加。
    if (phase_rad > WAVEFORM_SWEEP_PERIOD_RAD)
    {
        phase_rad -= WAVEFORM_SWEEP_PERIOD_RAD;
    }

    return WAVEFORM_SWEEP_AMPLITUDE * sinf(phase_rad);
}

/**
 * @brief 生成周期性交替阶跃，首次调用从低电平开始
 * @return 当前测试目标值
 */
float WAVEFORM_GenerateStep(void)
{
    static bool initialized;
    static uint32_t last_tick;
    static uint32_t phase_ms;

    const uint32_t period_ms = 2U * WAVEFORM_STEP_HOLD_MS;
    uint32_t now_tick = HAL_GetTick();

    if (!initialized)
    {
        last_tick = now_tick;
        initialized = true;
        return WAVEFORM_STEP_LOW_VALUE;
    }

    uint32_t elapsed_ms = (uint32_t)(now_tick - last_tick);
    last_tick = now_tick;
    //累加实际时间，循环得到当前处于哪个电平。
    phase_ms = (uint32_t)(((uint64_t)phase_ms + elapsed_ms) % period_ms);

    return (phase_ms < WAVEFORM_STEP_HOLD_MS)
           ? WAVEFORM_STEP_LOW_VALUE
           : WAVEFORM_STEP_HIGH_VALUE;
}

/**
 * @brief 生成周期性梯形波，首次调用从下限开始爬升
 * @return 当前目标值，单位与参数设置一致，速度环测试时为 rpm
 */
float WAVEFORM_GenerateTrapezoid(void)
{
    static bool initialized;
    static uint32_t last_tick;
    static uint32_t phase_ms;

    const uint32_t rise_end_ms = WAVEFORM_TRAP_RISE_MS;
    const uint32_t up_hold_end_ms = rise_end_ms + WAVEFORM_TRAP_UP_HOLD_MS;
    const uint32_t fall_end_ms = up_hold_end_ms + WAVEFORM_TRAP_FALL_MS;
    const uint32_t period_ms = fall_end_ms + WAVEFORM_TRAP_DOWN_HOLD_MS;
    const float amplitude = WAVEFORM_TRAP_UP_VALUE - WAVEFORM_TRAP_DOWN_VALUE;
    uint32_t now_tick = HAL_GetTick();

    if (!initialized)
    {
        last_tick = now_tick;
        initialized = true;
        return WAVEFORM_TRAP_DOWN_VALUE;
    }

    uint32_t elapsed_ms = (uint32_t)(now_tick - last_tick);
    last_tick = now_tick;
    //累加实际经过时间，任务延迟后恢复到当前应有相位。
    phase_ms = (uint32_t)(((uint64_t)phase_ms + elapsed_ms) % period_ms);

    if (phase_ms < rise_end_ms)
    {
        float ratio = (float)phase_ms / (float)WAVEFORM_TRAP_RISE_MS;
        return WAVEFORM_TRAP_DOWN_VALUE + amplitude * ratio;
    }

    if (phase_ms < up_hold_end_ms)
    {
        return WAVEFORM_TRAP_UP_VALUE;
    }

    if (phase_ms < fall_end_ms)
    {
        float ratio = (float)(phase_ms - up_hold_end_ms) / (float)WAVEFORM_TRAP_FALL_MS;
        return WAVEFORM_TRAP_UP_VALUE - amplitude * ratio;
    }

    return WAVEFORM_TRAP_DOWN_VALUE;
}
