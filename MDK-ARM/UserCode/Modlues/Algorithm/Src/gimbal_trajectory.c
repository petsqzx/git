#include "gimbal_trajectory.h"
#include "main.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* ======================== 可配置参数 ======================== */


/* ======================== 公开函数实现 ======================== */

/**
 * @brief 初始化规划器，初始速度和加速度为零
 */
bool GIMBAL_Trajectory_Init(GIMBAL_Trajectory_t *trajectory,
                           float position_deg)
{
    if (trajectory == NULL || !isfinite(position_deg))
    {
        return false;
    }

    *trajectory = (GIMBAL_Trajectory_t){0};
    trajectory->position_deg = position_deg;
    trajectory->target_deg = position_deg;

    return true;
}

/**
 * @brief 保持当前规划位置、速度和加速度连续，重新规划到目标
 */
bool GIMBAL_Trajectory_SetTarget(GIMBAL_Trajectory_t *trajectory,
                                float target_deg,
                                float duration_s)
{
    if (trajectory == NULL ||
        !isfinite(target_deg) ||
        !isfinite(duration_s) ||
        duration_s < 0.001f)
    {
        return false;
    }

    //相同目标不重复启动，避免规划时间不断复位
    if (target_deg == trajectory->target_deg)
    {
        return true;
    }

    float displacement_deg = target_deg - trajectory->position_deg;
    float velocity_scaled = trajectory->velocity_deg_s * duration_s;
    float acceleration_scaled =
        trajectory->acceleration_deg_s2 * duration_s * duration_s;

    /*
     * 归一化时间u = t / duration_s，范围为[0, 1]。
     * 起点继承当前位置、速度和加速度。
     * 终点到达目标，速度和加速度均为零。
     */
    trajectory->coefficient[0] = trajectory->position_deg;
    trajectory->coefficient[1] = velocity_scaled;
    trajectory->coefficient[2] = 0.5f * acceleration_scaled;

    trajectory->coefficient[3] =
        10.0f * displacement_deg -
        6.0f * velocity_scaled -
        1.5f * acceleration_scaled;

    trajectory->coefficient[4] =
        -15.0f * displacement_deg +
        8.0f * velocity_scaled +
        1.5f * acceleration_scaled;

    trajectory->coefficient[5] =
        6.0f * displacement_deg -
        3.0f * velocity_scaled -
        0.5f * acceleration_scaled;

    trajectory->target_deg = target_deg;
    trajectory->duration_s = duration_s;
    trajectory->elapsed_s = 0.0f;
    trajectory->active = true;

    return true;
}

/**
 * @brief 推进曲线并计算当前规划角度、角速度和角加速度
 */
bool GIMBAL_Trajectory_Update(GIMBAL_Trajectory_t *trajectory,
                             float dt_s)
{
    if (trajectory == NULL || !isfinite(dt_s) || dt_s < 0.0f)
    {
        return false;
    }

    if (!trajectory->active || dt_s == 0.0f)
    {
        return true;
    }

    trajectory->elapsed_s += dt_s;

    if (trajectory->elapsed_s >= trajectory->duration_s)
    {
        trajectory->position_deg = trajectory->target_deg;
        trajectory->velocity_deg_s = 0.0f;
        trajectory->acceleration_deg_s2 = 0.0f;
        trajectory->elapsed_s = trajectory->duration_s;
        trajectory->active = false;
        return true;
    }

    float u = trajectory->elapsed_s / trajectory->duration_s;
    float inverse_time = 1.0f / trajectory->duration_s;
    const float *c = trajectory->coefficient;

    trajectory->position_deg =
        ((((c[5] * u + c[4]) * u + c[3]) * u + c[2]) * u +
         c[1]) * u + c[0];

    trajectory->velocity_deg_s =
        ((((5.0f * c[5] * u + 4.0f * c[4]) * u +
           3.0f * c[3]) * u + 2.0f * c[2]) * u + c[1]) *
        inverse_time;

    trajectory->acceleration_deg_s2 =
        (((20.0f * c[5] * u + 12.0f * c[4]) * u +
          6.0f * c[3]) * u + 2.0f * c[2]) *
        inverse_time * inverse_time;

    return true;
}


/**
 * @brief 输入目标角度，返回五次曲线规划后的角度
 * @param target_deg 目标角度，单位°
 * @return 当前规划角度，单位°
 * @note 首次调用以传入角度作为起点；仅供一个轴、一个任务使用
 */
float GIMBAL_SmoothPitch(float target_deg)
{
    static GIMBAL_Trajectory_t trajectory;
    static bool initialized = false;
    static uint32_t last_tick = 0U;

    if (!isfinite(target_deg))
    {
        return trajectory.position_deg;
    }

    uint32_t now_tick = HAL_GetTick();

    if (!initialized)
    {
        GIMBAL_Trajectory_Init(&trajectory, target_deg);
        last_tick = now_tick;
        initialized = true;

        return trajectory.position_deg;
    }

    float dt_s = (uint32_t)(now_tick - last_tick) * 0.001f;
    last_tick = now_tick;

    //先推进旧轨迹，再从当前规划状态更新目标
    GIMBAL_Trajectory_Update(&trajectory, dt_s);

    GIMBAL_Trajectory_SetTarget(&trajectory,
                                target_deg,
                                GIMBAL_SMOOTH_DURATION_S);

    return trajectory.position_deg;
}

/**
 * @brief 按博客Logistic公式进行S形插值，并归一化有限时间端点
 * @param target_deg 已转换到控制坐标系并完成限幅的目标角度，单位deg
 * @return 当前规划角度，单位deg
 * @note 参考：https://blog.csdn.net/jiesunliu3215/article/details/139193610
 * @note 增大flexible使两端更缓、中间更陡；不限制速度、加速度或jerk。
 */
float GIMBAL_SmoothPitchSigmoid(float target_deg)
{
    static bool initialized = false;
    static uint32_t last_tick = 0U;
    static float start_deg = 0.0f;
    static float end_deg = 0.0f;
    static float output_deg = 0.0f;
    static float elapsed_s = 0.0f;
    static float sigmoid_start = 0.0f;
    static float sigmoid_scale = 1.0f;

    const float duration_s = GIMBAL_SIGMOID_DURATION_S;
    const float flexible = GIMBAL_SIGMOID_FLEXIBLE;
    uint32_t now_tick = HAL_GetTick();

    if (!isfinite(target_deg) || !isfinite(duration_s) ||
        !isfinite(flexible) || duration_s < 0.001f ||
        flexible < 0.1f || flexible > 20.0f)
    {
        last_tick = now_tick;
        return output_deg;
    }

    if (!initialized)
    {
        start_deg = target_deg;
        end_deg = target_deg;
        output_deg = target_deg;
        elapsed_s = duration_s;
        last_tick = now_tick;
        sigmoid_start = 1.0f / (1.0f + expf(flexible));
        float sigmoid_end = 1.0f / (1.0f + expf(-flexible));
        sigmoid_scale = 1.0f / (sigmoid_end - sigmoid_start);
        initialized = true;
        return output_deg;
    }

    float dt_s = (uint32_t)(now_tick - last_tick) * 0.001f;
    last_tick = now_tick;

    //先推进已有轨迹到当前时刻，完成后保持终点
    if (elapsed_s < duration_s)
    {
        elapsed_s += dt_s;
        if (elapsed_s >= duration_s)
        {
            elapsed_s = duration_s;
            output_deg = end_deg;
        }
        else
        {
            float progress = elapsed_s / duration_s;
            float sigmoid =
                1.0f / (1.0f + expf(-flexible * (2.0f * progress - 1.0f)));
            float ratio = (sigmoid - sigmoid_start) * sigmoid_scale;
            if (ratio < 0.0f) ratio = 0.0f;
            if (ratio > 1.0f) ratio = 1.0f;
            output_deg = (1.0f - ratio) * start_deg + ratio * end_deg;
        }
    }

    //相同目标不重复计时；新目标从当前规划位置开始
    if (target_deg != end_deg)
    {
        start_deg = output_deg;
        end_deg = target_deg;
        elapsed_s = 0.0f;
    }

    return output_deg;
}
