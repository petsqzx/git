#ifndef GIMBAL_TRAJECTORY_H
#define GIMBAL_TRAJECTORY_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* ======================== 5次多项式曲线参数 ======================== */

#define GIMBAL_SMOOTH_DURATION_S    (0.15f) //目标过渡时间，s

/* ======================== Logistic曲线参数 ======================== */

#define GIMBAL_SIGMOID_DURATION_S    (0.10f) //过渡时间，至少0.001s
#define GIMBAL_SIGMOID_FLEXIBLE      (0.2f)  //陡峭程度，范围0.1~20；增大后两端更平缓、中间更快


/* ======================== 数据结构 ======================== */

typedef struct
{
    float coefficient[6];    //归一化时间多项式系数
    float duration_s;        //本段规划时长
    float elapsed_s;         //本段已经运行的时间

    float position_deg;      //当前规划角度
    float velocity_deg_s;    //当前规划角速度
    float acceleration_deg_s2; //当前规划角加速度
    float target_deg;        //本段终点角度

    bool active;             //是否正在执行规划
} GIMBAL_Trajectory_t;

/* ======================== 函数声明 ======================== */

/**
 * @brief 初始化规划器，或将规划状态复位到指定角度
 */
bool GIMBAL_Trajectory_Init(GIMBAL_Trajectory_t *trajectory,
                           float position_deg);

/**
 * @brief 从当前规划状态生成到新目标的五次曲线
 * @param duration_s 到达目标的时间，单位s，必须大于零
 * @return 参数有效时返回true
 */
bool GIMBAL_Trajectory_SetTarget(GIMBAL_Trajectory_t *trajectory,
                                float target_deg,
                                float duration_s);

/**
 * @brief 按实际控制周期推进规划，结果保存在结构体中
 * @param dt_s 本次控制周期，单位s
 * @return 参数有效时返回true
 */
bool GIMBAL_Trajectory_Update(GIMBAL_Trajectory_t *trajectory,
                             float dt_s);

float GIMBAL_SmoothPitch(float target_deg);


/**
 * @brief 输入目标角度，返回端点归一化的Logistic规划角度
 * @note 首次以输入角度初始化；仅供pitch单任务调用，与五次规划状态独立。
 * @note 目标改变后从当前输出重新计时；仅保证位置连续，不保证导数连续。
 * @note 高频变化目标会反复重规划；调用者负责目标限位及反馈离线处理。
 */
float GIMBAL_SmoothPitchSigmoid(float target_deg);

#ifdef __cplusplus
}
#endif

#endif /* GIMBAL_TRAJECTORY_H */