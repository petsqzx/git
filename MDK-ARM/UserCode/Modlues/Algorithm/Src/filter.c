#include "filter.h"

/* ======================== 公开函数 ======================== */

/**
 * @brief 计算一阶低通滤波的本次输出
 * @param previous_value 上次滤波输出，初值由调用方指定
 * @param input_value 本次输入值
 * @param new_weight 新值权重，范围为 0.0f 至 1.0f
 * @return 本次滤波输出，由调用方保存
 */
float FILTER_LowPassUpdate(float previous_value, float input_value, float new_weight)
{
    return previous_value + new_weight * (input_value - previous_value);
}
