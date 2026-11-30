#ifndef FILTER_H
#define FILTER_H

#ifdef __cplusplus
extern "C"
{
#endif

/* ======================== 函数声明 ======================== */

float FILTER_LowPassUpdate(float previous_value, float input_value, float new_weight);

#ifdef __cplusplus
}
#endif

#endif /* FILTER_H */
