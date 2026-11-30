#ifndef WAVEFORM_H
#define WAVEFORM_H

#ifdef __cplusplus
extern "C"
{
#endif

/* ======================== 可配置参数 ======================== */

//固定频率和幅值的正弦波
#define WAVEFORM_SIN_AMPLITUDE_DEG   (30.0f)  //角度幅值，单位 deg
#define WAVEFORM_SIN_FREQUENCY_HZ    (1.5f)  //频率，单位 Hz

//固定幅值、频率线性变化的扫频信号
#define WAVEFORM_SWEEP_AMPLITUDE     (10.0f)  //输入电压幅值
#define WAVEFORM_SWEEP_START_HZ      (0.5f)  //起始频率，单位 Hz
#define WAVEFORM_SWEEP_END_HZ        (3.0f)  //结束频率，单位 Hz
#define WAVEFORM_SWEEP_DURATION_S    (15.0f)  //扫频总时长，单位 s

//周期性阶跃信号
#define WAVEFORM_STEP_LOW_VALUE      (-5.0f)  //低电平目标
#define WAVEFORM_STEP_HIGH_VALUE     (5.0f)  //高电平目标
#define WAVEFORM_STEP_HOLD_MS        (2000U)  //每个电平的保持时间，单位 ms

//周期性梯形信号
#define WAVEFORM_TRAP_DOWN_VALUE     (-16.0f)  //下限值，速度环测试时单位为 rpm
#define WAVEFORM_TRAP_UP_VALUE       (13.0f)  //上限值，速度环测试时单位为 rpm
#define WAVEFORM_TRAP_RISE_MS        (6000U)  //匀速上升时间，单位 ms
#define WAVEFORM_TRAP_UP_HOLD_MS     (1000U)  //上限保持时间，单位 ms
#define WAVEFORM_TRAP_FALL_MS        (6000U)  //匀速下降时间，单位 ms
#define WAVEFORM_TRAP_DOWN_HOLD_MS   (1000U)  //下限保持时间，单位 ms

/* ======================== 函数声明 ======================== */

float WAVEFORM_GenerateSin(void);
float WAVEFORM_GenerateSweep(void);
float WAVEFORM_GenerateStep(void);
float WAVEFORM_GenerateTrapezoid(void);

#ifdef __cplusplus
}
#endif

#endif /* WAVEFORM_H */
