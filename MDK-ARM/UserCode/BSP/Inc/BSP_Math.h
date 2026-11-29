#ifndef BSP_MATH_H
#define BSP_MATH_H
#include "main.h"
#include <stdbool.h>

/*======================波形生成函数参数====================*/
//固定频率幅值sin
#define sin_amplitude_deg  (30.0f)  //幅值
#define sin_frequency_hz   (1.5f)    //频率
// 扫频（线性频率，固定幅值）
#define sweep_amp         (10.0f)   // 输入电压幅值
#define sweep_start_hz    (0.5f)     // 起始频率Hz
#define sweep_end_hz      (3.0f)    // 结束频率Hz
#define sweep_duration    (15.0f)    // 扫频总时长 20秒 (0.5Hz扫到10Hz)
#define SWEEP_TIME_S      (0.0f)
// 方波信号
#define GIMBAL_STEP_LOW_VALUE       (-5.0f)   //低电平目标
#define GIMBAL_STEP_HIGH_VALUE      (5.0f)   //高电平目标
#define GIMBAL_STEP_HOLD_MS         (2000U)  //每个电平保持时间，ms
// 梯形信号
#define GIMBAL_TRAP_DOWN_VALUE       (-16.0f)  //下限值，速度环测试时单位为rpm
#define GIMBAL_TRAP_UP_VALUE         (13.0f)   //上限值，速度环测试时单位为rpm
#define GIMBAL_TRAP_RISE_MS          (6000U)  //匀速上升时间
#define GIMBAL_TRAP_UP_HOLD_MS       (1000U)  //上限保持时间
#define GIMBAL_TRAP_FALL_MS          (6000U)  //匀速下降时间
#define GIMBAL_TRAP_DOWN_HOLD_MS     (1000U)  //下限保持时间

//一阶低通滤波             
#define LAST_F_VALUE  0.0f;     // 全局或静态变量，保存上一次的滤波结果
#define ALPHA 0.1f              // 滤波系数 (通常设为 0.01 ~ 0.3 之间，根据实际调试)

// --- 数学工具函数 ---
#define Clamp(x, lower, upper) (x >= upper ? upper : (x <= lower ? lower : x))
#define Dead(x, deadband) (x >= deadband || x <= -deadband ? x : 0)
// --- 数学常数预定义 ---
#ifndef SQRT2
#define SQRT2 1.41421356237f
#endif

#ifndef HALF_SQRT2
#define HALF_SQRT2 0.70710678118f
#endif

#ifndef M_PI
#define M_PI 3.1415926535f
#endif

#define RADPS2RPM    9.5492966f
#define RPM2RADPS    0.104719755f
#define DEG2RAD (M_PI / 180.0f)
#define RAD2DEG (180.0f / M_PI)

/* =============================== CRC 校验 =============================== */
uint8_t CRC8_DJI_Table(const uint8_t *data, uint32_t length);      // CRC8_DJI 查表法校验
uint8_t CRC8_DJI(const uint8_t *data, uint32_t length);            // CRC8_DJI 逐位运算
uint16_t CRC16_CCITT_Table(const uint8_t *data, uint32_t length);  // CRC16_CCITT 查表法校验
uint16_t crc16_ccitt(const uint8_t *data, size_t length);          // CRC16_CCITT 逐位运算
uint16_t CRC16_DJI_Table(const uint8_t *data, uint32_t length);    // CRC16_CCITT 查表法校验（DJI裁判系统）
uint16_t crc16_DJI_ccitt(const uint8_t *data, size_t length);      // CRC16_CCITT 逐位运算（DJI裁判系统）
uint16_t CRC16_CCITT_FALSE(const uint8_t *data, uint32_t length);  // CRC16_CCITT_FALSE 逐位运算
uint16_t CRC16_MODBUS_Table(const uint8_t *data, uint32_t length); // CRC16_MODBUS 查表法校验
uint16_t crc16_modbus(const uint8_t *data, size_t length);         // CRC16_MODBUS 逐位运算
uint16_t CRC16_SUM(const uint8_t *data, uint32_t length);          // CRC16 累加和校验
/* =============================== 取帧工具 =============================== */
uint32_t GetBits(const uint8_t *frame, uint16_t bit_off, uint8_t bit_len);

/* =============================== 计次工具 =============================== */
typedef struct
{
    uint32_t cur_cnt;
} Math_Cnt;
uint8_t CNT(Math_Cnt *type_cnt, uint8_t cnt);

/* =============================== 递推统计 =============================== */
typedef struct
{
    uint32_t count; // 累计的样本数
    float mean;     // 递推均值
    float m2;       // 二阶中心矩，用于计算方差 Σ(x - mean)^2
    float variance; // 方差
} Stats;
void Stats_Update(Stats *s, float x, bool is_new);
float Stats_Var(Stats *s);
float Stats_VarOf(const float *data, uint32_t len, float *mean);

/* =============================== 角度归一化 =============================== */
float Wrap_pi_deg(float angle);
float Wrap_pi_rad(float angle);

/* =============================== 线速度转电机转速 =============================== */
float Linear_to_RRM(float linear_spd, float wheel_radius);

/* =============================== 加减速计算 =============================== */
float Cal_AccDec_Time(float total_dist, float max_a, float max_v);

/* =============================== 数学函数 =============================== */
// 比例限幅
void Saturate(uint8_t num, float Data[], float limit);
// 符号函数
float sign(float s);
// 饱和函数
float sat(float s, float phi);

/*============================== 波形生成 ==========================*/
float GIMBAL_WaveStep(void);
float GIMBAL_WaveSweep(void);
float GIMBAL_WaveSin(void);
float GIMBAL_WaveTrapezoid(void);

float FirstOrderFilter(float new_value);    //一阶低通滤波


/* =============================== 2D 矩阵计算 =============================== */
/* 2x2 矩阵 */
typedef struct
{
    float m[2][2];
} Mat2;

/* 2D 向量 */
typedef struct
{
    float x, y;
} Vec2;

// ---------- 构造 ----------
Mat2 mat2_identity(void);                 // 单位阵
Mat2 mat2_zero(void);                     // 零阵
Mat2 mat2_from_array(const float arr[4]); // 从数组构造（行优先）

// ---------- 基本旋转 ----------
Mat2 R2(float angle); // 绕 z 轴旋转（二维旋转）

// ---------- 运算 ----------
Mat2 mat2_mul(Mat2 A, Mat2 B);     // C = A * B
Vec2 mat2_mul_vec(Mat2 A, Vec2 v); // v' = A * v
Mat2 mat2_trans(Mat2 A);           // A^T
Mat2 mat2_add(Mat2 A, Mat2 B);     // A + B
Mat2 mat2_sub(Mat2 A, Mat2 B);     // A - B
Mat2 mat2_scale(Mat2 A, float k);  // k * A
float mat2_det(Mat2 A);            // det(A)
Mat2 mat2_inverse(Mat2 A);         // A^-1（通用伴随法）

// ---------- 向量 ----------
Vec2 vec2_add(Vec2 a, Vec2 b);
Vec2 vec2_sub(Vec2 a, Vec2 b);
Vec2 vec2_scale(Vec2 a, float k);
float vec2_dot(Vec2 a, Vec2 b); // 点积：投影
float vec2_norm(Vec2 a);        // 模长
Vec2 vec2_normalize(Vec2 a);    // 归一化

/* =============================== 3D 矩阵计算 =============================== */
typedef struct
{
    float m[3][3];
} Mat3;   //3维矩阵
typedef struct
{
    float x, y, z;
} Vec3;   //3维向量

// ---------- 构造 ----------
Mat3 mat3_identity(void);                 // 单位阵
Mat3 mat3_zero(void);                     // 零阵
Mat3 mat3_from_array(const float arr[9]); // 从数组构造（行优先）

// ---------- 基本旋转 ----------
Mat3 Rx(float phi);   // 绕 x 轴
Mat3 Ry(float theta); // 绕 y 轴
Mat3 Rz(float psi);   // 绕 z 轴

// ---------- 欧拉角 <-> 旋转矩阵 ----------
Mat3 eulerToMatrix(float roll_rad, float pitch_rad, float yaw_rad);            // 欧拉角转旋转矩阵
void matrixToEuler(Mat3 R, float *roll_deg, float *pitch_deg, float *yaw_deg); // 旋转矩阵转欧拉角

// ---------- 运算 ----------
Mat3 mat3_mul(Mat3 A, Mat3 B);     // C = A * B
Vec3 mat3_mul_vec(Mat3 A, Vec3 v); // v' = A * v
Mat3 mat3_trans(Mat3 A);           // A^T（旋转矩阵的逆）
Mat3 mat3_add(Mat3 A, Mat3 B);     // A + B
Mat3 mat3_sub(Mat3 A, Mat3 B);     // A - B
Mat3 mat3_scale(Mat3 A, float k);  // k * A
float mat3_det(Mat3 A);            // det(A)
Mat3 mat3_inverse(Mat3 A);         // A^-1（通用伴随法）

// ---------- 向量 ----------
Vec3 vec3_add(Vec3 a, Vec3 b);
Vec3 vec3_sub(Vec3 a, Vec3 b);
Vec3 vec3_scale(Vec3 a, float k);
float vec3_dot(Vec3 a, Vec3 b);  // 点积：投影
Vec3 vec3_cross(Vec3 a, Vec3 b); // 叉积：旋转轴
float vec3_norm(Vec3 a);         // 模长
Vec3 vec3_normalize(Vec3 a);     // 归一化

#endif
