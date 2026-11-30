#include "Gimbal_Control.h"
#include "BSP_CAN.h"
#include "PID.h"
#include "DJI.h"
#include "Data_Task.h"
#include "CanManage.h"
#include "Gimbal_Task.h"
#include "trajectory.h"
#include <math.h>
#include <string.h>


static void GIMBAL_UpdatePitchLimit(GIMBAL_Control_t *gimbal);

/* ======================== 模块变量 ======================== */

GIMBAL_Control_t gimbal;
GIMBAL_Api_t gimbal_api =
{
    .init = GIMBAL_Init,
    .update = GIMBAL_Update,
    .check_online = GIMBAL_CheckOnline,
};

/* ======================== 内部函数 ======================== */

/**
 * @brief 更新IMU输入
 */
static void GIMBAL_UpdateImu(GIMBAL_Control_t *gimbal, const IMU_Data *imu)
{
    gimbal->imu.roll = imu->roll;
    gimbal->imu.pitch = imu->pitch;
    gimbal->imu.yaw = imu->yaw;
    gimbal->imu.gyro_x = imu->wx;
    gimbal->imu.gyro_y = imu->wy;
    gimbal->imu.gyro_z = imu->wz;
}

/**
 * @brief 更新电机轴角度deg和角速度rad/s
 * @note  角度使用编码器反馈，角速度使用编码器反馈
 */
static void GIMBAL_UpdateAxis(GIMBAL_Control_t *gimbal)
{
    gimbal->axis.yaw = Wrap_pi_deg(
        GIMBAL_YAW_DIRECTION *
        ((float)gimbal->motors.yaw.feedback.angle - gimbal->axis.yaw_center_ecd) /
        GIMBAL_ENCODER_RESOLUTION * 360.0f
    );
    gimbal->axis.pitch = Wrap_pi_deg(
        GIMBAL_PITCH_DIRECTION *
        ((float)gimbal->motors.pitch.feedback.angle - gimbal->axis.pitch_center_ecd) /
        GIMBAL_ENCODER_RESOLUTION * 360.0f
    );
    gimbal->axis.gyro_yaw = gimbal->motors.yaw.feedback.cal_omega;             //电机反馈角速度，不推荐使用，精度低
    gimbal->axis.gyro_pitch = gimbal->motors.pitch.feedback.cal_omega;
}

/**
 * @brief 更新世界坐标系下的IMU数据
 */
static void GIMBAL_UpdateWorldData(GIMBAL_Control_t *gimbal)
{
    Vec3 euler = {gimbal->imu.roll * DEG2RAD,
                  gimbal->imu.pitch * DEG2RAD,
                  gimbal->imu.yaw * DEG2RAD};
    Vec3 gyro = {gimbal->imu.gyro_x,
                 gimbal->imu.gyro_y,
                 gimbal->imu.gyro_z};
    Mat3 rotation_world_gimbal = eulerToMatrix(euler.x, euler.y, euler.z);
    Vec3 gyro_world = mat3_mul_vec(rotation_world_gimbal, gyro);

    gimbal->world_data.gyro_yaw_measurement = gyro_world.z;
    gimbal->world_data.gyro_pitch_measurement = gyro_world.y;
    gimbal->world_data.yaw_projection = rotation_world_gimbal.m[2][2];
    gimbal->world_data.pitch_projection = rotation_world_gimbal.m[1][1];
}

/**
 * @brief 更新逆推底盘坐标系姿态
 */
static void GIMBAL_UpdateChassisData(GIMBAL_Control_t *gimbal)
{
    Vec3 gimbal_euler = {gimbal->imu.roll * DEG2RAD,
                         gimbal->imu.pitch * DEG2RAD,
                         gimbal->imu.yaw * DEG2RAD};
    Mat3 rotation_world_gimbal = eulerToMatrix(gimbal_euler.x, gimbal_euler.y, gimbal_euler.z);
    Mat3 rotation_chassis_gimbal = eulerToMatrix(0.0f,
                                                 gimbal->axis.pitch * DEG2RAD,
                                                 gimbal->axis.yaw * DEG2RAD);
    Mat3 rotation_world_chassis = mat3_mul(rotation_world_gimbal,
                                           mat3_trans(rotation_chassis_gimbal));

    matrixToEuler(rotation_world_chassis,
                  &gimbal->chassis_data.roll,
                  &gimbal->chassis_data.pitch,
                  &gimbal->chassis_data.yaw);
}

///**
// * @brief 根据姿态更新pitch在世界坐标系下的限位，自适应动态限位              //add_vision
// * @note 实际使用物理限位转换后的世界限位作为target限位
// */
//static void GIMBAL_UpdatePitchLimit(GIMBAL_Control_t *gimbal)
//{
//    Vec3 gimbal_euler = {gimbal->imu.roll * DEG2RAD,
//                         gimbal->imu.pitch * DEG2RAD,
//                         gimbal->imu.yaw * DEG2RAD};
//    Mat3 rotation_world_gimbal = eulerToMatrix(gimbal_euler.x, gimbal_euler.y, gimbal_euler.z);
//    Mat3 rotation_chassis_gimbal = eulerToMatrix(0.0f,
//                                                 gimbal->axis.pitch * DEG2RAD,
//                                                 gimbal->axis.yaw * DEG2RAD);
//    Mat3 rotation_world_chassis = mat3_mul(rotation_world_gimbal,
//                                           mat3_trans(rotation_chassis_gimbal));
//    Mat3 rotation_pitch_min = mat3_mul(
//        rotation_world_chassis,
//        eulerToMatrix(0.0f, gimbal->limit.mechanical_min * DEG2RAD, 0.0f)
//    );
//    Mat3 rotation_pitch_max = mat3_mul(
//        rotation_world_chassis,
//        eulerToMatrix(0.0f, gimbal->limit.mechanical_max * DEG2RAD, 0.0f)
//    );
////    float pitch_min;
////    float pitch_max;

////    matrixToEuler(rotation_pitch_min, NULL, &pitch_min, NULL);              //add_vision
////    matrixToEuler(rotation_pitch_max, NULL, &pitch_max, NULL);
//												 
//		float roll_deg = 0.0f;
//		float yaw_deg = 0.0f;
//		float pitch_min = 0.0f;         
//		float pitch_max = 0.0f;
//   matrixToEuler(rotation_pitch_min, &roll_deg, &pitch_min, &yaw_deg);
//   matrixToEuler(rotation_pitch_max, &roll_deg, &pitch_max, &yaw_deg);
//	 
//    gimbal->limit.pitch_min = fminf(pitch_min, pitch_max);
//    gimbal->limit.pitch_max = fmaxf(pitch_min, pitch_max);
//}

/**
 * @brief 更新cmd数据
 * @note 填入imu目标、视觉目标角度
 */
static void GIMBAL_UpdateCMD(GIMBAL_Control_t *gimbal)
{
    if(gimbal == NULL) return;
    gimbal->cmd.mode = GIMBAL_MODE_NORMAL;
    gimbal->cmd.yaw_delta = 0.0f;                 //普通模式每周期yaw增量，单位deg；锁中模式忽略
    gimbal->cmd.pitch_delta = 0.0f;               //普通/锁中模式每周期pitch增量，单位deg
    gimbal->cmd.yaw_target = -(vision_data.target_yaw_deg)*DEG2RAD;                //自瞄模式yaw目标，单位deg
    gimbal->cmd.pitch_target = -(vision_data.target_pitch_deg)*DEG2RAD;              //自瞄模式pitch目标，单位deg
    gimbal->cmd.auto_aim = 1U;              //add_vision
#if GIMBAL_DEBUG_SMOOTH

			gimbal->cmd.pitch_target = TRAJECTORY_SmoothPitchSigmoid((float)gimbal->cmd.pitch_target);
	//		gimbal->cmd.yaw_target = TRAJECTORY_SmoothPitchSigmoid((float)gimbal->cmd.yaw_target);
#endif
}

/**
 * @brief 更新IMU、编码器和坐标变换数据
 */
static void GIMBAL_UpdateFeedback(GIMBAL_Control_t *gimbal, const IMU_Data *imu)
{
    if (imu == NULL) return;
    GIMBAL_UpdateImu(gimbal, imu);
    GIMBAL_UpdateAxis(gimbal);
    GIMBAL_UpdateWorldData(gimbal);
    GIMBAL_UpdateChassisData(gimbal);
  //  GIMBAL_UpdatePitchLimit(gimbal);
    GIMBAL_UpdateCMD(gimbal);
}

/**
 * @brief 处理模式切换时的PID和目标初始化
 * @details 锁中模式初始化yaw、pitch归中，正常、自瞄模式保持原状态
 * @details 锁中模式单独一套pitch位置环pid；正常、自瞄模式pitch位置环同一套
 */
static void GIMBAL_EnterMode(GIMBAL_Control_t *gimbal, GIMBAL_Mode_t mode)
{
    if (mode == gimbal->last_mode) return;

    if (mode == GIMBAL_MODE_MANUAL)
    {
//        PID_Init(&gimbal->pid.pitch_position,                                    //add_vision
//                 1000.0f, 800.0f, 25.0f, 4.0f, 10.0f, GM6020_MAX_I, 0.1f);
        gimbal->target.yaw = 0.0f;
        gimbal->target.pitch = 0.0f;
    }
    else if (mode == GIMBAL_MODE_NORMAL || mode == GIMBAL_MODE_AUTO_AIM)
    {
//        PID_Init(&gimbal->pid.pitch_position,
//                 400.0f, 500.0f, 5.0f, 3.0f, 10.0f, GM6020_MAX_I, 0.1f);
        gimbal->target.yaw = gimbal->imu.yaw;
        gimbal->target.pitch = -gimbal->imu.pitch;
    }
    else
    {
        Clear_PID(&gimbal->pid.yaw_position);
        Clear_PID(&gimbal->pid.pitch_position);
        Clear_PID(&gimbal->pid.yaw_speed);
        Clear_PID(&gimbal->pid.pitch_speed);
    }
    gimbal->last_mode = mode;
}

/**
 * @brief 计算普通/自瞄模式输出
 * @note 当前pitch只位置环加重力前馈控制，yaw串级控制
 * @note 有动态限位，imu反馈角计算
 */
static void GIMBAL_ControlNormal(GIMBAL_Control_t *gimbal)
{
//    if (gimbal->target.pitch < gimbal->limit.pitch_min)
//        gimbal->target.pitch = gimbal->limit.pitch_min;
//    if (gimbal->target.pitch > gimbal->limit.pitch_max)
//        gimbal->target.pitch = gimbal->limit.pitch_max;


    PID_Angle_E(&gimbal->pid.yaw_position, gimbal->target.yaw, -vision_data.feedback_yaw_deg * DEG2RAD);               //add_vision
    PID_Angle_E(&gimbal->pid.pitch_position, gimbal->target.pitch, -vision_data.feedback_pitch_deg * DEG2RAD);

    float pitch_fdfor = GIMBAL_PitchFeedForwardCalculate(gimbal->axis.pitch);
#if 0
		float pitch_fdfor=0.0f;
	  if(gimbal->motors.pitch.feedback.rpm > 0.0f)
		{
			pitch_fdfor = GIMBAL_PitchFeedForwardCalculateDown(gimbal->axis.pitch);
		}
		else pitch_fdfor = GIMBAL_PitchFeedForwardCalculateUp(gimbal->axis.pitch);
#endif
    
    gimbal->pid.pitch_position.PID_Out = gimbal->pid.pitch_position.PID_Out + pitch_fdfor;
    PID_Base_E(&gimbal->pid.yaw_speed,
              GIMBAL_YAW_DIRECTION * gimbal->pid.yaw_position.PID_Out,
              gimbal->motors.yaw.observer.dq_est);
//		PID_Base_E(&gimbal->pid.pitch_speed,
//              GIMBAL_YAW_DIRECTION * gimbal->pid.pitch_position.PID_Out,
//              gimbal->motors.yaw.observer.dq_est);
		
		gimbal->pid.pitch_speed.PID_Out = Clamp(
        gimbal->pid.pitch_speed.PID_Out,
        -GIMBAL_ANGLE_MAX_OUTPUT,
        GIMBAL_ANGLE_MAX_OUTPUT
    );
		
		//gimbal->pid.pitch_position.PID_Out +=  pitch_fdfor;
		
    //DJI_Fun.DJI_Fill(&gimbal->motors.yaw, -gimbal->pid.yaw_speed.PID_Out);
		DJI_Fun.DJI_Fill(&gimbal->motors.yaw, gimbal->pid.yaw_speed.PID_Out);
    DJI_Fun.DJI_Fill(&gimbal->motors.pitch, gimbal->pid.pitch_position.PID_Out);
}

/**
 * @brief 计算手动模式输出
 * @note 无动态限位，motor反馈角计算
 */
static void GIMBAL_ControlManual(GIMBAL_Control_t *gimbal)
{
    if (gimbal->target.pitch < GIMBAL_PITCH_MIN_DEG)
        gimbal->target.pitch = GIMBAL_PITCH_MIN_DEG;
    if (gimbal->target.pitch > GIMBAL_PITCH_MAX_DEG)
        gimbal->target.pitch = GIMBAL_PITCH_MAX_DEG;

    PID_Angle_E(&gimbal->pid.yaw_position, 0.0f, gimbal->axis.yaw);
    PID_Angle_E(&gimbal->pid.pitch_position, gimbal->target.pitch, gimbal->axis.pitch);

    PID_DOM_E(&gimbal->pid.yaw_speed,
              GIMBAL_YAW_DIRECTION * gimbal->pid.yaw_position.PID_Out,
              gimbal->motors.yaw.feedback.rpm);
    float pitch_fdfor = GIMBAL_PitchFeedForwardCalculateDown(gimbal->axis.pitch);              //add_vision
    gimbal->pid.pitch_position.PID_Out += pitch_fdfor;
    gimbal->pid.pitch_position.PID_Out = Clamp(
        gimbal->pid.pitch_position.PID_Out,
        -GIMBAL_ANGLE_MAX_OUTPUT,
        GIMBAL_ANGLE_MAX_OUTPUT
    );

    DJI_Fun.DJI_Fill(&gimbal->motors.yaw, gimbal->pid.yaw_speed.PID_Out);
    DJI_Fun.DJI_Fill(&gimbal->motors.pitch, gimbal->pid.pitch_position.PID_Out);
}

/**
 * @brief 填充失能输出
 */
static void GIMBAL_DisableOutput(GIMBAL_Control_t *gimbal)
{
    DJI_Fun.DJI_Fill(&gimbal->motors.yaw, 0.0f);
    DJI_Fun.DJI_Fill(&gimbal->motors.pitch, 0.0f);
}

/**
 * @brief 发送云台两个电机的CAN输出
 */
static void GIMBAL_SendOutput(GIMBAL_Control_t *gimbal)
{
    DJI_Fun.DJI_Tx(gimbal->motors.yaw.hfdcan, gimbal->motors.yaw.identifier);
    DJI_Fun.DJI_Tx(gimbal->motors.pitch.hfdcan, gimbal->motors.pitch.identifier);
}

/**
 * @brief 根据指令执行云台模式
 */
static void GIMBAL_RunMode(GIMBAL_Control_t *gimbal)
{
    GIMBAL_Mode_t mode = gimbal->cmd.mode;
    if (!gimbal->online || mode > GIMBAL_MODE_AUTO_AIM)
        mode = GIMBAL_MODE_OFF;
    if (mode == GIMBAL_MODE_NORMAL && gimbal->cmd.auto_aim != 0U)     //正常模式且自瞄标志启动，自动转换为自瞄模式
        mode = GIMBAL_MODE_AUTO_AIM;

    GIMBAL_EnterMode(gimbal, mode);
    gimbal->mode = mode;
    switch (gimbal->mode)
    {
    case GIMBAL_MODE_NORMAL:
        gimbal->target.pitch += gimbal->cmd.pitch_delta;
        gimbal->target.yaw += gimbal->cmd.yaw_delta;
        GIMBAL_ControlNormal(gimbal);
        break;
    case GIMBAL_MODE_MANUAL:
        gimbal->target.pitch += gimbal->cmd.pitch_delta;
        GIMBAL_ControlManual(gimbal);
        break;
    case GIMBAL_MODE_AUTO_AIM:
        gimbal->target.pitch = gimbal->cmd.pitch_target;
        gimbal->target.yaw = gimbal->cmd.yaw_target;
        GIMBAL_ControlNormal(gimbal);
        break;
    case GIMBAL_MODE_OFF:
    default:
        GIMBAL_DisableOutput(gimbal);
        break;
    }
}

/* ======================== 函数实现 ======================== */

/**
 * @brief 初始化云台对象、电机和PID
 * @param gimbal 云台控制对象指针
 */
void GIMBAL_Init(GIMBAL_Control_t *gimbal)
{
    if (gimbal == NULL) return;
    memset(gimbal, 0, sizeof(*gimbal));
    gimbal->cmd.mode = GIMBAL_MODE_OFF;
    gimbal->mode = GIMBAL_MODE_OFF;
    gimbal->last_mode = GIMBAL_MODE_OFF;

    DJI_Fun.DJI_Init(&gimbal->motors.yaw, Shoot_Gimbal_Can, GM6020, Gimbal_DJI_Yaw);
    gimbal->motors.yaw.identifier = Gimbal_DJI_Yaw_Identi; //yaw 使用电压指令
    DJI_Fun.DJI_Init(&gimbal->motors.pitch, Shoot_Gimbal_Can, GM6020, Gimbal_DJI_Pitch);
    CANMANAGE_RegisterMotor(&gimbal->motors.yaw);
    CANMANAGE_RegisterMotor(&gimbal->motors.pitch);

	
//		PID_Init(&gimbal->pid.yaw_position, 20.0f, 0.0f, 0.0f, 3.0f, 10.0f, GM6020_MAX_V, 0.1f*DEG2RAD);
//		PID_Init(&gimbal->pid.yaw_speed, Kp_Speed_Loop, Ki_Speed_Loop, 0.0f, 3.0f, 200.0f, GM6020_MAX_V, 0.5f*RPM2RADPS);
////	  PID_Init(&gimbal->pid.yaw_speed, 1000.0f, 100.0f, 0.0f, 3.0f, 200.0f, GM6020_MAX_V, 1.0f*RPM2RADPS);
//    PID_Init(&gimbal->pid.pitch_position, 10.0f, 0.0f, 0.0f, 4.0f, 10.0f, GM6020_MAX_I, 0.1f*DEG2RAD);
//		PID_Init(&gimbal->pid.pitch_speed, kp_speed_pitch, ki_speed_pitch, 0.0f, 3.0f, 200.0f, GM6020_MAX_I, 0.5f*RPM2RADPS);
////    PID_Init(&gimbal->pid.pitch_speed, 700.0f, 10.0f, 0.0f, 3.0f, 200.0f, GM6020_MAX_I, 0.1f*RPM2RADPS);


    PID_Init(&gimbal->pid.yaw_position, 15.0f, 0.0f, 0.2f, 1.0f, 10.0f, GM6020_MAX_V, 0.0f*DEG2RAD);
    PID_Init(&gimbal->pid.yaw_speed, 4000.0f, 500.f, 0.0f, 1.0f, 200.0f, GM6020_MAX_V, 0.5f*RPM2RADPS);
    PID_Init(&gimbal->pid.pitch_position, 60000.0f, 500.0f, 2000.0f, 1.0f, 10.0f, GM6020_MAX_I, 0.1f*DEG2RAD);
    PID_Init(&gimbal->pid.pitch_speed, 4000.0f, 8000.0f, 0.0f, 1.0f, 200.0f, GM6020_MAX_I, 0.5f*RPM2RADPS);
		
//		PID_Init(&gimbal->pid.yaw_position, 10.0f, 0.0f, 0.1f, 3.0f, 10.0f, GM6020_MAX_V, 1.0f*DEG2RAD);
//    PID_Init(&gimbal->pid.yaw_speed, 2000.0f, 500.f, 0.0f, 3.0f, 200.0f, GM6020_MAX_V, 0.5f*RPM2RADPS);
//    PID_Init(&gimbal->pid.pitch_position, 10.0f, 0.0f, 0.1f, 4.0f, 10.0f, 2000.0f, 0.0f*DEG2RAD);
//    PID_Init(&gimbal->pid.pitch_speed, 2000.0f, 1000.0f, 0.0f, 3.0f, 200.0f, GM6020_MAX_I, 0.5f*RPM2RADPS);

    gimbal->axis.yaw_center_ecd = GIMBAL_YAW_CENTER_ECD;
    gimbal->axis.pitch_center_ecd = GIMBAL_PITCH_CENTER_ECD;
    gimbal->limit.mechanical_min = GIMBAL_PITCH_MIN_DEG;
    gimbal->limit.mechanical_max = GIMBAL_PITCH_MAX_DEG;
}

/**
 * @brief 执行指定对象的一次云台控制周期
 * @param gimbal 云台控制对象指针
 * @param imu 本周期IMU输入，只读
 */
void GIMBAL_Update(GIMBAL_Control_t *gimbal, const IMU_Data *imu)
{
    if (gimbal == NULL) return;
    if (imu == NULL)
    {
        GIMBAL_EnterMode(gimbal, GIMBAL_MODE_OFF);
        gimbal->mode = GIMBAL_MODE_OFF;
        GIMBAL_DisableOutput(gimbal);
        GIMBAL_SendOutput(gimbal);
        return;
    }
    GIMBAL_UpdateFeedback(gimbal, imu);
    GIMBAL_RunMode(gimbal);
    GIMBAL_SendOutput(gimbal);
}

/**
 * @brief 更新指定对象的电机在线状态
 * @param gimbal 云台控制对象指针
 */
void GIMBAL_CheckOnline(GIMBAL_Control_t *gimbal)
{
    if (gimbal == NULL) return;
    DJI_Fun.DJI_Check(&gimbal->motors.yaw);
    DJI_Fun.DJI_Check(&gimbal->motors.pitch);
    gimbal->online = gimbal->motors.yaw.online && gimbal->motors.pitch.online;
}


/**
 * @brief 拟合计算pitch重力前馈输出up
 * @param pitch 当前反馈pitch角度，deg
 */
float GIMBAL_PitchFeedForwardCalculate(float pitch)
{
    //一阶傅里叶
#if GIMBAL_FT_PITCH
	  float w = 0.0910f;
    float rad = pitch ;
    float output = -1461.0f* sinf(w*rad) +
                   -700.8f * cosf(w*rad) + (-1031.0f);
    output = Clamp(output, -GIMBAL_PITCH_Gfd_FT_max, GIMBAL_PITCH_Gfd_FT_max);
#endif    
    //一阶线性函数
#if GIMBAL_L1_PITCH
    float output =  -132.0f * pitch + (-1003.0f);
    output = Clamp(output, -GIMBAL_PITCH_Gfd_L1_max, GIMBAL_PITCH_Gfd_L1_max);
#endif
    return output;
}


//上升：`I3 = −382.661 × I1 + 329.355`
//下降：`I3 = −338.108 × I1 − 3617.981`

/**
 * @brief 拟合计算pitch重力前馈输出up
 * @param pitch 当前反馈pitch角度，deg
 */
float GIMBAL_PitchFeedForwardCalculateDown(float pitch)
{
    //一阶傅里叶
#if GIMBAL_FT_PITCH
    float rad = pitch * DEG2RAD;
    float output = GIMBAL_PITCH_Gfd_FT_a* sinf(rad) +
                   GIMBAL_PITCH_Gfd_FT_b * cosf(rad) + GIMBAL_PITCH_Gfd_FT_c;
    output = Clamp(output, -GIMBAL_PITCH_Gfd_FT_max, GIMBAL_PITCH_Gfd_FT_max);
#endif    
    //一阶线性函数
#if GIMBAL_L1_PITCH
    float output = -382.661f * pitch + (329.355f);
    output = Clamp(output, -GIMBAL_PITCH_Gfd_L1_max, GIMBAL_PITCH_Gfd_L1_max);
#endif
    return output;
}

//     线性模型 Poly1:
//     data(x) = p1*x + p2
//     系数(置信边界为 95%):
//       p1 =       118.1  (116.7, 119.5)
//       p2 =       -1298  (-1311, -1285)

/**
 * @brief 拟合计算pitch重力前馈输出down
 * @param pitch 当前反馈pitch角度，deg
 */
float GIMBAL_PitchFeedForwardCalculateUp(float pitch)
{
    //一阶傅里叶
#if GIMBAL_FT_PITCH
    float rad = pitch * DEG2RAD;
    float output = GIMBAL_PITCH_Gfd_FT_a* sinf(rad) +
                   GIMBAL_PITCH_Gfd_FT_b * cosf(rad) + GIMBAL_PITCH_Gfd_FT_c;
    output = Clamp(output, -GIMBAL_PITCH_Gfd_FT_max, GIMBAL_PITCH_Gfd_FT_max);
#endif    
    //一阶线性函数
#if GIMBAL_L1_PITCH
    float output = -338.108f * pitch + (-3617.981f);
    output = Clamp(output, -GIMBAL_PITCH_Gfd_L1_max, GIMBAL_PITCH_Gfd_L1_max);
#endif
    return output;
}
//     线性模型 Poly1:
//     data(x) = p1*x + p2
//     系数(置信边界为 95%):
//       p1 =        -132  (-132.2, -131.7)
//       p2 =       -1003  (-1005, -1001)


//     线性模型 Poly1:
//     data(x) = p1*x + p2
//     系数(置信边界为 95%):
//       p1 =       117.6  (116.2, 119)
//       p2 =       -3361  (-3374, -3348)

//     线性模型 Poly1:
//     data(x) = p1*x + p2
//     系数(置信边界为 95%):
//       p1 =       107.3  (105.6, 109)
//       p2 =       -2285  (-2303, -2267)


/**
 * @brief 拟合计算yaw阻力前馈输出
 */
float GIMBAL_YawFeedForwardCalculate(float angle_deg,float target_rpm)
{
    //3维，2元一次函数拟合
    if (!isfinite(angle_deg) || !isfinite(target_rpm))
    {
        return 0.0f;
    }

    if (target_rpm <= 0.0f)
    {
        return 0.0f;
    }
		
	float output = GIMBAL_YAW_3D_L1_c + GIMBAL_YAW_3D_L1_a*angle_deg + GIMBAL_YAW_3D_L1_b*target_rpm;
	output = Clamp(output,-GIMBAL_YAW_3D_L1_max,GIMBAL_YAW_3D_L1_max);
	return output;	
}




///**
// * @brief 根据机械剩余行程估算视觉控制坐标下的 pitch 限位
// * @note 底盘基本水平，取负后的视觉角与编码器角同方向
// */
//static void GIMBAL_UpdatePitchLimit(GIMBAL_Control_t *gimbal)
//{
//    float pitch_feedback = -vision_data.feedback_pitch_deg;
//    float pitch_axis = gimbal->axis.pitch;
//    float mechanical_min = gimbal->limit.mechanical_min;
//    float mechanical_max = gimbal->limit.mechanical_max;

//    /* 两套角度同方向，世界控制角变化量等于机械角变化量 */
//    gimbal->limit.pitch_min =
//        pitch_feedback + (mechanical_min - pitch_axis);
//    gimbal->limit.pitch_max =
//        pitch_feedback + (mechanical_max - pitch_axis);
//}