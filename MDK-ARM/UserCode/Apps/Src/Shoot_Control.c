#include "Shoot_Control.h"
#include "PID.h"
#include "DJI.h"
#include "BSP_CAN.h"
#include "BSP_Math.h"
#include "CanManage.h"
#include "Shoot_Task.h"
#include "Data_Task.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* ======================== 模块变量 ======================== */

SHOOT_Control_t shoot;
SHOOT_Api_t shoot_api =
{
    .init = SHOOT_Init,
    .update = SHOOT_Update,
    .check_online = SHOOT_CheckOnline,
};

/* ======================== 内部函数 ======================== */

/**
 * @brief 摩擦轮模式处理
 * @param shoot 发射控制结构体指针
 * @param cmd 本周期指令快照
 */
static void SHOOT_UpdateFlywheel(SHOOT_Control_t *shoot, const SHOOT_Command_t *cmd)
{
    //使能检测
    if (!cmd->enabled || !shoot->online)
    {
        shoot->flywheel_mode = SHOOT_FLYWHEEL_OFF;
        shoot->speed.flywheel_rpm = 0.0f;
        return;
    }
    shoot->flywheel_mode = cmd->flywheel_mode;
    shoot->speed.shot_speed_mps = cmd->shot_speed_mps;

    //直接指定转速，保留模式使能及转速限幅
    if (cmd->use_direct_rpm &&
        shoot->flywheel_mode >= SHOOT_FLYWHEEL_LOW && shoot->flywheel_mode <= SHOOT_FLYWHEEL_AUTO)
    {
        shoot->speed.flywheel_rpm = isfinite(cmd->flywheel_rpm)
                                  ? Clamp(cmd->flywheel_rpm, -SHOOT_FLYWHEEL_MAX_RPM, SHOOT_FLYWHEEL_MAX_RPM)
                                  : 0.0f;
        return;
    }

    switch (shoot->flywheel_mode)
    {
    case SHOOT_FLYWHEEL_OFF:
        shoot->speed.flywheel_rpm = 0.0f;
        break;
    case SHOOT_FLYWHEEL_LOW:
        shoot->speed.flywheel_rpm = SHOOT_FLYWHEEL_LOW_RPM;
        break;
    case SHOOT_FLYWHEEL_HIGH:
        shoot->speed.flywheel_rpm = SHOOT_FLYWHEEL_HIGH_RPM;
        break;
    case SHOOT_FLYWHEEL_AUTO:
    {
        float rpm_offset[5] = SHOOT_FLYWHEEL_RPM_OFFSETS; //摩擦轮转速偏移量
        switch (shoot->speed.shot_speed_mps)
        {
        case 15:
            shoot->speed.flywheel_rpm = 4100 - rpm_offset[0];
            break;
        case 18:
            shoot->speed.flywheel_rpm = 4500 - rpm_offset[1];
            break;
        case 22:
            shoot->speed.flywheel_rpm = 5140 - rpm_offset[2];
            break;
        case 30:
            shoot->speed.flywheel_rpm = 6870 - rpm_offset[3];
            break;
        default:
            shoot->speed.flywheel_rpm = 4100 - rpm_offset[4];
            break;
        }
        break;
    }
    default:
        shoot->flywheel_mode = SHOOT_FLYWHEEL_OFF;
        shoot->speed.flywheel_rpm = 0.0f;
        break;
    }
}

/**
 * @brief 摩擦轮控制
 * @details 根据摩擦轮目标速度和电机实际速度进行PID控制，计算电机输出电流，并填充DJI数据结构体
 * @param shoot 发射控制结构体指针
 * @param target_rpm 摩擦轮目标速度
 */
static void SHOOT_ControlFlywheel(SHOOT_Control_t *shoot, float target_rpm)
{
    //摩擦轮电机控制
    int motor_direction[2] = SHOOT_FLYWHEEL_DIRECTION; //摩擦轮电机方向
    target_rpm = Clamp(target_rpm, -SHOOT_FLYWHEEL_MAX_RPM, SHOOT_FLYWHEEL_MAX_RPM);
    PID_Base_E(&shoot->pid.flywheel_left, target_rpm * motor_direction[0], shoot->motors.flywheel_left.feedback.rpm);
    PID_Base_E(&shoot->pid.flywheel_right, target_rpm * motor_direction[1], shoot->motors.flywheel_right.feedback.rpm);
    // PID_Base_E(&shoot->pid.flywheel_left2, target_rpm * motor_direction[0], shoot->motors.flywheel_left2.feedback.rpm);      //add_dji
    // PID_Base_E(&shoot->pid.flywheel_right2, target_rpm * motor_direction[1], shoot->motors.flywheel_right2.feedback.rpm);

    //摩擦轮失能处理
    shoot->pid.flywheel_left.PID_Out = (shoot->flywheel_mode == SHOOT_FLYWHEEL_OFF) ? 0.0f : shoot->pid.flywheel_left.PID_Out;
    shoot->pid.flywheel_right.PID_Out = (shoot->flywheel_mode == SHOOT_FLYWHEEL_OFF) ? 0.0f : shoot->pid.flywheel_right.PID_Out;
    // shoot->pid.flywheel_left2.PID_Out = (shoot->flywheel_mode == SHOOT_FLYWHEEL_OFF) ? 0.0f : shoot->pid.flywheel_left2.PID_Out;      //add_dji
    // shoot->pid.flywheel_right2.PID_Out = (shoot->flywheel_mode == SHOOT_FLYWHEEL_OFF) ? 0.0f : shoot->pid.flywheel_right2.PID_Out;
    //填充摩擦轮电机数据
    DJI_Fun.DJI_Fill(&shoot->motors.flywheel_left, shoot->pid.flywheel_left.PID_Out);
    DJI_Fun.DJI_Fill(&shoot->motors.flywheel_right, shoot->pid.flywheel_right.PID_Out);
    // DJI_Fun.DJI_Fill(&shoot->motors.flywheel_left2, shoot->pid.flywheel_left2.PID_Out);      //add_dji
    // DJI_Fun.DJI_Fill(&shoot->motors.flywheel_right2, shoot->pid.flywheel_right2.PID_Out);
}

/**
 * @brief 更新供弹反馈及累计数量边界
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_UpdateFeedback(SHOOT_Control_t *shoot)
{
    //供弹电机当前角度
    shoot->feed.angle_deg = shoot->motors.feeder.feedback.angle_multi;

    //供弹电机目标限制
    if (shoot->feed.requested_shots < shoot->feed.completed_shots)
        shoot->feed.requested_shots = shoot->feed.completed_shots;
}

/**
 * @brief 同步供弹指令及新增数量，失能优先于内部恢复
 * @param shoot 发射控制结构体指针
 * @param cmd 本周期指令快照
 */
static void SHOOT_ApplyCommand(SHOOT_Control_t *shoot, const SHOOT_Command_t *cmd)
{
    //供弹模式处理（优先级仲裁：失能 > 故障锁存（需人工清除）> 堵转恢复模式(保证动作原子性) > 其他模式 ）
    if (!cmd->enabled || !shoot->online || cmd->feeder_mode == SHOOT_FEEDER_OFF)
    {
        shoot->feeder_mode = SHOOT_FEEDER_OFF;
        shoot->feed.recovery_ticks = 0;
    }
    else if (shoot->feed.jam_level == 3)
    {
        shoot->feeder_mode = SHOOT_FEEDER_OFF;
    }
    else if (shoot->feeder_mode != SHOOT_FEEDER_RECOVER)
    {
        shoot->feeder_mode = cmd->feeder_mode;
    }

    //同步发射模式，非法模式按停止处理
    switch (cmd->fire_mode)
    {
    case SHOOT_FIRE_BATCH:
    case SHOOT_FIRE_CONTINUOUS:
        shoot->feed.fire_mode = cmd->fire_mode;
        break;
    default:
        shoot->feed.fire_mode = SHOOT_FIRE_STOP;
        break;
    }

    //停止时取消排队，仅正常供弹状态接收新增数量
    if (shoot->feed.fire_mode == SHOOT_FIRE_STOP)
        shoot->feed.requested_shots = shoot->feed.completed_shots;    //拉平，相当于清空待发射队列
    else if (shoot->feeder_mode == SHOOT_FEEDER_RUN)
    {
        uint32_t requested_shots = (uint32_t)shoot->feed.requested_shots + cmd->add_shots;   //add_shots快照后上层清零
        shoot->feed.requested_shots = (requested_shots > UINT16_MAX) ? UINT16_MAX : (uint16_t)requested_shots;
    }
}

/**
 * @brief 检测堵转并更新恢复模式或故障锁定
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_CheckJam(SHOOT_Control_t *shoot)
{
    //堵转检测不能覆盖显式失能指令
    if (shoot->feeder_mode != SHOOT_FEEDER_OFF &&
        abs(shoot->motors.feeder.feedback.current) > SHOOT_JAM_CURRENT && abs(shoot->motors.feeder.feedback.rpm) < SHOOT_JAM_RPM)
    {

        shoot->feed.jam_ticks += SHOOT_JAM_TICK_STEP;
#if !NO_REVERSE
        if (shoot->feed.jam_ticks > SHOOT_JAM_THRESHOLD)
        {
            shoot->feed.jam_level = 3U; //堵转故障锁定
            shoot->feeder_mode = SHOOT_FEEDER_OFF;
        }
#endif
#if NO_REVERSE
        if (shoot->feed.jam_ticks > SHOOT_JAM_THRESHOLD)
        {
            shoot->feed.jam_level = 1; //卡弹置位，上层装载器查询，退两弹
        }
        if (shoot->feed.jam_ticks > SHOOT_JAM_THRESHOLD * 2U)
        {
            if (shoot->feeder_mode != SHOOT_FEEDER_RECOVER)
            {
                shoot->feed.recovery_ticks = 0U; //首次进入恢复时重新计时
            }

            shoot->feed.jam_level = 2U;
            shoot->feeder_mode = SHOOT_FEEDER_RECOVER;     //进入堵转恢复模式
        }
        if (shoot->feed.jam_ticks > SHOOT_JAM_THRESHOLD * 3)
        {
            shoot->feed.jam_level = 3;
            shoot->feeder_mode = SHOOT_FEEDER_OFF; //失能，需人工清除jam_level
        }
#endif
    }
    else
    {
        shoot->feed.jam_ticks = 0U;
    }
}

/**
 * @brief 供弹失能处理，保留三级堵转故障锁定
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_FeederOff(SHOOT_Control_t *shoot)
{
    //供弹失能
    if (shoot->feed.jam_level != 3)
    {
        shoot->feed.jam_ticks = 0;
        shoot->feed.jam_level = 0;
    }
    shoot->feed.requested_shots = 0;
    shoot->feed.completed_shots = 0;
    shoot->feed.target_deg = shoot->feed.angle_deg;
    shoot->feed.state = SHOOT_FEED_IDLE;
}

/**
 * @brief 装弹空闲状态：计算批次并判断是否开始供弹
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_FeedIdle(SHOOT_Control_t *shoot)
{
    shoot->feed.jam_ticks = 0;
    shoot->feed.jam_level = 0;
    //空闲状态，判断是否有发射需求
    shoot->feed.batch_completed = 0;
    shoot->feed.batch_shots = shoot->feed.requested_shots - shoot->feed.completed_shots;
    if (shoot->feed.fire_mode == SHOOT_FIRE_BATCH)
        shoot->feed.batch_shots = (shoot->feed.batch_shots > SHOOT_BATCH_LIMIT) ? SHOOT_BATCH_LIMIT : shoot->feed.batch_shots;
    else if (shoot->feed.fire_mode == SHOOT_FIRE_CONTINUOUS)
        shoot->feed.batch_shots = shoot->feed.requested_shots - shoot->feed.completed_shots;
    //有发射需求且摩擦轮已启动
    if (shoot->feed.batch_shots > 0 &&
        shoot->feed.fire_mode != SHOOT_FIRE_STOP &&
        shoot->flywheel_mode != SHOOT_FLYWHEEL_OFF && shoot->speed.flywheel_rpm != 0.0f)
    {
        shoot->feed.target_deg = shoot->feed.angle_deg + SHOOT_FEEDER_DIRECTION * SHOOT_FEED_DEG_PER_SHOT * SHOOT_FEEDER_GEAR_RATIO * shoot->feed.batch_shots;
        shoot->feed.start_deg = shoot->feed.angle_deg;
        shoot->feed.state = SHOOT_FEED_ADVANCE;
    }
}

/**
 * @brief 装弹运行状态：更新目标、完成数量及退弹切换
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_FeedAdvance(SHOOT_Control_t *shoot)
{
    //卡弹状态，退弹两发角度
    if (shoot->feed.jam_level != 0)
    {
        if (shoot->feed.jam_level == 1) //卡弹状态，退弹两发角度
        {
            shoot->feed.target_deg = shoot->feed.angle_deg - 2.0f * SHOOT_FEEDER_DIRECTION * SHOOT_FEED_DEG_PER_SHOT * SHOOT_FEEDER_GEAR_RATIO;
            shoot->feed.state = SHOOT_FEED_BACKOFF;
        }
    }
    //正常运行状态，判断成功发射数量
    else
    {
        //停火模式
        if (shoot->feed.fire_mode == SHOOT_FIRE_STOP)
        {
            shoot->feed.target_deg = shoot->feed.angle_deg;
            if (abs(shoot->motors.feeder.feedback.rpm) < SHOOT_FEED_READY_RPM)
                shoot->feed.requested_shots = shoot->feed.completed_shots;
        }
        else
        {
            //单发模式
            if (shoot->feed.fire_mode == SHOOT_FIRE_BATCH)
                shoot->feed.target_deg = shoot->feed.start_deg +
                                            SHOOT_FEEDER_DIRECTION * SHOOT_FEED_DEG_PER_SHOT * SHOOT_FEEDER_GEAR_RATIO * shoot->feed.batch_shots;

            //连发模式
            if (shoot->feed.fire_mode == SHOOT_FIRE_CONTINUOUS)
                shoot->feed.target_deg = shoot->feed.start_deg +
                                            SHOOT_FEEDER_DIRECTION * SHOOT_FEED_DEG_PER_SHOT * SHOOT_FEEDER_GEAR_RATIO *
                                                (shoot->feed.requested_shots - shoot->feed.completed_shots + shoot->feed.batch_completed);

            //计算已发射数量
            float degrees_per_shot = fabsf(SHOOT_FEED_DEG_PER_SHOT) * SHOOT_FEEDER_GEAR_RATIO;     //计算每发需要多少转（转子侧），°
            uint16_t passed_shots = (uint16_t)(((fabsf)(shoot->feed.angle_deg - shoot->feed.start_deg) + SHOOT_FEED_READY_DEG) / degrees_per_shot);   //记录已经发出几发
            if (passed_shots - shoot->feed.batch_completed > 0)
            {
                shoot->feed.completed_shots += (passed_shots - shoot->feed.batch_completed);
                shoot->feed.batch_completed = passed_shots;
            }
        }
        //到位判断
        if (fabsf(shoot->feed.angle_deg - shoot->feed.target_deg) < SHOOT_FEED_READY_DEG &&
            abs(shoot->motors.feeder.feedback.rpm) < SHOOT_FEED_READY_RPM) //到位状态，进入稳定状态
        {
            shoot->feed.state = SHOOT_FEED_IDLE;
        }
    }
}

/**
 * @brief 内部堵转退弹状态：等待到位后返回空闲
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_FeedBackoff(SHOOT_Control_t *shoot)
{
    //退弹状态，反转两发弹丸角度后恢复任务
    if (fabsf(shoot->feed.angle_deg - shoot->feed.target_deg) < SHOOT_FEED_READY_DEG &&
        abs(shoot->motors.feeder.feedback.rpm) < SHOOT_FEED_READY_RPM) //到位状态，恢复任务
    {
        shoot->feed.state = SHOOT_FEED_IDLE;
    }
}

/**
 * @brief 调度正常供弹模式下的装弹状态机
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_RunFeedState(SHOOT_Control_t *shoot)
{
    switch (shoot->feed.state)
    {
    case SHOOT_FEED_IDLE:
        SHOOT_FeedIdle(shoot);
        break;
    case SHOOT_FEED_ADVANCE:
        SHOOT_FeedAdvance(shoot);
        break;
    case SHOOT_FEED_BACKOFF:
        SHOOT_FeedBackoff(shoot);
        break;
    }
}

/**
 * @brief 外部退弹模式：持续按退弹速度运行
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_FeederReverse(SHOOT_Control_t *shoot)
{
    //退弹
    shoot->feed.target_deg = shoot->feed.angle_deg;
    shoot->feed.target_rpm = -SHOOT_FEEDER_DIRECTION * SHOOT_FEEDER_REVERSE_RPM;
    shoot->feed.state = SHOOT_FEED_IDLE;
}

/**
 * @brief 供弹重启模式：执行堵转恢复并判断恢复完成
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_FeederRecover(SHOOT_Control_t *shoot)
{
    //重启
    shoot->feed.target_deg = shoot->feed.angle_deg;
    shoot->feed.target_rpm = -SHOOT_FEEDER_DIRECTION * SHOOT_FEEDER_REVERSE_RPM;
    shoot->feed.state = SHOOT_FEED_IDLE;
    if (shoot->feed.recovery_ticks < UINT16_MAX)
        shoot->feed.recovery_ticks++;
    if (abs(shoot->motors.feeder.feedback.current) < SHOOT_JAM_CURRENT && abs(shoot->motors.feeder.feedback.rpm) > SHOOT_JAM_RPM)
    {
        if (shoot->feed.recovery_ticks > SHOOT_JAM_THRESHOLD + 100U)
        {
            shoot->feed.recovery_ticks = 0U; //结束本次恢复计时
            shoot->feeder_mode = SHOOT_FEEDER_RUN;
        }
    }
    else
        shoot->feed.recovery_ticks = 0;
}

/**
 * @brief 调度供弹模式，内部状态仅在正常供弹模式下运行
 * @param shoot 发射控制结构体指针
 */
static void SHOOT_RunFeederMode(SHOOT_Control_t *shoot)
{
    switch (shoot->feeder_mode)
    {
    case SHOOT_FEEDER_OFF:
        SHOOT_FeederOff(shoot);
        break;
    case SHOOT_FEEDER_RUN:
        SHOOT_RunFeedState(shoot);
        break;
#if !NO_REVERSE
    case SHOOT_FEEDER_REVERSE:
    case SHOOT_FEEDER_RECOVER:
    shoot->feeder_mode = SHOOT_FEEDER_OFF;
    SHOOT_FeederOff(shoot);
    break;
#endif
#if NO_REVERSE
    case SHOOT_FEEDER_REVERSE:
        SHOOT_FeederReverse(shoot);
        break;
    case SHOOT_FEEDER_RECOVER:
        SHOOT_FeederRecover(shoot);
        break;
#endif
    default:
        shoot->feeder_mode = SHOOT_FEEDER_OFF;
        break;
    }
}

/**
 * @brief 供弹状态总调度：反馈、指令、保护、模式执行
 * @param shoot 发射控制结构体指针
 * @param cmd 本周期指令快照
 */
static void SHOOT_UpdateFeeder(SHOOT_Control_t *shoot, const SHOOT_Command_t *cmd)
{
    SHOOT_UpdateFeedback(shoot);
    SHOOT_ApplyCommand(shoot, cmd);
    SHOOT_CheckJam(shoot);
    SHOOT_RunFeederMode(shoot);
}

/**
 * @brief 供弹控制
 * @details 根据供弹模式和目标角度控制供弹电机
 * @param shoot 发射控制结构体指针
 * @param target_deg 供弹电机目标角度(电机侧多圈角度)
 */
static void SHOOT_ControlFeeder(SHOOT_Control_t *shoot, float target_deg)
{
    //位置环控制
    PID_Base_E(&shoot->pid.feeder_pos, target_deg, shoot->motors.feeder.feedback.angle_multi);

    //速度环输入选择
    shoot->feed.target_rpm = (shoot->feeder_mode == SHOOT_FEEDER_REVERSE || shoot->feeder_mode == SHOOT_FEEDER_RECOVER) ? -SHOOT_FEEDER_DIRECTION*SHOOT_FEEDER_REVERSE_RPM : shoot->pid.feeder_pos.PID_Out;

    //速度环控制
    PID_Base_E(&shoot->pid.feeder_speed, shoot->feed.target_rpm, shoot->motors.feeder.feedback.rpm);

    //供弹失能处理
    shoot->pid.feeder_speed.PID_Out = (shoot->feeder_mode == SHOOT_FEEDER_OFF) ? 0.0f : shoot->pid.feeder_speed.PID_Out;

    //填充供弹电机数据
    DJI_Fun.DJI_Fill(&shoot->motors.feeder, shoot->pid.feeder_speed.PID_Out);
}

/* ======================== 函数实现 ======================== */

/**
 * @brief 初始化发射控制
 * @param shoot 发射控制结构体指针
 */
void SHOOT_Init(SHOOT_Control_t *shoot)
{
    //仅启动时初始化一次
    memset(shoot, 0, sizeof(*shoot));
    shoot->cmd.shot_speed_mps = 15;
    //初始化电机参数
    DJI_Fun.DJI_Init(&shoot->motors.flywheel_left, Shoot_Gimbal_Can, M3508, Shoot_Fric_L);
    DJI_Fun.DJI_Init(&shoot->motors.flywheel_right, Shoot_Gimbal_Can, M3508, Shoot_Fric_R);
    // DJI_Fun.DJI_Init(&shoot->motors.flywheel_left2, Shoot_Gimbal_Can, M3508, Shoot_Fric_L2);    //add_dji
    // DJI_Fun.DJI_Init(&shoot->motors.flywheel_right2, Shoot_Gimbal_Can, M3508, Shoot_Fric_R2);

    DJI_Fun.DJI_Init(&shoot->motors.feeder, Shoot_Gimbal_Can, M2006, Shoot_Supply);
    CANMANAGE_RegisterMotor(&shoot->motors.flywheel_left);
    CANMANAGE_RegisterMotor(&shoot->motors.flywheel_right);
    // CANMANAGE_RegisterMotor(&shoot->motors.flywheel_left2);         //add_dji
    // CANMANAGE_RegisterMotor(&shoot->motors.flywheel_right2);
    CANMANAGE_RegisterMotor(&shoot->motors.feeder);
    //初始化PID参数
    PID_Init(&shoot->pid.flywheel_left, 4.0f, 0.0f, 0.0f, 0.0f, 0.0f, SHOOT_FLYWHEEL_MAX_CURRENT, 20.0f);
    PID_Init(&shoot->pid.flywheel_right, 4.0f, 0.0f, 0.0f, 0.0f, 0.0f, SHOOT_FLYWHEEL_MAX_CURRENT, 20.0f);
    // PID_Init(&shoot->pid.flywheel_left2, 4.0f, 0.0f, 0.0f, 0.0f, 0.0f, SHOOT_FLYWHEEL_MAX_CURRENT, 20.0f);     //add_dji
    // PID_Init(&shoot->pid.flywheel_right2, 4.0f, 0.0f, 0.0f, 0.0f, 0.0f, SHOOT_FLYWHEEL_MAX_CURRENT, 20.0f);
    PID_Init(&shoot->pid.feeder_pos, 3.2f, 0.0f, 0.005f, 0.0f, 0.0f, SHOOT_FEEDER_MAX_RPM, 100.0f);
    PID_Init(&shoot->pid.feeder_speed, 5.0f, 0.0f, 0.0f, 0.0f, 0.0f, SHOOT_FEEDER_MAX_CURRENT, 100.0f);
    //初始化发射模式
    shoot->flywheel_mode = SHOOT_FLYWHEEL_OFF;
    shoot->feeder_mode = SHOOT_FEEDER_OFF;
    shoot->speed.shot_speed_mps = 15;
}

/**
 * @brief 发射控制
 */
void SHOOT_Update(SHOOT_Control_t *shoot)
{
    //每周期读取一次指令快照；多任务并发写入时需由上层同步
    SHOOT_Command_t cmd = shoot->cmd;
	
  //   cmd.enabled = vision_data.fire_valid;                                                    //add_vision
		static uint32_t last_vofa_tick;                           //3ms发一次，单发
     uint32_t fire_tick = HAL_GetTick();
     if ((uint32_t)(fire_tick - last_vofa_tick) >= 3000U)
     {
			  cmd.add_shots++;
        last_vofa_tick = fire_tick;
	 }
		 
    //失能优先于所有状态机，复位待执行动作并直接输出零电流
    if (!cmd.enabled || !shoot->online)
    {
        shoot->flywheel_mode = SHOOT_FLYWHEEL_OFF;
        shoot->feeder_mode = SHOOT_FEEDER_OFF;
        shoot->speed.flywheel_rpm = 0.0f;
        
        //拨弹盘保持当前位置，不产生运动
        memset(&shoot->feed, 0, sizeof(shoot->feed));
        shoot->feed.angle_deg = shoot->motors.feeder.feedback.angle_multi;
        shoot->feed.target_deg = shoot->feed.angle_deg;
        shoot->feed.start_deg = shoot->feed.angle_deg;

        Clear_PID(&shoot->pid.flywheel_left);
        Clear_PID(&shoot->pid.flywheel_right);
        // Clear_PID(&shoot->pid.flywheel_left2);         //add_dji
        // Clear_PID(&shoot->pid.flywheel_right2);
        Clear_PID(&shoot->pid.feeder_pos);
        Clear_PID(&shoot->pid.feeder_speed);
        DJI_Fun.DJI_Fill(&shoot->motors.flywheel_left, 0.0f);
        DJI_Fun.DJI_Fill(&shoot->motors.flywheel_right, 0.0f);
        // DJI_Fun.DJI_Fill(&shoot->motors.flywheel_left2, 0.0f);     //add_dji
        // DJI_Fun.DJI_Fill(&shoot->motors.flywheel_right2, 0.0f);
        DJI_Fun.DJI_Fill(&shoot->motors.feeder, 0.0f);
        DJI_Fun.DJI_Tx(Shoot_Gimbal_Can, Shoot_DJI_Identi);
        return;
    }
    SHOOT_UpdateFlywheel(shoot, &cmd);
    SHOOT_ControlFlywheel(shoot, shoot->speed.flywheel_rpm);
    SHOOT_UpdateFeeder(shoot, &cmd);
    SHOOT_ControlFeeder(shoot, shoot->feed.target_deg);
    DJI_Fun.DJI_Tx(Shoot_Gimbal_Can, Shoot_DJI_Identi);
}

/**
 * @brief 发射检查，三电机均在线online才置1
 * @param shoot 发射控制结构体指针
 */
void SHOOT_CheckOnline(SHOOT_Control_t *shoot)
{
    DJI_Fun.DJI_Check(&shoot->motors.flywheel_left);
    DJI_Fun.DJI_Check(&shoot->motors.flywheel_right);
    // DJI_Fun.DJI_Check(&shoot->motors.flywheel_left2);      //add_dji
    // DJI_Fun.DJI_Check(&shoot->motors.flywheel_right2);
    DJI_Fun.DJI_Check(&shoot->motors.feeder);
#if !SHOOT_DEBUG_ONLY_FEEDER
    if (shoot->motors.flywheel_left.online == 0 || shoot->motors.flywheel_right.online == 0 || shoot->motors.feeder.online == 0)
	//	if (shoot->motors.flywheel_left.online == 0 || shoot->motors.flywheel_right.online == 0 )
    {
        shoot->online = 0;
    }
#endif
#if SHOOT_DEBUG_ONLY_FEEDER
    if(shoot->motors.feeder.online == 0) shoot->online = 0;
#endif
    else
    {
        shoot->online = 1;
    }
}

