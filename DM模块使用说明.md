# DM 模块使用说明

## 模块与范围

保留现有 `DJI.c/h` 和 `DJI_Fun` 调用方式。新增 `Modlues/Device/Inc/dm.h`、`Src/dm.c`，独立完成达妙 MIT 协议打包与反馈解析，不依赖旧 `dm_motor`、`dm_control`。

`CanManage` 新增 `CANMANAGE_RegisterDM()`，最多登记 8 台达妙电机。旧达妙源文件从 Keil 构建列表移除，磁盘文件保留；移除测试任务旧头文件引用、云台任务旧初始化和使能调用。新模块不会自动让电机运动，按下方示例接到实际控制任务。

## 初始化：CAN 启动之前

```c
#include "dm.h"
#include "CanManage.h"

static DM_Motor_t yaw_dm;

/* 放入现有任务创建函数，位于 BSP_CAN_StartSelected 前 */
const DM_Config_t config = {
    .hfdcan = &hfdcan2,
    .motor_id = 1U,
    .master_id = 0x11U,
    .offline_ms = 100U,
    .limits = {
        .position_max_rad = 12.5f,
        .velocity_max_radps = 30.0f,
        .torque_max_n_m = 10.0f,
    },
};

if (!DM_Init(&yaw_dm, &config) || !CANMANAGE_RegisterDM(&yaw_dm))
{
    return 0U;
}
/* 后续沿用工程已有 CAN 启动语句，不重复启动。 */
```

量程示例来自此前 J4310-2EC 配置，必须核对电机实际固件参数。电机上位机设置为 MIT、控制 ID 1、Master ID 17（0x11）、与板端一致的波特率（当前 CAN2 为 1 Mbit/s）。软件不会修改电机端设置。

实例必须长期有效，初始化和注册仅在 CAN 启动前执行。注册期间不可修改配置或重新初始化；清空注册表需先停止接收。检查总线所有控制/反馈 ID，不能与 DJI 或其他设备发生冲突；注册表检查不能代替整条总线的 ID 规划。

## 任务：使能、读取、发送

任务启动后调用 `DM_Enable(&yaw_dm)`，检查返回值，再等待已使能反馈。电机应先上电就绪；应用可按固定间隔有限重试，驱动不会自动使能或清错。

任务循环示例：

```c
DM_Feedback_t feedback = {0};
DM_MIT_Command_t command = {0};

if (DM_GetFeedback(&yaw_dm, &feedback) && feedback.online &&
    feedback.status == DM_STATUS_ENABLED)
{
    command.position_rad = target_rad; //应用层设置并限制在机械允许范围内
    command.kp = position_kp;           //应用层调试参数
    command.kd = velocity_kd;
    if (DM_SendMIT(&yaw_dm, &command) != HAL_OK)
    {
        /* 记录发送失败，按应用策略处理；不要在这里忙等。 */
    }
}
osDelay(2U);
```

示例中的 `target_rad`、`position_kp`、`velocity_kd` 由应用定义。位置为 rad、速度为 rad/s、力矩为 N·m，均为电机协议输出轴物理量；不隐式换算外部减速比、方向或零点。MIT 指令包含位置、速度、Kp、Kd、前馈力矩；Kp 为 0~500，Kd 为 0~5，越协议量程或非有限参数直接拒绝发送。机械限位和实际输出限幅由控制层负责。

初次测试可使用 Kp=0、Kd=0、前馈力矩=0 的无主动保持目标确认通信；不要把回零位置指令误当作零力矩。正常目标需周期发送，超时保护应在电机端配置。当前初版仅支持 MIT，不提供速度模式、模式在线切换和保存零点接口。

## 反馈与停止

- `DM_GetFeedback()` 返回值代表读取接口成功，`received` 表示确实收到反馈，`online` 表示未超时；故障电机也可能在线。
- `status`：0 为失能，1 为使能，8~0xE 为故障。查看 `last_rx_ms` 是否持续更新，位置是否随轴变化。
- CAN 中断只负责反馈解析，任务通过临界区复制一致快照。不要直接读取共享 `motor.feedback` 进行控制；其中 `online` 不维护，在线状态以 API 输出为准。
- CAN 接收中断必须能被 FreeRTOS 临界区屏蔽；当前 CAN2 优先级及屏蔽阈值均为 5。所有发送接口由一个任务调用，共用同一 CAN 的其他发送也需由任务串行化或互斥。
- `DM_Disable()` 撤去主动保持力，调用前应退出正常目标发送；`DM_ClearError()` 仅清错，不自动重新使能。
- `BSP_CAN_SendStd()` 和达妙发送接口返回 HAL_OK 仅表示提交硬件队列成功，HAL_BUSY 表示队列满，HAL_ERROR 表示参数或外设状态等错误；实际执行需看反馈。
- CAN 回调按总线和 Master ID 自动分发，无需为每台电机写额外判断。旧 `CANMANAGE_HandleRxFrame()` 是兼容接口，直接调用时必须保证输入是有效标准数据帧且缓冲区至少 8 字节；正常 HAL 路径已校验。

## 验证范围

使用本机 ARM Compiler 5 编译工程 64 个源/汇编文件并进行独立链接检查；该验证不替代 Keil 原工程的 scatter 配置和下载步骤。未连接电机进行实机验证，下载前请在 Keil 重新构建。现有 DJI 测试任务和 VOFA 数据内容保留。
