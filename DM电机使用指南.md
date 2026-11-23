# DM 达妙电机使用指南

适用于当前工程的 `dm_motor.c/h` 驱动和 `dm_control.c/h` 接口，当前控制对象为 `yaw_motor`，驱动量程针对 DM-J4310-2EC。使用前核对实际电机型号与协议量程。

## 1. 电机配置

在达妙上位机中设置，与 `DM_Motor_Init()` 保持一致：

| 项目 | 当前配置 |
| --- | --- |
| 总线 | CAN2，经典 CAN 标准帧 |
| 波特率 | 与 MCU CAN2 一致，当前工程配置为 1 Mbit/s |
| 控制模式 | MIT |
| 控制 ID | 1（0x01） |
| 反馈 Master ID | 17（0x11） |
| 软件离线阈值 | 100 ms |
| 外部传动比 | 1.0，无额外减速机构 |

修改反馈 ID 时，需同步修改 `CanManage.c` 中的 `0x11U`。软件初始化不会修改电机实际模式、ID 或波特率。电机接板上 CAN 收发器的 CANH/CANL，供电及终端电阻按硬件要求配置。

## 2. 调用顺序

1. 将 `dm_motor.c`、`dm_control.c` 加入 Keil 工程，调用处包含 `dm_control.h`。
2. 在 `Test_TaskCreate()` 中调用 `DM_Motor_Init()`，然后启动 CAN2，再创建任务。
3. 在 `Test_Task()` 启动阶段调用一次 `DM_Motor_Enable()`。
4. 任务循环先调用 `DM_Motor_Update()`，返回 true 后发送目标。

```c
/* 任务循环中的基本调用 */
if (DM_Motor_Update())
{
    DM_Motor_SetMit(target_rad, 0.0f, kp, kd, torque_ff);
}
osDelay(1U);
```

`target_rad`、`kp`、`kd`、`torque_ff` 是应用层自行定义的目标与参数。当前 RTOS 为 1000 Hz，`osDelay(1U)` 为 1 个系统节拍，实际周期还包含任务运行时间。当前只启用测试任务；不要同时让多个任务初始化或控制同一电机，也不要重复启动 CAN2。

## 3. MIT 接口参数

```c
DM_Motor_SetMit(position_rad, velocity_radps, kp, kd, torque_n_m);
```

- `position_rad`：目标角度，单位 rad；角度转弧度为 `角度 × π / 180`。
- `velocity_radps`：目标角速度，单位 rad/s。
- `kp`：位置刚度；`kd`：速度阻尼。
- `torque_n_m`：前馈力矩，单位 N·m，不是 DJI 电机的电流/电压控制数值。

控制关系约为：`力矩 = kp × 位置误差 + kd × 速度误差 + 前馈力矩`。

当前测试调用 `DM_Motor_SetMit(0.0f, 0.0f, 20.0f, 1.0f, 0.0f)` 表示拉向并保持 0 rad，并非零输出。参数需按机构调试，目标应限制在实际机械范围内。MIT 模式不使用 `velocity_limit_radps` 限速。

当前软件为 MIT 模式，`DM_Motor_SetVelocity()` 不会发送速度命令，且它尚未在头文件公开声明。若改为速度模式，需要同步修改电机模式、软件配置和应用调用。

## 4. 反馈与判断

接收链路：CAN2 中断 → `CANMANAGE_ReadFifo()` 检查帧类型、长度及 ID → `dm_motor_on_rx()` → `yaw_motor`。

调试时观察：

| 变量 | 含义 |
| --- | --- |
| `yaw_motor.last_rx_ms` | 应随反馈持续更新 |
| `yaw_motor.measurement.status_code` | 0：失能；1：使能；8～0xE：故障 |
| `yaw_motor.measurement.angle_rad` | 反馈角度，rad |
| `yaw_motor.measurement.speed_radps` | 反馈速度，rad/s |
| `yaw_motor.measurement.torque_n_m` | 反馈力矩，N·m |
| `yaw_motor.offline` | 超过 100 ms 没有反馈时置 true |

`DM_Motor_Update()` 已在临界区内更新离线状态并检查使能反馈；正常任务不要无保护地复制整份共享反馈。CAN2 中断优先级和 FreeRTOS 临界区阈值当前均为 5，修改优先级后需重新核对。当前测试任务的 VOFA 仍发送 DJI 数据，不是达妙数据。

## 5. 停止与排查

需要失能时，在控制任务中停止正常目标发送，再调用底层驱动：

```c
dm_frame_t frame = {0};

if (dm_motor_cmd_disable(&yaw_motor, &frame) == DM_OK)
{
    FDCAN_Tx(&hfdcan2, frame.id, frame.data, FDCAN_DLC_BYTES_8);
}
```

失能会撤去主动保持力。断线后报文可能无法到达，需配置电机自身的通信超时保护；软件 `offline` 只停止正常指令，不会自动失能。

- 先确认完整编译成功，再下载新程序。若 ARM Compiler 5 报 `_Static_assert` 错误，需要将驱动中的编译期断言改成兼容写法；本次注释更新不修改驱动。
- 无反馈：检查供电、接线、波特率和反馈 ID。
- 有反馈但状态不是 1：检查使能及故障。当前使能只发一次，无自动重试，电机应先就绪。
- 当前 `FDCAN_Tx()` 不返回 HAL 结果，调用完成不等于发送成功；必要时在 HAL 发送位置调试返回值。
- 当前 `Test_Task` 还调用 DJI 测试逻辑，会发送 `0x200` 报文；它不是达妙控制帧。
