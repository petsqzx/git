#ifndef BSP_CAN_CONFIG_H
#define BSP_CAN_CONFIG_H

#include <stdint.h>

/* ======================== 编译期 CAN 能力配置 ======================== */
//适配板子，如果板子不支持某个CAN，直接ban掉

#define BSP_CAN1_ENABLED    0U
#define BSP_CAN2_ENABLED    1U
#define BSP_CAN3_ENABLED    0U

/* ======================== 运行时 CAN 通道掩码 ======================== */

#define BSP_CAN_CHANNEL_1   (1UL << 0U)
#define BSP_CAN_CHANNEL_2   (1UL << 1U)
#define BSP_CAN_CHANNEL_3   (1UL << 2U)

#endif /* BSP_CAN_CONFIG_H */
