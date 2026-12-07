#ifndef TRAFFIC_TUNING_H
#define TRAFFIC_TUNING_H

/* 场地调参。修改后编译 C50C 的 Mec_Car 目标。 */
#define TRAFFIC_CRUISE_MPS 0.12f
#define TRAFFIC_LEFT_ANGLE_DEG 90.0f
#define TRAFFIC_RIGHT_ANGLE_DEG 90.0f
#define TRAFFIC_UTURN_ANGLE_DEG 180.0f
/* 识别后到发出刹车指令前，按编码器累计向前行驶的距离。 */
#define TRAFFIC_LEFT_ENTRY_M 0.00f
#define TRAFFIC_RIGHT_ENTRY_M 0.00f
#define TRAFFIC_TURN_EXIT_M 0.15f /* 转完后低速对线的路程，0 关闭 */
#define TRAFFIC_TURN_EXIT_MPS 0.07f
#define TRAFFIC_TURN_EXIT_MAX_VY 0.04f /* 麦轮横移回线的速度上限，0 禁用 */

#define TRAFFIC_CRUISE_MPS 0.12f
#define TRAFFIC_TURN_RADPS 0.45f
#define TRAFFIC_TURN_SLOW_RADPS 0.18f
#define TRAFFIC_TURN_SLOW_RAD 0.25f
#define TRAFFIC_LINE_KP 0.32f
#define TRAFFIC_LINE_KD 0.02f
#define TRAFFIC_HEADING_KP 0.10f
#define TRAFFIC_LINE_MAX_RADPS 0.25f
#define TRAFFIC_CURVE_SLOW_FRACTION 0.35f /* 纠偏达到角速度上限时的减速比例 */
#endif
