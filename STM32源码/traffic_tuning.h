#ifndef TRAFFIC_TUNING_H
#define TRAFFIC_TUNING_H

/* 场地调参。建议先校准入弯点，再校准转角，最后调出弯回线。
 * 只改数值，保留浮点数末尾的 f。改数值后 Build 并下载 C50C 的 Mec_Car 目标。
 */

/* 前进速度 */

/* 正常前进目标速度（m/s）。当前 0.12 即 12 cm/s。越大越快，实际入弯停车点也可能更靠后。 */
#define TRAFFIC_CRUISE_MPS 0.12f

/* 入弯位置 */

/* 识别左转牌后，继续巡线走多少米再发停车指令。转早就加大，0 代表立即发停车指令。 */
#define TRAFFIC_LEFT_ENTRY_M 0.00f
/* 识别右转牌后的对应距离（m）。例如 0.05 表示再走 5 cm 才发停车指令。 */
#define TRAFFIC_RIGHT_ENTRY_M 0.00f

/* 这两段距离按编码器前进量累计，停着等障碍时基本不会消耗。
 * 发停车指令后还有制动距离，现场以车实际停稳的位置为准。
 */

/* 转角和转速 */

/* 左转目标角（度，填正数）。实车左转过头就减小，转不够就增大。 */
#define TRAFFIC_LEFT_ANGLE_DEG 77.0f
/* 右转目标角（度，填正数）。右转方向由程序确定，左右分别校准。 */
#define TRAFFIC_RIGHT_ANGLE_DEG 77.0f
/* 掉头目标角（度，填正数）。用于掉头牌触发的原地转向。 */
#define TRAFFIC_UTURN_ANGLE_DEG 180.0f
/* 左转、右转和掉头全程的固定角速度（rad/s），达到目标角度后停车。 */
#define TRAFFIC_TURN_RADPS 0.90f

/* 左右变道 */

/* 识别靠左牌后，按编码器累计的向左横移距离（m），填正数。 */
#define TRAFFIC_LEFT_SHIFT_M 0.50f
/* 识别靠右牌后，按编码器累计的向右横移距离（m），填正数。 */
#define TRAFFIC_RIGHT_SHIFT_M 0.40f

/* 出弯回线 */

/* 转完并停稳后，低速对线持续的向前距离（m）。回线段太短就加大，0 关闭该阶段。 */
#define TRAFFIC_TURN_EXIT_M 0.15f
/* 出弯的前进速度上限（m/s）。偏移明显时可调低，给横移和转向留出时间。 */
#define TRAFFIC_TURN_EXIT_MPS 0.07f
/* 出弯时横向速度的上限（m/s），随新巡线帧的横向误差变化。
 * 回线太慢就加大，来回摆动就减小，0 关闭横移。看不到线时只有低速前进。
 */
#define TRAFFIC_TURN_EXIT_MAX_VY 0.04f

/* Calibration at boot and after left/right turns. */
#define TRAFFIC_CAL_SHIFT_MPS 0.04f /* lateral search speed (m/s) */
#define TRAFFIC_CAL_MAX_RADPS 0.25f /* maximum in-place alignment speed (rad/s) */

/* 巡线纠偏 */

/* 横向偏移对转向的影响。偏在一边回线慢就加大，左右来回摆就减小。 */
#define TRAFFIC_LINE_KP 0.32f
/* 相邻视觉帧横向偏移变化对转向的影响。边线跳动导致转向突变时可调低。 */
#define TRAFFIC_LINE_KD 0.02f
/* 线在画面中倾斜时的转向修正。车头斜着走、对正太慢就适当加大。 */
#define TRAFFIC_HEADING_KP 0.10f
/* 巡线纠偏的最大角速度（rad/s）。限制的是巡线，原地转弯另用上面的转速。 */
#define TRAFFIC_LINE_MAX_RADPS 0.25f
/* 巡线角速度达到上限时，前进目标速度减少的比例。0.35 表示最多减 35%。 */
#define TRAFFIC_CURVE_SLOW_FRACTION 0.35f

#endif
