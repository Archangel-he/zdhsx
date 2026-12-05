#ifndef LAB3_INTERNAL_H
#define LAB3_INTERNAL_H
/* 固定采集和通信设置，日常无需调整。 */
#define LAB_RANGE_MIN_MM          20U   /* 最小可信测距；小于它按无效停车 */
#define LAB_RANGE_MAX_MM          4000U /* 最大可信测距 */
#define LAB_RANGE_MAX_AGE_MS      250U  /* 最长允许测量年龄，过期停车 */
#define LAB3_IMU_MAX_AGE_MS       150U  /* 姿态年龄上限，ms */
#define LAB3_LINK_TIMEOUT_MS      200U  /* 合法报文接收超时，ms；C50C */

/* 5. C10B 采集和输出节拍，单位 ms。勿为了响应更快随意缩短测距周期。 */

#define LAB3_ECHO_TIMEOUT_MS      35U
#define LAB3_UPLINK_PERIOD_MS     50U   /* C10B→C50C 报文发送间隔 */
#define LAB3_DEBUG_PERIOD_MS      250U  /* USART1 文本输出间隔 */
#define LAB3_DISPLAY_PERIOD_MS    100U  /* C10B OLED 刷新间隔 */
#define LAB3_STATS_MAX_AGE_MS     700U  /* C10B 回传统计过期后显示横线 */

/* 6. 舵机演示（不用舵机时不必改），脉宽单位 us。 */
#define LAB3_SERVO_CENTER_US      1500U
#define LAB3_SERVO_LEFT_US        1200U
#define LAB3_SERVO_RIGHT_US       1800U
#define LAB3_SERVO_SETTLE_MS      250U
#define LAB3_KEY_DEBOUNCE_MS      300U


#define LAB3_STOP_SPEED_MPS 0.01f
#define LAB3_POSITION_TOL_M 0.015f
#if LAB3_RANGE_PERIOD_MS < 60 || LAB3_ECHO_TIMEOUT_MS >= LAB3_RANGE_PERIOD_MS
#error Invalid_sonar_period
#endif
#if LAB_RANGE_STOP_MM < LAB_RANGE_MIN_MM || LAB_RANGE_STOP_MM > LAB_RANGE_MAX_MM
#error Invalid_obstacle_distance
#endif
#if LAB_RANGE_MAX_AGE_MS <= LAB3_RANGE_PERIOD_MS
#error Range_age_must_exceed_period
#endif
#endif
