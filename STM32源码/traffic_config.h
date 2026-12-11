#ifndef TRAFFIC_CONFIG_H
#define TRAFFIC_CONFIG_H
#include "traffic_tuning.h"
#define TRAFFIC_TURN_SIGN 1.0f /* positive chassis Vz = left */
#define TRAFFIC_ODOM_SIGN 1.0f /* positive measured wz = left */
#define TRAFFIC_ODOM_SCALE 1.0f /* calibrate after checking wheel geometry */
#define TRAFFIC_TURN_TOL_RAD 0.012f
#define TRAFFIC_TURN_TIMEOUT_MS 15000U /* commanded rotation time; fault latches */
#define TRAFFIC_STOP_SPEED_MPS 0.015f
#define TRAFFIC_STOP_SETTLE_MS 150U
#define TRAFFIC_STOP_GONE_MS 3000U
#define TRAFFIC_YIELD_WAIT_MS 5000U
#define TRAFFIC_YIELD_COOLDOWN_MS 10000U /* begins after 5 s wait finishes */
#define TRAFFIC_ARROW_GONE_MS 800U
#define TRAFFIC_LINK_TIMEOUT_MS 200U
#define TRAFFIC_RANGE_TIMEOUT_MS 500U /* bounded last-good hold, matching obstacle reference */
#define TRAFFIC_RANGE_STOP_MM 100U
#define TRAFFIC_RANGE_CLEAR_MM 120U
#define TRAFFIC_RANGE_MIN_MM 20U
#define TRAFFIC_RANGE_MAX_MM 4000U
#define TRAFFIC_RANGE_DEFAULT_MM 3000U /* requested no-echo / far-distance value */
/* error > 0 means the line is right of image centre, so negative yaw. */
#define TRAFFIC_LINE_STEER_SIGN -1.0f
#define TRAFFIC_CAL_CONFIRM_FRAMES 2U
#define TRAFFIC_CAL_FRAME_TIMEOUT_MS 1500U
#define TRAFFIC_CAL_MOVE_LIMIT_MS 5000U
#define TRAFFIC_CAL_MIN_RADPS 0.12f
#define TRAFFIC_CAL_HEADING_TOL 35 /* normalized image error, not degrees */
#define TRAFFIC_SHIFT_M 0.40f
#define TRAFFIC_SHIFT_VY 0.10f
#define TRAFFIC_SHIFT_SIGN 1.0f /* positive Vy is left; verify wheels lifted */
#define TRAFFIC_SHIFT_TIMEOUT_MS 12000U
#define TRAFFIC_UTURN_TIMEOUT_MS 25000U
#endif
