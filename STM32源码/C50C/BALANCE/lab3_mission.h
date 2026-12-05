#ifndef LAB3_MISSION_H
#define LAB3_MISSION_H
/* Display/telemetry compatibility only. Traffic decisions live in shared/traffic_mission.h. */
typedef struct {
    int state,blocked,active;
    float turn_angle,leg,total,time,average,vx,wz;
} LAB3_MISSION;
#endif
