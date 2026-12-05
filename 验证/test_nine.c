#include <assert.h>
#include <stdio.h>
#include "../STM32源码/shared/traffic_mission.h"
static void tick(TrafficMission*m,TrafficInput*i){i->now+=10;i->vision_seq++;Traffic_Update(m,i);}
int main(void){TrafficMission m;TrafficInput i={0};int k;
i.enabled=i.link_ok=i.vision_ok=i.range_ok=i.stopped=1;i.distance=3000;i.flags=TF_CAMERA_OK;i.dt_ms=10;
Traffic_Init(&m);i.sign=SIGN_HORN;tick(&m,&i);assert(m.horn_event);tick(&m,&i);assert(!m.horn_event);
i.sign=0;for(k=0;k<82;k++)tick(&m,&i);i.sign=SIGN_HORN;tick(&m,&i);assert(!m.horn_event);
Traffic_Init(&m);i.sign=SIGN_UTURN;tick(&m,&i);assert(m.turn_target>3.14f);for(k=0;k<18;k++)tick(&m,&i);assert(m.state==TS_TURN);i.actual_wz=1;
for(k=0;k<160;k++)tick(&m,&i);assert(m.turn_phase==2);for(k=0;k<160;k++)tick(&m,&i);i.actual_wz=0;for(k=0;k<20;k++)tick(&m,&i);assert(!m.turn_phase);tick(&m,&i);assert(!m.turn_phase);
for(k=0;k<2;k++){int n;Traffic_Init(&m);i.sign=k?SIGN_KEEP_RIGHT:SIGN_KEEP_LEFT;tick(&m,&i);for(n=0;n<18;n++)tick(&m,&i);assert(m.state==TS_SHIFT&&m.vx>0&&(k?m.vy<0:m.vy>0));
i.flags|=TF_RED;tick(&m,&i);assert(m.vx==0&&m.vy==0);i.flags=TF_CAMERA_OK|TF_GREEN;tick(&m,&i);i.flags=TF_CAMERA_OK;
i.actual_vy=k?-.1f:.1f;for(n=0;n<390;n++)tick(&m,&i);assert(m.shift_phase==2);for(n=0;n<12;n++)tick(&m,&i);assert(m.vy==0);i.actual_vy=0;for(n=0;n<20;n++)tick(&m,&i);assert(!m.shift_phase);tick(&m,&i);assert(!m.shift_phase);}
puts("PASS horn once per boot, 180deg turn, signed 40cm shifts, pause/resume, no retrigger");return 0;}
