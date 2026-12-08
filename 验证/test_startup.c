#include <assert.h>
#include <stdio.h>
#include "../STM32婧愮爜/shared/traffic_mission.h"
int main(void){
 TrafficMission m; TrafficInput i={0};
 assert(Traffic_RangeMM(65535,0)==3000);
 assert(Traffic_RangeMM(0,0)==3000);
 assert(Traffic_RangeMM(3500,1)==3000);
 assert(Traffic_RangeMM(5000,1)==3000);
 assert(Traffic_RangeMM(400,1)==400);
 Traffic_Init(&m);i.enabled=i.link_ok=i.vision_ok=i.stopped=1;
 i.dt_ms=10;i.flags=TF_CAMERA_OK|TF_LINE;i.distance=1000;
 Traffic_Update(&m,&i);assert(m.state==TS_OBSTACLE&&m.vx==0);
 i.flags|=TF_GREEN;i.vision_seq++;Traffic_Update(&m,&i);
 assert(m.state==TS_OBSTACLE&&m.vx==0); /* green cannot bypass no echo */
 i.range_ok=1;i.flags=TF_CAMERA_OK|TF_LINE;i.vision_seq++;
 Traffic_Update(&m,&i);assert(m.state==TS_FOLLOW&&m.vx>0); /* no startup green */
 i.distance=100;Traffic_Update(&m,&i);assert(m.state==TS_OBSTACLE);
 i.distance=120;Traffic_Update(&m,&i);assert(m.state==TS_OBSTACLE);
 i.distance=121;Traffic_Update(&m,&i);assert(m.state==TS_FOLLOW);
 i.range_ok=0;Traffic_Update(&m,&i);assert(m.state==TS_OBSTACLE);
 i.range_ok=1;i.distance=1000;i.flags|=TF_RED;i.vision_seq++;
 Traffic_Update(&m,&i);assert(m.state==TS_RED);
 i.flags=TF_CAMERA_OK|TF_LINE;i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_RED);
 i.flags|=TF_GREEN;i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_FOLLOW);
 i.flags=TF_CAMERA_OK;i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_FOLLOW&&m.vx>0&&m.wz==0);
 /* Adapter maps no echo to 3m, clearing an earlier obstacle and driving with no line. */
 i.distance=100;Traffic_Update(&m,&i);assert(m.state==TS_OBSTACLE);
 i.distance=Traffic_RangeMM(65535,0);Traffic_Update(&m,&i);
 assert(m.state==TS_FOLLOW&&m.vx>0&&m.wz==0);
 i.flags|=TF_LINE;i.error=500;i.vision_seq++;Traffic_Update(&m,&i);assert(m.wz!=0);
 i.flags=TF_CAMERA_OK;i.vision_seq++;Traffic_Update(&m,&i);assert(m.wz==0&&m.vx>0);i.error=0;
 i.flags|=TF_LINE;i.sign=SIGN_STOP;i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_STOP_SIGN);
 i.sign=SIGN_NONE;i.now=100;i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_STOP_SIGN);
 i.now=3099;Traffic_Update(&m,&i);assert(m.state==TS_STOP_SIGN);
 i.now=3100;i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_FOLLOW);
 i.flags=TF_CAMERA_OK;i.vision_seq++;i.now+=10;Traffic_Update(&m,&i);
 assert(m.vx==TRAFFIC_LINE_CREEP_MPS && m.wz==0);
 i.now+=TRAFFIC_LINE_LOST_MS;Traffic_Update(&m,&i);
 assert(m.state==TS_NO_LINE && m.vx==0);
 i.flags|=TF_LINE;Traffic_Update(&m,&i);
 assert(m.state==TS_NO_LINE && m.vx==0); /* duplicate frame */
 i.vision_seq++;Traffic_Update(&m,&i);assert(m.state==TS_FOLLOW && m.vx>0);
 Traffic_Init(&m);i.flags=TF_CAMERA_OK;Traffic_Update(&m,&i);
 assert(m.state==TS_NO_LINE && m.vx==0); /* no blind startup */
 i.link_ok=0;Traffic_Update(&m,&i);assert(m.state==TS_LINK&&m.vx==0);
 puts("PASS: 3m normalization, default forward, no stale steering, obstacle brake, red latch, STOP 3s, link-loss");
 return 0;
}
