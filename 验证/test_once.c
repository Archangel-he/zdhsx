#include <assert.h>
#include <stdio.h>
#include "../STM32婧愮爜/shared/traffic_mission.h"
static void tick(TrafficMission*m,TrafficInput*i){
    i->now+=10;i->vision_seq++;
    i->actual_wz=m->wz;i->actual_vy=m->vy;
    i->stopped=fabsf(m->wz)<.001f && fabsf(m->vy)<.001f;
    Traffic_Update(m,i);
}
int main(void){
    TrafficMission m;TrafficInput i={0};int sign,k;
    i.enabled=i.link_ok=i.vision_ok=i.range_ok=i.stopped=1;
    i.distance=3000;i.flags=TF_CAMERA_OK;i.dt_ms=10;
    Traffic_Init(&m);
    /* Each distinct sign still executes, even after another sign was used. */
    for(sign=SIGN_STOP;sign<=SIGN_KEEP_RIGHT;sign++){
        i.sign=sign;tick(&m,&i);
        assert(m.signs_used&(1U<<sign));
        if(sign==SIGN_STOP){
            for(k=0;k<50;k++)tick(&m,&i);
            assert(m.stop_hold);i.sign=0;
        }
        if(sign==SIGN_YIELD){
            assert(m.yield_wait);
            for(k=0;k<499;k++)tick(&m,&i);
            assert(m.yield_wait);
        }
        if(sign==SIGN_HORN)assert(m.horn_event);
        if(sign==SIGN_LEFT || sign==SIGN_RIGHT || sign==SIGN_UTURN)assert(m.turn_phase);
        if(sign==SIGN_KEEP_LEFT || sign==SIGN_KEEP_RIGHT)assert(m.shift_phase);
        for(k=0;k<2200;k++)tick(&m,&i);
        assert(!m.fault && !m.stop_hold && !m.yield_wait && !m.turn_phase && !m.shift_phase);
        /* Remain visible >10s, disappear >10s, then appear a second time. */
        i.sign=0;for(k=0;k<1100;k++)tick(&m,&i);
        i.sign=sign;for(k=0;k<1100;k++){
            tick(&m,&i);
            assert(!m.stop_hold && !m.yield_wait && !m.turn_phase && !m.shift_phase && !m.horn_event);
        }
    }
    assert(m.signs_used==0x3fe);
    /* Link loss / red / disable never rearm completed signs. */
    i.link_ok=i.vision_ok=i.enabled=0;tick(&m,&i);assert(m.signs_used==0x3fe);
    i.link_ok=i.vision_ok=i.enabled=1;i.flags|=TF_RED;tick(&m,&i);assert(m.state==TS_RED);
    i.flags=TF_CAMERA_OK|TF_GREEN|TF_LINE;tick(&m,&i);assert(m.state==TS_FOLLOW);
    Traffic_Init(&m);i.sign=SIGN_HORN;tick(&m,&i);assert(m.horn_event);
    Traffic_Init(&m);i.sign=SIGN_YIELD;tick(&m,&i);assert(m.yield_wait);
    puts("PASS: all nine signs once per boot, YIELD stays ignored after 10s, distinct signs independent, reboot rearms");
    return 0;
}
