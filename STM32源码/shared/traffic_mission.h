#ifndef TRAFFIC_MISSION_H
#define TRAFFIC_MISSION_H
#include <math.h>
#include "traffic_protocol.h"
#include "../traffic_config.h"
enum { TS_READY,TS_FOLLOW,TS_OBSTACLE,TS_STOP_SIGN,TS_YIELD,TS_RED,
       TS_TURN_BRAKE,TS_TURN,TS_TURN_SETTLE,TS_NO_LINE,TS_LINK,TS_FAULT,TS_DISABLED,TS_SHIFT,TS_SHIFT_SETTLE,TS_TURN_ENTRY,TS_TURN_EXIT };
typedef struct {
    uint32_t now,dt_ms;
    uint8_t link_ok,vision_ok,enabled,stopped,range_ok;
    uint16_t distance,vision_seq;
    uint8_t flags,sign;
    int16_t error,heading;
    float actual_wz,actual_vy,actual_vx;
} TrafficInput;
typedef struct {
    float vx,vy,wz,turn_angle,last_error,turn_target,shift_m;
    float turn_entry_m,turn_exit_m;
    uint8_t turn_exit,exit_line_ready;
    uint8_t shift_phase,horn_event,turn_sign;
    uint16_t signs_used; /* One bit per sign; cleared only by Traffic_Init at boot. */
    int8_t shift_dir;
    uint32_t shift_ms;
    uint8_t state,red_latched,stop_hold,stop_absent,yield_wait,yield_timing;
    uint8_t turn_phase,fault,seen,blocked;
    uint8_t line_tracking,settling,line_seen;
    uint32_t last_line_at;
    int8_t turn_dir;
    uint16_t last_seq;
    uint32_t stop_absent_at,yield_at,turn_ms,settle_at;
} TrafficMission;
/* Application policy: unknown/out-of-range sonar is treated as 3 metres.
 * Link validity is checked separately by the chassis adapter. */
static uint16_t Traffic_RangeMM(uint16_t mm,int valid)
{
    if(!valid || mm<TRAFFIC_RANGE_MIN_MM)return TRAFFIC_RANGE_DEFAULT_MM;
    return mm>TRAFFIC_RANGE_DEFAULT_MM?TRAFFIC_RANGE_DEFAULT_MM:mm;
}
static uint32_t Traffic_Elapsed(uint32_t now,uint32_t then){return now-then;}
static void Traffic_Init(TrafficMission *m){memset(m,0,sizeof(*m));}
static float Traffic_ForwardStep(const TrafficInput *i)
{
    return i->actual_vx>0 && i->dt_ms<=100 ? i->actual_vx*i->dt_ms*.001f : 0;
}
static void Traffic_Update(TrafficMission *m,const TrafficInput *i)
{
    int new_frame=i->vision_ok && (!m->seen || i->vision_seq!=m->last_seq);
    float error,derivative=0,remaining;
    m->vx=m->vy=m->wz=0;m->horn_event=0;m->state=TS_READY;
    /* Continue observing physical rotation during a safety pause / braking. */
    if((m->turn_phase==2 || m->turn_phase==3) && i->dt_ms<=100)
        m->turn_angle+=i->actual_wz*TRAFFIC_ODOM_SIGN*TRAFFIC_ODOM_SCALE*(i->dt_ms*0.001f)*m->turn_dir;
    if(m->turn_phase==4)m->turn_entry_m-=Traffic_ForwardStep(i);
    if(m->turn_exit)m->turn_exit_m-=Traffic_ForwardStep(i);
    if(m->shift_phase && i->dt_ms<=100)
        m->shift_m+=i->actual_vy*TRAFFIC_SHIFT_SIGN*m->shift_dir*i->dt_ms*.001f;
    if(new_frame){
        m->seen=1;m->last_seq=i->vision_seq;
        /* Red always wins over green in the same observation. No startup green requirement. */
        if(i->flags&TF_RED)m->red_latched=1;
        else if(i->flags&TF_GREEN)m->red_latched=0;
        if(i->sign==SIGN_STOP){
            if(!(m->signs_used & (1U<<SIGN_STOP))){
                m->signs_used|=1U<<SIGN_STOP;m->stop_hold=1;
            }
            if(m->stop_hold)m->stop_absent=0;
        }else if(m->stop_hold && !m->stop_absent){m->stop_absent=1;m->stop_absent_at=i->now;}
        if(i->sign==SIGN_YIELD && !(m->signs_used & (1U<<SIGN_YIELD))){
            m->signs_used|=1U<<SIGN_YIELD;m->yield_wait=1;m->yield_timing=0;
        }
        if(i->sign==SIGN_STRAIGHT)m->signs_used|=1U<<SIGN_STRAIGHT;
        if(i->sign==SIGN_HORN && !(m->signs_used & (1U<<SIGN_HORN))){
            m->signs_used|=1U<<SIGN_HORN;m->horn_event=1;
        }
        if(i->sign>=SIGN_LEFT && i->sign<=SIGN_KEEP_RIGHT && i->sign!=SIGN_HORN &&
           !(m->signs_used & (1U<<i->sign)) && !m->turn_phase && !m->shift_phase){
            m->signs_used|=1U<<i->sign;m->settling=0;m->turn_exit=0;
            if(i->sign==SIGN_KEEP_LEFT || i->sign==SIGN_KEEP_RIGHT){
                m->shift_phase=1;m->shift_dir=i->sign==SIGN_KEEP_LEFT?1:-1;
                m->shift_m=0;m->shift_ms=0;
            }else{
                m->turn_dir=i->sign==SIGN_RIGHT?-1:1;m->turn_phase=1;m->turn_sign=i->sign;
                m->turn_target=(i->sign==SIGN_UTURN?TRAFFIC_UTURN_ANGLE_DEG:
                    i->sign==SIGN_RIGHT?TRAFFIC_RIGHT_ANGLE_DEG:TRAFFIC_LEFT_ANGLE_DEG)*0.01745329252f;
                m->turn_entry_m=i->sign==SIGN_UTURN?0:
                    i->sign==SIGN_RIGHT?TRAFFIC_RIGHT_ENTRY_M:TRAFFIC_LEFT_ENTRY_M;
                if(m->turn_entry_m>0)m->turn_phase=4;
                m->turn_angle=0;m->turn_ms=0;
            }
        }
    }
    /* Missing frames never count as evidence that STOP disappeared. */
    if(!i->vision_ok)m->stop_absent=0;
    if(m->stop_hold && m->stop_absent && i->vision_ok &&
       Traffic_Elapsed(i->now,m->stop_absent_at)>=TRAFFIC_STOP_GONE_MS)m->stop_hold=0;
    /* Five full seconds stationary; red/obstacle may keep the car stopped longer. */
    if(m->yield_wait){
        if(!i->stopped)m->yield_timing=0;
        else if(!m->yield_timing){m->yield_timing=1;m->yield_at=i->now;}
        else if(Traffic_Elapsed(i->now,m->yield_at)>=TRAFFIC_YIELD_WAIT_MS){
            m->yield_wait=0;
        }
    }
    if(i->range_ok){
        if(i->distance<=TRAFFIC_RANGE_STOP_MM)m->blocked=1;
        else if(i->distance>TRAFFIC_RANGE_CLEAR_MM)m->blocked=0;
    }
    if(m->fault){m->state=TS_FAULT;goto paused;}
    if(!i->enabled){m->state=TS_DISABLED;goto paused;}
    if(!i->link_ok || !i->vision_ok){m->state=TS_LINK;goto paused;}
    if(!i->range_ok || m->blocked){m->state=TS_OBSTACLE;goto paused;}
    if(m->stop_hold){m->state=TS_STOP_SIGN;goto paused;}
    if(m->red_latched){m->state=TS_RED;goto paused;}
    if(m->yield_wait){m->state=TS_YIELD;goto paused;}
    if(m->turn_phase==4 && m->turn_entry_m<=0)m->turn_phase=1;
    if(m->turn_phase && m->turn_phase!=4){
        m->line_tracking=0;
        if(m->turn_phase==1){
            m->state=TS_TURN_BRAKE;
            if(!i->stopped)m->settling=0;
            else if(!m->settling){m->settling=1;m->settle_at=i->now;}
            else if(Traffic_Elapsed(i->now,m->settle_at)>=TRAFFIC_STOP_SETTLE_MS){
                m->turn_phase=2;m->turn_angle=0;m->settling=0;
            }
            return;
        }
        remaining=m->turn_target-m->turn_angle;
        if(m->turn_phase==2 && remaining<=TRAFFIC_TURN_TOL_RAD){m->turn_phase=3;m->settling=0;}
        if(m->turn_phase==3){
            m->state=TS_TURN_SETTLE;
            if(!i->stopped)m->settling=0;
            else if(!m->settling){m->settling=1;m->settle_at=i->now;}
            else if(Traffic_Elapsed(i->now,m->settle_at)>=TRAFFIC_STOP_SETTLE_MS){
                m->turn_phase=0;m->settling=0;
                m->turn_exit=TRAFFIC_TURN_EXIT_M>0;
                m->turn_exit_m=TRAFFIC_TURN_EXIT_M;
                m->exit_line_ready=0;m->line_seen=0;
            }
            return;
        }
        m->turn_ms+=i->dt_ms;
        if(m->turn_ms>=(m->turn_sign==SIGN_UTURN?TRAFFIC_UTURN_TIMEOUT_MS:TRAFFIC_TURN_TIMEOUT_MS)){m->fault=1;m->state=TS_FAULT;return;}
        m->state=TS_TURN;
        m->wz=m->turn_dir*TRAFFIC_TURN_SIGN*TRAFFIC_TURN_RADPS;
        return;
    }
    if(m->shift_phase){
        m->line_tracking=0;
        if(m->shift_m>=TRAFFIC_SHIFT_M)m->shift_phase=3;
        if(m->shift_phase==1 || m->shift_phase==3){
            m->state=TS_SHIFT_SETTLE;
            if(!i->stopped)m->settling=0;
            else if(!m->settling){m->settling=1;m->settle_at=i->now;}
            else if(Traffic_Elapsed(i->now,m->settle_at)>=TRAFFIC_STOP_SETTLE_MS){
                if(m->shift_phase==1){m->shift_phase=2;m->shift_m=0;}
                else m->shift_phase=0;
                m->settling=0;
            }
            return;
        }
        m->shift_ms+=i->dt_ms;
        if(m->shift_ms>=TRAFFIC_SHIFT_TIMEOUT_MS){m->fault=1;m->state=TS_FAULT;return;}
        m->state=TS_SHIFT;m->vx=TRAFFIC_CRUISE_MPS;
        m->vy=m->shift_dir*TRAFFIC_SHIFT_SIGN*TRAFFIC_SHIFT_VY;
        return;
    }
    if(m->turn_exit && m->turn_exit_m<=0)m->turn_exit=0;
    m->state=m->turn_phase==4?TS_TURN_ENTRY:m->turn_exit?TS_TURN_EXIT:TS_FOLLOW;
    m->vx=TRAFFIC_CRUISE_MPS;
    if(m->turn_exit && m->vx>TRAFFIC_TURN_EXIT_MPS)m->vx=TRAFFIC_TURN_EXIT_MPS;
    if(new_frame && (i->flags&TF_LINE)){
        m->line_seen=1;m->last_line_at=i->now;
        if(m->turn_exit)m->exit_line_ready=1;
    }
    if(!m->line_seen || Traffic_Elapsed(i->now,m->last_line_at)>=TRAFFIC_LINE_LOST_MS){
        m->state=TS_NO_LINE;m->vx=0;
        m->line_tracking=0;m->last_error=0;return;
    }
    if(!(i->flags&TF_LINE) || (m->turn_exit && !m->exit_line_ready)){
        if(m->vx>TRAFFIC_LINE_CREEP_MPS)m->vx=TRAFFIC_LINE_CREEP_MPS;
        m->line_tracking=0;m->last_error=0;return;
    }
    error=i->error/1000.0f;
    if(new_frame){
        if(m->line_tracking)derivative=error-m->last_error;
        m->last_error=error;
    }
    m->line_tracking=1;
    /* Positive image error means line on the right; negative Vy moves right. */
    if(m->turn_exit)m->vy=-TRAFFIC_TURN_EXIT_MAX_VY*error;
    m->wz=TRAFFIC_LINE_STEER_SIGN*(TRAFFIC_LINE_KP*error+TRAFFIC_LINE_KD*derivative+TRAFFIC_HEADING_KP*i->heading/1000.0f);
    if(m->wz>TRAFFIC_LINE_MAX_RADPS)m->wz=TRAFFIC_LINE_MAX_RADPS;
    if(m->wz<-TRAFFIC_LINE_MAX_RADPS)m->wz=-TRAFFIC_LINE_MAX_RADPS;
    return;
paused:
    m->line_tracking=0;m->settling=0;
}
#endif
