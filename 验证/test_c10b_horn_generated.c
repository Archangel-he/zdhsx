#include <assert.h>
#include <stdio.h>
#include "../STM32源码/shared/traffic_protocol.h"
#define GPIOA 0
#define beep_Pin 15
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
static uint32_t now;static int pin,starts;
static uint32_t HAL_GetTick(void){return now;}
static void HAL_GPIO_WritePin(int port,int p,int level){(void)port;(void)p;pin=level;if(level)starts++;}
static TrafficParser vision_parser;
static volatile TrafficVision vision;
static volatile uint32_t vision_at;
static volatile uint8_t vision_seen;
static volatile uint8_t lab_horn_used,lab_horn_pending;
static uint8_t lab_beep_active;
static uint32_t lab_beep_at;
/* Same one-second long beep as the C50C startup sound. Never block UART/ranging. */
static void Lab_BeepStart(uint32_t now)
{
    HAL_GPIO_WritePin(GPIOA,beep_Pin,GPIO_PIN_SET);
    lab_beep_active=1;lab_beep_at=now;
}
static void Lab_BeepTask(uint32_t now)
{
    if(lab_beep_active && (uint32_t)(now-lab_beep_at)>=1000U){
        HAL_GPIO_WritePin(GPIOA,beep_Pin,GPIO_PIN_RESET);lab_beep_active=0;
    }
    if(lab_horn_pending && !lab_beep_active){
        lab_horn_pending=0;Lab_BeepStart(now);
    }
}
static void Vision_Byte(uint8_t v)
{
    TrafficVision next;
    if(Traffic_Feed(&vision_parser,v,VISION_BYTES,0xA5,0x5A)){
        memcpy(&next,vision_parser.data,VISION_BYTES);
        if(Traffic_VisionValid(&next) && (!vision_seen || next.sequence!=vision.sequence)){
            vision=next;vision_at=HAL_GetTick();vision_seen=1;
            if((next.flags&TF_CAMERA_OK) && next.sign==SIGN_HORN && !lab_horn_used){
                lab_horn_used=1;lab_horn_pending=1;
            }
        }
    }
}

static void send(uint16_t seq,uint8_t flags){
 TrafficVision v={0};uint8_t bytes[VISION_BYTES];unsigned k;
 v.head1=0xA5;v.head2=0x5A;v.version=TRAFFIC_VERSION;v.sequence=seq;
 v.flags=flags;v.sign=SIGN_HORN;v.score=99;
 memcpy(bytes,&v,VISION_BYTES);Traffic_Put16(bytes+VISION_BYTES-2,Traffic_CRC(bytes,VISION_BYTES-2));
 for(k=0;k<VISION_BYTES;k++)Vision_Byte(bytes[k]);
}
int main(void){
 Lab_BeepStart(0);assert(pin&&starts==1);
 send(1,0);assert(!lab_horn_used&&!lab_horn_pending);
 send(2,TF_CAMERA_OK);assert(lab_horn_used&&lab_horn_pending);
 now=999;Lab_BeepTask(now);assert(pin&&starts==1);
 now=1000;Lab_BeepTask(now);assert(pin&&starts==2&&!lab_horn_pending);
 now=1999;Lab_BeepTask(now);assert(pin);
 now=2000;Lab_BeepTask(now);assert(!pin);
 send(3,TF_CAMERA_OK);now=20000;Lab_BeepTask(now);assert(!pin&&starts==2);
 puts("PASS: C10B real parser -> one horn per boot, invalid frames rejected, startup/horn each 1000ms, nonblocking pending");
 return 0;
}
