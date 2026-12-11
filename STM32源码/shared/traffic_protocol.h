#ifndef TRAFFIC_PROTOCOL_H
#define TRAFFIC_PROTOCOL_H
#include <stdint.h>
#include <string.h>
#define TRAFFIC_VERSION 3
#define VISION_BYTES 18
#define UPLINK_BYTES 40
#define TF_LINE 1
#define TF_RED 2
#define TF_GREEN 4
#define TF_CAMERA_OK 8
#define TF_LINE_LEFT 16
#define TF_LINE_RIGHT 32
#define TF_LINE_SAMPLE 64
enum { SIGN_NONE, SIGN_STOP, SIGN_YIELD, SIGN_STRAIGHT, SIGN_LEFT, SIGN_RIGHT, SIGN_HORN, SIGN_UTURN, SIGN_KEEP_LEFT, SIGN_KEEP_RIGHT };
/* Little endian on the wire. CRC16-CCITT-FALSE: poly 1021, init FFFF. */
static uint16_t Traffic_CRC(const uint8_t *p,unsigned n)
{
    uint16_t crc=0xffff;unsigned i;
    while(n--){crc^=(uint16_t)*p++<<8;for(i=0;i<8;i++)crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1);}
    return crc;
}
static uint16_t Traffic_U16(const uint8_t *p){return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}
static void Traffic_Put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
#pragma pack(push,1)
typedef struct {
    uint8_t head1,head2,version,flags;
    uint16_t sequence;
    int16_t error,heading;
    uint8_t sign,score;
    uint16_t cx,area,crc;
} TrafficVision;
/* First 23 bytes retain the old sensor/display field names. */
typedef struct {
    uint8_t Head1,Head2,k210_alive;
    uint16_t k210_cx,k210_size,distance;
    int16_t temperature,pitch,roll,yaw;
    uint8_t flags,sequence;
    uint16_t range_age_ms,imu_age_ms;
    uint8_t version,vision_flags,sign;
    uint16_t vision_sequence,vision_age_ms;
    int16_t line_error,line_heading;
    uint8_t sign_score,reserved;
    uint16_t reserved2,crc;
} TrafficUplink;
#pragma pack(pop)
typedef char traffic_vision_size[(sizeof(TrafficVision)==VISION_BYTES)?1:-1];
typedef char traffic_uplink_size[(sizeof(TrafficUplink)==UPLINK_BYTES)?1:-1];
/* Rolling window: recovers from noise, a dropped byte, partial or merged frames.
 * CRC and length are checked before publishing any packet. */
typedef struct {uint8_t data[UPLINK_BYTES];unsigned used;} TrafficParser;
static int Traffic_Feed(TrafficParser *s,uint8_t byte,unsigned length,uint8_t h1,uint8_t h2)
{
    if(s->used==length){memmove(s->data,s->data+1,length-1);s->used--;}
    s->data[s->used++]=byte;
    if(s->used!=length || s->data[0]!=h1 || s->data[1]!=h2)return 0;
    return Traffic_U16(s->data+length-2)==Traffic_CRC(s->data,length-2);
}
static int Traffic_VisionValid(const TrafficVision *v)
{
    return v->version==TRAFFIC_VERSION && !(v->flags&0x80) && v->sign<=SIGN_KEEP_RIGHT &&
        v->error>=-1000 && v->error<=1000 && v->heading>=-1000 && v->heading<=1000 &&
        v->cx<320 && v->score<=100;
}
#endif
