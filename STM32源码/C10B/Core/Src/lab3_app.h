#ifndef LAB3_APP_H
#define LAB3_APP_H
#include <math.h>
#include "../../../shared/traffic_protocol.h"
#include "../../../traffic_config.h"
#include "../../../lab3_config.h"
extern volatile uint32_t lab3_imu_stamp;
static TIM_HandleTypeDef lab_servo;
static volatile uint8_t lab_imu_due,lab_echo_state,lab_echo_ready;
static volatile uint16_t lab_echo_start,lab_echo_width;
static uint32_t lab_ping_at,lab_echo_at,lab_send_at,lab_display_at,lab_servo_at;
static uint16_t lab_front_mm=65535;
static uint8_t lab_range_valid;
static volatile uint32_t lab_echo_count;
static uint32_t lab_timeout_count;
static uint8_t lab_packet[UPLINK_BYTES],lab_seq;


static uint8_t lab_rx_byte,lab_rx[13],lab_rx_count;
static volatile uint32_t lab_stats_at,lab_total_mm;
static volatile uint16_t lab_avg_mmps;
static volatile uint8_t lab_stats_valid;
static TrafficParser vision_parser;
static volatile TrafficVision vision;
static volatile uint32_t vision_at;
static volatile uint8_t vision_seen;
static uint8_t vision_byte;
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
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    unsigned int i;uint8_t sum=0,v;
    if(h==&huart3){Vision_Byte(vision_byte);HAL_UART_Receive_IT(h,&vision_byte,1);return;}
    if(h!=&huart5)return;
    v=lab_rx_byte;
    if(lab_rx_count==0){if(v==0xCC)lab_rx[lab_rx_count++]=v;}
    else if(lab_rx_count==1 && v!=0xEE){lab_rx_count=v==0xCC?1:0;}
    else {
        lab_rx[lab_rx_count++]=v;
        if(lab_rx_count==13){
            lab_rx_count=0;for(i=0;i<12;i++)sum^=lab_rx[i];
            if(sum==lab_rx[12]){
                lab_total_mm=(uint32_t)lab_rx[4]|((uint32_t)lab_rx[5]<<8)|((uint32_t)lab_rx[6]<<16)|((uint32_t)lab_rx[7]<<24);
                lab_avg_mmps=(uint16_t)lab_rx[8]|((uint16_t)lab_rx[9]<<8);
                lab_stats_at=HAL_GetTick();lab_stats_valid=1;
            }
        }
    }
    HAL_UART_Receive_IT(&huart5,&lab_rx_byte,1);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if(h==&huart5){lab_rx_count=0;HAL_UART_Receive_IT(h,&lab_rx_byte,1);}
    if(h==&huart3){vision_parser.used=0;HAL_UART_Receive_IT(h,&vision_byte,1);}
}

static void Lab_Init(void)
{
    GPIO_InitTypeDef g={0}; TIM_OC_InitTypeDef oc={0};
    __HAL_RCC_TIM1_CLK_ENABLE();__HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin=GPIO_PIN_8;g.Mode=GPIO_MODE_AF_PP;g.Speed=GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA,&g);
    lab_servo.Instance=TIM1;lab_servo.Init.Prescaler=71;
    lab_servo.Init.CounterMode=TIM_COUNTERMODE_UP;lab_servo.Init.Period=19999;
    lab_servo.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_PWM_Init(&lab_servo);
    oc.OCMode=TIM_OCMODE_PWM1;oc.Pulse=LAB3_SERVO_CENTER_US;oc.OCPolarity=TIM_OCPOLARITY_HIGH;
    HAL_TIM_PWM_ConfigChannel(&lab_servo,&oc,TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&lab_servo,TIM_CHANNEL_1);
    lab_servo_at=HAL_GetTick();
    Lab_BeepStart(lab_servo_at);
    HAL_UART_Receive_IT(&huart3,&vision_byte,1);
    HAL_UART_Receive_IT(&huart5,&lab_rx_byte,1);
}
static void Lab_Loop(void)
{
    uint32_t now=HAL_GetTick();uint8_t flags=0;
    Lab_BeepTask(now);
    if(lab_imu_due){lab_imu_due=0;Read_DMP();}
    if(lab_echo_ready){
        uint16_t mm;__disable_irq();mm=lab_echo_width;lab_echo_ready=0;__enable_irq();
        mm=(uint16_t)((uint32_t)mm*17/100);
        lab_range_valid=mm>=LAB_RANGE_MIN_MM && mm<=LAB_RANGE_MAX_MM;
        lab_front_mm=lab_range_valid?mm:65535;
        lab_echo_at=now;
    }
    if(lab_echo_state && now-lab_ping_at>LAB3_ECHO_TIMEOUT_MS){
        lab_echo_state=0;lab_timeout_count++;
        /* A timeout is not a new distance. Preserve the last good sample only
         * until the bounded hold expires; never fabricate a far reading. */
        TIM_RESET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_2);
        TIM_SET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_2,TIM_ICPOLARITY_RISING);
    }
    if(!lab_echo_state && now-lab_ping_at>=LAB3_RANGE_PERIOD_MS && now-lab_servo_at>=LAB3_SERVO_SETTLE_MS){
        lab_echo_state=1;lab_ping_at=now;
        HAL_GPIO_WritePin(ranger_tri_GPIO_Port,ranger_tri_Pin,GPIO_PIN_SET);
        delay_us(15);HAL_GPIO_WritePin(ranger_tri_GPIO_Port,ranger_tri_Pin,GPIO_PIN_RESET);
    }
    if(lab_range_valid && now-lab_echo_at<TRAFFIC_RANGE_TIMEOUT_MS)flags|=1;
    if(lab3_imu_stamp && now-lab3_imu_stamp<LAB3_IMU_MAX_AGE_MS && isfinite(Yaw))flags|=2;
    if(now-lab_send_at>=LAB3_UPLINK_PERIOD_MS && huart5.gState==HAL_UART_STATE_READY){
        lab_send_at=now;
        TrafficVision v;TrafficUplink p;uint32_t at;uint8_t seen;uint32_t age;
        uint32_t irq=__get_PRIMASK();__disable_irq();v=vision;at=vision_at;seen=vision_seen;__set_PRIMASK(irq);
        now=HAL_GetTick(); /* sampled AFTER the interrupt-owned timestamp snapshot */
        age=seen?now-at:65535U;if(age>65535U)age=65535U;
        memset(&p,0,sizeof(p));p.Head1=0xCC;p.Head2=0xDD;p.version=TRAFFIC_VERSION;
        p.distance=lab_front_mm;p.pitch=(int16_t)(Pitch*100);p.roll=(int16_t)(Roll*100);p.yaw=(int16_t)(Yaw*100);
        p.flags=flags;p.sequence=lab_seq++;
        p.range_age_ms=(uint16_t)(now-lab_echo_at>65535?65535:now-lab_echo_at);
        p.imu_age_ms=(uint16_t)(now-lab3_imu_stamp>65535?65535:now-lab3_imu_stamp);
        p.k210_alive=seen && age<TRAFFIC_VISION_TIMEOUT_MS;
        p.k210_cx=v.cx;p.k210_size=v.area;p.vision_flags=seen?v.flags:0;p.sign=seen?v.sign:0;
        p.vision_sequence=v.sequence;p.vision_age_ms=(uint16_t)age;
        p.line_error=v.error;p.line_heading=v.heading;p.sign_score=v.score;
        memcpy(lab_packet,&p,sizeof(p));Traffic_Put16(lab_packet+38,Traffic_CRC(lab_packet,38));
        HAL_UART_Transmit_IT(&huart5,lab_packet,UPLINK_BYTES);
    }
    if(now-lab_display_at>=LAB3_DISPLAY_PERIOD_MS){
        lab_display_at=now;OLED_Clear();
        OLED_ShowString(0,0,"Front m");
        if(flags&1)OLED_ShowFloat(64,0,lab_front_mm/1000.0f,1,2);
        else OLED_ShowString(64,0,"--.--");
        OLED_ShowString(0,18,"E:");OLED_ShowNumber(16,18,lab_echo_count%10000,4,12);
        OLED_ShowString(60,18,"T:");OLED_ShowNumber(76,18,lab_timeout_count%10000,4,12);
        OLED_ShowString(0,30,"Total:");
        OLED_ShowString(104,30,"m");
        OLED_ShowString(0,42,"Avg:");OLED_ShowString(96,42,"m/s");
        if(lab_stats_valid && now-lab_stats_at<LAB3_STATS_MAX_AGE_MS){
            OLED_ShowFloat(48,30,lab_total_mm/1000.0f,2,2);
            OLED_ShowFloat(32,42,lab_avg_mmps/1000.0f,1,3);
        }else{
            OLED_ShowString(48,30,"--.--");OLED_ShowString(32,42,"-.---");
        }
        OLED_ShowString(0,54,vision_seen && now-vision_at<TRAFFIC_VISION_TIMEOUT_MS?"CAM OK S:":"CAM LOST");
        if(vision_seen && now-vision_at<TRAFFIC_VISION_TIMEOUT_MS)OLED_ShowNumber(72,54,vision.sign,1,12);
        OLED_Refresh_Gram();
    }
}
static void Lab_Capture(TIM_HandleTypeDef *h)
{
    if(h!=&htim2 || h->Channel!=HAL_TIM_ACTIVE_CHANNEL_2)return;
    if(lab_echo_state==1){
        lab_echo_start=(uint16_t)HAL_TIM_ReadCapturedValue(h,TIM_CHANNEL_2);
        lab_echo_state=2;
        TIM_RESET_CAPTUREPOLARITY(h,TIM_CHANNEL_2);
        TIM_SET_CAPTUREPOLARITY(h,TIM_CHANNEL_2,TIM_ICPOLARITY_FALLING);
    }else if(lab_echo_state==2){
        lab_echo_width=(uint16_t)((uint16_t)HAL_TIM_ReadCapturedValue(h,TIM_CHANNEL_2)-lab_echo_start);
        lab_echo_ready=1;lab_echo_state=0;lab_echo_count++;
        TIM_RESET_CAPTUREPOLARITY(h,TIM_CHANNEL_2);
        TIM_SET_CAPTUREPOLARITY(h,TIM_CHANNEL_2,TIM_ICPOLARITY_RISING);
    }
}
#endif
