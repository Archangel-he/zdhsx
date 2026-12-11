#include "show_task.h"
#include "bsp_gamepad.h"

OLED_t oled;

void OLED_ShowGamePadState(void)
{
	oled.page = 0;
}

//OLED结构体初始化
void OLED_Param_Init(OLED_t* p)
{
	p->page = 1;
	p->last_page = 1;
	p->refrsh = 0;
	p->MAX_PAGE = OLED_MAX_PAGE;
}

/**************************************************************************
Function: Read the battery voltage, buzzer alarm, start the self-test, send data to APP, OLED display task
Input   : none
Output  : none
函数功能：读取电池电压、蜂鸣器报警、开启自检、向APP发送数据、OLED显示屏显示任务
入口参数：无
返回  值：无
**************************************************************************/
TaskHandle_t show_TaskHandle = NULL;
void show_task(void *pvParameters)
{
    u32 lastWakeTime = getSysTickCnt();
    while(1)
    {
        vTaskDelayUntil(&lastWakeTime, F2T(SHOW_TASK_RATE));//This task runs at 10Hz //此任务以10Hz的频率运行

        //蜂鸣器任务,使用 Buzzer_AddTask(a,b) 函数可添加蜂鸣器任务
		Buzzer_task(SHOW_TASK_RATE);
		
        //读取电池电压任务
		uint8_t i=0;
		float tmp = 0;
        for(i=0; i<100; i++)
        {
            tmp+=Get_battery_volt();
        }
        robot.voltage=tmp/100.0f;
        robot.voltage = VolMean_Filter(robot.voltage);
		
		//低电量蜂鸣1次
		static uint8_t low_power = 0;
		if( robot.voltage<20 && low_power==0 ) Buzzer_AddTask(1,100),low_power=1;
		if( robot.voltage>21.0f ) low_power = 0;
		
		//电量低,存在回充装备且收到充电桩的红外信号,自动开启回充功能
		if( 1 == low_power && 1 == SysVal.HardWare_charger && charger.RED_STATE>=2 )
		{
			if( SysVal.Time_count>CONTROL_DELAY ) charger.AllowRecharge = 1;
		}
		
		
		//OLED显示数据任务
		OLED_ShowTask();
    }
}


/**************************************************************************
Functionality: Battery voltage sliding filter function.
Input Parameters: Collected battery voltage data.
Return Value: Filtered battery voltage data.
Author: WHEELTEC
函数功能：电池电压滑动滤波函数
入口参数：采集到的电池电压数据
返回  值：经过滤波后的电池电压数据
作    者：WHEELTEC
**************************************************************************/
#define VOL_COUNT 100
static float VolMean_Filter(float data)
{
    u8 i;
    double Sum_Speed = 0;
    float Filter_Speed;
    static  float Speed_Buf[VOL_COUNT]= {0};

    /*----------- 数组初始化 -----------*/
    static u8 once=1;
    if(once)
    {
        once=0;
        for(i=0; i<VOL_COUNT; i++)
            Speed_Buf[i]= robot.voltage ;
    }
    /*-------------------------------*/

    for(i = 1 ; i<VOL_COUNT; i++)
    {
        Speed_Buf[i - 1] = Speed_Buf[i];
    }
    Speed_Buf[VOL_COUNT - 1] =data;

    for(i = 0 ; i < VOL_COUNT; i++)
    {
        Sum_Speed += Speed_Buf[i];
    }
    Filter_Speed = (float)(Sum_Speed / VOL_COUNT);
    return Filter_Speed;
}

/**************************************************************************
Function: The OLED display displays tasks
Input   : none
Output  : none
函数功能：OLED显示屏显示任务
入口参数：无
返回  值：无
**************************************************************************/
#include "uartx_callback.h"
#include "lab3_mission.h"
extern LAB3_MISSION lab_mission;
extern volatile uint8_t traffic_diag_link,traffic_diag_camera,traffic_diag_range,traffic_diag_line;
extern volatile uint8_t traffic_diag_disabled,traffic_diag_slow;
extern volatile uint16_t traffic_diag_mm;
static void OLED_ShowTask(void)
{
    static unsigned char divider=0;
    if(++divider<2)return;
    divider=0;
    OLED_Clear();
    const char *reason="READY";
    /* Display codes group mission states on the OLED only. */
    uint8_t display_code=0;
    switch(lab_mission.state){
    case 1:display_code=1;reason="RUN";break;
    case 2:display_code=2;reason=traffic_diag_range?"OBSTACLE":"NO RANGE";break;
    case 3:display_code=3;reason="STOP SIGN";break;case 4:display_code=3;reason="YIELD";break;
    case 5:display_code=3;reason="RED HOLD";break;case 6:case 7:case 8:display_code=4;reason="TURN";break;
    case 9:display_code=5;reason="NO LINE";break;
    case 10:display_code=7;reason=traffic_diag_link?"CAM INVALID":"LINK LOST";break;
    case 13:display_code=4;reason="DIAGONAL";break;case 14:display_code=4;reason="SHIFT WAIT";break;
    case 15:display_code=4;reason="TURN ENTRY";break;case 16:display_code=4;reason="TURN EXIT";break;
    case 17:display_code=5;reason="CAL WAIT";break;case 18:display_code=5;reason="CAL SHIFT";break;
    case 19:display_code=5;reason="CAL ALIGN";break;
    case 11:display_code=8;reason="FAULT";break;
    case 12:display_code=8;reason=traffic_diag_slow?"TICK DELAY":traffic_diag_disabled==1?"LOW BAT":
        traffic_diag_disabled==2?"EN OFF":traffic_diag_disabled==3?"MOTOR ERR":
        traffic_diag_disabled==4?"SOFT STOP":traffic_diag_disabled==5?"CHARGING":"DISABLED";break;
    }
    OLED_ShowNumber(0,0,display_code,1,12);
    OLED_ShowString(20,0,(u8*)reason);
    OLED_ShowString(0,15,traffic_diag_camera?"CAM OK":"CAM LOST");
    OLED_ShowString(68,15,traffic_diag_line?"L:1":"L:0");
    OLED_ShowString(0,30,"Range mm:");
    if(traffic_diag_range)OLED_ShowNumber(72,30,traffic_diag_mm,4,12);
    else OLED_ShowString(72,30,"----");
    OLED_ShowString(0,45,"Battery V");
    oled_showfloat(robot.voltage,76,45,2,1);
    OLED_Refresh_Gram();
}
