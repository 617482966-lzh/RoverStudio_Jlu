#include "AutoRecharge.h"

// Enable navigation to find charging pile
//是否开启导航寻找充电桩
u8 nav_walk=0;
// Whether automatic charging is allowed
//是否允许进行自动回充
u8 Allow_Recharge=0;
// Whether the robot is charging, and whether the recharge equipment receives infrared signals
//机器人是否在充电，回充装备是否接收到红外信号
u8 Charging, RED_STATE;
float Charging_Current=0;
float Recharge_Red_Move_X, Recharge_Red_Move_Y, Recharge_Red_Move_Z; 
float Recharge_UP_Move_X, Recharge_UP_Move_Y, Recharge_UP_Move_Z; 
float Red_Docker_X=-0.15, Red_Docker_Y=0, Red_Docker_Z=0.1; 
u8 L_A,L_B,R_B,R_A;
void CAN_Send_AutoRecharge(void)
{
	u8 CAN_SENT[8]={0};
	
	//预留位
	CAN_SENT[0]=0;
	
	//Set the speed of the infrared interconnection, unit m/s
	//设置红外对接的速度大小，单位mm/s
	CAN_SENT[1]=((short)(Red_Docker_X*1000))>>8;
	CAN_SENT[2]=((short)(Red_Docker_X*1000));
	CAN_SENT[3]=((short)(Red_Docker_Y*1000))>>8;
	CAN_SENT[4]=((short)(Red_Docker_Y*1000));
	CAN_SENT[5]=((short)(Red_Docker_Z*1000))>>8;
	CAN_SENT[6]=((short)(Red_Docker_Z*1000));
	
	CAN1_Send_Num(0x105,CAN_SENT);
}


/* Recharge protocol stays with the recharge feature, outside the CAN driver. */
static float recharge_read_speed(const u8 *data)
{
    int value=((int)data[0]<<8)|data[1];
    if(value>=32768) value-=65536;
    return value*0.001f;
}

static void recharge_receive(u32 id,u8 ide,u8 rtr,u8 length,const u8 *data)
{
    u8 i,charging,la,lb,rb,ra,red;
    u16 check=0;
    float vx,vy,vz,current;
    if(rtr) return;
    if(ide && id==0x12345678UL && length==8) {
        for(i=0;i<8;++i) check+=data[i];
        if(check==8) Get_Charging_HardWare=1;
    } else if(!ide && id==0x182) {
        if(length<8) { ++Can1Diagnostics.rx_invalid; return; }
        vx=recharge_read_speed(data); vy=recharge_read_speed(data+2); vz=recharge_read_speed(data+4);
        charging=data[6]&1;
        la=(data[6]>>5)&1; lb=(data[6]>>4)&1;
        rb=(data[6]>>3)&1; ra=(data[6]>>2)&1;
        red=la+lb+rb+ra;
        if(!red || charging) vx=vy=vz=0;
        current=(data[7]<128 ? (int)data[7] : (int)data[7]-256)*30;
        taskENTER_CRITICAL();
        charger_check=0;
        Recharge_Red_Move_X=vx; Recharge_Red_Move_Y=vy; Recharge_Red_Move_Z=vz;
        Charging=charging; L_A=la; L_B=lb; R_B=rb; R_A=ra; RED_STATE=red;
        Charging_Current=current;
        taskEXIT_CRITICAL();
    }
}

BaseType_t AutoRecharge_CAN_Init(void)
{
    return CAN1_RegisterRxHandler(recharge_receive);
}