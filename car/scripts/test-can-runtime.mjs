import fs from 'node:fs';
import {spawnSync} from 'node:child_process';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
process.chdir(root);
const vehicleSource=fs.readFileSync('BALANCE/can_vehicle.c','ascii').replace(/^#include[^\n]*\n/gm,'');
const vehicleHeader=fs.readFileSync('BALANCE/can_vehicle.h','ascii');
const feedbackType=vehicleHeader.match(/typedef struct\s*\{[^}]*\}\s*CAN_VehicleFeedback\s*;/)?.[0];
if(!feedbackType) throw Error('Cannot find production CAN_VehicleFeedback type');
const feedbackDefines=vehicleHeader.split(/\r?\n/).filter(line=>/^#define\s+CAN_VEHICLE_(?:VELOCITY_UNITS_PER_RPM|FEEDBACK_TIMEOUT_MS)\s/.test(line)).join('\n');
const sdoHeader=fs.readFileSync('BALANCE/can_sdo.h','ascii').replace(/^#include(?! "can_sdo_objects\.def")[^\n]*\n/gm,'');
const rechargeSource=new TextDecoder('gb18030').decode(fs.readFileSync('AutoRecharge/AutoRecharge.c'));
const source=fs.readFileSync('HARDWARE/can.c','ascii');
function extract(name,text=source) {
 const re=new RegExp('(?:static )?(?:u8|void|int32_t|float|TickType_t|BaseType_t) '+name+'\\(');
 const start=text.search(re); if(start<0) throw Error(name);
 const open=text.indexOf('{',start); let n=1,end=open+1;
 for(;n && end<text.length;++end) { if(text[end]==='{') ++n; if(text[end]==='}') --n; }
 return text.slice(start,end);
}
const names=['can_ticks','can_now','CAN1_Queue_Tx','CAN1_Queue_LatestBatch','can_hw_submit','CAN1_Tx_Staus','can_process_rx','can_same_batch_layout','can_task'];
const actual=extract('CAN1_RegisterRxHandler')+'\n'+names.map(n=>extract(n)).join('\n').replace('for(;;) {','for(;mock_ticks<max_ticks;) {')+'\n'+vehicleSource+'\n'+['recharge_read_speed','recharge_receive','AutoRecharge_CAN_Init'].map(n=>extract(n,rechargeSource)).join('\n');
const harness=String.raw`
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned short uint16_t;
typedef signed char int8_t;
typedef unsigned int u32;
typedef int int32_t;
typedef unsigned int TickType_t;
typedef int BaseType_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
#define pdPASS 1
#define pdFAIL 0
#define CAN_VEHICLE_ENABLED 1
#define CAN1_MAX_TX_BATCH_FRAMES 4U
#define CAN_VEHICLE_DRIVE 0
#define CAN_VEHICLE_SPIN 1
#define CAN_VEHICLE_STOP 2
#define pdFALSE 0
#define taskSCHEDULER_NOT_STARTED 0
#define CAN_NO_MAILBOX 255
#define CAN_TX_TIMEOUT_MS 10
#define CAN_COMMAND_MAX_AGE_MS 50
#define pdMS_TO_TICKS(x) (x)
#define CAN_TSR_TME0 (1u<<26)
#define CAN_TSR_TME1 (1u<<27)
#define CAN_TSR_TME2 (1u<<28)
#define CAN_TSR_RQCP0 1u
#define CAN_ID_EXT 4u
#define CAN_RTR_REMOTE 2u
#define CAN_TI0R_TXRQ 1u
#define ALL_EMPTY (7u<<26)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define configASSERT(x) ((void)0)
${feedbackDefines}
${feedbackType}
${sdoHeader}
#define Akm_Car 2
#define FourWheel_Car 4
void *memcpy(void *dst,const void *src,size_t n) { u8*d=dst; const u8*s=src; while(n--) *d++=*s++; return dst; }
void *memset(void *dst,int value,size_t n) { u8*d=dst; while(n--) *d++=(u8)value; return dst; }
typedef struct {u32 id;TickType_t queued_at;u8 ide,rtr,len,data[8];} CAN_Frame;
typedef struct {u32 id;u8 ide,rtr,len,data[8];} CAN1_Message;
typedef struct {TickType_t queued_at;u8 count;CAN1_Message frames[4];} CAN_TxBatch;
typedef void (*CAN1_RxHandler)(u32,u8,u8,u8,const u8*);
static CAN1_RxHandler rx_handlers[4];
static u8 rx_handler_count;
typedef struct {u32 tx_queued,tx_completed,tx_queue_full,tx_failed,tx_timeout,tx_stale,tx_batches,rx_received,rx_queue_full,rx_overrun,rx_invalid,invalid_argument,last_error_status;} CAN1_Diagnostics;
volatile CAN1_Diagnostics Can1Diagnostics;
typedef struct {u32 TIR,TDTR,TDLR,TDHR;} Mailbox;
struct {u32 TSR,ESR;Mailbox sTxMailBox[3];} hw;
#define CAN1 (&hw)
typedef struct {u8 storage[16][128];u32 count,capacity,size;} MockQueue;
typedef MockQueue *QueueHandle_t;
MockQueue tq,rq,mq,lq;
QueueHandle_t tx_queue=&tq,rx_queue=&rq,batch_queue=&mq,legacy_rx_queue=&lq;
static u8 can_ready=1,rx_disabled;
u32 mock_ticks,max_ticks,ack_mode,send_count,cancel_count;
u32 sent_id[32],sent_low[32],sent_high[32],sent_len[32];
int in_flight=-1;
u32 __get_IPSR(void) {return 0;}
int mock_state;
int xTaskGetSchedulerState(void) {return mock_state;}
TickType_t xTaskGetTickCount(void) {return mock_ticks;}
BaseType_t xQueueSend(QueueHandle_t q,const void *item,u32 wait) {
 (void)wait;if(q->count>=q->capacity) return 0;memcpy(q->storage[q->count++],item,q->size);return 1;
}
BaseType_t xQueueOverwrite(QueueHandle_t q,const void *item) {q->count=1;memcpy(q->storage[0],item,q->size);return 1;}
BaseType_t xQueueReceive(QueueHandle_t q,void *item,u32 wait) {
 (void)wait;if(!q->count) return 0;memcpy(item,q->storage[0],q->size);--q->count;
 for(u32 i=0;i<q->count;++i) memcpy(q->storage[i],q->storage[i+1],q->size);return 1;
}
void vTaskDelete(void*p) {(void)p;}
void CAN_CancelTransmit(void*p,u8 m) {(void)p;++cancel_count;hw.sTxMailBox[m].TIR&=~1u;hw.TSR|=(1u<<(26+m));in_flight=-1;}
void vTaskDelay(u32 delay) {
 mock_ticks+=delay;
 for(int m=0;m<3;++m) if((hw.sTxMailBox[m].TIR&1u) && in_flight!=m) {
  in_flight=m;
  if(send_count<32) {sent_id[send_count]=hw.sTxMailBox[m].TIR>>21;sent_low[send_count]=hw.sTxMailBox[m].TDLR;sent_high[send_count]=hw.sTxMailBox[m].TDHR;sent_len[send_count]=hw.sTxMailBox[m].TDTR;++send_count;}
 }
 if(in_flight>=0) {
  int m=in_flight;
  if(ack_mode) {hw.TSR=ALL_EMPTY|(3u<<(m*8));hw.sTxMailBox[m].TIR&=~1u;in_flight=-1;}
  else hw.TSR=ALL_EMPTY&~(1u<<(26+m));
 } else hw.TSR=ALL_EMPTY;
}
typedef struct {u32 speed,position;} Motor_parameter;
Motor_parameter MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
u8 Car_Mode=FourWheel_Car;
static CAN_SDO_MotorSnapshot mock_sdo[4];
u8 CAN_SDO_ReadMotor(u8 target,CAN_SDO_MotorSnapshot *out) {
 if(target>=4 || !out)return 0;*out=mock_sdo[target];return 1;
}
void CAN_SDO_Service(void) { }
u8 start_position_flagLB,start_position_flagRA,Get_Charging_HardWare,charger_check,Charging,L_A,L_B,R_B,R_A,RED_STATE;
int32_t start_position_motorLB,start_position_motorRA;
float Recharge_Red_Move_X,Recharge_Red_Move_Y,Recharge_Red_Move_Z,Charging_Current;
`+actual+String.raw`
static void reset(void) {
 memset(&Can1Diagnostics,0,sizeof(Can1Diagnostics));memset(&hw,0,sizeof(hw));hw.TSR=ALL_EMPTY;
 memset(&tq,0,sizeof(tq));memset(&rq,0,sizeof(rq));memset(&mq,0,sizeof(mq));memset(&lq,0,sizeof(lq));
 tq.capacity=16;rq.capacity=16;mq.capacity=1;lq.capacity=4;
 tq.size=rq.size=lq.size=sizeof(CAN_Frame);mq.size=sizeof(CAN_TxBatch);
 mock_ticks=send_count=cancel_count=0;max_ticks=12;ack_mode=1;in_flight=-1;
 rx_handler_count=0;mock_state=0;CAN_Vehicle_Init();AutoRecharge_CAN_Init();mock_state=1;
 Car_Mode=FourWheel_Car;
 memset(mock_sdo,0,sizeof(mock_sdo));
 start_position_flagLB=start_position_flagRA=0;
}
static void pdo_feedback(u8 node,int32_t position,int32_t velocity) {
 CAN_Frame frame;
 u32 p=(u32)position,v=(u32)velocity;
 memset(&frame,0,sizeof(frame));frame.id=0x380+node;frame.len=8;
 for(u32 i=0;i<4;++i) {frame.data[i]=(u8)(p>>(8*i));frame.data[i+4]=(u8)(v>>(8*i));}
 can_process_rx(&frame);
}
static void feedback(u8 node,int32_t position,int32_t velocity) {
 for(u8 target=0;target<4;++target)if(CAN_Vehicle_NodeId(target)==node){
  CAN_SDO_MotorSnapshot *sample=&mock_sdo[target];
  sample->node_id=node;
  sample->values[CAN_SDO_POSITION].raw=(u32)position;
  sample->values[CAN_SDO_POSITION].updated=mock_ticks;
  sample->values[CAN_SDO_POSITION].valid=1;
  sample->values[CAN_SDO_POSITION].width=4;
  sample->values[CAN_SDO_VELOCITY].raw=(u32)velocity;
  sample->values[CAN_SDO_VELOCITY].updated=mock_ticks;
  sample->values[CAN_SDO_VELOCITY].valid=1;
  sample->values[CAN_SDO_VELOCITY].width=2;
 }
}
static int near(float a,float b) {float d=a-b;return d>-.00001f && d<.00001f;}
static int all_zero(const float values[4]) {
 for(u32 i=0;i<4;++i) if(values[i]!=0) return 0;
 return 1;
}
static void four_feedback(void) {
 feedback(1,-123456,4800);feedback(2,2147483647,-9600);
 feedback(3,(-2147483647-1),14400);feedback(4,0x12345678,-19200);
}
int _fltused=0;
int test(void) {
 CAN_Frame f;CAN1_Message frames[2]={{0}};
 CAN_VehicleFeedback observed;
 float wheels[4]={9,9,9,9};
 u8 data[8]={1,2,3,4,5,6,7,8};
 reset();
 hw.TSR=ALL_EMPTY|(3u<<8);
 if(CAN1_Tx_Staus(0)!=4 || CAN1_Tx_Staus(1)!=7 || CAN1_Tx_Staus(2)!=4) return 1;
 hw.TSR=ALL_EMPTY|(3u<<16);
 if(CAN1_Tx_Staus(0)!=4 || CAN1_Tx_Staus(1)!=4 || CAN1_Tx_Staus(2)!=7) return 2;
 reset();
 if(CAN1_Queue_Tx(0x800,0,0,8,data)!=1 || CAN1_Queue_Tx(1,0,0,9,data)!=1 || CAN1_Queue_Tx(1,0,0,1,NULL)!=1) return 3;
 if(CAN1_Queue_Tx(0x123,0,0,2,data)) return 4;
 data[0]=99;can_task(NULL);
 if(send_count!=1 || sent_id[0]!=0x123 || sent_low[0]!=0x201 || sent_high[0] || sent_len[0]!=2 || Can1Diagnostics.tx_completed!=1) return 5;
 reset();
 Car_Mode=Akm_Car;memset(&f,0,sizeof(f));f.id=0x187;f.len=3;MOTOR_B.position=123;
 can_process_rx(&f);if(MOTOR_B.position!=123 || Can1Diagnostics.rx_invalid!=1) return 6;
 f.len=4;f.data[0]=0x88;f.data[1]=f.data[2]=f.data[3]=0xff;can_process_rx(&f);
 if(MOTOR_B.position!=(u32)-120 || start_position_motorLB!=-120 || !start_position_flagLB) return 7;
 f.id=0x182;f.len=8;f.data[0]=0xff;f.data[1]=0x9c;f.data[2]=f.data[3]=f.data[4]=f.data[5]=0;f.data[6]=0x20;f.data[7]=0x80;can_process_rx(&f);
 if(Recharge_Red_Move_X<-.101f || Recharge_Red_Move_X>-.099f || Charging_Current!=-3840 || RED_STATE!=1) return 8;
 reset();
 CAN_Vehicle_Update(0,0,0,0,1,CAN_VEHICLE_DRIVE);
 if(CAN_Vehicle_Update(1,2,3,4,1,CAN_VEHICLE_DRIVE) || mq.count!=1) return 9;
 can_task(NULL);
 if(send_count!=4 || Can1Diagnostics.tx_completed!=4) return 10;
 for(u32 i=0;i<4;++i) if(sent_id[i]!=0x401+i || sent_len[i]!=7 || (sent_low[i]&0xffffff)!=0x03000f) return 11;
 int32_t expected[4]={480,-1440,960,-1920};
 for(u32 i=0;i<4;++i) if(((sent_low[i]>>24)|(sent_high[i]<<8))!=(u32)expected[i]) return 12;
 reset();CAN_Vehicle_Update(1,2,3,4,1,CAN_VEHICLE_SPIN);can_task(NULL);
 if(((sent_low[1]>>24)|(sent_high[1]<<8))!=1440 || ((sent_low[3]>>24)|(sent_high[3]<<8))!=1920) return 13;
 reset();CAN_Vehicle_Update(1,2,3,4,1,CAN_VEHICLE_STOP);can_task(NULL);
 for(u32 i=0;i<4;++i) if((sent_low[i]>>24)||sent_high[i]) return 14;
 reset();frames[0].id=0x120;frames[1].id=0x456;frames[0].len=frames[1].len=1;frames[0].data[0]=11;frames[1].data[0]=22;
 if(CAN1_Queue_LatestBatch(frames,2)) return 15;
 frames[0].data[0]=77;can_task(NULL);
 if(send_count!=2 || sent_id[0]!=0x120 || sent_id[1]!=0x456 || sent_low[0]!=11 || sent_low[1]!=22 || sent_high[0]) return 16;
 if(!CAN1_Queue_LatestBatch(NULL,1) || !CAN1_Queue_LatestBatch(frames,0) || !CAN1_Queue_LatestBatch(frames,5)) return 17;
 reset();ack_mode=0;max_ticks=35;CAN_Vehicle_Update(1,2,3,4,1,CAN_VEHICLE_DRIVE);can_task(NULL);
 if(mock_ticks!=35 || Can1Diagnostics.tx_timeout<3 || cancel_count<3) return 18;
 reset();CAN_Vehicle_Update(1,2,3,4,1,CAN_VEHICLE_DRIVE);mock_ticks=100;max_ticks=110;can_task(NULL);
 if(send_count || Can1Diagnostics.tx_stale!=4) return 19;
 if(CAN1_RegisterRxHandler(vehicle_receive)!=pdFAIL) return 20;
 mock_state=0;if(CAN1_RegisterRxHandler(vehicle_receive)!=pdPASS || rx_handler_count!=2 || CAN1_RegisterRxHandler(NULL)!=pdFAIL) return 21;
 reset();memset(&observed,0x7f,sizeof(observed));
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=0 || observed.received_mask || observed.fresh_mask) return 22;
 if(CAN_Vehicle_ReadWheelSpeeds(1,wheels)!=0 || !all_zero(wheels)) return 23;
 mock_ticks=100;feedback(1,-123456,4800);
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=1 || observed.received_mask!=1 || observed.position[0]!=-123456 || observed.velocity_raw[0]!=4800) return 24;
 for(u32 i=0;i<4;++i) wheels[i]=9;
 if(CAN_Vehicle_ReadWheelSpeeds(1,wheels)!=0 || !all_zero(wheels)) return 25;
 four_feedback();
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || observed.received_mask!=15 || observed.fresh_mask!=15 || observed.node_id[0]!=1 || observed.node_id[1]!=3 || observed.node_id[2]!=2 || observed.node_id[3]!=4) return 26;
 if(observed.velocity_raw[0]!=4800 || observed.velocity_raw[1]!=14400 || observed.velocity_raw[2]!=-9600 || observed.velocity_raw[3]!=-19200) return 27;
 if(observed.position[0]!=-123456 || observed.position[1]!=(-2147483647-1) || observed.position[2]!=2147483647 || observed.position[3]!=0x12345678) return 28;
 if(!near(observed.wheel_speed[0],1) || !near(observed.wheel_speed[1],3) || !near(observed.wheel_speed[2],2) || !near(observed.wheel_speed[3],4)) return 29;
 if(!CAN_Vehicle_ReadWheelSpeeds(1,wheels) || !near(wheels[0],1) || !near(wheels[1],3) || !near(wheels[2],2) || !near(wheels[3],4)) return 30;
 if(CAN_Vehicle_NodeId(0)!=1 || CAN_Vehicle_NodeId(1)!=3 || CAN_Vehicle_NodeId(2)!=2 || CAN_Vehicle_NodeId(3)!=4 || CAN_Vehicle_NodeId(4)!=0) return 31;
 mock_ticks=600;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || !CAN_Vehicle_ReadWheelSpeeds(1,wheels)) return 32;
 mock_ticks=601;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=0 || observed.fresh_mask || observed.received_mask!=15 || observed.velocity_raw[2]!=-9600) return 33;
 if(CAN_Vehicle_ReadWheelSpeeds(1,wheels) || !all_zero(wheels)) return 34;
 reset();mock_ticks=100;feedback(1,1,4800);mock_ticks=150;
 feedback(2,2,-9600);feedback(3,3,14400);feedback(4,4,-19200);mock_ticks=601;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=14 || observed.received_mask!=15 || CAN_Vehicle_ReadWheelSpeeds(1,wheels) || !all_zero(wheels)) return 35;
 reset();mock_ticks=0xfffffff0u;four_feedback();mock_ticks=0x10;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || !CAN_Vehicle_ReadWheelSpeeds(1,wheels)) return 36;
 mock_ticks=0x1e4;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15) return 37;
 mock_ticks=0x1e5;
 if(CAN_Vehicle_ReadFeedback(1,&observed) || CAN_Vehicle_ReadWheelSpeeds(1,wheels) || !all_zero(wheels)) return 38;
 reset();mock_ticks=100;four_feedback();
 memset(&f,0,sizeof(f));f.id=0x381;f.len=7;
 can_process_rx(&f);
 if(Can1Diagnostics.rx_invalid!=0 || CAN_Vehicle_ReadFeedback(1,&observed)!=15 || observed.velocity_raw[0]!=4800) return 39;
 f.len=8;f.ide=1;can_process_rx(&f);f.ide=0;f.rtr=1;can_process_rx(&f);
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || observed.velocity_raw[0]!=4800 || observed.position[0]!=-123456) return 40;
 f.rtr=0;f.id=0x385;can_process_rx(&f);f.id=0x380;can_process_rx(&f);
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || observed.velocity_raw[0]!=4800 || observed.node_id[3]!=4) return 41;
 if(CAN_Vehicle_ReadFeedback(0,&observed) || observed.received_mask!=15 || CAN_Vehicle_ReadWheelSpeeds(0,wheels) || !all_zero(wheels)) return 42;
 if(CAN_Vehicle_ReadFeedback(-1,&observed) || CAN_Vehicle_ReadWheelSpeeds(-1,wheels) || !all_zero(wheels)) return 43;
 if(CAN_Vehicle_ReadFeedback(1,NULL) || CAN_Vehicle_ReadWheelSpeeds(1,NULL)) return 44;
 if(CAN_Vehicle_ReadFeedback(0.5f,&observed)!=15 || !near(observed.wheel_speed[0],0.5f) || !near(observed.wheel_speed[1],1.5f) || !near(observed.wheel_speed[2],1) || !near(observed.wheel_speed[3],2)) return 45;
 union {u32 bits;float value;} nan={0x7fc00000u};
 if(CAN_Vehicle_ReadFeedback(nan.value,&observed) || observed.received_mask!=15 || CAN_Vehicle_ReadWheelSpeeds(nan.value,wheels) || !all_zero(wheels)) return 46;
 reset();Car_Mode=Akm_Car;MOTOR_D.speed=123;MOTOR_C.speed=456;MOTOR_A.speed=789;MOTOR_B.speed=987;
 pdo_feedback(1,15,-600);pdo_feedback(2,25,700);
 if(MOTOR_D.speed!=(u32)-600 || MOTOR_C.speed!=700 || MOTOR_A.speed!=789 || MOTOR_B.speed!=987) return 47;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=0 || observed.received_mask!=0 || observed.fresh_mask!=0) return 48;
 reset();four_feedback();mock_state=0;
 if(CAN_Vehicle_Init()!=pdPASS) return 49;
 mock_state=1;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || observed.received_mask!=15 || !CAN_Vehicle_ReadWheelSpeeds(1,wheels)) return 50;
 reset();feedback(1,0,-4800);feedback(2,0,9600);feedback(3,0,-14400);feedback(4,0,19200);
 if(!CAN_Vehicle_ReadWheelSpeeds(1,wheels) || !near(wheels[0],-1) || !near(wheels[1],-3) || !near(wheels[2],-2) || !near(wheels[3],-4)) return 51;
 reset();mock_ticks=100;four_feedback();
 pdo_feedback(1,123,999);pdo_feedback(2,456,-999);pdo_feedback(3,789,999);pdo_feedback(4,987,-999);
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=15 || observed.position[0]!=-123456 || observed.velocity_raw[0]!=4800 || !near(observed.wheel_speed[0],1)) return 52;
 mock_sdo[0].values[CAN_SDO_POSITION].valid=0;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=14 || observed.received_mask!=14 || CAN_Vehicle_ReadWheelSpeeds(1,wheels) || !all_zero(wheels)) return 53;
 mock_sdo[0].values[CAN_SDO_POSITION].valid=1;mock_sdo[0].values[CAN_SDO_VELOCITY].valid=0;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=14 || observed.received_mask!=14) return 54;
 mock_sdo[0].values[CAN_SDO_VELOCITY].valid=1;mock_sdo[0].values[CAN_SDO_POSITION].unsupported=1;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=14 || observed.received_mask!=15) return 55;
 mock_sdo[0].values[CAN_SDO_POSITION].unsupported=0;mock_sdo[0].values[CAN_SDO_VELOCITY].unsupported=1;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=14 || observed.received_mask!=15) return 56;
 mock_sdo[0].values[CAN_SDO_VELOCITY].unsupported=0;mock_ticks=601;
 mock_sdo[0].values[CAN_SDO_VELOCITY].updated=601;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=0 || observed.received_mask!=15 || observed.wheel_speed[0]!=0) return 57;
 for(u8 t=0;t<4;++t)mock_sdo[t].values[CAN_SDO_POSITION].updated=601;
 if(CAN_Vehicle_ReadFeedback(1,&observed)!=1 || observed.received_mask!=15 || CAN_Vehicle_ReadWheelSpeeds(1,wheels)) return 58;
 return 0;
}
`;
const output=path.resolve('.validation/can-runtime');
fs.mkdirSync(output,{recursive:true});
fs.writeFileSync(path.join(output,'test.c'),harness);
const clang=process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD ?? path.join(path.dirname(clang),'lld.exe');
for(const [p,a] of [[clang,['-O1','-ffreestanding','-fno-builtin','-Wno-incompatible-pointer-types-discards-qualifiers','-c',path.join(output,'test.c'),'-o',path.join(output,'test.obj')]],[lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',path.join(output,'test.obj'),`/out:${path.join(output,'test.exe')}`]],[path.join(output,'test.exe'),[]]]) {
 const r=spawnSync(p,p===clang?['-I',path.join(root,'BALANCE'),...a]:a,{encoding:'utf8'});if(r.error || r.status) throw Error(`${p}: ${r.error ?? r.status}\n${r.stdout}\n${r.stderr}`);
}
console.log('PASS: 58 CAN vehicle/driver/recharge checks against production C (controlled SDO snapshots, PDO control, legacy Ackermann replies, mapping and freshness).');
