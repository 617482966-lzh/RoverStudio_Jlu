// Run the real SDO scheduler/decoder -> Balance wheel update -> serial packer
// and optional raw feedback packer in one native C translation unit.
// Only time, CAN dispatch registration, local TIM reads and unused curved
// Ackermann math are mocked. No serial port or physical hardware is opened.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const output=path.join(root,'.validation/can-feedback-path');
fs.mkdirSync(output,{recursive:true});
const decode=name=>new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root,name)));
const stripIncludes=text=>text.replace(/^#include(?! "can_sdo_objects\.def")[^\n]*\n/gm,'');
const vehicleHeader=stripIncludes(decode('BALANCE/can_vehicle.h'));
const vehicleSource=stripIncludes(decode('BALANCE/can_vehicle.c'));
const telemetryHeader=stripIncludes(decode('HARDWARE/can_telemetry.h'));
const telemetrySource=stripIncludes(decode('HARDWARE/can_telemetry.c'));
const sdoHeader=stripIncludes(decode('BALANCE/can_sdo.h'));
const sdoSource=stripIncludes(decode('BALANCE/can_sdo.c'));
const serialHeader=decode('HARDWARE/usartx.h');
const serialSource=decode('HARDWARE/usartx.c');
const systemHeader=decode('BALANCE/system.h');
const balanceSource=decode('BALANCE/balance.c');
function extract(text,signature) {
  const start=text.indexOf(signature);
  if(start<0) throw Error(`Missing production function ${signature}`);
  const open=text.indexOf('{',start);let depth=1,end=open+1;
  for(;end<text.length && depth;++end) {
    if(text[end]==='{') ++depth;
    if(text[end]==='}') --depth;
  }
  if(depth) throw Error(`Unbalanced production function ${signature}`);
  return text.slice(start,end);
}
const motorType=systemHeader.match(/typedef struct\s*\{[^}]*\}\s*Motor_parameter\s*;/)?.[0];
const carEnum=systemHeader.match(/typedef enum\s*\{[^}]*\}\s*CarMode\s*;/)?.[0];
if(!motorType || !carEnum) throw Error('Missing production motor or car-mode type');
const typesStart=serialHeader.indexOf('typedef struct __Mpu6050_Data_');
const typesEnd=serialHeader.indexOf('void data_task(',typesStart);
if(typesStart<0 || typesEnd<0) throw Error('Missing production serial packet types');
const serialTypes=serialHeader.slice(typesStart,typesEnd);
const serialDefines=serialHeader.split(/\r?\n/).filter(line=>/^#define\s+(?:FRAME_HEADER|FRAME_TAIL|SEND_DATA_SIZE|RECEIVE_DATA_SIZE|AutoCharge_HEADER|AutoCharge_TAIL|AutoCharge_DATA_SIZE)\s/.test(line)).join('\n');
const checks=[];
function check(condition,label) {
  checks.push(label);
  return `if(!(${condition})) return ${checks.length};`;
}
const common=`
typedef unsigned char u8;
typedef unsigned short uint16_t;
typedef unsigned short u16;
typedef unsigned int u32;
typedef unsigned int uint32_t;
typedef signed char int8_t;
typedef int int32_t;
typedef unsigned int TickType_t;
typedef int BaseType_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
#define pdPASS 1
#define pdFAIL 0
#define pdMS_TO_TICKS(x) (x)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define CAN1_MAX_TX_BATCH_FRAMES 4
#define CONTROL_FREQUENCY 50
int _fltused=0;
void *memcpy(void *d,const void *s,size_t n) {u8*out=d;const u8*in=s;while(n--)*out++=*in++;return d;}
void *memset(void *d,int v,size_t n) {u8*out=d;while(n--)*out++=(u8)v;return d;}
${carEnum}
${motorType}
${serialDefines}
${serialTypes}
${vehicleHeader}
${telemetryHeader}
${sdoHeader}
typedef struct {u32 id;u8 ide,rtr,len,data[8];} CAN1_Message;
typedef void (*CAN1_RxHandler)(u32,u8,u8,u8,const u8*);
static CAN1_RxHandler handlers[4];static unsigned handler_count;
static BaseType_t CAN1_RegisterRxHandler(CAN1_RxHandler handler) {
 unsigned i;for(i=0;i<handler_count;++i)if(handlers[i]==handler)return pdPASS;
 if(handler_count==4)return pdFAIL;handlers[handler_count++]=handler;return pdPASS;
}
static unsigned control_batches;static CAN1_Message control_frames[4];
static u8 CAN1_Queue_LatestBatch(const CAN1_Message *frames,u8 count) {
 unsigned i;if(count!=4)return 1;++control_batches;for(i=0;i<4;++i)control_frames[i]=frames[i];return 0;
}
typedef struct {u32 id;u8 data[8];} Upload;
static Upload uploads[4096];static unsigned upload_count,upload_read,bad_upload;
static u8 CAN1_Queue_Tx(u32 id,u8 ide,u8 rtr,u8 len,const u8 *data) {
 if(ide || rtr || len!=8 || data[0]!=0x40 || id<0x601 || id>0x67F)++bad_upload;
 if(upload_count==4096)return 1;uploads[upload_count].id=id;memcpy(uploads[upload_count].data,data,8);++upload_count;return 0;
}
struct {u32 rx_invalid;} Can1Diagnostics;
static TickType_t ticks=1000;
static TickType_t xTaskGetTickCount(void) {return ticks;}
Motor_parameter MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;
SEND_DATA Send_Data;
RECEIVE_DATA Receive_Data;
SEND_AutoCharge_DATA Send_AutoCharge_Data;
u8 Car_Mode=FourWheel_Car,Flag_Stop,start_position_flagLB,start_position_flagRA;
int32_t start_position_motorLB,start_position_motorRA;
float Wheel_perimeter=1,Wheel_spacing=0.5f,Axle_spacing=0.5f,Encoder_precision=1000;
float Omni_turn_radiaus=0.25f,X_PARAMETER=0.5f,Voltage=12.5f,Charging_Current,ETS;
u8 RED_STATE,Charging,Allow_Recharge;
struct Axes {short x,y,z;};
struct {struct Axes accel,gyro;} imu;
struct {int A,B,C,D;} OriginalEncoder;
static unsigned tim_reads,math_calls;
static int tim[6];
static int Read_Encoder(int timer) {++tim_reads;return tim[timer];}
static float fabsf(float x) {return x<0 ? -x : x;}
static float sqrtf(float x) {++math_calls;return x;}
static float atanf(float x) {++math_calls;return x;}
static void usart1_send(u8 byte) {(void)byte;}
static void usart3_send(u8 byte) {(void)byte;}
static void usart5_send(u8 byte) {(void)byte;}
${vehicleSource}
${sdoSource}
${extract(balanceSource,'void Get_Velocity_Form_Encoder(')}
${extract(serialSource,'u8 Check_Sum(')}
${extract(serialSource,'u8 Check_Sum_AutoCharge(')}
${extract(serialSource,'void data_transition(')}
${extract(telemetrySource,'static void telemetry_write_le32(')}
${extract(telemetrySource,'static uint16_t telemetry_mm_per_second(')}
${extract(telemetrySource,'u8 CAN_Telemetry_Pack(')}
static int near(float a,float b) {float d=a-b;return d>-.00001f && d<.00001f;}
static int be16(const u8 *p) {unsigned v=((unsigned)p[0]<<8)|p[1];return v>=32768 ? (int)v-65536 : (int)v;}
static u32 le32(const u8 *p) {return (u32)p[0]|((u32)p[1]<<8)|((u32)p[2]<<16)|((u32)p[3]<<24);}
static int standard_valid(void) {
  unsigned i;u8 sum=0;for(i=0;i<22;++i)sum^=Send_Data.buffer[i];
  return Send_Data.buffer[0]==0x7B && Send_Data.buffer[22]==sum && Send_Data.buffer[23]==0x7D;
}
static int extended_valid(const u8 *p) {
  unsigned i;u8 sum=0;for(i=0;i<50;++i)sum^=p[i];
  return p[0]==0x7E && p[1]==0xE1 && p[2]==1 && p[3]==52 && p[50]==sum && p[51]==0x7F;
}
static int zero_speed(void) {return MOTOR_A.Encoder==0 && MOTOR_B.Encoder==0 && MOTOR_C.Encoder==0 && MOTOR_D.Encoder==0;}
#if CAN_VEHICLE_ENABLED
static int32_t measured_position[4]={-12345,-34567,2147483647,(-2147483647-1)};
static int32_t measured_velocity[4]={4800,4800,-4800,-4800};
static u32 measured_current[4]={12000,8000,4000,2000};
static u8 position_width[4]={2,4,4,4},velocity_width[4]={2,4,2,4};
static void dispatch(u32 id,const u8 bytes[8]) {
 unsigned i;for(i=0;i<handler_count;++i)handlers[i](id,0,0,8,bytes);
}
static void forward(void) {
 measured_velocity[0]=measured_velocity[1]=4800;measured_velocity[2]=measured_velocity[3]=-4800;
}
static void pump(TickType_t at,unsigned answer_mask) {
 ticks=at;CAN_SDO_Service();
 while(upload_read<upload_count){
  Upload *request=uploads+upload_read++;unsigned target,field,index;
  u32 raw;u8 width,bytes[8];
  for(target=0;target<4;++target)if(request->id==0x600U+CAN_Vehicle_NodeId((u8)target))break;
  if(target==4 || !(answer_mask&(1u<<target)))continue;
  index=(unsigned)request->data[1]|((unsigned)request->data[2]<<8);
  for(field=0;field<CAN_SDO_OBJECT_COUNT;++field)
   if(CAN_SDO_Objects[field].index==index && CAN_SDO_Objects[field].subindex==request->data[3])break;
  if(field==CAN_SDO_OBJECT_COUNT){++bad_upload;continue;}
  width=CAN_SDO_Objects[field].width;raw=field;
  if(field==CAN_SDO_POSITION){raw=(u32)measured_position[target];width=position_width[target];}
  if(field==CAN_SDO_VELOCITY){raw=(u32)measured_velocity[target];width=velocity_width[target];}
  if(field==CAN_SDO_CURRENT)raw=measured_current[target];
  bytes[0]=width==1?0x4F:(width==2?0x4B:0x43);
  bytes[1]=request->data[1];bytes[2]=request->data[2];bytes[3]=request->data[3];
  for(field=0;field<4;++field)bytes[field+4]=(u8)(raw>>(field*8));
  dispatch(request->id-0x80,bytes);
 }
}
static void cycle(TickType_t at,unsigned answer_mask) {
 unsigned i;for(i=0;i<14;++i)pump(at+i,answer_mask);
}
static void reset_monitoring(void) {
 ticks=1000;upload_count=upload_read=bad_upload=0;CAN_SDO_Init();
}
static void update_standard(void) {Get_Velocity_Form_Encoder();data_transition();}
#endif
`;
const enabled=`
int test(void) {
  u8 ext[CAN_TELEMETRY_SIZE],pdo[8]={0,0,0,0,0xC0,0x12,0,0};unsigned i;
  CAN_SDO_MotorSnapshot snapshot;
  ${check('CAN_Vehicle_Init()==pdPASS && CAN_SDO_Init()==pdPASS && handler_count==2','production vehicle and SDO initialization register both real receive consumers')}
  Get_Velocity_Form_Encoder();
  ${check('tim_reads==0 && zero_speed()','CAN chassis without SDO samples returns zero wheels and never reads local timers')}
  data_transition();CAN_Telemetry_Pack(ext);
  ${check('standard_valid() && be16(Send_Data.buffer+2)==0 && be16(Send_Data.buffer+6)==0 && extended_valid(ext) && ext[4]==0 && ext[5]==0','cold boot emits valid legacy and extension frames with explicit missing feedback')}
  for(i=1;i<=4;++i)dispatch(0x380U+i,pdo);
  update_standard();CAN_Telemetry_Pack(ext);
  ${check('zero_speed() && ext[4]==0 && ext[5]==0 && be16(Send_Data.buffer+2)==0','unsolicited PDO monitoring cannot populate or override four-wheel SDO measurements')}
  imu.accel.y=1234;imu.accel.z=-2222;imu.gyro.z=321;
  reset_monitoring();cycle(1000,1);update_standard();CAN_Telemetry_Pack(ext);
  ${check('zero_speed() && be16(Send_Data.buffer+2)==0 && be16(Send_Data.buffer+6)==0 && standard_valid()','one responding wheel cannot produce a partial chassis velocity')}
  ${check('ext[4]==1 && ext[5]==1 && le32(ext+7)==(u32)-12345 && le32(ext+11)==4800 && be16(ext+42)==1000 && extended_valid(ext)','partial raw feedback remains observable independently of chassis velocity')}
  CAN_SDO_ReadMotor(0,&snapshot);
  ${check('snapshot.values[CAN_SDO_POSITION].raw==(u32)-12345 && snapshot.values[CAN_SDO_POSITION].width==2 && snapshot.values[CAN_SDO_VELOCITY].width==2','two-byte signed SDO position and velocity are decoded before vehicle conversion')}
  ${check('snapshot.values[CAN_SDO_CURRENT].valid && snapshot.values[CAN_SDO_CURRENT].raw==12000 && snapshot.values[CAN_SDO_CURRENT].width==2','actual motor current survives the same real SDO polling and reply path')}
  reset_monitoring();forward();cycle(1000,15);update_standard();
  ${check('near(MOTOR_A.Encoder,1) && near(MOTOR_B.Encoder,1) && near(MOTOR_C.Encoder,1) && near(MOTOR_D.Encoder,1) && tim_reads==0','four actual SDO velocity replies become measured wheel speeds without TIM overwrite')}
  ${check('be16(Send_Data.buffer+2)==1000 && be16(Send_Data.buffer+4)==0 && be16(Send_Data.buffer+6)==0 && standard_valid()','measured forward wheel speeds reach legacy VX in signed big-endian mm/s')}
  ${check('Send_Data.buffer[2]==3 && Send_Data.buffer[3]==0xE8 && be16(Send_Data.buffer+8)==1234 && be16(Send_Data.buffer+12)==-2222 && be16(Send_Data.buffer+18)==321 && be16(Send_Data.buffer+20)==12500','measured velocity leaves sensor samples, voltage and existing offsets intact')}
  CAN_Telemetry_Pack(ext);
  ${check('ext[4]==15 && ext[5]==15 && ext[6]==1 && ext[15]==3 && ext[24]==2 && ext[33]==4 && extended_valid(ext)','complete raw extension follows the same target order and freshness as measured chassis speed')}
  ${check('le32(ext+7)==(u32)-12345 && le32(ext+16)==(u32)-34567 && le32(ext+25)==0x7FFFFFFFu && le32(ext+34)==0x80000000u && le32(ext+11)==4800 && le32(ext+20)==4800 && le32(ext+29)==(u32)-4800 && le32(ext+38)==(u32)-4800','signed two/four-byte positions and velocity bits reach E1 from the actual SDO replies')}
  ${check('be16(ext+42)==1000 && be16(ext+44)==1000 && be16(ext+46)==1000 && be16(ext+48)==1000','extension converted wheel speeds agree with the Balance inputs behind VX')}
  CAN_SDO_ReadMotor(1,&snapshot);
  ${check('snapshot.values[CAN_SDO_POSITION].raw==(u32)-34567 && snapshot.values[CAN_SDO_POSITION].width==4 && snapshot.values[CAN_SDO_VELOCITY].raw==4800 && snapshot.values[CAN_SDO_VELOCITY].width==4','four-byte actual position and velocity variants share the same measured data path')}
  ${check('CanSdoDiagnostics.request==52 && CanSdoDiagnostics.response==52 && !bad_upload && !CanSdoDiagnostics.timeout','one healthy cycle performs only matched read-only uploads for twelve dynamic plus one slow field per node')}
  CAN_Vehicle_Update(0.1f,0.1f,0.1f,0.1f,1,CAN_VEHICLE_DRIVE);
  ${check('control_batches==1 && control_frames[0].id==0x401 && control_frames[1].id==0x402 && control_frames[2].id==0x403 && control_frames[3].id==0x404 && control_frames[0].data[0]==0x0F && control_frames[0].data[2]==3','control commands continue using the original PDO batch independently of read-only SDO monitoring')}
  measured_velocity[0]=measured_velocity[1]=-4800;measured_velocity[2]=measured_velocity[3]=4800;
  cycle(1100,15);update_standard();CAN_Telemetry_Pack(ext);
  ${check('be16(Send_Data.buffer+2)==-1000 && be16(Send_Data.buffer+6)==0 && be16(ext+42)==-1000 && be16(ext+48)==-1000 && standard_valid() && extended_valid(ext)','negative measured wheel speeds retain signs through both serial formats')}
  for(i=0;i<4;++i)measured_velocity[i]=-4800;
  cycle(1200,15);update_standard();CAN_Telemetry_Pack(ext);
  ${check('be16(Send_Data.buffer+2)==0 && be16(Send_Data.buffer+4)==0 && be16(Send_Data.buffer+6)==2000 && standard_valid()','opposite measured left and right wheel speeds produce positive yaw in the legacy protocol')}
  ${check('be16(ext+42)==-1000 && be16(ext+44)==-1000 && be16(ext+46)==1000 && be16(ext+48)==1000 && extended_valid(ext)','raw-node polarities become the same signed wheels used to compute positive yaw')}
  for(i=0;i<4;++i)measured_velocity[i]=4800;
  cycle(1300,15);update_standard();CAN_Telemetry_Pack(ext);
  ${check('be16(Send_Data.buffer+2)==0 && be16(Send_Data.buffer+6)==-2000 && be16(ext+42)==1000 && be16(ext+46)==-1000 && standard_valid()','reversing the measured wheel difference reverses yaw rather than reporting a command target')}
  ticks=1802;update_standard();CAN_Telemetry_Pack(ext);
  ${check('zero_speed() && be16(Send_Data.buffer+2)==0 && be16(Send_Data.buffer+6)==0 && standard_valid() && tim_reads==0','expired CAN samples clear measured chassis speed without falling back to disconnected local timers')}
  ${check('ext[4]==15 && ext[5]==0 && le32(ext+11)==4800 && le32(ext+38)==4800 && be16(ext+42)==0 && be16(ext+48)==0 && extended_valid(ext)','expired raw readings remain visible while freshness and converted extension wheels are cleared')}
  ${check('be16(Send_Data.buffer+8)==1234 && be16(Send_Data.buffer+20)==12500','expired motor feedback does not suppress current IMU or voltage')}
  measured_position[2]=202;measured_velocity[2]=-4800;
  cycle(2000,4);update_standard();CAN_Telemetry_Pack(ext);
  ${check('zero_speed() && be16(Send_Data.buffer+2)==0 && ext[4]==15 && ext[5]==4 && le32(ext+25)==202 && be16(ext+46)==1000 && be16(ext+42)==0 && extended_valid(ext)','a single refreshed node is observable but cannot silently restore incomplete chassis odometry')}
  forward();for(i=2014;i<=2200;++i)pump(i,15);
  update_standard();CAN_Telemetry_Pack(ext);
  ${check('be16(Send_Data.buffer+2)==1000 && be16(Send_Data.buffer+6)==0 && ext[5]==15 && standard_valid() && extended_valid(ext) && tim_reads==0','four fresh measurements restore both formats after a communication gap')}
  tim[2]=20;tim[3]=20;tim[4]=-20;tim[5]=-20;Car_Mode=Mec_Car;
  update_standard();
  ${check('tim_reads==4 && near(MOTOR_A.Encoder,1) && near(MOTOR_C.Encoder,1) && be16(Send_Data.buffer+2)==1000 && standard_valid()','a different PWM chassis preserves its existing local encoder source')}
  Car_Mode=FourWheel_Car_V550;update_standard();
  ${check('tim_reads==8 && near(MOTOR_B.Encoder,1) && near(MOTOR_D.Encoder,1) && be16(Send_Data.buffer+2)==1000 && standard_valid()','V550 keeps its local encoder path rather than adopting the four-node CAN layout')}
  ${check('math_calls==0','end-to-end differential tests never depend on mocked curved-Ackermann math')}
  return 0;
}
`;
const enabledCount=checks.length;
const disabled=`
int test(void) {
  u8 ext[CAN_TELEMETRY_SIZE];
  ${check('CAN_Vehicle_Init()==pdPASS && CAN_SDO_Init()==pdPASS && handler_count==0','CAN-disabled headers register neither monitoring nor legacy receive callbacks')}
  tim[2]=20;tim[3]=20;tim[4]=-20;tim[5]=-20;
  Get_Velocity_Form_Encoder();data_transition();
  ${check('tim_reads==4 && near(MOTOR_A.Encoder,1) && near(MOTOR_B.Encoder,1) && near(MOTOR_C.Encoder,1) && near(MOTOR_D.Encoder,1) && be16(Send_Data.buffer+2)==1000 && be16(Send_Data.buffer+6)==0 && standard_valid()','CAN-disabled four-wheel builds preserve real local encoder conversion and legacy feedback')}
  ${check('CAN_Telemetry_Pack(ext)==0','CAN-disabled builds do not append a raw extension packet')}
  return 0;
}
`;
const clang=process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD ?? path.join(path.dirname(clang),'lld.exe');
function run(program,args) {
  const result=spawnSync(program,args,{cwd:root,encoding:'utf8'});
  if(result.error || result.status!==0)throw Error(`${program}: ${result.error ?? result.stderr ?? result.stdout}`);
}
for(const [name,flag,test] of [['enabled',1,enabled],['disabled',0,disabled]]) {
  const c=path.join(output,`${name}.c`),object=path.join(output,`${name}.obj`),exe=path.join(output,`${name}.exe`);
  fs.writeFileSync(c,`#define CAN_VEHICLE_ENABLED ${flag}\n${common}\n${test}`);
  run(clang,['-O1','-ffreestanding','-fno-builtin','-I',path.join(root,'BALANCE'),'-c',c,'-o',object]);
  run(lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',object,`/out:${exe}`]);
  const result=spawnSync(exe);
  if(result.error || result.status!==0)throw Error(`CAN feedback path ${name}: ${result.error ?? `case ${result.status}: ${checks[result.status-1] ?? 'unknown failure'}`}`);
}
console.log(`PASS: ${checks.length} CAN feedback path checks against production C (${enabledCount} enabled and ${checks.length-enabledCount} disabled; real SDO engine -> Balance -> legacy and E1 serial packets, PDO control retained).`);
