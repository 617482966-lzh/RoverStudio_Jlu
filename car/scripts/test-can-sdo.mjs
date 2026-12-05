// Execute the production read-only SDO engine with a deterministic CAN queue
// and clock. No serial device, CAN hardware, scheduler or target is opened.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const output=path.join(root,'.validation/can-sdo');
fs.mkdirSync(output,{recursive:true});
const stripIncludes=text=>text.replace(/^#include(?! "can_sdo_objects\.def")[^\n]*\n/gm,'');
const header=stripIncludes(fs.readFileSync(path.join(root,'BALANCE/can_sdo.h'),'utf8'));
const source=stripIncludes(fs.readFileSync(path.join(root,'BALANCE/can_sdo.c'),'utf8'));
const checks=[];
function check(condition,label){checks.push(label);return `if(!(${condition}))return ${checks.length};`;}
const common=`
typedef unsigned char u8;
typedef unsigned short uint16_t;
typedef unsigned int u32;
typedef unsigned int TickType_t;
typedef int BaseType_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
#define pdPASS 1
#define pdFAIL 0
#define pdMS_TO_TICKS(x) (x)
static unsigned critical_depth,critical_error;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() do {if(!critical_depth)++critical_error;else --critical_depth;}while(0)
void *memcpy(void *d,const void *s,size_t n){u8*out=d;const u8*in=s;while(n--)*out++=*in++;return d;}
void *memset(void *d,int v,size_t n){u8*out=d;while(n--)*out++=(u8)v;return d;}
${header}
typedef void (*CAN1_RxHandler)(u32,u8,u8,u8,const u8*);
typedef struct {u32 id;u8 data[8],ide,rtr,len;TickType_t at;} Request;
static Request wire[4096];
static unsigned wire_count,queue_attempts;
static unsigned queue_fail_mask;
static TickType_t now;
static CAN1_RxHandler receiver;
static int register_ok=1;
static const u8 nodes[4]={1,3,2,4};
static u8 CAN_Vehicle_NodeId(u8 target){return target<4?nodes[target]:0;}
static BaseType_t CAN1_RegisterRxHandler(CAN1_RxHandler h){if(!register_ok)return pdFAIL;receiver=h;return pdPASS;}
static TickType_t xTaskGetTickCount(void){return now;}
static unsigned target_of(u8 node){unsigned i;for(i=0;i<4;++i)if(nodes[i]==node)return i;return 4;}
static u8 CAN1_Queue_Tx(u32 id,u8 ide,u8 rtr,u8 len,const u8 *data){
 unsigned target=target_of((u8)(id-0x600));++queue_attempts;
 if(critical_depth)++critical_error;
 if(target==4 || wire_count>=4096 || (queue_fail_mask&(1u<<target)))return 1;
 wire[wire_count].id=id;wire[wire_count].ide=ide;wire[wire_count].rtr=rtr;wire[wire_count].len=len;
 wire[wire_count].at=now;memcpy(wire[wire_count].data,data,8);++wire_count;return 0;
}
${source}
static unsigned object_of(const Request *request){
 unsigned i,index=(unsigned)request->data[1]|((unsigned)request->data[2]<<8);
 for(i=0;i<CAN_SDO_OBJECT_COUNT;++i)
  if(CAN_SDO_Objects[i].index==index && CAN_SDO_Objects[i].subindex==request->data[3])return i;
 return CAN_SDO_OBJECT_COUNT;
}
static void reply_length(const Request *request,u8 cs,u32 raw,u8 length){
 u8 bytes[8];unsigned i;
 bytes[0]=cs;bytes[1]=request->data[1];bytes[2]=request->data[2];bytes[3]=request->data[3];
 for(i=0;i<4;++i)bytes[4+i]=(u8)(raw>>(i*8));
 receiver(request->id-0x80,0,0,length,bytes);
}
static void reply(const Request *request,u8 cs,u32 raw){reply_length(request,cs,raw,8);}
static unsigned requests_for(unsigned target,unsigned object){
 unsigned i,count=0;for(i=0;i<wire_count;++i)
  if(wire[i].id==0x600u+nodes[target] && (object==CAN_SDO_OBJECT_COUNT || object_of(wire+i)==object))++count;
 return count;
}
static const Request *last_request(unsigned target){
 unsigned i=wire_count;while(i--)if(wire[i].id==0x600u+nodes[target])return wire+i;return NULL;
}
static int auto_abort_object=-1;
static unsigned auto_abort_target;
static u32 auto_abort_code;
static void reset(void){
 now=wire_count=queue_attempts=queue_fail_mask=critical_depth=critical_error=0;register_ok=1;receiver=NULL;
 auto_abort_object=-1;auto_abort_target=0;auto_abort_code=0;
 CAN_SDO_Init();
}
static void pump(TickType_t at,unsigned answer_mask){
 unsigned first=wire_count,i;now=at;CAN_SDO_Service();
 for(i=first;i<wire_count;++i){
  unsigned target=target_of((u8)(wire[i].id-0x600)),object=object_of(wire+i);
  u8 width=CAN_SDO_Objects[object].width;
  if(!(answer_mask&(1u<<target)))continue;
  if((int)object==auto_abort_object && target==auto_abort_target)reply(wire+i,0x80,auto_abort_code);
  else reply(wire+i,width==1?0x4F:(width==2?0x4B:0x43),0x1200u+object);
 }
}
`;
const enabled=`
int test(void){
 CAN_SDO_MotorSnapshot snapshot;
 unsigned i,j,k,count;
 u8 bytes[8];
 const Request *request;
 ${check('CAN_SDO_OBJECT_COUNT==47 && CAN_SDO_DYNAMIC_COUNT==12','catalog has exactly twelve dynamic and thirty-five slow objects')}
 ${check('CAN_SDO_Objects[CAN_SDO_POSITION].index==0x6064 && CAN_SDO_Objects[CAN_SDO_POSITION].width==4 && CAN_SDO_Objects[CAN_SDO_POSITION].is_signed && CAN_SDO_Objects[CAN_SDO_VELOCITY].index==0x606C && CAN_SDO_Objects[CAN_SDO_VELOCITY].width==2 && CAN_SDO_Objects[CAN_SDO_MODE].width==1','catalog preserves the documented dynamic object widths and signed metadata')}
 reset();CAN_SDO_Service();
 ${check('receiver!=NULL && wire_count==4 && CanSdoDiagnostics.request==4','first service creates one independent pending upload per configured node')}
 {int ok=1;for(i=0;i<4;++i)if(wire[i].id!=0x600u+nodes[i] || wire[i].ide || wire[i].rtr || wire[i].len!=8 || wire[i].data[0]!=0x40 || object_of(wire+i)!=CAN_SDO_POSITION)ok=0;
  ${check('ok','requests use only standard eight-byte CS40 uploads and the A/B/C/D node map')}
 }
 CAN_SDO_Service();now=19;CAN_SDO_Service();
 ${check('wire_count==4 && CanSdoDiagnostics.timeout==0','one in-flight request per node is maintained without busy waiting')}
 reset();for(i=0;i<3500;++i)pump(i,15);
 ${check('CanSdoDiagnostics.request==1820 && CanSdoDiagnostics.response==1820 && !CanSdoDiagnostics.timeout && !CanSdoDiagnostics.abort && !CanSdoDiagnostics.cycle_overrun','healthy operation completes twelve dynamic plus one slow read per node every 100ms')}
 {int ok=1;for(i=0;i<4;++i)for(j=0;j<12;++j)if(requests_for(i,j)!=35)ok=0;
  ${check('ok','all forty-eight dynamic fields maintain exactly ten polls per second')}
 }
 {int ok=1;for(i=0;i<4;++i)for(j=12;j<47;++j)if(requests_for(i,j)!=1)ok=0;
  ${check('ok','all thirty-five static objects are visited once per motor in 3.5 seconds')}
 }
 {int ok=1;for(i=0;i<4;++i){if(!CAN_SDO_ReadMotor((u8)i,&snapshot) || snapshot.node_id!=nodes[i])ok=0;
   for(j=0;j<47;++j)if(!snapshot.values[j].valid || snapshot.values[j].unsupported)ok=0;}
  ${check('ok','completed objects are exposed through independent motor snapshots')}
 }
 {int ok=1;for(i=0;i<wire_count;++i){if(wire[i].data[0]!=0x40 || wire[i].ide || wire[i].rtr || wire[i].len!=8)ok=0;for(j=4;j<8;++j)if(wire[i].data[j])ok=0;}
  ${check('ok','the complete healthy request history contains no SDO writes or nonzero upload payload')}
 }
 reset();for(i=0;i<100;++i)pump(i,15);
 ${check('requests_for(0,CAN_SDO_POSITION)==1 && requests_for(0,CAN_SDO_OBJECT_COUNT)==13','a completed cycle stays idle until its 100ms period expires')}
 pump(100,15);
 ${check('requests_for(0,CAN_SDO_POSITION)==2 && requests_for(0,CAN_SDO_OBJECT_COUNT)==14','the next period begins at 100ms rather than after the last response')}
 reset();CAN_SDO_Service();reply(wire,0x43,0x80000000u);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_POSITION].raw==0x80000000u && snapshot.values[CAN_SDO_POSITION].width==4 && snapshot.values[CAN_SDO_POSITION].valid','four-byte signed positions retain all bits including INT32_MIN')}
 now=1;CAN_SDO_Service();request=last_request(0);reply(request,0x4B,0xFF9Cu);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_VELOCITY].raw==0xFFFFFF9Cu && snapshot.values[CAN_SDO_VELOCITY].width==2 && snapshot.values[CAN_SDO_VELOCITY].updated==1','two-byte actual velocity is sign-extended and timestamped')}
 now=2;CAN_SDO_Service();request=last_request(0);reply(request,0x4B,0xFFFFu);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_CURRENT].raw==0xFFFFu && snapshot.values[CAN_SDO_CURRENT].width==2','unsigned actual current is not accidentally sign-extended')}
 for(i=3;i<=6;++i){now=i;CAN_SDO_Service();reply(last_request(0),0x4B,1);}
 now=7;CAN_SDO_Service();reply(last_request(0),0x47,0x800000u);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_PWM].raw==0xFF800000u && snapshot.values[CAN_SDO_PWM].width==3','three-byte expedited replies record actual width and sign-extend correctly')}
 now=8;CAN_SDO_Service();reply(last_request(0),0x4B,1);
 now=9;CAN_SDO_Service();reply(last_request(0),0x4F,0x80);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_MODE].raw==0xFFFFFF80u && snapshot.values[CAN_SDO_MODE].width==1','one-byte signed mode replies are sign-extended')}
 reset();CAN_SDO_Service();reply(wire,0x43,123);now=1;CAN_SDO_Service();reply(last_request(0),0x43,(u32)-600);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_VELOCITY].raw==(u32)-600 && snapshot.values[CAN_SDO_VELOCITY].width==4','606C firmware variants returning four bytes are accepted without truncation')}
 reset();CAN_SDO_Service();request=wire;memset(bytes,0,8);bytes[0]=0x43;bytes[1]=0x64;bytes[2]=0x60;
 receiver(0x581,1,0,8,bytes);receiver(0x581,0,1,8,bytes);receiver(0x581,0,0,7,bytes);receiver(0x581,0,0,8,NULL);
 ${check('CanSdoDiagnostics.invalid==4 && CanSdoDiagnostics.response==0','extended, RTR, bad-DLC and NULL replies cannot complete a request')}
 receiver(0x5FF,0,0,8,bytes);
 ${check('CanSdoDiagnostics.invalid==4 && CanSdoDiagnostics.unmatched==0','unconfigured nodes are ignored instead of corrupting another motor state')}
 bytes[1]=0x65;receiver(0x581,0,0,8,bytes);bytes[1]=0x64;bytes[3]=1;receiver(0x581,0,0,8,bytes);
 ${check('CanSdoDiagnostics.unmatched==2 && CanSdoDiagnostics.response==0','object index and subindex must match the current upload')}
 bytes[3]=0;bytes[0]=0x60;receiver(0x581,0,0,8,bytes);bytes[0]=0x41;receiver(0x581,0,0,8,bytes);bytes[0]=0x40;receiver(0x581,0,0,8,bytes);
 ${check('CanSdoDiagnostics.invalid==7 && CanSdoDiagnostics.response==0','write acknowledgements, segmented uploads and unsupported command bytes are rejected')}
 reply(request,0x43,0x12345678);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0x12345678','invalid replies leave the pending request available for its proper response')}
 reply(request,0x43,99);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.unmatched==3 && snapshot.values[CAN_SDO_POSITION].raw==0x12345678','duplicate or unsolicited replies never overwrite a completed measurement')}
 reset();for(i=0;i<20;++i)pump(i,14);
 ${check('requests_for(0,CAN_SDO_OBJECT_COUNT)==1 && requests_for(1,CAN_SDO_OBJECT_COUNT)==13 && !CanSdoDiagnostics.timeout','an unresponsive first motor does not block healthy peers')}
 pump(20,14);
 ${check('CanSdoDiagnostics.timeout==1 && requests_for(0,CAN_SDO_OBJECT_COUNT)==1','a pending request times out at exactly twenty milliseconds')}
 now=30;reply(wire,0x43,999);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.unmatched==1 && !snapshot.values[CAN_SDO_POSITION].valid','a late reply during isolation cannot masquerade as a measurement')}
 for(i=21;i<100;++i)pump(i,14);
 ${check('requests_for(0,CAN_SDO_OBJECT_COUNT)==1','timeout isolation holds the node for the full additional eighty milliseconds')}
 pump(100,14);
 ${check('requests_for(0,CAN_SDO_OBJECT_COUNT)==2 && object_of(last_request(0))==CAN_SDO_VELOCITY && requests_for(1,CAN_SDO_OBJECT_COUNT)==14 && CanSdoDiagnostics.cycle_overrun==1','isolation expiry resumes the failed node while healthy peers start their next cycle')}
 reset();CAN_SDO_Service();now=20;reply(wire,0x43,999);CAN_SDO_Service();CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.timeout==4 && CanSdoDiagnostics.unmatched==1 && !snapshot.values[CAN_SDO_POSITION].valid','a deadline-expired reply is rejected even when receive processing precedes service')}
 reset();queue_fail_mask=1;pump(0,14);pump(1,14);
 ${check('CanSdoDiagnostics.queue_full==2 && requests_for(0,CAN_SDO_OBJECT_COUNT)==0 && !CanSdoDiagnostics.timeout','a full low-priority queue never creates a phantom in-flight upload')}
 queue_fail_mask=0;pump(2,15);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('requests_for(0,CAN_SDO_OBJECT_COUNT)==1 && object_of(last_request(0))==CAN_SDO_POSITION && snapshot.values[CAN_SDO_POSITION].valid','a rejected queue submission retries the same object when capacity returns')}
 reset();auto_abort_object=CAN_SDO_POSITION;auto_abort_code=0x06020000u;
 for(i=0;i<5000;++i)pump(i,15);
 CAN_SDO_ReadMotor(0,&snapshot);
 ${check('requests_for(0,CAN_SDO_POSITION)==1 && snapshot.values[CAN_SDO_POSITION].unsupported && !snapshot.values[CAN_SDO_POSITION].valid && snapshot.values[CAN_SDO_POSITION].abort_code==0x06020000u','object-not-found aborts are recorded and suppressed for at least five seconds')}
 ${check('requests_for(0,CAN_SDO_VELOCITY)==50 && requests_for(1,CAN_SDO_POSITION)==50 && CanSdoDiagnostics.abort==1','unsupported objects are skipped without slowing other dynamic fields or nodes')}
 pump(5000,15);
 ${check('requests_for(0,CAN_SDO_POSITION)==2 && last_request(0)->at==5000 && CanSdoDiagnostics.abort==2','unsupported dynamic objects are probed again after their five-second backoff')}
 reset();CAN_SDO_Service();reply(wire,0x80,0x06090011u);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_POSITION].unsupported && snapshot.values[CAN_SDO_POSITION].abort_code==0x06090011u && CanSdoDiagnostics.abort==1','subindex-not-found aborts use the same unsupported-object policy')}
 reset();CAN_SDO_Service();reply(wire,0x80,0x06010000u);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('!snapshot.values[CAN_SDO_POSITION].unsupported && snapshot.values[CAN_SDO_POSITION].abort_code==0x06010000u && !snapshot.values[CAN_SDO_POSITION].valid','other abort codes remain diagnostic failures without falsely marking the object absent')}
 reset();for(i=0;i<100;++i)pump(i,15);CAN_SDO_ReadMotor(0,&snapshot);count=snapshot.values[CAN_SDO_POSITION].raw;
 now=100;CAN_SDO_Service();reply(last_request(0),0x80,0x06020000u);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_POSITION].valid && snapshot.values[CAN_SDO_POSITION].raw==count && snapshot.values[CAN_SDO_POSITION].updated==0 && snapshot.values[CAN_SDO_POSITION].unsupported','a later abort preserves the last real value and its original timestamp')}
 reset();for(i=0;i<200;++i)pump(0xFFFFFFF0u+i,15);
 ${check('requests_for(0,CAN_SDO_POSITION)==2 && CanSdoDiagnostics.response==104 && !CanSdoDiagnostics.timeout','healthy hundred-millisecond scheduling survives tick wraparound')}
 reset();now=0xFFFFFFF0u;CAN_SDO_Service();now=3;CAN_SDO_Service();
 ${check('wire_count==4 && !CanSdoDiagnostics.timeout','a nineteen-millisecond pending request stays live across tick wrap')}
 now=4;CAN_SDO_Service();
 ${check('CanSdoDiagnostics.timeout==4 && wire_count==4','twenty-millisecond response deadlines survive tick wrap')}
 now=83;CAN_SDO_Service();
 ${check('wire_count==4','quarantine does not expire one millisecond early across tick wrap')}
 now=84;CAN_SDO_Service();
 ${check('wire_count==8 && CanSdoDiagnostics.cycle_overrun==4','quarantine expires after eighty milliseconds across tick wrap')}
 reset();auto_abort_object=CAN_SDO_POSITION;auto_abort_code=0x06020000u;
 for(i=0;i<=5000;++i)pump(0xFFFFFFF0u+i,15);
 ${check('requests_for(0,CAN_SDO_POSITION)==2 && CanSdoDiagnostics.abort==2','unsupported-object five-second backoff is wrap-safe')}
 ${check('!CAN_SDO_ReadMotor(4,&snapshot) && !CAN_SDO_ReadMotor(0,NULL)','snapshot calls validate target and output pointer')}
 CAN_SDO_ReadMotor(1,&snapshot);snapshot.values[CAN_SDO_POSITION].raw=0xDEADBEEFu;CAN_SDO_ReadMotor(1,&snapshot);
 ${check('snapshot.values[CAN_SDO_POSITION].raw!=0xDEADBEEFu && !critical_depth && !critical_error','snapshots copy state without exposing mutable storage or leaking critical sections')}
 reset();pump(0,15);CAN_SDO_Init();CAN_SDO_ReadMotor(0,&snapshot);
 ${check('!snapshot.values[CAN_SDO_POSITION].valid && !CanSdoDiagnostics.request && !CanSdoDiagnostics.response','initialization clears old measurements and diagnostic counters')}
 register_ok=0;wire_count=0;
 ${check('CAN_SDO_Init()==pdFAIL','initialization reports RX registration failure')}
 CAN_SDO_Service();
 ${check('wire_count==0','a failed initialization never submits monitoring requests')}
 /* Compact expedited replies omit only padding, never a required header/data byte. */
 reset();CAN_SDO_Service();reply(wire,0x43,0x80000000u);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_POSITION].raw==0x80000000u && snapshot.values[CAN_SDO_POSITION].width==4 && CanSdoDiagnostics.response==1','four-byte expedited data still requires and accepts all eight bytes')}
 now=1;CAN_SDO_Service();reply_length(last_request(0),0x4B,0xFF9Cu,6);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_VELOCITY].raw==0xFFFFFF9Cu && snapshot.values[CAN_SDO_VELOCITY].width==2 && snapshot.values[CAN_SDO_VELOCITY].updated==1 && CanSdoDiagnostics.response==2 && !CanSdoDiagnostics.invalid','six-byte expedited velocity replies preserve signed16 values and finish their pending upload')}
 now=2;CAN_SDO_Service();reply_length(last_request(0),0x4B,0xFFFFu,6);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_CURRENT].raw==0xFFFFu && snapshot.values[CAN_SDO_CURRENT].width==2 && CanSdoDiagnostics.response==3','six-byte current replies retain unsigned16 semantics')}
 for(i=3;i<=6;++i){now=i;CAN_SDO_Service();reply_length(last_request(0),0x4B,1,6);}
 now=7;CAN_SDO_Service();reply_length(last_request(0),0x47,0x800000u,7);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_PWM].raw==0xFF800000u && snapshot.values[CAN_SDO_PWM].width==3 && snapshot.values[CAN_SDO_PWM].updated==7','seven-byte expedited replies preserve and sign-extend their three actual payload bytes')}
 now=8;CAN_SDO_Service();reply_length(last_request(0),0x4B,1,6);
 now=9;CAN_SDO_Service();reply_length(last_request(0),0x4F,0x80,5);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('snapshot.values[CAN_SDO_MODE].raw==0xFFFFFF80u && snapshot.values[CAN_SDO_MODE].width==1 && CanSdoDiagnostics.response==10 && !CanSdoDiagnostics.invalid','five-byte expedited replies preserve and sign-extend one actual payload byte')}
 {int ok=1;for(i=0;i<wire_count;++i)if(wire[i].len!=8 || wire[i].data[0]!=0x40)ok=0;
  ${check('ok','short reply compatibility never changes padded eight-byte read-only requests')}
 }
 reset();CAN_SDO_Service();request=wire;
 reply_length(request,0x43,0x12345678u,7);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.invalid==1 && !CanSdoDiagnostics.response && !snapshot.values[CAN_SDO_POSITION].valid && sdo_motors[0].pending','a truncated four-byte payload neither publishes data nor cancels the pending request')}
 reply_length(request,0x43,0x12345678u,8);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0x12345678u && !sdo_motors[0].pending','the proper eight-byte answer can complete a request after truncated data')}
 reset();CAN_SDO_Service();request=wire;
 reply_length(request,0x4B,0xFF9Cu,5);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.invalid==1 && !snapshot.values[CAN_SDO_POSITION].valid && sdo_motors[0].pending','CS4B with fewer than six bytes leaves the cache and pending state untouched')}
 reply_length(request,0x4B,0xFF9Cu,6);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0xFFFFFF9Cu && snapshot.values[CAN_SDO_POSITION].width==2','a matching six-byte CS4B answer remains acceptable after truncation')}
 reset();CAN_SDO_Service();request=wire;
 reply_length(request,0x4F,0x80,4);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.invalid==1 && !snapshot.values[CAN_SDO_POSITION].valid && sdo_motors[0].pending','header-only CS4F is rejected without reading a missing data byte')}
 reply_length(request,0x4F,0x80,5);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0xFFFFFF80u && snapshot.values[CAN_SDO_POSITION].width==1','a matching five-byte CS4F answer completes the still-pending upload')}
 reset();CAN_SDO_Service();request=wire;
 reply_length(request,0x47,0x800000u,6);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.invalid==1 && !snapshot.values[CAN_SDO_POSITION].valid && sdo_motors[0].pending','CS47 requires at least seven bytes and preserves pending on truncation')}
 reply_length(request,0x47,0x800000u,7);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0xFF800000u && snapshot.values[CAN_SDO_POSITION].width==3','a matching seven-byte CS47 answer completes after a truncated reply')}
 reset();CAN_SDO_Service();request=wire;
 for(i=4;i<=7;++i)reply_length(request,0x80,0x06020000u,(u8)i);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.invalid==4 && !CanSdoDiagnostics.abort && !snapshot.values[CAN_SDO_POSITION].abort_code && !snapshot.values[CAN_SDO_POSITION].unsupported && sdo_motors[0].pending','abort replies require all four error-code bytes and cannot finish on DLC4 through DLC7')}
 reply_length(request,0x80,0x06020000u,8);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.abort==1 && snapshot.values[CAN_SDO_POSITION].unsupported && snapshot.values[CAN_SDO_POSITION].abort_code==0x06020000u && !sdo_motors[0].pending','a later full-length abort is processed normally after rejected short aborts')}
 reset();CAN_SDO_Service();request=wire;
 bytes[0]=0x4F;bytes[1]=0x64;bytes[2]=0x60;bytes[3]=0;bytes[4]=0x80;
 receiver(0x581,0,0,3,bytes);receiver(0x581,0,0,9,bytes);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.invalid==2 && !CanSdoDiagnostics.response && !snapshot.values[CAN_SDO_POSITION].valid && sdo_motors[0].pending','less than four header bytes and more than eight total bytes reject before index/subindex access')}
 reply_length(request,0x4F,0x80,5);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0xFFFFFF80u','a valid short reply completes after header-size violations')}
 reset();CAN_SDO_Service();request=wire;
 bytes[0]=0x4F;bytes[1]=0x65;bytes[2]=0x60;bytes[3]=0;bytes[4]=0x80;
 receiver(0x581,0,0,5,bytes);bytes[1]=0x64;bytes[3]=1;receiver(0x581,0,0,5,bytes);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.unmatched==2 && !CanSdoDiagnostics.response && !snapshot.values[CAN_SDO_POSITION].valid && sdo_motors[0].pending','short replies still require matching index and subindex before updating any field')}
 bytes[3]=0;receiver(0x581,1,0,5,bytes);receiver(0x581,0,1,5,bytes);
 ${check('CanSdoDiagnostics.invalid==2 && !CanSdoDiagnostics.response && sdo_motors[0].pending','extended and remote short frames cannot bypass the standard-data-frame restriction')}
 reply_length(request,0x4F,0x80,8);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0xFFFFFF80u && snapshot.values[CAN_SDO_POSITION].width==1','existing padded eight-byte replies remain compatible with narrow payload widths')}
 reply_length(request,0x4F,0x7F,5);CAN_SDO_ReadMotor(0,&snapshot);
 ${check('CanSdoDiagnostics.unmatched==3 && CanSdoDiagnostics.response==1 && snapshot.values[CAN_SDO_POSITION].raw==0xFFFFFF80u','unsolicited duplicate short replies cannot overwrite a completed sample')}
 return 0;
}
`;
const enabledCount=checks.length;
const disabled=`
int test(void){CAN_SDO_MotorSnapshot snapshot;unsigned i;int clear=1;
 memset(&snapshot,0xA5,sizeof(snapshot));
 ${check('CAN_SDO_Init()==pdPASS','disabled initialization is harmless')}
 CAN_SDO_Service();
 ${check('wire_count==0 && receiver==NULL','disabled service neither registers RX nor submits uploads')}
 ${check('CAN_SDO_ReadMotor(0,&snapshot)==0','disabled snapshots report unavailable data')}
 for(i=0;i<CAN_SDO_OBJECT_COUNT;++i)if(snapshot.values[i].raw || snapshot.values[i].valid || snapshot.values[i].abort_code || snapshot.values[i].width || snapshot.values[i].updated || snapshot.values[i].unsupported)clear=0;
 ${check('clear && snapshot.node_id==0','disabled snapshots clear all previous readings and metadata')}
 ${check('CAN_SDO_OBJECT_COUNT==47 && CAN_SDO_Objects[CAN_SDO_POSITION].index==0x6064','catalog metadata remains available to disabled telemetry builds')}
 return 0;}
`;
const clang=process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD ?? path.join(path.dirname(clang),'lld.exe');
function run(program,args){const r=spawnSync(program,args,{cwd:root,encoding:'utf8'});if(r.error || r.status!==0)throw Error(`${program}: ${r.error ?? r.stderr ?? r.stdout}`);}
for(const [name,vehicle,monitor,test] of [['enabled',1,1,enabled],['vehicle-disabled',0,1,disabled],['sdo-disabled',1,0,disabled]]){
 const c=path.join(output,`${name}.c`),obj=path.join(output,`${name}.obj`),exe=path.join(output,`${name}.exe`);
 fs.writeFileSync(c,`#define CAN_VEHICLE_ENABLED ${vehicle}\n#define CAN_SDO_ENABLED ${monitor}\n${common}\n${test}`);
 run(clang,['-O1','-ffreestanding','-fno-builtin','-I',path.join(root,'BALANCE'),'-c',c,'-o',obj]);
 run(lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',obj,`/out:${exe}`]);
 const result=spawnSync(exe);
 if(result.error || result.status!==0)throw Error(`SDO ${name}: ${result.error ?? `case ${result.status}: ${checks[result.status-1] ?? 'unknown failure'}`}`);
}
console.log(`PASS: ${checks.length} SDO checks against production C (${enabledCount} engine checks, ${checks.length-enabledCount} disabled checks repeated for both switches; polling, expedited reads, backoff and wraparound).`);
