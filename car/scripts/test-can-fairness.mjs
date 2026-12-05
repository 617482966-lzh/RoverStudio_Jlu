// Exercise the production CAN task with continuous latest-value updates and
// delayed successful hardware completions. The register/queue mocks model
// one capture tick plus ACK delay; 6/9ms delays still finish by the 10ms limit.
// No physical CAN, ARM build, serial port or target is used.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const output=path.join(root,'.validation/can-fairness');
fs.mkdirSync(output,{recursive:true});
const source=fs.readFileSync(path.join(root,'HARDWARE/can.c'),'utf8');
const header=fs.readFileSync(path.join(root,'HARDWARE/can.h'),'utf8');
function extract(name,text=source) {
 const pattern=new RegExp('(?:static )?(?:u8|void|TickType_t) '+name+'\\(');
 const start=text.search(pattern);if(start<0)throw Error(name);
 const open=text.indexOf('{',start);let depth=1,end=open+1;
 for(;depth && end<text.length;++end){if(text[end]==='{')++depth;if(text[end]==='}')--depth;}
 if(depth)throw Error(`Unbalanced ${name}`);return text.slice(start,end);
}
function type(text,name){const result=text.match(new RegExp('typedef struct\\s*\\{[^}]*\\}\\s*'+name+'\\s*;'))?.[0];if(!result)throw Error(name);return result;}
const checks=[];
function check(condition,label){checks.push(label);return `if(!(${condition}))return ${checks.length};`;}
const helpers=['can_ticks','can_now','CAN1_Queue_Tx','CAN1_Queue_LatestBatch','CAN1_Tx_Staus','can_process_rx','can_same_batch_layout'].map(name=>extract(name)).join('\n');
const taskSource=process.env.CAN_FAIRNESS_TASK_SOURCE ? fs.readFileSync(process.env.CAN_FAIRNESS_TASK_SOURCE,'utf8') : source;
const task=extract('can_task',taskSource).replace('for(;;) {','for(;mock_ticks<max_ticks;) {');
const harness=`
typedef unsigned char u8;
typedef unsigned int u32;
typedef unsigned int TickType_t;
typedef int BaseType_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
#define pdPASS 1
#define pdFAIL 0
#define taskSCHEDULER_NOT_STARTED 0
#define CAN1_MAX_TX_BATCH_FRAMES 4U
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
#define configASSERT(x) ((void)0)
void *memcpy(void *d,const void *s,size_t n){u8*out=d;const u8*in=s;while(n--)*out++=*in++;return d;}
void *memset(void *d,int v,size_t n){u8*out=d;while(n--)*out++=(u8)v;return d;}
${type(source,'CAN_Frame')}
${type(header,'CAN1_Message')}
${type(source,'CAN_TxBatch')}
${type(header,'CAN1_Diagnostics')}
volatile CAN1_Diagnostics Can1Diagnostics;
typedef void (*CAN1_RxHandler)(u32,u8,u8,u8,const u8*);
static CAN1_RxHandler rx_handlers[4];static u8 rx_handler_count;
typedef struct {u32 TIR,TDTR,TDLR,TDHR;} Mailbox;
static struct {u32 TSR,ESR;Mailbox sTxMailBox[3];} hw;
#define CAN1 (&hw)
typedef struct {u8 storage[16][128];unsigned count,capacity,size;} Queue;
typedef Queue *QueueHandle_t;
static Queue tq,rq,bq,lq;
static QueueHandle_t tx_queue=&tq,rx_queue=&rq,batch_queue=&bq,legacy_rx_queue=&lq;
static u8 can_ready=1,rx_disabled;
static unsigned mock_ticks,max_ticks,ack_delay,cancel_count,block_until,block_after_first;
static int in_flight=-1;
static unsigned captured_at;
static unsigned periodic,stop_at,inject_at,inject_count,inject_ide,inject_rtr,inject_len,inject_payload;
static u32 inject_ids[4];
static unsigned fill_low_at,sdo_load;
typedef struct {CAN_Frame frame;unsigned at;} Event;
static Event events[1024];static unsigned event_count,event_overflow;
static u32 __get_IPSR(void){return 0;}
static int xTaskGetSchedulerState(void){return 1;}
static TickType_t xTaskGetTickCount(void){return mock_ticks;}
static BaseType_t xQueueSend(QueueHandle_t q,const void *item,u32 wait){
 (void)wait;if(q->count>=q->capacity)return pdFAIL;memcpy(q->storage[q->count++],item,q->size);return pdPASS;
}
static BaseType_t xQueueOverwrite(QueueHandle_t q,const void *item){q->count=1;memcpy(q->storage[0],item,q->size);return pdPASS;}
static BaseType_t xQueueReceive(QueueHandle_t q,void *item,u32 wait){
 unsigned i;(void)wait;if(!q->count)return pdFAIL;memcpy(item,q->storage[0],q->size);--q->count;
 for(i=0;i<q->count;++i)memcpy(q->storage[i],q->storage[i+1],q->size);return pdPASS;
}
static void vTaskDelete(void *p){(void)p;}
static void CAN_CancelTransmit(void *p,u8 mailbox){(void)p;++cancel_count;hw.sTxMailBox[mailbox].TIR&=~1u;hw.TSR|=1u<<(26+mailbox);in_flight=-1;}
${helpers}
${extract('can_hw_submit').replace('can_hw_submit(','can_hw_submit_production(')}
static u8 can_hw_submit(const CAN_Frame *frame){
 u8 mailbox=can_hw_submit_production(frame);
 if(mailbox!=CAN_NO_MAILBOX){if(event_count<1024){events[event_count].frame=*frame;events[event_count].at=mock_ticks;++event_count;}else ++event_overflow;}
 return mailbox;
}
static void publish(unsigned count,const u32 *ids,unsigned value,u8 ide,u8 rtr,u8 length){
 CAN1_Message frames[4];unsigned i,j;memset(frames,0,sizeof(frames));
 for(i=0;i<count;++i){frames[i].id=ids[i];frames[i].ide=ide;frames[i].rtr=rtr;frames[i].len=length;for(j=0;j<4;++j)frames[i].data[j]=(u8)(value>>(8*j));}
 CAN1_Queue_LatestBatch(frames,(u8)count);
}
static void publish_four(unsigned value){const u32 ids[4]={0x401,0x402,0x403,0x404};publish(4,ids,value,0,0,4);}
static void CAN_SDO_Service(void){
 u8 request[8]={0x40,0x64,0x60,0,0,0,0,0};
 if(sdo_load && mock_ticks%3==0)CAN1_Queue_Tx(0x601,0,0,8,request);
}
static void vTaskDelay(u32 delay){
 int m;u8 request[8]={0x40,0x64,0x60,0,0,0,0,0};mock_ticks+=delay;
 for(m=0;m<3;++m)if((hw.sTxMailBox[m].TIR&1u) && in_flight!=m){in_flight=m;captured_at=mock_ticks;}
 if(in_flight>=0){m=in_flight;if(mock_ticks-captured_at>=ack_delay){hw.TSR=ALL_EMPTY|(3u<<(m*8));hw.sTxMailBox[m].TIR&=~1u;in_flight=-1;}else hw.TSR=ALL_EMPTY&~(1u<<(26+m));}
 else hw.TSR=ALL_EMPTY;
 if(block_after_first && event_count==1 && in_flight<0){block_until=block_after_first;block_after_first=0;}
 if(mock_ticks<block_until && in_flight<0)hw.TSR=0;
 if(fill_low_at && mock_ticks==fill_low_at)CAN1_Queue_Tx(0x602,0,0,8,request);
 if(periodic && mock_ticks%20==0 && (!stop_at || mock_ticks<stop_at))publish_four(mock_ticks/20+1);
 if(stop_at && mock_ticks==stop_at)publish_four(0);
 if(inject_at && mock_ticks==inject_at)publish(inject_count,inject_ids,inject_payload,(u8)inject_ide,(u8)inject_rtr,(u8)inject_len);
}
${task}
static void reset(void){
 memset(&Can1Diagnostics,0,sizeof(Can1Diagnostics));memset(&hw,0,sizeof(hw));hw.TSR=ALL_EMPTY;
 memset(&tq,0,sizeof(tq));memset(&rq,0,sizeof(rq));memset(&bq,0,sizeof(bq));memset(&lq,0,sizeof(lq));
 tq.capacity=rq.capacity=16;bq.capacity=1;lq.capacity=4;tq.size=rq.size=lq.size=sizeof(CAN_Frame);bq.size=sizeof(CAN_TxBatch);
 mock_ticks=cancel_count=event_count=event_overflow=0;max_ticks=200;ack_delay=1;in_flight=-1;captured_at=0;
 periodic=stop_at=inject_at=inject_ide=inject_rtr=inject_payload=fill_low_at=sdo_load=block_until=block_after_first=0;
 inject_count=4;inject_len=4;for(unsigned i=0;i<4;++i)inject_ids[i]=0x401+i;
}
static unsigned payload(const Event *event){return (unsigned)event->frame.data[0]|((unsigned)event->frame.data[1]<<8)|((unsigned)event->frame.data[2]<<16)|((unsigned)event->frame.data[3]<<24);}
static unsigned sent(u32 id){unsigned count=0;for(unsigned i=0;i<event_count;++i)if(events[i].frame.id==id)++count;return count;}
static unsigned node_mask_after(unsigned at,unsigned value){unsigned mask=0;for(unsigned i=0;i<event_count;++i)if(events[i].at>=at && events[i].frame.id>=0x401 && events[i].frame.id<=0x404 && payload(events+i)==value)mask|=1u<<(events[i].frame.id-0x401);return mask;}
static int fair(void){unsigned min=1024,max=0;for(unsigned i=0;i<4;++i){unsigned count=sent(0x401+i);if(count<min)min=count;if(count>max)max=count;}return min>=4 && max-min<=1;}
static int latest_payloads(void){for(unsigned i=0;i<event_count;++i)if(events[i].frame.id>=0x401 && events[i].frame.id<=0x404 && payload(events+i)!=events[i].at/20+1)return 0;return 1;}
static int no_old_after(unsigned at,unsigned value){for(unsigned i=0;i<event_count;++i)if(events[i].at>=at && events[i].frame.id>=0x401 && events[i].frame.id<=0x404 && payload(events+i)!=value)return 0;return 1;}
static const Event *first_after(unsigned at){for(unsigned i=0;i<event_count;++i)if(events[i].at>=at)return events+i;return NULL;}
int test(void){
 const Event *event;CAN_Frame returned;unsigned i;
 reset();periodic=1;publish_four(1);can_task(NULL);
 ${check('sent(0x401)==10 && sent(0x402)==10 && sent(0x403)==10 && sent(0x404)==10 && !Can1Diagnostics.tx_timeout','healthy completion preserves all four motor updates at 50Hz')}
 reset();periodic=1;ack_delay=6;publish_four(1);can_task(NULL);
 ${check('fair() && !Can1Diagnostics.tx_timeout && !cancel_count','six-millisecond successful completions cannot starve later motor nodes')}
 ${check('latest_payloads() && !event_overflow','continuous replacements send the current payload rather than replaying older nonzero targets')}
 reset();periodic=1;ack_delay=9;publish_four(1);can_task(NULL);
 ${check('fair() && !Can1Diagnostics.tx_timeout && !cancel_count','nine-millisecond successful completions keep the round-robin cursor across latest batches')}
 ${check('latest_payloads()','slow successful transfers still select the latest values at submission')}
 reset();periodic=1;ack_delay=6;sdo_load=1;publish_four(1);can_task(NULL);
 ${check('fair() && !Can1Diagnostics.tx_timeout','a continuously busy low-priority SDO queue cannot starve PDO motor updates')}
 reset();ack_delay=9;inject_at=2;inject_payload=7;max_ticks=70;
 {u8 upload[8]={0x40};CAN1_Queue_Tx(0x601,0,0,8,upload);}can_task(NULL);
 ${check('event_count>=5 && events[0].frame.id==0x601 && !cancel_count && node_mask_after(2,7)==15','an already transmitting upload is allowed to finish before a complete new PDO round')}
 reset();ack_delay=0;block_until=8;hw.TSR=0;inject_at=2;inject_payload=7;max_ticks=30;
 {u8 upload[8]={0x40};CAN1_Queue_Tx(0x601,0,0,8,upload);}can_task(NULL);
 ${check('events[0].frame.id==0x401 && node_mask_after(2,7)==15 && sent(0x601)==1','a selected but unsent upload returns to the FIFO so a new PDO batch goes first')}
 reset();block_until=8;hw.TSR=0;inject_at=2;inject_payload=7;max_ticks=3;
 {u8 upload[8]={0x40};CAN1_Queue_Tx(0x601,0,0,8,upload);}can_task(NULL);
 memcpy(&returned,tq.storage[0],sizeof(returned));
 ${check('tq.count==1 && returned.id==0x601 && returned.queued_at==0 && !Can1Diagnostics.tx_queue_full','preemption preserves the original upload timestamp instead of renewing stale diagnostics')}
 reset();ack_delay=0;tq.capacity=1;block_until=8;hw.TSR=0;fill_low_at=1;inject_at=2;inject_payload=7;max_ticks=30;
 {u8 upload[8]={0x40};CAN1_Queue_Tx(0x601,0,0,8,upload);}can_task(NULL);
 ${check('Can1Diagnostics.tx_queue_full==1 && events[0].frame.id==0x401 && !sent(0x601) && sent(0x602)==1','failed low-priority requeue is counted while PDO service proceeds')}
 reset();ack_delay=0;block_until=8;hw.TSR=0;inject_at=3;inject_payload=7;max_ticks=30;publish_four(1);can_task(NULL);
 ${check('event_count==4 && no_old_after(0,7) && node_mask_after(3,7)==15','an unsent batch frame is overwritten by its matching latest slot')}
 ${check('events[0].frame.queued_at==3 && events[0].frame.id==0x401 && events[1].frame.id==0x402','overwriting an unsent slot updates its age while preserving the next motor index')}
 reset();ack_delay=0;block_after_first=8;inject_at=3;inject_payload=9;max_ticks=30;publish_four(1);can_task(NULL);
 event=first_after(3);
 ${check('event && event->frame.id==0x402 && payload(event)==9 && node_mask_after(3,9)==15 && no_old_after(3,9)','mid-round replacement continues at the blocked motor and wraps to update earlier motors too')}
 reset();ack_delay=6;inject_at=4;inject_count=2;inject_ids[0]=0x120;inject_ids[1]=0x456;inject_payload=9;max_ticks=45;publish_four(1);can_task(NULL);
 event=first_after(4);
 ${check('event && event->frame.id==0x120 && sent(0x120)==1 && sent(0x456)==1 && sent(0x402)==0 && sent(0x403)==0 && sent(0x404)==0','a changed count and ID layout starts its own complete batch safely')}
 reset();ack_delay=6;inject_at=4;inject_payload=9;max_ticks=45;for(i=0;i<4;++i)inject_ids[i]=0x404-i;publish_four(1);can_task(NULL);
 event=first_after(4);
 ${check('event && event->frame.id==0x404 && node_mask_after(4,9)==15','reordering IDs resets the layout cursor instead of skipping new slots')}
 reset();ack_delay=6;inject_at=4;inject_payload=9;inject_ide=1;max_ticks=45;publish_four(1);can_task(NULL);
 event=first_after(4);
 ${check('event && event->frame.id==0x401 && event->frame.ide==1 && node_mask_after(4,9)==15','changing standard versus extended layout resets the cursor')}
 reset();ack_delay=6;inject_at=4;inject_payload=9;inject_rtr=1;max_ticks=45;publish_four(1);can_task(NULL);
 event=first_after(4);
 ${check('event && event->frame.id==0x401 && event->frame.rtr==1 && node_mask_after(4,9)==15','changing data versus remote layout resets the cursor')}
 reset();ack_delay=0;block_after_first=8;inject_at=3;inject_payload=9;inject_len=2;max_ticks=30;publish_four(1);can_task(NULL);
 event=first_after(3);
 ${check('event && event->frame.id==0x402 && event->frame.len==2 && payload(event)==9 && node_mask_after(3,9)==15','a payload length change within the same IDs keeps fairness and copies the new slot length')}
 reset();periodic=1;stop_at=25;ack_delay=9;publish_four(1);can_task(NULL);
 ${check('node_mask_after(25,0)==15 && no_old_after(25,0) && !Can1Diagnostics.tx_timeout','one latest stop reaches all four nodes even when it arrives mid-round and is not repeated')}
 reset();ack_delay=0;block_until=8;hw.TSR=0;inject_at=3;inject_payload=0;max_ticks=30;publish_four(1);can_task(NULL);
 ${check('event_count==4 && node_mask_after(3,0)==15 && no_old_after(0,0)','a stop replaces blocked nonzero payloads before any frame enters hardware')}
 reset();publish_four(1);mock_ticks=100;max_ticks=110;can_task(NULL);
 ${check('event_count==0 && Can1Diagnostics.tx_stale==4','expired snapshots are discarded rather than replayed after scheduling delay')}
 reset();periodic=1;ack_delay=9;sdo_load=1;publish_four(1);can_task(NULL);
 ${check('fair() && latest_payloads() && !Can1Diagnostics.tx_timeout && !event_overflow','combined slow ACKs, 50Hz replacement and SDO pressure preserve current control on every motor')}
 return 0;
}
`;
const c=path.join(output,'test.c'),obj=path.join(output,'test.obj'),exe=path.join(output,'test.exe');
fs.writeFileSync(c,harness);
const clang=process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD ?? path.join(path.dirname(clang),'lld.exe');
function run(program,args){const r=spawnSync(program,args,{cwd:root,encoding:'utf8'});if(r.error || r.status!==0)throw Error(`${program}: ${r.error ?? r.stderr ?? r.stdout}`);}
run(clang,['-O1','-ffreestanding','-fno-builtin','-c',c,'-o',obj]);
run(lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',obj,`/out:${exe}`]);
const result=spawnSync(exe);
if(result.error || result.status!==0)throw Error(`CAN fairness: ${result.error ?? `case ${result.status}: ${checks[result.status-1] ?? 'unknown failure'}`}`);
console.log(`PASS: ${checks.length} CAN fairness checks against production task (slow successful ACKs, latest values, stop coverage, layouts and PDO priority).`);
