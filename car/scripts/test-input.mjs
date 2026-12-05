// Compile the production input state machine as native C. Hardware registers,
// FreeRTOS queues and clock are mocked; parsing and arbitration remain real C.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const clang = process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld = process.env.LLD ?? path.join(path.dirname(clang), 'lld.exe');
const output = path.join(root, '.validation', 'input');
fs.mkdirSync(output, { recursive: true });
const source = new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root, 'HARDWARE/usartx.c')));
function extract(signature) {
  const start = source.indexOf(signature);
  const open = source.indexOf('{', start);
  let depth = 1, end = open + 1;
  for (; end < source.length && depth; ++end) {
    if (source[end] === '{') ++depth;
    if (source[end] === '}') --depth;
  }
  if (start < 0 || depth) throw new Error(`Cannot extract ${signature}`);
  return source.slice(start, end);
}
const start = source.indexOf('typedef enum {\n    INPUT_NONE');
const end = source.indexOf('float Vz_to_Akm_Angle(', start);
if (start < 0 || end < 0) throw new Error('Cannot extract production input state machine');
const runtime = source.slice(start, end);
const harness = `
typedef unsigned char u8;
typedef unsigned int u32;
typedef unsigned int uint32_t;
typedef int int32_t;
typedef unsigned int TickType_t;
typedef int BaseType_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
#define pdFALSE 0
#define pdTRUE 1
#define pdPASS 1
#define pdFAIL 0
#define taskSCHEDULER_NOT_STARTED 0
#define taskSCHEDULER_RUNNING 1
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
#define portYIELD_FROM_ISR(x) ((void)(x))
#define M2T(x) ((TickType_t)(x))
#define RECEIVE_DATA_SIZE 11
#define FRAME_HEADER 0x7B
#define FRAME_TAIL 0x7D
#define CONTROL_SERIAL_TIMEOUT_MS 500
#define CONTROL_REMOTE_TIMEOUT_MS 500
#define CONTROL_DELAY 1000
#define Akm_Car 2
#define PSB_START 4
#define USART_SR_PE 1
#define USART_SR_FE 2
#define USART_SR_NE 4
#define USART_SR_ORE 8
#define USART_SR_RXNE 32
#define USART_SR_TXE 128
int _fltused;
static TickType_t test_tick = 1000;
static int test_scheduler = taskSCHEDULER_RUNNING;
static unsigned reset_requests, delays;
static void *memcpy(void *d, const void *s, size_t n) {
    u8 *a=d; const u8 *b=s; while(n--) *a++=*b++; return d;
}
static void *memset(void *d, int v, size_t n) {
    u8 *a=d; while(n--) *a++=(u8)v; return d;
}
static void *memmove(void *d, const void *s, size_t n) {
    u8 *a=d; const u8 *b=s;
    if(a < b) return memcpy(d,s,n);
    while(n--) a[n]=b[n]; return d;
}
typedef struct { unsigned capacity, item_size, head, count; u8 items[256][16]; } TestQueue;
typedef TestQueue *QueueHandle_t;
static TestQueue test_queues[5];
static unsigned allocated;
static QueueHandle_t xQueueCreate(unsigned capacity, unsigned item_size) {
    TestQueue *q;
    if(allocated == 5 || capacity > 256 || item_size > 16) return NULL;
    q=&test_queues[allocated++]; q->capacity=capacity; q->item_size=item_size; return q;
}
static void vQueueDelete(QueueHandle_t q) { (void)q; }
static void xQueueReset(QueueHandle_t q) { q->head=0; q->count=0; }
static BaseType_t xQueueSendFromISR(QueueHandle_t q,const void *item,BaseType_t *wake) {
    unsigned index;
    (void)wake;
    if(q->count == q->capacity) return pdFAIL;
    index=(q->head+q->count)%q->capacity;
    memcpy(q->items[index],item,q->item_size); ++q->count; return pdPASS;
}
static BaseType_t xQueueOverwrite(QueueHandle_t q,const void *item) {
    xQueueReset(q); return xQueueSendFromISR(q,item,NULL);
}
static BaseType_t xQueueReceive(QueueHandle_t q,void *item,unsigned timeout) {
    (void)timeout; if(!q->count) return pdFAIL;
    memcpy(item,q->items[q->head],q->item_size);
    q->head=(q->head+1)%q->capacity; --q->count; return pdPASS;
}
static TickType_t xTaskGetTickCount(void) { return test_tick; }
static TickType_t xTaskGetTickCountFromISR(void) { return test_tick; }
static BaseType_t xTaskGetSchedulerState(void) { return test_scheduler; }
static void vTaskDelay(unsigned ticks) { ++delays; test_tick+=ticks; }
static unsigned __get_IPSR(void) { return 0; }
static void NVIC_SystemReset(void) { ++reset_requests; }
typedef struct { volatile u32 SR,DR; } USART_TypeDef;
static USART_TypeDef test_uart[4];
#define USART1 (&test_uart[0])
#define USART2 (&test_uart[1])
#define USART3 (&test_uart[2])
#define UART5 (&test_uart[3])
typedef struct { TickType_t tick; u8 connected,key,lx,ly,rx,ry; TickType_t report_tick; } ControlPS2Sample;
static float Move_X,Move_Y,Move_Z;
static struct { float VX,VY,VZ; } smooth_control;
static u8 Zero_radius_Turn,Flag_Direction,Flag_Left,Flag_Right;
static u8 PS2_ON_Flag,Remote_ON_Flag,APP_ON_Flag,Usart1_ON_Flag,Usart5_ON_Flag;
static u8 Allow_Recharge,nav_walk,RED_STATE,Car_Mode,command_lost_count,Turn_Flag,PID_Send;
static float Recharge_UP_Move_X,Recharge_UP_Move_Y,Recharge_UP_Move_Z;
static float Recharge_Red_Move_X,Recharge_Red_Move_Y,Recharge_Red_Move_Z;
static float Red_Docker_X,Red_Docker_Y,Red_Docker_Z;
static float RC_Velocity=500,Velocity_KP,Velocity_KI;
static float PS2_KEY,PS2_LX,PS2_LY,PS2_RX,PS2_RY;
static int Check;
static u8 uart2_send_flag,uart3_send_flag,uart3_receive_message[50],message_count;
static struct { unsigned Time_count; } SysVal={1000};
static volatile int Remoter_Ch1=1500,Remoter_Ch2=1500,Remoter_Ch3=1500,Remoter_Ch4=1500;
static volatile TickType_t Remote_LastCapture[4];
static float Vz_to_Akm_Angle(float x,float z) { (void)x; return z; }
float XYZ_Target_Speed_transition(u8 High,u8 Low);
u8 AT_Command_Capture(u8 uart_recv);
void _System_Reset_(u8 uart_recv);
${runtime}
${extract('float XYZ_Target_Speed_transition(')}
${extract('u8 AT_Command_Capture(')}
${extract('void _System_Reset_(')}
${extract('static void Input_UARTSend(')}
static void reset_case(void) {
    unsigned i;
    test_tick+=1000; Check=0; SysVal.Time_count=1000;
    for(i=0;i<4;++i) { xQueueReset(input_uart[i]); input_rx_error[i]=0; }
    xQueueReset(input_ps2); memset(input_parser,0,sizeof(input_parser));
    memset(&ps2_sample,0,sizeof(ps2_sample));
    input_source=INPUT_NONE; input_command_valid=0; input_last_command=test_tick;
    ps2_armed=0; ps2_neutral_seen=0; ps2_previous_forward=0; ps2_previous_start=0;
    ps2_published_start=0; ps2_start_sequence=0; ps2_seen_start_sequence=0; ps2_start_event_tick=0; ps2_takeover_pending=0;
    remote_previous_forward=0; remote_neutral_seen=0;
    app_previous_byte=0; app_parameter_count=0; app_parameter_active=0;
    Remoter_Ch1=1500; Remoter_Ch2=1500; Remoter_Ch3=1500; Remoter_Ch4=1500;
    for(i=0;i<4;++i) Remote_LastCapture[i]=test_tick;
    Input_Stop(); AT_Command_Capture(0);
}
static void byte(u8 port,u8 value) {
    test_uart[port].SR=USART_SR_RXNE; test_uart[port].DR=value;
    Input_UART_IRQHandler(&test_uart[port],port);
}
static void make_frame(u8 *frame,int x,int y,int z) {
    unsigned i; frame[0]=FRAME_HEADER; frame[1]=0; frame[2]=0;
    frame[3]=(u8)(x>>8); frame[4]=(u8)x;
    frame[5]=(u8)(y>>8); frame[6]=(u8)y;
    frame[7]=(u8)(z>>8); frame[8]=(u8)z;
    frame[9]=0; for(i=0;i<9;++i) frame[9]^=frame[i]; frame[10]=FRAME_TAIL;
}
static void frame(u8 port,int x,int y,int z) {
    u8 data[11]; unsigned i; make_frame(data,x,y,z);
    for(i=0;i<11;++i) byte(port,data[i]);
}
static int near(float a,float b) { float d=a-b; return d > -0.00001f && d < 0.00001f; }
static void ps2(u8 key,u8 ly) {
    ControlPS2Sample sample={0,1,0,128,128,128,128};
    sample.tick=++test_tick; sample.report_tick=sample.tick; sample.key=key; sample.ly=ly;
    Control_PS2Publish(&sample); Control_InputProcess();
}
int test(void) {
    unsigned i; u8 a[11],b[11]; TickType_t saved;
    if(Control_InputInit()!=pdPASS) return 1;
    reset_case(); ps2(PSB_START,128); ps2(0,100);
    if(!PS2_ON_Flag) return 2;
    Zero_radius_Turn=255; smooth_control.VX=1;
    ++test_tick; frame(2,100,-200,300); Control_InputProcess();
    if(PS2_ON_Flag || Zero_radius_Turn || !near(Move_X,0.1f) || !near(Move_Y,-0.2f) || !near(Move_Z,0.3f) || smooth_control.VX) return 3;
    ps2(0,100); if(PS2_ON_Flag) return 4;
    ps2(0,128); ps2(0,100); if(!PS2_ON_Flag) return 5;
    reset_case(); make_frame(a,900,900,900); a[9]^=1;
    for(i=0;i<11;++i) byte(2,a[i]); Control_InputProcess();
    if(input_source!=INPUT_NONE || Move_X) return 6;
    reset_case(); make_frame(a,100,200,300); make_frame(b,400,500,600);
    for(i=0;i<11;++i) { byte(2,a[i]); byte(3,b[i]); }
    Control_InputProcess();
    if(input_source!=INPUT_UART5 || !near(Move_X,0.4f) || !near(Move_Y,0.5f) || !near(Move_Z,0.6f)) return 7;
    reset_case(); saved=test_tick; frame(2,100,0,0);
    ++test_tick; frame(0,200,0,0); Control_InputProcess();
    if(input_source!=INPUT_UART1 || !near(Move_X,0.2f) || input_last_command!=test_tick) return 8;
    reset_case(); for(i=0;i<20000;++i) AT_Command_Capture('+');
    AT_Command_Capture('\\n'); if(AT_Command_Capture('A')!=0) return 9;
    byte(1,'{'); for(i=0;i<120;++i) byte(1,'9'); byte(1,'}'); Control_InputProcess();
    if(app_parameter_count || app_parameter_active) return 10;
    byte(1,'{'); byte(1,'0'); byte(1,':'); byte(1,'7'); byte(1,'5'); byte(1,'0'); byte(1,'}'); Control_InputProcess();
    if(!near(RC_Velocity,750)) return 11;
    reset_case(); frame(2,200,0,0); Control_InputProcess(); test_tick+=501; Control_InputProcess();
    if(input_source!=INPUT_NONE || Move_X || Move_Y || Move_Z || smooth_control.VX) return 12;
    reset_case(); Control_InputProcess(); Remoter_Ch2=1700; ++test_tick; Control_InputProcess();
    if(!Remote_ON_Flag) return 13;
    ++test_tick; frame(0,100,0,0); Control_InputProcess();
    if(Remote_ON_Flag || !Usart1_ON_Flag) return 14;
    ++test_tick; Control_InputProcess(); if(Remote_ON_Flag) return 15;
    Remoter_Ch2=1500; Control_InputProcess(); Remoter_Ch2=1700; ++test_tick; Control_InputProcess();
    if(!Remote_ON_Flag) return 16;
    reset_case(); ps2(PSB_START,128); ps2(0,100); saved=test_tick;
    --test_tick; frame(0,800,0,0); test_tick=saved; Control_InputProcess();
    if(!PS2_ON_Flag || Move_X) return 17;
    reset_case(); Check=1; message_count=0; uart3_send_flag=0;
    for(i=0;i<1000;++i) { byte(2,'a'); if(i%100==99) Control_InputProcess(); }
    byte(2,'#'); Control_InputProcess(); if(message_count>=50 || !uart3_send_flag) return 18;
    reset_case(); for(i=0;i<300;++i) byte(2,FRAME_HEADER); Control_InputProcess();
    if(!Control_UartDropCount[2] || input_parser[2].count) return 19;
    frame(2,120,0,0); Control_InputProcess(); if(!near(Move_X,0.12f)) return 20;
    reset_case(); test_scheduler=taskSCHEDULER_NOT_STARTED; byte(0,FRAME_HEADER);
    if(input_uart[0]->count) return 21; test_scheduler=taskSCHEDULER_RUNNING;
    USART1->SR=USART_SR_ORE|USART_SR_RXNE; Input_UART_IRQHandler(USART1,0);
    if(!Control_UartErrorCount[0]) return 22;
    reset_case(); delays=0; USART1->SR=0; Input_UARTSend(USART1,42);
    if(delays!=10) return 23;
    USART1->SR=USART_SR_TXE; Input_UARTSend(USART1,42); if(USART1->DR!=42) return 24;
    reset_case(); Control_InputProcess(); Remoter_Ch2=1700; ++test_tick; Control_InputProcess();
    if(!Remote_ON_Flag) return 25;
    test_tick+=501; Remote_LastCapture[0]=test_tick; Control_InputProcess();
    if(Remote_ON_Flag || input_source!=INPUT_NONE) return 26;
    reset_case(); ps2(PSB_START,128); ps2(0,100); test_tick+=501; Control_InputProcess();
    if(PS2_ON_Flag || input_source!=INPUT_NONE) return 27;
    /* Start with the stick already forward remains a supported gesture. */
    reset_case(); ps2(PSB_START,100);
    if(!PS2_ON_Flag) return 28;
    /* A short Start press can be overwritten by its release at 100 Hz before
       the 50 Hz consumer runs; the event must survive that overwrite. */
    reset_case();
    ControlPS2Sample sample={0,1,PSB_START,128,128,128,128,0};
    sample.tick=++test_tick; sample.report_tick=sample.tick; Control_PS2Publish(&sample);
    sample.tick=++test_tick; sample.report_tick=sample.tick; sample.key=0; sample.ly=100; Control_PS2Publish(&sample);
    Control_InputProcess(); if(!PS2_ON_Flag) return 29;
    /* An unchanged/NAK USB controller stays connected and armed, but stale
       report values must never be used to keep the motors moving. */
    reset_case(); ps2(PSB_START,128); sample=ps2_sample;
    test_tick+=501; sample.tick=test_tick; Control_PS2Publish(&sample); Control_InputProcess();
    if(!ps2_armed || PS2_ON_Flag || PS2_KEY || PS2_LY!=128) return 30;
    ps2(0,100); if(!PS2_ON_Flag) return 31;
    Move_X=0.1f; Move_Y=0.2f; smooth_control.VX=0.3f;
    sample=ps2_sample; test_tick+=501; sample.tick=test_tick;
    Control_PS2Publish(&sample); Control_InputProcess();
    if(!PS2_ON_Flag || !ps2_armed || Move_X || Move_Y || smooth_control.VX || PS2_KEY || PS2_LY!=128) return 32;
    /* Stale reports cannot synthesize a neutral edge and reclaim UART. */
    reset_case(); ps2(PSB_START,100); ++test_tick; frame(0,100,0,0); Control_InputProcess();
    sample=ps2_sample; test_tick+=501; sample.tick=test_tick;
    Control_PS2Publish(&sample); Control_InputProcess();
    ps2(0,100); if(PS2_ON_Flag) return 33;
    ps2(0,128); ps2(0,100); if(!PS2_ON_Flag) return 34;
    /* A new Start edge explicitly reclaims control even while held forward. */
    ++test_tick; frame(0,100,0,0); Control_InputProcess(); ps2(0,100); ps2(PSB_START,100);
    if(!PS2_ON_Flag) return 35;
    /* Preserve the original ability to arm during the startup interval. */
    reset_case(); SysVal.Time_count=999; ps2(PSB_START,100);
    if(PS2_ON_Flag || !ps2_armed) return 36;
    SysVal.Time_count=1000; ps2(0,100); if(!PS2_ON_Flag) return 37;
    return 0;
}
`;
const c = path.join(output, 'test.c');
const object = path.join(output, 'test.obj');
const executable = path.join(output, 'test.exe');
fs.writeFileSync(c, harness);
function run(program, args) {
  const result = spawnSync(program, args, { encoding: 'utf8', cwd: root });
  if (result.error || result.status !== 0)
    throw new Error(`${program}: ${result.error ?? result.stderr ?? result.stdout}`);
}
run(clang, ['-O1', '-ffreestanding', '-fno-builtin', '-c', c, '-o', object]);
run(lld, ['-flavor', 'link', '/entry:test', '/subsystem:console', '/nodefaultlib', object, `/out:${executable}`]);
const result = spawnSync(executable);
if (result.error || result.status !== 0)
  throw new Error(`Input regression failed: ${result.error ?? `case ${result.status}`}`);
console.log('PASS: 37 input checks against production C (queues, parsers, takeover, timeout and UART bounds).');
