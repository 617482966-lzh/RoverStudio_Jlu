// Check the production CAN initialization without touching a real peripheral.
// In particular, disabling an IRQ must not leave its later RTOS priority at 0.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const source=fs.readFileSync(path.join(root,'HARDWARE/can.c'),'utf8');
const begin=source.indexOf('u8 CAN1_Mode_Init(');
let end=source.indexOf('{',begin)+1,depth=1;
for(;end<source.length&&depth;++end){if(source[end]==='{')++depth;if(source[end]==='}')--depth;}
if(begin<0||depth)throw Error('Cannot extract CAN initializer');
const initializer=source.slice(begin,end);
const harness=`
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
typedef __SIZE_TYPE__ size_t;
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5U
#define CAN1_RX0_IRQn 20
#define CAN1 ((void*)1)
#define GPIOD ((void*)2)
#define RCC_AHB1Periph_GPIOD 1U
#define RCC_APB1Periph_CAN1 1U
#define ENABLE 1U
#define DISABLE 0U
#define GPIO_Pin_0 1U
#define GPIO_Pin_1 2U
#define GPIO_PinSource0 0U
#define GPIO_PinSource1 1U
#define GPIO_AF_CAN1 9U
#define GPIO_Mode_AF 2U
#define GPIO_OType_PP 0U
#define GPIO_Speed_100MHz 3U
#define GPIO_PuPd_UP 1U
#define CAN_InitStatus_Success 1U
#define CAN_FilterMode_IdMask 0U
#define CAN_FilterScale_32bit 1U
#define CAN_FIFO0 0U
typedef struct {u32 GPIO_Pin,GPIO_Mode,GPIO_OType,GPIO_Speed,GPIO_PuPd;} GPIO_InitTypeDef;
typedef struct {u32 CAN_Mode,CAN_SJW,CAN_BS1,CAN_BS2,CAN_Prescaler,CAN_ABOM,CAN_NART,CAN_TXFP;} CAN_InitTypeDef;
typedef struct {u32 CAN_FilterNumber,CAN_FilterMode,CAN_FilterScale,CAN_FilterFIFOAssignment,CAN_FilterActivation;} CAN_FilterInitTypeDef;
typedef struct {u32 NVIC_IRQChannel,NVIC_IRQChannelPreemptionPriority,NVIC_IRQChannelSubPriority,NVIC_IRQChannelCmd;} NVIC_InitTypeDef;
static u8 can_ready,rx_disabled;
static unsigned priority,enabled,pending,init_result=1;
void *memset(void*d,int v,size_t n){u8*p=d;while(n--)*p++=(u8)v;return d;}
void NVIC_DisableIRQ(int irq){(void)irq;enabled=0;}
void NVIC_SetPriority(int irq,unsigned value){(void)irq;priority=value;}
unsigned NVIC_GetPriority(int irq){(void)irq;return priority;}
void NVIC_ClearPendingIRQ(int irq){(void)irq;pending=0;}
/* Matches StdPeriph: the DISABLE branch never programs the priority. */
void NVIC_Init(NVIC_InitTypeDef*n){enabled=n->NVIC_IRQChannelCmd;if(enabled)priority=n->NVIC_IRQChannelPreemptionPriority;}
void RCC_AHB1PeriphClockCmd(u32 a,u32 b){(void)a;(void)b;}
void RCC_APB1PeriphClockCmd(u32 a,u32 b){(void)a;(void)b;}
void GPIO_StructInit(GPIO_InitTypeDef*p){memset(p,0,sizeof(*p));}
void GPIO_Init(void*g,GPIO_InitTypeDef*p){(void)g;(void)p;}
void GPIO_PinAFConfig(void*g,u32 a,u32 b){(void)g;(void)a;(void)b;}
void CAN_DeInit(void*p){(void)p;}
void CAN_StructInit(CAN_InitTypeDef*p){memset(p,0,sizeof(*p));}
u8 CAN_Init(void*p,CAN_InitTypeDef*c){(void)p;(void)c;return (u8)init_result;}
void CAN_FilterInit(CAN_FilterInitTypeDef*p){(void)p;}
${initializer}
int test(void){
 enabled=1;priority=0;pending=1;
 if(CAN1_Mode_Init(1,7,6,3,0)!=0||!can_ready)return 1;
 if(enabled)return 2;
 if(NVIC_GetPriority(CAN1_RX0_IRQn)!=6)return 3;
 if(pending)return 4;
 if(!CAN1_Mode_Init(0,7,6,3,0))return 5;
 init_result=0;enabled=1;
 if(CAN1_Mode_Init(1,7,6,3,0)!=2||can_ready||enabled)return 6;
 return 0;
}
`;
const output=path.join(root,'.validation','can-irq');fs.mkdirSync(output,{recursive:true});
fs.writeFileSync(path.join(output,'test.c'),harness);
const clang=process.env.CLANG??'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD??path.join(path.dirname(clang),'lld.exe');
for(const [program,args] of [
 [clang,['-O1','-ffreestanding','-fno-builtin','-c',path.join(output,'test.c'),'-o',path.join(output,'test.obj')]],
 [lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',path.join(output,'test.obj'),'/out:'+path.join(output,'test.exe')]],
 [path.join(output,'test.exe'),[]]
]){
 const result=spawnSync(program,args,{encoding:'utf8'});
 if(result.error||result.status!==0)throw Error(`${program}: ${result.error??result.status}\n${result.stderr}`);
}
console.log('PASS: 6 CAN initialization checks (RTOS-safe priority before deferred IRQ enable).');
