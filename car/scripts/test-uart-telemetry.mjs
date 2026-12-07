// Run the production triple-UART DMA driver as native C. DMA registers/NVIC
// are mocked, but bank ownership, packet copies and all ISR logic are real.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawnSync } from 'node:child_process';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const out = path.join(root, '.validation', 'uart-telemetry');
fs.mkdirSync(out, { recursive: true });
const read = p => fs.readFileSync(path.join(root, p), 'utf8');
const source = read('HARDWARE/uart_telemetry.c').replace(/^#include[^\n]*\n/gm, '');
const header = read('HARDWARE/uart_telemetry.h');
const chip = new TextDecoder('gb18030').decode(fs.readFileSync(path.join(root, 'USER/stm32f4xx.h')));
const names = ['DMA_HISR_TCIF7', 'DMA_HISR_TEIF7', 'DMA_HISR_DMEIF7',
  'DMA_HISR_FEIF7', 'DMA_HISR_HTIF7', 'DMA_SxCR_PL_1', 'DMA_SxCR_MINC',
  'DMA_SxCR_DIR_0', 'DMA_SxCR_TCIE', 'DMA_SxCR_TEIE', 'DMA_SxCR_DMEIE',
  'DMA_SxCR_EN', 'DMA_SxFCR_FEIE', 'DMA_SxFCR_DMDIS', 'USART_CR3_DMAT',
  'RCC_AHB1ENR_DMA1EN', 'RCC_AHB1ENR_DMA2EN'];
const definitions = names.map(name => {
  const line = chip.split(/\r?\n/).find(s => new RegExp(`^#define\\s+${name}\\s`).test(s));
  if (!line) throw Error(`Missing actual hardware definition ${name}`);
  return line;
}).join('\n');
const limits = header.split(/\r?\n/).filter(s => /^#define UART_TELEMETRY_(?:MAX_PACKET|PORT_COUNT)\s/.test(s)).join('\n');
const counters = header.slice(header.indexOf('typedef struct'), header.indexOf('extern volatile'));
const checks = [];
function check(condition, label) {
  checks.push(label);
  return `if (!(${condition})) return ${checks.length};`;
}
const harness = `
typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned short uint16_t;
typedef unsigned int u32;
typedef unsigned int uint32_t;
typedef unsigned long long uintptr_t;
typedef unsigned long long size_t;
#define NULL ((void*)0)
${limits}
${counters}
${definitions}
typedef struct { volatile u32 CR, NDTR, PAR, M0AR, M1AR, FCR; } DMA_Stream_TypeDef;
typedef struct { volatile u32 LISR, HISR, LIFCR, HIFCR; } DMA_TypeDef;
typedef struct { volatile u32 SR,DR,BRR,CR1,CR2,CR3; } USART_TypeDef;
typedef struct { volatile u32 AHB1ENR; } RCC_TypeDef;
typedef int IRQn_Type;
enum { DMA1_Stream3_IRQn=14, DMA1_Stream7_IRQn=47, DMA2_Stream7_IRQn=70 };
static DMA_Stream_TypeDef streams[3];
static DMA_TypeDef controllers[2];
static USART_TypeDef uarts[3];
static RCC_TypeDef rcc;
#define USART1 (&uarts[0])
#define USART3 (&uarts[1])
#define UART5 (&uarts[2])
#define DMA2_Stream7 (&streams[0])
#define DMA1_Stream3 (&streams[1])
#define DMA1_Stream7 (&streams[2])
#define DMA1 (&controllers[0])
#define DMA2 (&controllers[1])
#define RCC (&rcc)
static unsigned priorities[128], enabled[128], cleared[128], disabled[128];
static unsigned critical_depth, critical_entries, barriers, exception, bad_requests;
static void NVIC_SetPriority(IRQn_Type irq,unsigned p) { priorities[irq]=p; }
static void NVIC_EnableIRQ(IRQn_Type irq) { enabled[irq]++; }
static void NVIC_DisableIRQ(IRQn_Type irq) { disabled[irq]++; }
static void NVIC_ClearPendingIRQ(IRQn_Type irq) { cleared[irq]++; }
static unsigned __get_IPSR(void) { return exception; }
static void __DMB(void) {
    unsigned p;
    ++barriers;
    for(p=0;p<3;++p)
        if(streams[p].NDTR && !(streams[p].CR & DMA_SxCR_EN) &&
           (uarts[p].CR3 & USART_CR3_DMAT)) ++bad_requests;
}
#define taskENTER_CRITICAL() (++critical_depth, ++critical_entries)
#define taskEXIT_CRITICAL() (--critical_depth)
void *memcpy(void *dst,const void *src,size_t n) {
    u8 *d=dst; const u8 *s=src; while(n--) *d++=*s++; return dst;
}
${source}
static int same(const u8 *a,const u8 *b,unsigned n) {
    unsigned i;for(i=0;i<n;i++)if(a[i]!=b[i])return 0;return 1;
}
static void fill(u8 *p,unsigned n,u8 seed) {
    unsigned i;for(i=0;i<n;i++)p[i]=(u8)(seed+i*17U);
}
static int all_counter(unsigned which,unsigned expected) {
    unsigned i;for(i=0;i<3;i++) {
        unsigned actual=which==0?UartTelemetryDiagnostics[i].rejected:
                        which==1?UartTelemetryDiagnostics[i].submitted:
                                 UartTelemetryDiagnostics[i].overwritten;
        if(actual!=expected)return 0;
    }return 1;
}
static void irq(unsigned port,u32 flags) {
    *uart_dma_hw[port].status=flags;
    if(flags & UART_DMA_TC) {
        uart_dma_hw[port].stream->CR &= ~DMA_SxCR_EN;
        uart_dma_hw[port].stream->NDTR=0;
    }
    if(port==0)DMA2_Stream7_IRQHandler();
    else if(port==1)DMA1_Stream3_IRQHandler();
    else DMA1_Stream7_IRQHandler();
    /* Model write-one-to-clear status after the production ISR's IFCR write. */
    if(*uart_dma_hw[port].clear & flags) *uart_dma_hw[port].status=0;
}
int test(void) {
    u8 a[512],b[512],c[512],saved[512];
    unsigned i,p,entry_before;
    fill(a,512,0x11);fill(b,512,0x22);fill(c,512,0x33);memcpy(saved,a,512);
    ${check('UART_Telemetry_Submit(a,512)==0 && all_counter(0,1)', 'submitting before initialization is rejected for all ports')}
    UART_Telemetry_Init();
    ${check('(RCC->AHB1ENR & (RCC_AHB1ENR_DMA1EN|RCC_AHB1ENR_DMA2EN))==(RCC_AHB1ENR_DMA1EN|RCC_AHB1ENR_DMA2EN)', 'both DMA controller clocks are enabled')}
    { int ok=1;for(p=0;p<3;p++) {
        const UART_DMA_Hardware *hw=&uart_dma_hw[p];
        if(priorities[hw->irq]!=6 || enabled[hw->irq]!=1 || disabled[hw->irq]!=1 || cleared[hw->irq]!=1)ok=0;
      }
      ${check('ok', 'each DMA IRQ is disabled, explicitly assigned priority 6, cleared and enabled')}
    }
    ${check('uart_dma_hw[0].stream==DMA2_Stream7 && uart_dma_hw[1].stream==DMA1_Stream3 && uart_dma_hw[2].stream==DMA1_Stream7 && uart_dma_hw[0].uart==USART1 && uart_dma_hw[1].uart==USART3 && uart_dma_hw[2].uart==UART5', 'USART1/USART3/UART5 use their reserved DMA2S7/DMA1S3/DMA1S7 mappings')}
    ${check('uart_dma_hw[0].status==&DMA2->HISR && uart_dma_hw[1].status==&DMA1->LISR && uart_dma_hw[2].status==&DMA1->HISR', 'stream3 uses low status flags and stream7 uses high status flags')}
    {int ok=1;for(p=0;p<3;p++) {
        const UART_DMA_Hardware *hw=&uart_dma_hw[p];
        if(hw->stream->CR!=UART_DMA_CONFIG || hw->stream->FCR!=(DMA_SxFCR_DMDIS|DMA_SxFCR_FEIE) || hw->stream->PAR!=(u32)(uintptr_t)&hw->uart->DR || (hw->uart->CR3&USART_CR3_DMAT) || *hw->clear!=UART_DMA_FLAGS)ok=0;
      }
      ${check('ok', 'channel4 byte-width memory-to-peripheral incrementing normal DMA is configured without starting a transfer')}
    }
    ${check('UART_Telemetry_Submit(NULL,1)==0 && UART_Telemetry_Submit(a,0)==0 && UART_Telemetry_Submit(a,513)==0 && all_counter(0,4)', 'null, empty and oversized packets are rejected without DMA ownership')}
    exception=1;entry_before=critical_entries;
    ${check('UART_Telemetry_Submit(a,1)==0 && all_counter(0,5) && critical_entries==entry_before', 'ISR callers are rejected without invoking task critical APIs')}
    exception=0;
    ${check('UART_Telemetry_Submit(a,512)==1 && all_counter(1,1)', 'maximum length packets are accepted once for all ports')}
    {int ok=1;for(p=0;p<3;p++) {
        if(!uart_dma_state[p].busy || uart_dma_state[p].active!=0 || uart_dma_state[p].pending || streams[p].NDTR!=512 || !(streams[p].CR&DMA_SxCR_EN) || !same(uart_dma_state[p].data[0],saved,512))ok=0;
      }
      ${check('ok && barriers==3 && critical_depth==0', 'three independent SRAM copies start DMA concurrently and publish each buffer before EN')}
    }
    ${check('bad_requests==0', 'peripheral requests stay disabled until each configured DMA stream is armed')}
    fill(a,512,0x99);
    ${check('same(uart_dma_state[0].data[0],saved,512) && same(uart_dma_state[1].data[0],saved,512) && same(uart_dma_state[2].data[0],saved,512)', 'caller storage can change immediately after acceptance without changing active DMA bytes')}
    UART_Telemetry_Init();
    ${check('streams[0].NDTR==512 && uart_dma_state[0].busy && enabled[DMA2_Stream7_IRQn]==1', 'repeated initialization does not interrupt a live transfer')}
    UART_Telemetry_Submit(b,408);
    {int ok=1;for(p=0;p<3;p++)if(!uart_dma_state[p].pending || uart_dma_state[p].active!=0 || !same(uart_dma_state[p].data[1],b,408) || !same(uart_dma_state[p].data[0],saved,512))ok=0;
      ${check('ok && all_counter(2,0)', 'a second packet occupies only the inactive pending bank')}
    }
    UART_Telemetry_Submit(c,400);
    {int ok=1;for(p=0;p<3;p++)if(!uart_dma_state[p].pending || !same(uart_dma_state[p].data[1],c,400) || !same(uart_dma_state[p].data[0],saved,512) || streams[p].NDTR!=512)ok=0;
      ${check('ok && all_counter(2,1) && all_counter(1,3)', 'newer submissions overwrite the pending packet while preserving the complete active packet')}
    }
    irq(0,UART_DMA_TC);
    ${check('UartTelemetryDiagnostics[0].completed==1 && UartTelemetryDiagnostics[1].completed==0 && uart_dma_state[0].active==1 && uart_dma_state[0].busy && !uart_dma_state[0].pending && streams[0].NDTR==400 && same(uart_dma_state[0].data[1],c,400)', 'completion automatically starts the latest pending bank only on the completed port')}
    irq(0,UART_DMA_TC);
    ${check('UartTelemetryDiagnostics[0].completed==2 && !uart_dma_state[0].busy && !(streams[0].CR&DMA_SxCR_EN)', 'completion with no pending packet returns the port to idle')}
    UART_Telemetry_Submit(a,1);
    ${check('uart_dma_state[0].active==1 && streams[0].NDTR==1 && uart_dma_state[1].active==0 && uart_dma_state[1].pending && UartTelemetryDiagnostics[1].overwritten==2 && same(uart_dma_state[1].data[0],saved,512)', 'one broadcast handles mixed idle and busy ports without corrupting old active banks')}
    irq(1,DMA_HISR_TEIF7);
    ${check('UartTelemetryDiagnostics[1].errors==1 && UartTelemetryDiagnostics[1].completed==0 && uart_dma_state[1].active==1 && streams[1].NDTR==1 && (uarts[1].CR3&USART_CR3_DMAT) && uart_dma_state[1].busy', 'transfer error drops only the failed active packet and starts a waiting latest packet')}
    irq(2,DMA_HISR_DMEIF7|UART_DMA_TC);
    ${check('UartTelemetryDiagnostics[2].errors==1 && UartTelemetryDiagnostics[2].completed==0 && uart_dma_state[2].active==1 && streams[2].NDTR==1', 'error and completion together are counted once as an error, then recover')}
    irq(0,DMA_HISR_FEIF7);
    ${check('UartTelemetryDiagnostics[0].errors==1 && !uart_dma_state[0].busy && !(uarts[0].CR3&USART_CR3_DMAT)', 'FIFO error without pending data releases the active bank and pauses DMA requests')}
    ${check('UartTelemetryDiagnostics[0].last_error_flags==DMA_HISR_FEIF7', 'hardware error flags are retained for live target diagnosis')}
    UART_Telemetry_Submit(b,512);
    ${check('uart_dma_state[0].busy && streams[0].NDTR==512 && (uarts[0].CR3&USART_CR3_DMAT) && same(uart_dma_state[0].data[1],b,512)', 'the next packet restarts a UART after a DMA error without reinitialization')}
    irq(0,DMA_HISR_HTIF7);
    ${check('uart_dma_state[0].busy && streams[0].NDTR==512 && UartTelemetryDiagnostics[0].completed==2 && UartTelemetryDiagnostics[0].errors==1', 'half-transfer status is cleared without releasing active ownership')}
    *uart_dma_hw[0].clear=0;
    irq(0,0);
    ${check('*uart_dma_hw[0].clear==0 && uart_dma_state[0].busy', 'a spurious IRQ with no relevant flags changes neither status nor ownership')}
    for(p=0;p<3;p++){irq(p,UART_DMA_TC);if(uart_dma_state[p].busy)irq(p,UART_DMA_TC);}
    {int ok=1;for(p=0;p<3;p++)if(uart_dma_state[p].busy || uart_dma_state[p].pending)ok=0;
      ${check('ok && critical_depth==0', 'independent completion sequences drain every UART and balance producer critical sections')}
    }
    {unsigned before=UartTelemetryDiagnostics[0].errors;irq(0,DMA_HISR_TEIF7);
      ${check('UartTelemetryDiagnostics[0].errors==before && !uart_dma_state[0].busy', 'an old error flag on an idle stream is cleared without creating a false packet error')}
    }
    UART_Telemetry_Submit(a,10);
    uart_dma_state[0].stopping=1;streams[0].CR|=DMA_SxCR_EN;
    UART_Telemetry_Submit(b,20);
    ${check('uart_dma_state[0].stopping && uart_dma_state[0].busy && uart_dma_state[0].pending && same(uart_dma_state[0].data[uart_dma_state[0].active],a,10)', 'a not-yet-disabled stream retains its active bank and accepts only an inactive latest packet')}
    streams[0].CR &= ~DMA_SxCR_EN;
    UART_Telemetry_Submit(c,30);
    ${check('!uart_dma_state[0].stopping && uart_dma_state[0].busy && uart_dma_state[0].pending && streams[0].NDTR==20 && same(uart_dma_state[0].data[uart_dma_state[0].active],b,20) && same(uart_dma_state[0].data[uart_dma_state[0].active^1],c,30)', 'a later producer call nonblockingly completes delayed disable and preserves next/latest ownership')}
    ${check('sizeof(uart_dma_state)<3300 && UART_TELEMETRY_MAX_PACKET==512 && UART_TELEMETRY_PORT_COUNT==3', 'all six fixed packet banks and state consume about 3 KiB and require no allocation')}
    return 0;
}
`;
const c=path.join(out,'test.c'), object=path.join(out,'test.obj'), exe=path.join(out,'test.exe');
fs.writeFileSync(c,harness);
const clang=process.env.CLANG ?? 'C:/Program Files/MATLAB/R2025b/toolbox/sldrt/clang/win64/clang.exe';
const lld=process.env.LLD ?? path.join(path.dirname(clang),'lld.exe');
for(const [program,args] of [[clang,['-O1','-ffreestanding','-fno-builtin','-c',c,'-o',object]],
                            [lld,['-flavor','link','/entry:test','/subsystem:console','/nodefaultlib',object,`/out:${exe}`]]]) {
    const r=spawnSync(program,args,{cwd:root,encoding:'utf8'});
    if(r.error || r.status!==0) throw Error(`${program}: ${r.error ?? r.stderr ?? r.stdout}`);
}
const r=spawnSync(exe);
if(r.error || r.status!==0) throw Error(`UART DMA case ${r.status}: ${checks[r.status-1] ?? r.error ?? 'unknown failure'}`);
console.log(`PASS: ${checks.length} UART telemetry DMA checks against production C (triple UARTs, bank ownership, latest overwrite, errors and ISR priorities).`);
