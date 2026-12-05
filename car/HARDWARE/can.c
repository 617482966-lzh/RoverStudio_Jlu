#include "can.h"
#include "can_sdo.h"
#include "task.h"
#include "queue.h"
#include <string.h>
#define CAN_NO_MAILBOX 0xFF
#define CAN_TX_TIMEOUT_MS 10
#define CAN_COMMAND_MAX_AGE_MS 50

typedef struct {
    u32 id;
    TickType_t queued_at;
    u8 ide,rtr,len,data[8];
} CAN_Frame;
typedef struct {
    TickType_t queued_at;
    u8 count;
    CAN1_Message frames[CAN1_MAX_TX_BATCH_FRAMES];
} CAN_TxBatch;
volatile CAN1_Diagnostics Can1Diagnostics;
static QueueHandle_t tx_queue,rx_queue,batch_queue,legacy_rx_queue;
static u8 can_ready,rx_disabled;
static CAN1_RxHandler rx_handlers[4];
static u8 rx_handler_count;

BaseType_t CAN1_RegisterRxHandler(CAN1_RxHandler handler)
{
    u8 i;
    if (!handler || __get_IPSR() || xTaskGetSchedulerState()!=taskSCHEDULER_NOT_STARTED) return pdFAIL;
    for (i=0;i<rx_handler_count;++i) if (rx_handlers[i]==handler) return pdPASS;
    if (rx_handler_count>=sizeof(rx_handlers)/sizeof(rx_handlers[0])) return pdFAIL;
    rx_handlers[rx_handler_count++]=handler;
    return pdPASS;
}
static TickType_t can_ticks(u32 ms)
{
    TickType_t ticks=pdMS_TO_TICKS(ms);
    return ticks ? ticks : 1;
}
static TickType_t can_now(void)
{
    return xTaskGetSchedulerState()==taskSCHEDULER_NOT_STARTED ? 0 : xTaskGetTickCount();
}
BaseType_t CAN1_RTOS_Init(void)
{
    if(tx_queue && rx_queue && batch_queue && legacy_rx_queue) return pdPASS;
    if(__get_IPSR() || xTaskGetSchedulerState()!=taskSCHEDULER_NOT_STARTED) return pdFAIL;
    tx_queue=xQueueCreate(16,sizeof(CAN_Frame));
    rx_queue=xQueueCreate(32,sizeof(CAN_Frame));
    batch_queue=xQueueCreate(1,sizeof(CAN_TxBatch));
    legacy_rx_queue=xQueueCreate(4,sizeof(CAN_Frame));
    if(!tx_queue || !rx_queue || !batch_queue || !legacy_rx_queue) {
        if(tx_queue) vQueueDelete(tx_queue);
        if(rx_queue) vQueueDelete(rx_queue);
        if(batch_queue) vQueueDelete(batch_queue);
        if(legacy_rx_queue) vQueueDelete(legacy_rx_queue);
        tx_queue=rx_queue=batch_queue=legacy_rx_queue=NULL;
        return pdFAIL;
    }
    return pdPASS;
}
u8 CAN1_Mode_Init(u8 tsjw,u8 tbs2,u8 tbs1,u16 brp,u8 mode)
{
    GPIO_InitTypeDef gpio;
    CAN_InitTypeDef init;
    CAN_FilterInitTypeDef filter;
    if(!tsjw || tsjw>4 || !tbs2 || tbs2>8 || !tbs1 || tbs1>16 || !brp || brp>1024 || mode>3) return 1;
    can_ready=0;
    rx_disabled=0;
    NVIC_DisableIRQ(CAN1_RX0_IRQn);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD,ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1,ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_1;
    gpio.GPIO_Mode=GPIO_Mode_AF;
    gpio.GPIO_OType=GPIO_OType_PP;
    gpio.GPIO_Speed=GPIO_Speed_100MHz;
    gpio.GPIO_PuPd=GPIO_PuPd_UP;
    GPIO_Init(GPIOD,&gpio);
    GPIO_PinAFConfig(GPIOD,GPIO_PinSource0,GPIO_AF_CAN1);
    GPIO_PinAFConfig(GPIOD,GPIO_PinSource1,GPIO_AF_CAN1);
    CAN_DeInit(CAN1);
    CAN_StructInit(&init);
    init.CAN_Mode=mode;
    init.CAN_SJW=tsjw-1;
    init.CAN_BS1=tbs1-1;
    init.CAN_BS2=tbs2-1;
    init.CAN_Prescaler=brp;
    init.CAN_ABOM=ENABLE;
    init.CAN_NART=ENABLE;
    init.CAN_TXFP=ENABLE;
    if(CAN_Init(CAN1,&init)!=CAN_InitStatus_Success) return 2;
    memset(&filter,0,sizeof(filter));
    filter.CAN_FilterNumber=0;
    filter.CAN_FilterMode=CAN_FilterMode_IdMask;
    filter.CAN_FilterScale=CAN_FilterScale_32bit;
    filter.CAN_FilterFIFOAssignment=CAN_FIFO0;
    filter.CAN_FilterActivation=ENABLE;
    CAN_FilterInit(&filter);
    /* StdPeriph NVIC_Init(DISABLE) does not write NVIC->IP. Program the
     * priority explicitly while leaving RX disabled until can_task starts. */
    NVIC_SetPriority(CAN1_RX0_IRQn,configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY+1U);
    NVIC_ClearPendingIRQ(CAN1_RX0_IRQn);
    can_ready=1;
    return 0;
}
u8 CAN1_Queue_Tx(u32 id,u8 ide,u8 rtr,u8 len,const u8 *dat)
{
    CAN_Frame frame;
    if(__get_IPSR() || !tx_queue || ide>1 || rtr>1 || len>8 || (len && !dat) || id>(ide ? 0x1FFFFFFFUL : 0x7FFUL)) {
        Can1Diagnostics.invalid_argument++;
        return 1;
    }
    memset(&frame,0,sizeof(frame));
    frame.id=id; frame.ide=ide; frame.rtr=rtr; frame.len=len;
    frame.queued_at=can_now();
    if(len) memcpy(frame.data,dat,len);
    if(xQueueSend(tx_queue,&frame,0)!=pdPASS) {
        Can1Diagnostics.tx_queue_full++;
        return 1;
    }
    Can1Diagnostics.tx_queued++;
    return 0;
}
u8 CAN1_Queue_LatestBatch(const CAN1_Message *frames,u8 count)
{
    CAN_TxBatch batch;
    u8 i;
    if (__get_IPSR() || !batch_queue || !frames || !count || count>CAN1_MAX_TX_BATCH_FRAMES) {
        ++Can1Diagnostics.invalid_argument;
        return 1;
    }
    for (i=0;i<count;++i) {
        if (frames[i].ide>1 || frames[i].rtr>1 || frames[i].len>8 ||
            frames[i].id>(frames[i].ide ? 0x1FFFFFFFUL : 0x7FFUL)) {
            ++Can1Diagnostics.invalid_argument;
            return 1;
        }
    }
    memset(&batch,0,sizeof(batch));
    batch.queued_at=can_now();
    batch.count=count;
    for (i=0;i<count;++i) {
        batch.frames[i]=frames[i];
        memset(batch.frames[i].data+frames[i].len,0,8-frames[i].len);
    }
    if (xQueueOverwrite(batch_queue,&batch)!=pdPASS) return 1;
    ++Can1Diagnostics.tx_batches;
    return 0;
}
/* Only can_task may access TX mailboxes. All payloads are eight-byte objects. */
static u8 can_hw_submit(const CAN_Frame *frame)
{
    u8 mailbox;
    u32 tsr=CAN1->TSR;
    if(tsr & CAN_TSR_TME0) mailbox=0;
    else if(tsr & CAN_TSR_TME1) mailbox=1;
    else if(tsr & CAN_TSR_TME2) mailbox=2;
    else return CAN_NO_MAILBOX;
    CAN1->TSR=CAN_TSR_RQCP0 << (mailbox*8);
    CAN1->sTxMailBox[mailbox].TIR=frame->ide ? (frame->id<<3)|CAN_ID_EXT : frame->id<<21;
    CAN1->sTxMailBox[mailbox].TIR|=frame->rtr ? CAN_RTR_REMOTE : 0;
    CAN1->sTxMailBox[mailbox].TDTR=frame->len;
    CAN1->sTxMailBox[mailbox].TDLR=(u32)frame->data[0]|((u32)frame->data[1]<<8)|((u32)frame->data[2]<<16)|((u32)frame->data[3]<<24);
    CAN1->sTxMailBox[mailbox].TDHR=(u32)frame->data[4]|((u32)frame->data[5]<<8)|((u32)frame->data[6]<<16)|((u32)frame->data[7]<<24);
    CAN1->sTxMailBox[mailbox].TIR|=CAN_TI0R_TXRQ;
    return mailbox;
}
u8 CAN1_Tx_Staus(u8 mailbox)
{
    u32 tsr;
    if(mailbox>2) return 5;
    tsr=CAN1->TSR;
    return (u8)(((tsr>>(mailbox*8))&3UL)|(((tsr>>(26+mailbox))&1UL)<<2));
}
static void can_hw_receive(CAN_Frame *frame)
{
    u32 rir=CAN1->sFIFOMailBox[0].RIR;
    u32 low=CAN1->sFIFOMailBox[0].RDLR;
    u32 high=CAN1->sFIFOMailBox[0].RDHR;
    u8 i;
    frame->ide=(rir & CAN_ID_EXT) ? 1 : 0;
    frame->rtr=(rir & CAN_RTR_REMOTE) ? 1 : 0;
    frame->id=frame->ide ? (rir>>3)&0x1FFFFFFFUL : (rir>>21)&0x7FFUL;
    frame->len=(u8)(CAN1->sFIFOMailBox[0].RDTR&15UL);
    frame->queued_at=0;
    for(i=0;i<4;++i) {
        frame->data[i]=(u8)(low>>(i*8));
        frame->data[i+4]=(u8)(high>>(i*8));
    }
    CAN1->RF0R=CAN_RF0R_RFOM0;
}
#if CAN1_RX0_INT_ENABLE
void CAN1_RX0_IRQHandler(void)
{
    CAN_Frame frame;
    BaseType_t woken=pdFALSE;
    u8 count=0;
    if(CAN1->RF0R & CAN_RF0R_FOVR0) {
        Can1Diagnostics.rx_overrun++;
        CAN1->RF0R=CAN_RF0R_FOVR0;
    }
    /* Three hardware FIFO entries per entry: bounded ISR under a busy bus. */
    while((CAN1->RF0R & CAN_RF0R_FMP0) && count++<3) {
        can_hw_receive(&frame);
        if(frame.len>8) Can1Diagnostics.rx_invalid++;
        else if(!rx_queue || xQueueSendFromISR(rx_queue,&frame,&woken)!=pdPASS) Can1Diagnostics.rx_queue_full++;
        else Can1Diagnostics.rx_received++;
    }
    portYIELD_FROM_ISR(woken);
}
#endif


static void can_process_rx(const CAN_Frame *frame)
{
    u8 i;
    if (!frame->ide && !frame->rtr && frame->id==0x12) {
        if (xQueueSend(legacy_rx_queue,frame,0)!=pdPASS) ++Can1Diagnostics.rx_queue_full;
    }
    for (i=0;i<rx_handler_count;++i)
        rx_handlers[i](frame->id,frame->ide,frame->rtr,frame->len,frame->data);
}
static u8 can_same_batch_layout(const CAN_TxBatch *left, const CAN_TxBatch *right)
{
    u8 i;
    if (left->count != right->count) return 0;
    for (i = 0; i < left->count; ++i)
        if (left->frames[i].id != right->frames[i].id ||
            left->frames[i].ide != right->frames[i].ide ||
            left->frames[i].rtr != right->frames[i].rtr) return 0;
    return 1;
}
void can_task(void *pvParameters)
{
    CAN_Frame rx,pending;
    CAN_TxBatch batch={0},latest;
    TickType_t started=0,now;
    u8 mailbox=CAN_NO_MAILBOX,have_pending=0,pending_is_batch=0,batch_index=0;
    u8 batch_remaining=0,pending_batch_index=0;
    u8 count,status;
    (void)pvParameters;
    configASSERT(tx_queue && rx_queue && batch_queue && legacy_rx_queue && can_ready);
    if(!tx_queue || !rx_queue || !batch_queue || !legacy_rx_queue || !can_ready) {
        vTaskDelete(NULL);
        return;
    }
#if CAN1_RX0_INT_ENABLE
    if(!rx_disabled) {
        configASSERT(NVIC_GetPriority(CAN1_RX0_IRQn)>=configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
        NVIC_ClearPendingIRQ(CAN1_RX0_IRQn);
        CAN_ITConfig(CAN1,CAN_IT_FMP0,ENABLE);
        NVIC_EnableIRQ(CAN1_RX0_IRQn);
    }
#endif
    for(;;) {
        for(count=0;count<16 && xQueueReceive(rx_queue,&rx,0)==pdPASS;++count) can_process_rx(&rx);
        /* Diagnostic uploads use the lower-priority FIFO; PDO latest batches
         * retain priority below. Service never waits for a motor response. */
        CAN_SDO_Service();
        now=xTaskGetTickCount();
        if(xQueueReceive(batch_queue,&latest,0)==pdPASS) {
            u8 same_layout=can_same_batch_layout(&batch,&latest);
            /* Continue round-robin service for the same motor layout. Resetting
             * to slot zero on every update can permanently starve later nodes
             * when a successful hardware transfer takes several ticks. Every
             * new snapshot gets a complete round, including a one-shot stop. */
            if(!same_layout || batch_index>=latest.count) batch_index=0;
            batch=latest; batch_remaining=batch.count;
            if(have_pending && mailbox==CAN_NO_MAILBOX) {
                if(pending_is_batch && same_layout) {
                    const CAN1_Message *slot=&batch.frames[pending_batch_index];
                    pending.id=slot->id; pending.ide=slot->ide;
                    pending.rtr=slot->rtr; pending.len=slot->len;
                    pending.queued_at=batch.queued_at;
                    memcpy(pending.data,slot->data,8);
                    --batch_remaining;
                } else {
                    /* An unsent low-priority upload must not delay a new PDO
                     * round. Keep its original timestamp when returning it. */
                    if(!pending_is_batch && xQueueSend(tx_queue,&pending,0)!=pdPASS)
                        ++Can1Diagnostics.tx_queue_full;
                    have_pending=0;
                }
            }
        }
        if(have_pending && mailbox!=CAN_NO_MAILBOX) {
            status=CAN1_Tx_Staus(mailbox);
            if(status==7) { Can1Diagnostics.tx_completed++; have_pending=0; }
            else if((TickType_t)(now-pending.queued_at)>can_ticks(CAN_COMMAND_MAX_AGE_MS)) {
                CAN_CancelTransmit(CAN1,mailbox);
                Can1Diagnostics.tx_stale++;
                have_pending=0;
            }
            else if(status==5 || (TickType_t)(now-started)>=can_ticks(CAN_TX_TIMEOUT_MS)) {
                Can1Diagnostics.last_error_status=CAN1->ESR;
                if(status==5) Can1Diagnostics.tx_failed++;
                else Can1Diagnostics.tx_timeout++;
                CAN_CancelTransmit(CAN1,mailbox);
                have_pending=0;
            }
        }
        if(!have_pending) {
            mailbox=CAN_NO_MAILBOX;
            if(batch_remaining && (TickType_t)(now-batch.queued_at)>can_ticks(CAN_COMMAND_MAX_AGE_MS)) {
                Can1Diagnostics.tx_stale+=batch_remaining;
                batch_remaining=0;
            }
            if(batch_remaining) {
                memset(&pending,0,sizeof(pending));
                pending.id=batch.frames[batch_index].id;
                pending.ide=batch.frames[batch_index].ide;
                pending.rtr=batch.frames[batch_index].rtr;
                pending.len=batch.frames[batch_index].len;
                pending.queued_at=batch.queued_at;
                pending_batch_index=batch_index;
                memcpy(pending.data,batch.frames[batch_index].data,8);
                if(++batch_index>=batch.count) batch_index=0;
                --batch_remaining;
                pending_is_batch=1; have_pending=1;
            } else if(xQueueReceive(tx_queue,&pending,0)==pdPASS) {
                pending_is_batch=0;
                if((TickType_t)(now-pending.queued_at)<=can_ticks(CAN_COMMAND_MAX_AGE_MS)) have_pending=1;
                else Can1Diagnostics.tx_stale++;
            }
            started=now;
        }
        if(have_pending && mailbox==CAN_NO_MAILBOX) {
            if((TickType_t)(now-pending.queued_at)>can_ticks(CAN_COMMAND_MAX_AGE_MS)) {
                Can1Diagnostics.tx_stale++;
                have_pending=0;
            } else mailbox=can_hw_submit(&pending);
            if(have_pending && mailbox==CAN_NO_MAILBOX && (TickType_t)(now-started)>=can_ticks(CAN_TX_TIMEOUT_MS)) {
                CAN_CancelTransmit(CAN1,0); CAN_CancelTransmit(CAN1,1); CAN_CancelTransmit(CAN1,2);
                Can1Diagnostics.last_error_status=CAN1->ESR;
                Can1Diagnostics.tx_timeout++; have_pending=0;
            }
        }
        /* Always yield, including bus-off or disconnected motors. */
        vTaskDelay(1);
    }
}
u8 CAN1_Tx_Msg(u32 id,u8 ide,u8 rtr,u8 len,u8 *dat) { return CAN1_Queue_Tx(id,ide,rtr,len,dat) ? 0xFF : 0; }
u8 CAN1_Send_Msg(u8 *msg,u8 len) { return CAN1_Queue_Tx(0x601,0,0,len,msg); }
u8 CAN1_Send_MsgTEST(u8 *msg,u8 len) { return CAN1_Queue_Tx(0x701,0,0,len,msg); }
u8 CAN1_Send_Num(u32 id,u8 *msg) { return CAN1_Queue_Tx(id,0,0,8,msg); }
u8 CAN1_Send_EXTid_Num(u32 id,u8 *msg) { return CAN1_Queue_Tx(id,1,0,8,msg); }
u8 CAN1_Msg_Pend(u8 fifox)
{
    if(__get_IPSR() || fifox || !legacy_rx_queue) return 0;
    return (u8)uxQueueMessagesWaiting(legacy_rx_queue);
}
void CAN1_Rx_Msg(u8 fifox,u32 *id,u8 *ide,u8 *rtr,u8 *len,u8 *dat)
{
    CAN_Frame frame;
    if(!id || !ide || !rtr || !len || !dat) return;
    *len=0;
    if(__get_IPSR() || fifox || !legacy_rx_queue || xQueueReceive(legacy_rx_queue,&frame,0)!=pdPASS) return;
    *id=frame.id; *ide=frame.ide; *rtr=frame.rtr; *len=frame.len;
    memcpy(dat,frame.data,8);
}
u8 CAN1_Receive_Msg(u8 *buf)
{
    CAN_Frame frame;
    if(__get_IPSR() || !buf || !legacy_rx_queue || xQueueReceive(legacy_rx_queue,&frame,0)!=pdPASS) return 0;
    memcpy(buf,frame.data,frame.len);
    return frame.len;
}
void CAN1_Disable_Rx(void)
{
    rx_disabled=1;
    NVIC_DisableIRQ(CAN1_RX0_IRQn);
    CAN_ITConfig(CAN1,CAN_IT_FMP0,DISABLE);
    CAN1->FMR|=CAN_FMR_FINIT;
    CAN1->FA1R&=~CAN_FA1R_FACT0;
    CAN1->FMR&=~CAN_FMR_FINIT;
}
