#ifndef __CAN_H
#define __CAN_H
#include "sys.h"
#include "FreeRTOS.h"
#define CAN1_RX0_INT_ENABLE 1
#define CAN_TASK_PRIO 5
#define CAN_STK_SIZE 384

typedef struct {
    u32 tx_queued, tx_completed, tx_queue_full, tx_failed, tx_timeout, tx_stale;
    u32 tx_batches, rx_received, rx_queue_full, rx_overrun, rx_invalid;
    u32 invalid_argument, last_error_status;
} CAN1_Diagnostics;
extern volatile CAN1_Diagnostics Can1Diagnostics;
/* Init before systemInit. All send APIs copy into queues, never wait for CAN ACK. */
BaseType_t CAN1_RTOS_Init(void);
void can_task(void *pvParameters);
u8 CAN1_Mode_Init(u8 tsjw,u8 tbs2,u8 tbs1,u16 brp,u8 mode);
/* Task context only. 0 = queued, 1 = rejected; not a hardware acknowledgement. */
u8 CAN1_Queue_Tx(u32 id,u8 ide,u8 rtr,u8 len,const u8 *dat);
/* Generic latest-value batch. The caller owns IDs, protocol and frame count. */
#define CAN1_MAX_TX_BATCH_FRAMES 4U
typedef struct {
    u32 id;
    u8 ide,rtr,len,data[8];
} CAN1_Message;
typedef void (*CAN1_RxHandler)(u32 id,u8 ide,u8 rtr,u8 length,const u8 *data);
u8 CAN1_Queue_LatestBatch(const CAN1_Message *frames,u8 count);
/* Register task-level consumers before the scheduler starts. */
BaseType_t CAN1_RegisterRxHandler(CAN1_RxHandler handler);
u8 CAN1_Send_Msg(u8 *msg,u8 len);
u8 CAN1_Send_MsgTEST(u8 *msg,u8 len);
u8 CAN1_Send_Num(u32 id,u8 *msg);
u8 CAN1_Send_EXTid_Num(u32 id,u8 *msg);
/* Compatibility: now 0 = queued, 0xFF = rejected, NOT a hardware mailbox. */
u8 CAN1_Tx_Msg(u32 id,u8 ide,u8 rtr,u8 len,u8 *dat);
/* Read-only diagnostic: 0 pending, 4 empty, 5 failed, 7 completed. */
u8 CAN1_Tx_Staus(u8 mbox);
/* Legacy standard-ID 0x12 software cache; never consumes hardware RX FIFO. */
u8 CAN1_Msg_Pend(u8 fifox);
void CAN1_Rx_Msg(u8 fifox,u32 *id,u8 *ide,u8 *rtr,u8 *len,u8 *dat);
u8 CAN1_Receive_Msg(u8 *buf);
void CAN1_Disable_Rx(void);
#endif