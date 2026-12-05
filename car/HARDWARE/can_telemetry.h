#ifndef CAN_TELEMETRY_H
#define CAN_TELEMETRY_H

#include "sys.h"
#include "FreeRTOS.h"

/* Optional motor feedback follows, rather than changes, the legacy 24-byte
 * chassis packet. Both packet types have independent framing and checksums. */
#define CAN_TELEMETRY_SIZE 52U
#define CAN_SDO_DYNAMIC_TELEMETRY_SIZE 250U
#define CAN_SDO_OBJECT_TELEMETRY_SIZE 82U
#define CAN_SDO_COMPACT_RAW_SIZE (CAN_SDO_DYNAMIC_TELEMETRY_SIZE + CAN_SDO_OBJECT_TELEMETRY_SIZE)
#define CAN_SDO_COMPACT_TELEMETRY_MAX_SIZE (8U + CAN_SDO_COMPACT_RAW_SIZE + 3U)
#define CAN_TELEMETRY_COMBINED_MAX_SIZE (24U + CAN_SDO_COMPACT_TELEMETRY_MAX_SIZE)
/* Kept for callers that reserve the complete DMA packet buffer. */
#define CAN_TELEMETRY_COMBINED_SIZE CAN_TELEMETRY_COMBINED_MAX_SIZE

/* Returns one after packing, or zero for NULL/output disabled at build time. */
u8 CAN_Telemetry_Pack(u8 output[CAN_TELEMETRY_SIZE]);
u8 CAN_Telemetry_PackDynamic(u8 output[CAN_SDO_DYNAMIC_TELEMETRY_SIZE],
                             u32 sequence, TickType_t now);
u8 CAN_Telemetry_PackObject(u8 output[CAN_SDO_OBJECT_TELEMETRY_SIZE],
                            u32 sequence, TickType_t now, u8 field);
/* E4 wraps the complete E2+E3 bytes without changing their values or CRCs.
 * Codec 0 is raw; codec 1 uses RLE8 tokens: 0..127 = token+1 literals,
 * 128..255 = repeat the following byte (token&127)+3 times. RLE8 is used
 * only when strictly smaller. Returns actual length, or zero on failure. */
u16 CAN_Telemetry_PackCompact(u8 output[CAN_SDO_COMPACT_TELEMETRY_MAX_SIZE],
                              u32 sequence, TickType_t now, u8 field);
/* Task context only. Copies legacy + one lossless E4 into one DMA job. */
void CAN_Telemetry_Send(void);

#endif
