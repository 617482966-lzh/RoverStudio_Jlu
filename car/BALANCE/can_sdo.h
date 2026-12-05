#ifndef CAN_SDO_H
#define CAN_SDO_H

#include "sys.h"
#include "FreeRTOS.h"

#ifndef CAN_VEHICLE_ENABLED
#define CAN_VEHICLE_ENABLED 1
#endif
#ifndef CAN_SDO_ENABLED
#define CAN_SDO_ENABLED 1
#endif

#define CAN_SDO_DYNAMIC_COUNT 12U
#define CAN_SDO_FRESH_MS 500U
#define CAN_SDO_PERIOD_MS 100U
#define CAN_SDO_RESPONSE_TIMEOUT_MS 20U
#define CAN_SDO_QUARANTINE_MS 80U
#define CAN_SDO_UNSUPPORTED_RETRY_MS 5000U

typedef enum {
#define SDO_OBJECT(name, index, sub, width, signed_value) CAN_SDO_##name,
#include "can_sdo_objects.def"
#undef SDO_OBJECT
    CAN_SDO_OBJECT_COUNT
} CAN_SDO_ObjectId;

typedef struct {
    uint16_t index;
    u8 subindex, width, is_signed;
} CAN_SDO_Object;
extern const CAN_SDO_Object CAN_SDO_Objects[CAN_SDO_OBJECT_COUNT];

typedef struct {
    u32 raw;
    TickType_t updated;
    u32 abort_code;
    u8 width, valid, unsupported;
} CAN_SDO_Value;

/* Target order A/B/C/D. raw is sign-extended according to the catalog;
 * width records the actual expedited response size, including 606C 2/4-byte
 * firmware variants. valid means a successful reading exists; use updated
 * and CAN_SDO_FRESH_MS to distinguish stale data. Abort never forges a sample. */
typedef struct {
    u8 node_id;
    CAN_SDO_Value values[CAN_SDO_OBJECT_COUNT];
} CAN_SDO_MotorSnapshot;

typedef struct {
    u32 request, response, abort, timeout, unmatched, invalid;
    u32 queue_full, cycle_overrun;
} CAN_SDO_Diagnostics;
extern volatile CAN_SDO_Diagnostics CanSdoDiagnostics;

#if CAN_VEHICLE_ENABLED && CAN_SDO_ENABLED
/* Init before scheduler startup; registration and all storage are static. */
BaseType_t CAN_SDO_Init(void);
/* Call from can_task; never waits, sleeps, writes an SDO, or accesses TX HW. */
void CAN_SDO_Service(void);
/* Task-context snapshot; returns zero for bad arguments. No freshness claim. */
u8 CAN_SDO_ReadMotor(u8 target, CAN_SDO_MotorSnapshot *out);
#else
static inline BaseType_t CAN_SDO_Init(void) { return pdPASS; }
static inline void CAN_SDO_Service(void) { }
static inline u8 CAN_SDO_ReadMotor(u8 target, CAN_SDO_MotorSnapshot *out)
{
    unsigned int i;
    (void)target;
    if (out != 0) {
        out->node_id = 0;
        for (i = 0; i < CAN_SDO_OBJECT_COUNT; ++i) {
            out->values[i].raw = 0;
            out->values[i].updated = 0;
            out->values[i].abort_code = 0;
            out->values[i].width = 0;
            out->values[i].valid = 0;
            out->values[i].unsupported = 0;
        }
    }
    return 0;
}
#endif
#endif
