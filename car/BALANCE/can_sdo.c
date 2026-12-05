/* Low-priority, upload-only CANopen monitoring. PDO owns motor control. */
#include "can_sdo.h"
#include "can.h"
#include "can_vehicle.h"
#include "task.h"
#include <string.h>

const CAN_SDO_Object CAN_SDO_Objects[CAN_SDO_OBJECT_COUNT] = {
#define SDO_OBJECT(name, index, sub, width, signed_value) {index, sub, width, signed_value},
#include "can_sdo_objects.def"
#undef SDO_OBJECT
};
volatile CAN_SDO_Diagnostics CanSdoDiagnostics;

#if CAN_VEHICLE_ENABLED && CAN_SDO_ENABLED
typedef struct {
    CAN_SDO_MotorSnapshot snapshot;
    TickType_t unsupported_at[CAN_SDO_OBJECT_COUNT];
    TickType_t cycle_at, pending_at, quarantine_at;
    u8 started, active, dynamic_next, slow_next, slow_sent;
    u8 pending, pending_object, quarantine, overrun_reported;
} SdoMotor;

static SdoMotor sdo_motors[4];
static u8 sdo_ready;

static TickType_t sdo_ticks(u32 ms)
{
    TickType_t result = pdMS_TO_TICKS(ms);
    return result != 0 ? result : 1;
}

static u32 sdo_read_le(const u8 *bytes, u8 width)
{
    u32 result = 0;
    unsigned int i;
    for (i = 0; i < width; ++i) result |= (u32)bytes[i] << (8U * i);
    return result;
}

static void sdo_timeout(SdoMotor *motor, TickType_t now)
{
    motor->pending = 0;
    motor->quarantine = 1;
    motor->quarantine_at = now;
    ++CanSdoDiagnostics.timeout;
}

static void sdo_receive(u32 id, u8 ide, u8 rtr, u8 length, const u8 *data)
{
    SdoMotor *motor = NULL;
    const CAN_SDO_Object *object;
    CAN_SDO_Value *value;
    TickType_t now;
    unsigned int i;
    u32 raw;
    u8 width, object_id;
    if (!sdo_ready) return;
    for (i = 0; i < 4; ++i) {
        if (sdo_motors[i].snapshot.node_id != 0 &&
            id == 0x580U + sdo_motors[i].snapshot.node_id) {
            motor = &sdo_motors[i];
            break;
        }
    }
    if (motor == NULL) return;
    /* Some drives omit unused expedited-upload padding. The four-byte SDO
     * header must exist before reading index/subindex; payload is checked
     * against the actual command width below. Requests remain padded DLC8. */
    if (ide || rtr || length < 4 || length > 8 || data == NULL) {
        ++CanSdoDiagnostics.invalid;
        return;
    }
    if (!motor->pending) { ++CanSdoDiagnostics.unmatched; return; }
    now = xTaskGetTickCount();
    if ((TickType_t)(now - motor->pending_at) >= sdo_ticks(CAN_SDO_RESPONSE_TIMEOUT_MS)) {
        sdo_timeout(motor, now);
        ++CanSdoDiagnostics.unmatched;
        return;
    }
    object_id = motor->pending_object;
    object = &CAN_SDO_Objects[object_id];
    if (sdo_read_le(data + 1, 2) != object->index || data[3] != object->subindex) {
        ++CanSdoDiagnostics.unmatched;
        return;
    }
    value = &motor->snapshot.values[object_id];
    if (data[0] == 0x80) {
        if (length != 8) { ++CanSdoDiagnostics.invalid; return; }
        raw = sdo_read_le(data + 4, 4);
        taskENTER_CRITICAL();
        value->abort_code = raw;
        value->unsupported = raw == 0x06020000UL || raw == 0x06090011UL;
        if (value->unsupported) motor->unsupported_at[object_id] = now;
        taskEXIT_CRITICAL();
        motor->pending = 0;
        ++CanSdoDiagnostics.abort;
        return;
    }
    switch (data[0]) {
        case 0x4F: width = 1; break;
        case 0x4B: width = 2; break;
        case 0x47: width = 3; break;
        case 0x43: width = 4; break;
        default: ++CanSdoDiagnostics.invalid; return;
    }
    if (length < 4U + width) { ++CanSdoDiagnostics.invalid; return; }
    raw = sdo_read_le(data + 4, width);
    if (object->is_signed && width < 4 && (raw & (1UL << (width * 8U - 1U))))
        raw |= 0xFFFFFFFFUL << (width * 8U);
    taskENTER_CRITICAL();
    value->raw = raw;
    value->updated = now;
    value->abort_code = 0;
    value->width = width;
    value->valid = 1;
    value->unsupported = 0;
    taskEXIT_CRITICAL();
    motor->pending = 0;
    ++CanSdoDiagnostics.response;
}

BaseType_t CAN_SDO_Init(void)
{
    unsigned int i;
    sdo_ready = 0;
    memset(sdo_motors, 0, sizeof(sdo_motors));
    memset((void *)&CanSdoDiagnostics, 0, sizeof(CanSdoDiagnostics));
    for (i = 0; i < 4; ++i) {
        sdo_motors[i].snapshot.node_id = CAN_Vehicle_NodeId((u8)i);
        sdo_motors[i].slow_next = CAN_SDO_DYNAMIC_COUNT;
    }
    if (CAN1_RegisterRxHandler(sdo_receive) != pdPASS) return pdFAIL;
    sdo_ready = 1;
    return pdPASS;
}

static u8 sdo_eligible(const SdoMotor *motor, u8 object_id, TickType_t now)
{
    return !motor->snapshot.values[object_id].unsupported ||
        (TickType_t)(now - motor->unsupported_at[object_id]) >=
            sdo_ticks(CAN_SDO_UNSUPPORTED_RETRY_MS);
}

void CAN_SDO_Service(void)
{
    TickType_t now;
    unsigned int i;
    if (!sdo_ready) return;
    now = xTaskGetTickCount();
    for (i = 0; i < 4; ++i) {
        SdoMotor *motor = &sdo_motors[i];
        const CAN_SDO_Object *object;
        u8 object_id, slow, scan, request[8] = {0x40, 0, 0, 0, 0, 0, 0, 0};
        if (motor->snapshot.node_id == 0 || motor->snapshot.node_id > 127) continue;
        if (motor->active && !motor->overrun_reported &&
            (TickType_t)(now - motor->cycle_at) >= sdo_ticks(CAN_SDO_PERIOD_MS)) {
            ++CanSdoDiagnostics.cycle_overrun;
            motor->overrun_reported = 1;
        }
        if (motor->pending) {
            if ((TickType_t)(now - motor->pending_at) < sdo_ticks(CAN_SDO_RESPONSE_TIMEOUT_MS)) continue;
            sdo_timeout(motor, now);
        }
        if (motor->quarantine) {
            if ((TickType_t)(now - motor->quarantine_at) < sdo_ticks(CAN_SDO_QUARANTINE_MS)) continue;
            motor->quarantine = 0;
        }
        if (!motor->active) {
            if (motor->started &&
                (TickType_t)(now - motor->cycle_at) < sdo_ticks(CAN_SDO_PERIOD_MS)) continue;
            motor->cycle_at = now;
            motor->started = motor->active = 1;
            motor->dynamic_next = motor->slow_sent = motor->overrun_reported = 0;
        }
        while (motor->dynamic_next < CAN_SDO_DYNAMIC_COUNT &&
               !sdo_eligible(motor, motor->dynamic_next, now)) ++motor->dynamic_next;
        slow = motor->dynamic_next >= CAN_SDO_DYNAMIC_COUNT;
        if (slow) {
            if (motor->slow_sent) { motor->active = 0; continue; }
            object_id = motor->slow_next;
            for (scan = 0; scan < CAN_SDO_OBJECT_COUNT - CAN_SDO_DYNAMIC_COUNT; ++scan) {
                if (sdo_eligible(motor, object_id, now)) break;
                if (++object_id >= CAN_SDO_OBJECT_COUNT) object_id = CAN_SDO_DYNAMIC_COUNT;
            }
            if (scan == CAN_SDO_OBJECT_COUNT - CAN_SDO_DYNAMIC_COUNT) {
                motor->active = 0;
                continue;
            }
        } else object_id = motor->dynamic_next;
        object = &CAN_SDO_Objects[object_id];
        request[1] = (u8)object->index;
        request[2] = (u8)(object->index >> 8);
        request[3] = object->subindex;
        if (CAN1_Queue_Tx(0x600U + motor->snapshot.node_id, 0, 0, 8, request)) {
            ++CanSdoDiagnostics.queue_full;
            continue;
        }
        motor->pending = 1;
        motor->pending_object = object_id;
        motor->pending_at = now;
        ++CanSdoDiagnostics.request;
        if (slow) {
            motor->slow_sent = 1;
            motor->slow_next = (u8)(object_id + 1);
            if (motor->slow_next >= CAN_SDO_OBJECT_COUNT) motor->slow_next = CAN_SDO_DYNAMIC_COUNT;
        } else ++motor->dynamic_next;
    }
}

u8 CAN_SDO_ReadMotor(u8 target, CAN_SDO_MotorSnapshot *out)
{
    if (target >= 4 || out == NULL) return 0;
    taskENTER_CRITICAL();
    memcpy(out, &sdo_motors[target].snapshot, sizeof(*out));
    taskEXIT_CRITICAL();
    return 1;
}
#endif
