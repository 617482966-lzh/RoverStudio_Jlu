#include "can_telemetry.h"
#include "can_vehicle.h"
#include "can_sdo.h"
#include "usartx.h"
#include "system.h"
#include "uart_telemetry.h"
#include <string.h>

extern SEND_DATA Send_Data;

#if CAN_VEHICLE_ENABLED
static void telemetry_write_le32(u8 *output, int32_t value)
{
    u32 raw = (u32)value;
    output[0] = (u8)raw;
    output[1] = (u8)(raw >> 8);
    output[2] = (u8)(raw >> 16);
    output[3] = (u8)(raw >> 24);
}

static uint16_t telemetry_mm_per_second(float value)
{
    float scaled = value * 1000.0f;
    int32_t result;
    if (scaled != scaled) return 0; /* NaN is not a measurement. */
    if (scaled >= 32767.0f) result = 32767;
    else if (scaled <= -32768.0f) result = -32768;
    else result = (int32_t)scaled;
    return (uint16_t)result;
}

static void telemetry_write_le16(u8 *output, u16 value)
{
    output[0] = (u8)value;
    output[1] = (u8)(value >> 8);
}

static u32 telemetry_tick_ms(TickType_t ticks)
{
    /* Avoid overflowing ticks * 1000 before dividing on 32-bit targets. */
    return (u32)(ticks / configTICK_RATE_HZ) * 1000U +
           (u32)(ticks % configTICK_RATE_HZ) * 1000U / configTICK_RATE_HZ;
}

static u16 telemetry_crc16(const u8 *bytes, u16 length)
{
    u16 crc = 0xFFFFU;
    u16 i;
    u8 bit;
    for (i = 0; i < length; ++i) {
        crc ^= (u16)bytes[i] << 8;
        for (bit = 0; bit < 8; ++bit)
            crc = (u16)((crc & 0x8000U) ? ((u32)crc << 1) ^ 0x1021U : (u32)crc << 1);
    }
    return crc;
}

static u8 telemetry_sdo_valid(const CAN_SDO_Value *value)
{
    return value->valid && !value->unsupported && value->width >= 1 && value->width <= 4;
}

static u8 telemetry_sdo_fresh(const CAN_SDO_Value *value, TickType_t now)
{
    TickType_t timeout = pdMS_TO_TICKS(CAN_SDO_FRESH_MS);
    if (timeout == 0) timeout = 1;
    return telemetry_sdo_valid(value) && (TickType_t)(now - value->updated) <= timeout;
}

static void telemetry_sdo_header(u8 *output, u8 type, u16 length,
                                  u32 sequence, TickType_t now)
{
    memset(output, 0, length);
    output[0] = 0x7E;
    output[1] = type;
    output[2] = 1;
    telemetry_write_le16(output + 3, length);
    telemetry_write_le32(output + 5, (int32_t)sequence);
    telemetry_write_le32(output + 9, (int32_t)telemetry_tick_ms(now));
}

/* Write directly to the caller's bounded E4 payload area. Zero means the
 * candidate did not fit, so the caller can fall back to the raw inner bytes. */
static u16 telemetry_rle8(const u8 *input, u16 length, u8 *output, u16 capacity)
{
    u16 source = 0, written = 0;
    while (source < length) {
        u16 run = 1;
        while (run < 130U && source + run < length &&
               input[source + run] == input[source]) ++run;
        if (run >= 3U) {
            if (written + 2U > capacity) return 0;
            output[written++] = (u8)(0x80U | (run - 3U));
            output[written++] = input[source];
            source = (u16)(source + run);
        } else {
            u16 start = source;
            do {
                ++source;
                if (source >= length || source - start >= 128U) break;
                run = 1;
                while (run < 3U && source + run < length &&
                       input[source + run] == input[source]) ++run;
            } while (run < 3U);
            run = (u16)(source - start);
            if (written + 1U + run > capacity) return 0;
            output[written++] = (u8)(run - 1U);
            memcpy(output + written, input + start, run);
            written = (u16)(written + run);
        }
    }
    return written;
}
#endif

u8 CAN_Telemetry_Pack(u8 output[CAN_TELEMETRY_SIZE])
{
#if CAN_VEHICLE_ENABLED
    CAN_VehicleFeedback snapshot = {0};
    unsigned int i;
    u8 checksum = 0;
    if (output == 0) return 0;
    (void)CAN_Vehicle_ReadFeedback(Wheel_perimeter, &snapshot);
    output[0] = 0x7E;
    output[1] = 0xE1;
    output[2] = 0x01;
    output[3] = CAN_TELEMETRY_SIZE;
    output[4] = snapshot.received_mask;
    output[5] = snapshot.fresh_mask;
    for (i = 0; i < 4; ++i) {
        unsigned int offset = 6U + 9U * i;
        uint16_t speed = telemetry_mm_per_second(snapshot.wheel_speed[i]);
        output[offset] = snapshot.node_id[i];
        telemetry_write_le32(output + offset + 1, snapshot.position[i]);
        telemetry_write_le32(output + offset + 5, snapshot.velocity_raw[i]);
        output[42U + i * 2U] = (u8)(speed >> 8);
        output[43U + i * 2U] = (u8)speed;
    }
    for (i = 0; i < 50; ++i) checksum ^= output[i];
    output[50] = checksum;
    output[51] = 0x7F;
    return 1;
#else
    (void)output;
    return 0;
#endif
}

u8 CAN_Telemetry_PackDynamic(u8 output[CAN_SDO_DYNAMIC_TELEMETRY_SIZE],
                             u32 sequence, TickType_t now)
{
#if CAN_VEHICLE_ENABLED
    CAN_SDO_MotorSnapshot snapshot;
    unsigned int target, field;
    if (output == 0) return 0;
    telemetry_sdo_header(output, 0xE2, CAN_SDO_DYNAMIC_TELEMETRY_SIZE, sequence, now);
    output[13] = CAN_SDO_DYNAMIC_COUNT;
    output[14] = 4;
    for (target = 0; target < 4; ++target) {
        unsigned int offset = 15U + target * 58U;
        u16 valid = 0, fresh = 0, unsupported = 0;
        u32 widths = 0;
        TickType_t sampled_now;
        memset(&snapshot, 0, sizeof(snapshot));
        (void)CAN_SDO_ReadMotor((u8)target, &snapshot);
        sampled_now = xTaskGetTickCount();
        output[offset] = CAN_Vehicle_NodeId((u8)target);
        for (field = 0; field < CAN_SDO_DYNAMIC_COUNT; ++field) {
            const CAN_SDO_Value *value = &snapshot.values[field];
            u32 width_code = value->width >= 1 && value->width <= 4 ? value->width - 1U : 0;
            if (telemetry_sdo_valid(value)) valid |= (u16)(1U << field);
            if (telemetry_sdo_fresh(value, sampled_now)) fresh |= (u16)(1U << field);
            if (value->unsupported) unsupported |= (u16)(1U << field);
            widths |= width_code << (field * 2U);
            telemetry_write_le32(output + offset + 10U + field * 4U, (int32_t)value->raw);
        }
        telemetry_write_le16(output + offset + 1U, valid);
        telemetry_write_le16(output + offset + 3U, fresh);
        telemetry_write_le16(output + offset + 5U, unsupported);
        output[offset + 7U] = (u8)widths;
        output[offset + 8U] = (u8)(widths >> 8);
        output[offset + 9U] = (u8)(widths >> 16);
    }
    telemetry_write_le16(output + 247, telemetry_crc16(output, 247));
    output[249] = 0x7F;
    return 1;
#else
    (void)output; (void)sequence; (void)now;
    return 0;
#endif
}

u8 CAN_Telemetry_PackObject(u8 output[CAN_SDO_OBJECT_TELEMETRY_SIZE],
                            u32 sequence, TickType_t now, u8 field)
{
#if CAN_VEHICLE_ENABLED
    CAN_SDO_MotorSnapshot snapshot;
    unsigned int target;
    if (output == 0 || field >= CAN_SDO_OBJECT_COUNT) return 0;
    telemetry_sdo_header(output, 0xE3, CAN_SDO_OBJECT_TELEMETRY_SIZE, sequence, now);
    output[13] = field;
    telemetry_write_le16(output + 14, CAN_SDO_Objects[field].index);
    output[16] = CAN_SDO_Objects[field].subindex;
    output[17] = CAN_SDO_Objects[field].is_signed;
    output[18] = 4;
    for (target = 0; target < 4; ++target) {
        unsigned int offset = 19U + target * 15U;
        const CAN_SDO_Value *value;
        TickType_t sampled_now;
        memset(&snapshot, 0, sizeof(snapshot));
        (void)CAN_SDO_ReadMotor((u8)target, &snapshot);
        sampled_now = xTaskGetTickCount();
        value = &snapshot.values[field];
        output[offset] = CAN_Vehicle_NodeId((u8)target);
        output[offset + 1U] = (u8)(telemetry_sdo_valid(value) |
                              (telemetry_sdo_fresh(value, sampled_now) << 1) |
                              (value->unsupported ? 4U : 0U));
        output[offset + 2U] = value->width;
        telemetry_write_le32(output + offset + 3U, (int32_t)value->raw);
        telemetry_write_le32(output + offset + 7U,
                            value->valid ? (int32_t)telemetry_tick_ms(sampled_now - value->updated) : (int32_t)0xFFFFFFFFU);
        telemetry_write_le32(output + offset + 11U, (int32_t)value->abort_code);
    }
    telemetry_write_le16(output + 79, telemetry_crc16(output, 79));
    output[81] = 0x7F;
    return 1;
#else
    (void)output; (void)sequence; (void)now; (void)field;
    return 0;
#endif
}

u16 CAN_Telemetry_PackCompact(u8 output[CAN_SDO_COMPACT_TELEMETRY_MAX_SIZE],
                              u32 sequence, TickType_t now, u8 field)
{
#if CAN_VEHICLE_ENABLED
    u8 inner[CAN_SDO_COMPACT_RAW_SIZE];
    u16 payload_length, length;
    u8 codec = 1;
    if (output == 0 || field >= CAN_SDO_OBJECT_COUNT) return 0;
    if (!CAN_Telemetry_PackDynamic(inner, sequence, now) ||
        !CAN_Telemetry_PackObject(inner + CAN_SDO_DYNAMIC_TELEMETRY_SIZE,
                                 sequence, now, field)) return 0;
    payload_length = telemetry_rle8(inner, CAN_SDO_COMPACT_RAW_SIZE,
                                    output + 8, CAN_SDO_COMPACT_RAW_SIZE);
    if (payload_length == 0 || payload_length >= CAN_SDO_COMPACT_RAW_SIZE) {
        codec = 0;
        payload_length = CAN_SDO_COMPACT_RAW_SIZE;
        memcpy(output + 8, inner, CAN_SDO_COMPACT_RAW_SIZE);
    }
    length = (u16)(8U + payload_length + 3U);
    output[0] = 0x7E;
    output[1] = 0xE4;
    output[2] = 1;
    telemetry_write_le16(output + 3, length);
    output[5] = codec;
    telemetry_write_le16(output + 6, CAN_SDO_COMPACT_RAW_SIZE);
    telemetry_write_le16(output + length - 3U, telemetry_crc16(output, (u16)(length - 3U)));
    output[length - 1U] = 0x7F;
    return length;
#else
    (void)output; (void)sequence; (void)now; (void)field;
    return 0;
#endif
}

void CAN_Telemetry_Send(void)
{
    u8 output[CAN_TELEMETRY_COMBINED_SIZE];
    u16 length = 24U;
    memcpy(output, Send_Data.buffer, 24U);
#if CAN_VEHICLE_ENABLED
    {
        static u32 sequence;
        static u8 object_field;
        TickType_t now = xTaskGetTickCount();
        length = (u16)(length + CAN_Telemetry_PackCompact(output + length,
                                                        sequence, now, object_field));
        ++sequence;
        object_field = (u8)((object_field + 1U) % CAN_SDO_OBJECT_COUNT);
    }
#endif
    (void)UART_Telemetry_Submit(output, length);
}
