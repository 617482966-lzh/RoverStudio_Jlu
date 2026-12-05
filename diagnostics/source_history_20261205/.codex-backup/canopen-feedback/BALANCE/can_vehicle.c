/* Vehicle-specific CAN protocol. Modify motor IDs, target mapping, polarity,
 * gear ratios and feedback IDs here. The CAN driver has no chassis logic. */
#include "can_vehicle.h"
#include "can.h"
#include "system.h"
#include <string.h>

#if CAN_VEHICLE_ENABLED

typedef struct {
    u32 id;
    u8 target_index;
    int8_t drive_polarity;
    int8_t spin_polarity;
    float ratio;
} VehicleMotor;

/* Index 0/1/2/3 means kinematic target A/B/C/D. Preserve the existing wiring. */
static const VehicleMotor vehicle_motors[] = {
    {0x401, 0,  1, 1, 8.0f},
    {0x402, 2, -1, 1, 8.0f},
    {0x403, 1,  1, 1, 8.0f},
    {0x404, 3, -1, 1, 8.0f}
};
#define VEHICLE_MOTOR_COUNT (sizeof(vehicle_motors) / sizeof(vehicle_motors[0]))
#define VEHICLE_FUNCTION_CODE 0x000FU
#define VEHICLE_CONTROL_WORD 0x03U
#define VEHICLE_SPEED_D_ID 0x381U
#define VEHICLE_SPEED_C_ID 0x382U
#define VEHICLE_POSITION_B_ID 0x187U
#define VEHICLE_POSITION_A_ID 0x188U

void CAN_Vehicle_PackCommand(uint16_t function_code, u8 control_word,
                             float value, float ratio, float wheel_perimeter,
                             char command, u8 output[8])
{
    float scaled = 0;
    int32_t signed_value;
    u32 raw;
    if (output == NULL) return;
    if (command == 'p') scaled = (value / (3.14f * 2.0f)) * ratio * 32768.0f;
    else if (wheel_perimeter > 0.0f) scaled = value * ratio * 60.0f / wheel_perimeter;
    /* Reject NaN/infinity/out-of-range values before conversion to int32. */
    if (!(scaled >= -2147483520.0f && scaled <= 2147483520.0f)) scaled = 0;
    signed_value = (int32_t)scaled;
    raw = (u32)signed_value;
    output[0] = (u8)function_code;
    output[1] = (u8)(function_code >> 8);
    output[2] = control_word;
    output[3] = (u8)raw;
    output[4] = (u8)(raw >> 8);
    output[5] = (u8)(raw >> 16);
    output[6] = (u8)(raw >> 24);
    output[7] = 0;
}

u8 CAN_Vehicle_Update(float a, float b, float c, float d,
                      float wheel_perimeter, u8 mode)
{
    const float targets[4] = {a, b, c, d};
    CAN1_Message frames[VEHICLE_MOTOR_COUNT];
    unsigned int i;
    if (VEHICLE_MOTOR_COUNT > CAN1_MAX_TX_BATCH_FRAMES) return 1;
    memset(frames, 0, sizeof(frames));
    for (i = 0; i < VEHICLE_MOTOR_COUNT; ++i) {
        const VehicleMotor *motor = &vehicle_motors[i];
        float value = 0;
        if (motor->target_index >= 4) return 1;
        if (mode == CAN_VEHICLE_DRIVE)
            value = targets[motor->target_index] * motor->drive_polarity;
        else if (mode == CAN_VEHICLE_SPIN)
            value = targets[motor->target_index] * motor->spin_polarity;
        frames[i].id = motor->id;
        frames[i].len = 8;
        CAN_Vehicle_PackCommand(VEHICLE_FUNCTION_CODE, VEHICLE_CONTROL_WORD,
                                value, motor->ratio, wheel_perimeter, 'v', frames[i].data);
    }
    return CAN1_Queue_LatestBatch(frames, (u8)VEHICLE_MOTOR_COUNT);
}

static int32_t vehicle_read_le32(const u8 *data)
{
    u32 bits = (u32)data[0] | ((u32)data[1] << 8) |
               ((u32)data[2] << 16) | ((u32)data[3] << 24);
    int32_t result;
    memcpy(&result, &bits, sizeof(result));
    return result;
}

static void vehicle_receive(u32 id, u8 ide, u8 rtr, u8 length, const u8 *data)
{
    int32_t value;
    if (ide || rtr) return;
    if (id == VEHICLE_SPEED_D_ID || id == VEHICLE_SPEED_C_ID) {
        if (length < 8) { ++Can1Diagnostics.rx_invalid; return; }
        value = vehicle_read_le32(data + 4);
        taskENTER_CRITICAL();
        if (id == VEHICLE_SPEED_D_ID) MOTOR_D.speed = (u32)value;
        else MOTOR_C.speed = (u32)value;
        taskEXIT_CRITICAL();
    } else if (id == VEHICLE_POSITION_B_ID || id == VEHICLE_POSITION_A_ID) {
        if (length < 4) { ++Can1Diagnostics.rx_invalid; return; }
        value = vehicle_read_le32(data);
        taskENTER_CRITICAL();
        if (id == VEHICLE_POSITION_B_ID) {
            MOTOR_B.position = (u32)value;
            if (!start_position_flagLB) {
                start_position_motorLB = value;
                start_position_flagLB = 1;
            }
        } else {
            MOTOR_A.position = (u32)value;
            if (!start_position_flagRA) {
                start_position_motorRA = value;
                start_position_flagRA = 1;
            }
        }
        taskEXIT_CRITICAL();
    }
}

BaseType_t CAN_Vehicle_Init(void)
{
    return CAN1_RegisterRxHandler(vehicle_receive);
}
#endif
