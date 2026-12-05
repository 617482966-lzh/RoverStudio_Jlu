#ifndef CAN_VEHICLE_H
#define CAN_VEHICLE_H

#include "sys.h"
#include "FreeRTOS.h"

/* Set OFF with CMake -DENABLE_CAN_VEHICLE=OFF. Keil defaults to enabled. */
#ifndef CAN_VEHICLE_ENABLED
#define CAN_VEHICLE_ENABLED 1
#endif

/* SDO object 606C:00 is raw/10 rpm in manual p12. Keep calibration explicit. */
#ifndef CAN_VEHICLE_VELOCITY_UNITS_PER_RPM
#define CAN_VEHICLE_VELOCITY_UNITS_PER_RPM 10.0f
#endif
#ifndef CAN_VEHICLE_FEEDBACK_TIMEOUT_MS
#define CAN_VEHICLE_FEEDBACK_TIMEOUT_MS 500U
#endif

/* Arrays and masks use kinematic target order A/B/C/D, not node order.
 * Raw readings remain available after timeout; wheel_speed is zero if stale. */
typedef struct {
    u8 node_id[4];
    int32_t position[4], velocity_raw[4];
    float wheel_speed[4];
    u8 received_mask, fresh_mask;
} CAN_VehicleFeedback;

enum {
    CAN_VEHICLE_DRIVE = 0,
    CAN_VEHICLE_SPIN = 1,
    CAN_VEHICLE_STOP = 2
};

#if CAN_VEHICLE_ENABLED
/* Call before the scheduler starts. Registers the motor feedback decoder. */
BaseType_t CAN_Vehicle_Init(void);
/* Returns the configured CANopen node for target order A/B/C/D. */
u8 CAN_Vehicle_NodeId(u8 target);
/* Task context. Returns fresh_mask; no frames/invalid geometry returns zero. */
u8 CAN_Vehicle_ReadFeedback(float wheel_perimeter, CAN_VehicleFeedback *out);
/* Requires four fresh wheels. Otherwise clears all outputs and returns zero. */
u8 CAN_Vehicle_ReadWheelSpeeds(float wheel_perimeter, float out[4]);
/* Target order is A/B/C/D, as produced by the chassis kinematics. Returns
 * zero when the latest complete command was queued, not when ACKed on CAN. */
u8 CAN_Vehicle_Update(float a, float b, float c, float d,
                      float wheel_perimeter, u8 mode);
void CAN_Vehicle_PackCommand(uint16_t function_code, u8 control_word,
                             float value, float ratio, float wheel_perimeter,
                             char command, u8 output[8]);
#else
static inline BaseType_t CAN_Vehicle_Init(void) { return pdPASS; }
static inline u8 CAN_Vehicle_NodeId(u8 target) { (void)target; return 0; }
static inline u8 CAN_Vehicle_ReadFeedback(float wheel_perimeter, CAN_VehicleFeedback *out)
{
    unsigned int i;
    (void)wheel_perimeter;
    if (out != 0) {
        for (i = 0; i < 4; ++i) {
            out->node_id[i] = 0;
            out->position[i] = 0;
            out->velocity_raw[i] = 0;
            out->wheel_speed[i] = 0;
        }
        out->received_mask = out->fresh_mask = 0;
    }
    return 0;
}
static inline u8 CAN_Vehicle_ReadWheelSpeeds(float wheel_perimeter, float out[4])
{
    unsigned int i;
    (void)wheel_perimeter;
    if (out != 0) for (i = 0; i < 4; ++i) out[i] = 0;
    return 0;
}
static inline u8 CAN_Vehicle_Update(float a, float b, float c, float d,
                                    float wheel_perimeter, u8 mode)
{
    (void)a; (void)b; (void)c; (void)d; (void)wheel_perimeter; (void)mode;
    return 0;
}
#endif
#endif
