#ifndef CAN_VEHICLE_H
#define CAN_VEHICLE_H

#include "sys.h"
#include "FreeRTOS.h"

/* Set OFF with CMake -DENABLE_CAN_VEHICLE=OFF. Keil defaults to enabled. */
#ifndef CAN_VEHICLE_ENABLED
#define CAN_VEHICLE_ENABLED 1
#endif

enum {
    CAN_VEHICLE_DRIVE = 0,
    CAN_VEHICLE_SPIN = 1,
    CAN_VEHICLE_STOP = 2
};

#if CAN_VEHICLE_ENABLED
/* Call before the scheduler starts. Registers the motor feedback decoder. */
BaseType_t CAN_Vehicle_Init(void);
/* Target order is A/B/C/D, as produced by the chassis kinematics. Returns
 * zero when the latest complete command was queued, not when ACKed on CAN. */
u8 CAN_Vehicle_Update(float a, float b, float c, float d,
                      float wheel_perimeter, u8 mode);
void CAN_Vehicle_PackCommand(uint16_t function_code, u8 control_word,
                             float value, float ratio, float wheel_perimeter,
                             char command, u8 output[8]);
#else
static inline BaseType_t CAN_Vehicle_Init(void) { return pdPASS; }
static inline u8 CAN_Vehicle_Update(float a, float b, float c, float d,
                                    float wheel_perimeter, u8 mode)
{
    (void)a; (void)b; (void)c; (void)d; (void)wheel_perimeter; (void)mode;
    return 0;
}
#endif
#endif
