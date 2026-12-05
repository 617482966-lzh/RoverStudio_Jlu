/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
官网：wheeltec.net
淘宝店铺：shop114407458.taobao.com 
速卖通: https://minibalance.aliexpress.com/store/4455017
版本：V5.0
修改时间：2022-05-05

Brand: WHEELTEC
Website: wheeltec.net
Taobao shop: shop114407458.taobao.com 
Aliexpress: https://minibalance.aliexpress.com/store/4455017
Version: V5.0
Update：2022-05-05

All rights reserved
***********************************************/
#include "system.h"
#include "can_vehicle.h"
#include "can_sdo.h"
#include "uart_telemetry.h"

/* Create every queue before peripheral interrupts can receive commands, and
 * create every task before the scheduler starts. A partial startup must stop. */
int main(void)
{
    configASSERT(CAN1_RTOS_Init() == pdPASS);
    configASSERT(Control_InputInit() == pdPASS);
    configASSERT(CAN_Vehicle_Init() == pdPASS);
    configASSERT(CAN_SDO_Init() == pdPASS);
    configASSERT(AutoRecharge_CAN_Init() == pdPASS);

    systemInit();
    UART_Telemetry_Init();

    configASSERT(xTaskCreate(can_task, "CAN_task", CAN_STK_SIZE,
                            NULL, CAN_TASK_PRIO, NULL) == pdPASS);
    configASSERT(xTaskCreate(Balance_task, "Balance_task", BALANCE_STK_SIZE,
                            NULL, BALANCE_TASK_PRIO, NULL) == pdPASS);

    if (SysVal.HardWare_Ver == V1_0)
    {
        configASSERT(xTaskCreate(MPU6050_task, "IMU_task", IMU_STK_SIZE,
                                NULL, IMU_TASK_PRIO, NULL) == pdPASS);
    }
    else if (SysVal.HardWare_Ver == V1_1)
    {
        configASSERT(xTaskCreate(ICM20948_task, "IMU_task", IMU_STK_SIZE,
                                NULL, IMU_TASK_PRIO, NULL) == pdPASS);
    }
    else
    {
        configASSERT(0);
    }

    configASSERT(xTaskCreate(show_task, "show_task", SHOW_STK_SIZE,
                            NULL, SHOW_TASK_PRIO, NULL) == pdPASS);
    configASSERT(xTaskCreate(led_task, "led_task", LED_STK_SIZE,
                            NULL, LED_TASK_PRIO, NULL) == pdPASS);
    configASSERT(xTaskCreate(pstwo_task, "PSTWO_task", PS2_STK_SIZE,
                            NULL, PS2_TASK_PRIO, NULL) == pdPASS);
    configASSERT(xTaskCreate(data_task, "DATA_task", DATA_STK_SIZE,
                            NULL, DATA_TASK_PRIO, NULL) == pdPASS);

    vTaskStartScheduler();
    /* Returning means the scheduler could not allocate its internal tasks. */
    configASSERT(0);
    for (;;)
    {
    }
}
