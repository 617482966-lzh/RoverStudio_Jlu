/**
  ******************************************************************************
  * @file    Project/STM32F4xx_StdPeriph_Templates/stm32f4xx_it.c 
  * @author  MCD Application Team
  * @version V1.4.0
  * @date    04-August-2014
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT 2014 STMicroelectronics</center></h2>
  *
  * Licensed under MCD-ST Liberty SW License Agreement V2, (the "License");
  * You may not use this file except in compliance with the License.
  * You may obtain a copy of the License at:
  *
  *        http://www.st.com/software_license_agreement_liberty_v2
  *
  * Unless required by applicable law or agreed to in writing, software 
  * distributed under the License is distributed on an "AS IS" BASIS, 
  * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
  * See the License for the specific language governing permissions and
  * limitations under the License.
  *
  ******************************************************************************
  */

#include "stm32f4xx_it.h"
#include "system.h"

/* Inspect SystemFault in the debugger after a stop:
 * reason 1=assert, 2=allocation, 3=task stack, 4=HardFault,
 *        5=MemManage, 6=BusFault, 7=UsageFault, 8=NMI.
 * This record lives in RAM and is not retained across a reset. */
typedef struct
{
    uint32_t reason;
    const char *file;
    uint32_t line;
    TaskHandle_t task;
    char task_name[configMAX_TASK_NAME_LEN];
    uint32_t cfsr, hfsr, dfsr, afsr, mmfar, bfar, shcsr, icsr;
    uint32_t ipsr, primask, basepri, msp, psp;
} SystemFaultRecord;

volatile SystemFaultRecord SystemFault;

static void Fault_DisablePwm(void)
{
    /* Check clocks so this also works during early queue/task allocation. */
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0)
    {
        TIM1->CCR1 = 0;
        TIM1->CCR2 = 0;
        TIM1->CCR3 = 0;
        TIM1->CCR4 = 0;
        TIM1->EGR = TIM_EGR_UG;
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        TIM1->CCER = 0;
        TIM1->CR1 &= ~TIM_CR1_CEN;
    }
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM9EN) != 0)
    {
        TIM9->CCR1 = 0;
        TIM9->CCR2 = 0;
        TIM9->EGR = TIM_EGR_UG;
        TIM9->CCER = 0;
        TIM9->CR1 &= ~TIM_CR1_CEN;
    }
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM10EN) != 0)
    {
        TIM10->CCR1 = 0;
        TIM10->EGR = TIM_EGR_UG;
        TIM10->CCER = 0;
        TIM10->CR1 &= ~TIM_CR1_CEN;
    }
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM11EN) != 0)
    {
        TIM11->CCR1 = 0;
        TIM11->EGR = TIM_EGR_UG;
        TIM11->CCER = 0;
        TIM11->CR1 &= ~TIM_CR1_CEN;
    }
}

static void Fault_Stop(uint32_t reason, const char *file, uint32_t line,
                       TaskHandle_t task, const char *task_name)
{
    uint32_t index;
    uint32_t saved_primask = __get_PRIMASK();

    __disable_irq();
    Fault_DisablePwm();

    SystemFault.reason = reason;
    SystemFault.file = file;
    SystemFault.line = line;
    SystemFault.cfsr = SCB->CFSR;
    SystemFault.hfsr = SCB->HFSR;
    SystemFault.dfsr = SCB->DFSR;
    SystemFault.afsr = SCB->AFSR;
    SystemFault.mmfar = SCB->MMFAR;
    SystemFault.bfar = SCB->BFAR;
    SystemFault.shcsr = SCB->SHCSR;
    SystemFault.icsr = SCB->ICSR;
    SystemFault.ipsr = __get_IPSR();
    SystemFault.primask = saved_primask;
    SystemFault.basepri = __get_BASEPRI();
    SystemFault.msp = __get_MSP();
    SystemFault.psp = __get_PSP();

    /* These two task getters only read the TCB; they never schedule or lock.
     * For hardware faults, avoid dereferencing a potentially damaged TCB. */
    if (task == NULL)
    {
        task = xTaskGetCurrentTaskHandle();
        if ((reason == 1 || reason == 2) && task != NULL)
        {
            task_name = pcTaskGetName(task);
        }
    }
    SystemFault.task = task;
    for (index = 0; index < configMAX_TASK_NAME_LEN - 1; ++index)
    {
        if (task_name == NULL || task_name[index] == '\0')
        {
            break;
        }
        SystemFault.task_name[index] = task_name[index];
    }
    SystemFault.task_name[index] = '\0';
    __DSB();

    /* Do not print, allocate, block, reset, or send CAN from a fault handler. */
    for (;;)
    {
        __NOP();
    }
}

void vAssertCalled(const char *file, int line)
{
    Fault_Stop(1, file, (uint32_t)line, NULL, NULL);
}

void vApplicationMallocFailedHook(void)
{
    Fault_Stop(2, NULL, 0, NULL, NULL);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    Fault_Stop(3, NULL, 0, task, task_name);
}

void NMI_Handler(void)
{
    Fault_Stop(8, NULL, 0, NULL, NULL);
}

void HardFault_Handler(void)
{
    Fault_Stop(4, NULL, 0, NULL, NULL);
}

void MemManage_Handler(void)
{
    Fault_Stop(5, NULL, 0, NULL, NULL);
}

void BusFault_Handler(void)
{
    Fault_Stop(6, NULL, 0, NULL, NULL);
}

void UsageFault_Handler(void)
{
    Fault_Stop(7, NULL, 0, NULL, NULL);
}

void DebugMon_Handler(void)
{
}

/* SVC/PendSV are provided by the FreeRTOS port.
 * SysTick_Handler is provided by SYSTEM/delay/delay.c. */
