cmake_minimum_required(VERSION 3.21)
project(YuTuFirmware VERSION 1.0 LANGUAGES C ASM)

option(ENABLE_CAN_VEHICLE "Build vehicle motor CAN protocol and control" ON)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Explicit source list mirrors USER/YuTu.uvprojx. Replace only its ARMCC
# startup/FreeRTOS port with their GNU counterparts and add newlib support.
add_executable(firmware
    USER/main.c
    USER/stm32f4xx_it.c
    USER/system_stm32f4xx.c
    HARDWARE/adc.c
    HARDWARE/can.c
    HARDWARE/can_telemetry.c
    HARDWARE/uart_telemetry.c
    HARDWARE/encoder.c
    HARDWARE/key.c
    HARDWARE/LED.C
    HARDWARE/motor.c
    HARDWARE/oled.c
    HARDWARE/pstwo.c
    HARDWARE/timer.c
    HARDWARE/usartx.c
    AutoRecharge/AutoRecharge.c
    HARDWARE/ICM20948/ICM20948.c
    HARDWARE/MPU6050/MPU6050.c
    HARDWARE/I2C.c
    SYSTEM/delay/delay.c
    SYSTEM/sys/sys.c
    SYSTEM/usart/usart.c
    FWLIB/src/misc.c
    FWLIB/src/stm32f4xx_gpio.c
    FWLIB/src/stm32f4xx_rcc.c
    FWLIB/src/stm32f4xx_syscfg.c
    FWLIB/src/stm32f4xx_usart.c
    FWLIB/src/stm32f4xx_adc.c
    FWLIB/src/stm32f4xx_can.c
    FWLIB/src/stm32f4xx_dma.c
    FWLIB/src/stm32f4xx_tim.c
    FWLIB/src/stm32f4xx_pwr.c
    FreeRTOS/croutine.c
    FreeRTOS/event_groups.c
    FreeRTOS/list.c
    FreeRTOS/queue.c
    FreeRTOS/tasks.c
    FreeRTOS/timers.c
    FreeRTOS/portable/GCC/ARM_CM4F/port.c
    FreeRTOS/portable/MemMang/heap_4.c
    BALANCE/system.c
    BALANCE/balance.c
    BALANCE/robot_select_init.c
    BALANCE/show.c
    BALANCE/imu_task.c
    HARDWARE/USB/STM32_USB_OTG_Driver/src/usb_core.c
    HARDWARE/USB/STM32_USB_OTG_Driver/src/usb_hcd.c
    HARDWARE/USB/STM32_USB_OTG_Driver/src/usb_hcd_int.c
    HARDWARE/USB/STM32_USB_HOST_Library/Core/src/usbh_core.c
    HARDWARE/USB/STM32_USB_HOST_Library/Core/src/usbh_hcs.c
    HARDWARE/USB/STM32_USB_HOST_Library/Core/src/usbh_ioreq.c
    HARDWARE/USB/STM32_USB_HOST_Library/Core/src/usbh_stdreq.c
    HARDWARE/USB/STM32_USB_HOST_Library/Class/HID/src/usbh_hid_core.c
    HARDWARE/USB/USB_APP/usbh_hid_joy.c
    HARDWARE/USB/USB_APP/usb_bsp.c
    HARDWARE/USB/USB_APP/usbh_usr.c
    cmake/startup_stm32f407xx.S
    cmake/syscalls.c
)
set_target_properties(firmware PROPERTIES SUFFIX ".elf")
if(ENABLE_CAN_VEHICLE)
    target_sources(firmware PRIVATE BALANCE/can_vehicle.c BALANCE/can_sdo.c)
endif()
target_compile_definitions(firmware PRIVATE CAN_VEHICLE_ENABLED=$<BOOL:${ENABLE_CAN_VEHICLE}>)
# Keil treats the existing uppercase LED.C as C, rather than C++.
set_source_files_properties(HARDWARE/LED.C PROPERTIES LANGUAGE C)

target_include_directories(firmware PRIVATE
    FreeRTOS/portable/GCC/ARM_CM4F
    CORE SYSTEM/delay SYSTEM/sys SYSTEM/usart USER FWLIB/inc
    FreeRTOS/include BALANCE HARDWARE HARDWARE/MPU6050 AutoRecharge
    HARDWARE/USB/STM32_USB_HOST_Library/Core/inc
    HARDWARE/USB/STM32_USB_HOST_Library/Class/HID/inc
    HARDWARE/USB/STM32_USB_OTG_Driver/inc
    HARDWARE/USB/USB_APP/Inc HARDWARE/ICM20948
)
target_compile_definitions(firmware PRIVATE
    STM32F40_41xxx USE_STDPERIPH_DRIVER __FPU_PRESENT=1
    __TARGET_FPU_VFP ARM_MATH_CM4 USE_USB_OTG_FS
)
set(_cpu_flags -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
target_compile_options(firmware PRIVATE
    ${_cpu_flags}
    $<$<COMPILE_LANGUAGE:C>:-ffunction-sections;-fdata-sections;-fno-strict-aliasing;-finput-charset=GBK;-fexec-charset=GBK;-Wall;-Wextra;-Wno-unused-parameter>
    $<$<CONFIG:Debug>:-Og;-g3>
    $<$<CONFIG:Release>:-O2>
)
set(_linker_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32f407ve.ld")
set_property(TARGET firmware APPEND PROPERTY LINK_DEPENDS "${_linker_script}")
target_link_options(firmware PRIVATE
    ${_cpu_flags}
    --specs=nano.specs -nostartfiles
    "-T${_linker_script}"
    "-Wl,-Map=$<TARGET_FILE_DIR:firmware>/firmware.map"
    -Wl,--gc-sections,--print-memory-usage,-z,noexecstack
)
target_link_libraries(firmware PRIVATE m c gcc)
add_custom_command(TARGET firmware POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:firmware>"
            "$<TARGET_FILE_DIR:firmware>/firmware.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:firmware>"
            "$<TARGET_FILE_DIR:firmware>/firmware.bin"
    COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:firmware>"
    COMMENT "Creating firmware.hex/firmware.bin and reporting memory use"
    VERBATIM
)
