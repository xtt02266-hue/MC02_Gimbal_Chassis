cmake_minimum_required(VERSION 3.20)

# Cross-compilation settings (must be set before project())
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(TOOLCHAIN_PREFIX arm-none-eabi-)
set(CMAKE_C_COMPILER ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_ASM_COMPILER ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_OBJCOPY ${TOOLCHAIN_PREFIX}objcopy)
set(CMAKE_SIZE ${TOOLCHAIN_PREFIX}size)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

project(Basic_Framework_MC02 C ASM)

set(TARGET_NAME ${PROJECT_NAME})

# MCU flags
set(MCU_FLAGS
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-d16
    -mfloat-abi=hard
)

# C sources (synced from Makefile)
set(C_SOURCES
    Core/Src/main.c
    Core/Src/gpio.c
    Core/Src/freertos.c
    Core/Src/adc.c
    Core/Src/dma.c
    Core/Src/fdcan.c
    Core/Src/octospi.c
    Core/Src/spi.c
    Core/Src/tim.c
    Core/Src/usart.c
    Core/Src/i2c.c
    Core/Src/stm32h7xx_it.c
    Core/Src/stm32h7xx_hal_msp.c
    Core/Src/stm32h7xx_hal_timebase_tim.c
    Core/Src/system_stm32h7xx.c
    Core/Src/sysmem.c
    Core/Src/syscalls.c
    USB_DEVICE/App/usb_device.c
    USB_DEVICE/App/usbd_desc.c
    USB_DEVICE/App/usbd_cdc_if.c
    USB_DEVICE/Target/usbd_conf.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_ospi.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    Middlewares/Third_Party/FreeRTOS/Source/list.c
    Middlewares/Third_Party/FreeRTOS/Source/queue.c
    Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    Middlewares/Third_Party/FreeRTOS/Source/timers.c
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
    Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_printf.c
    Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.c
    bsp/dwt/bsp_dwt.c
    bsp/pwm/bsp_pwm.c
    bsp/gpio/bsp_gpio.c
    bsp/spi/bsp_spi.c
    bsp/iic/bsp_iic.c
    bsp/can/bsp_can.c
    bsp/usart/bsp_usart.c
    bsp/usb/bsp_usb.c
    bsp/log/bsp_log.c
    bsp/bsp_tools.c
    modules/algorithm/controller.c
    modules/algorithm/kalman_filter.c
    modules/algorithm/QuaternionEKF.c
    modules/algorithm/crc8.c
    modules/algorithm/crc16.c
    modules/algorithm/user_lib.c
    modules/bluetooth/HC05.c
    modules/BMI088/bmi088.c
    modules/imu/BMI088driver.c
    modules/imu/BMI088Middleware.c
    modules/imu/ins_task.c
    modules/master_machine/master_process.c
    modules/master_machine/seasky_protocol.c
    modules/motor/DJImotor/dji_motor.c
    modules/motor/HTmotor/HT04.c
    modules/motor/LKmotor/LK9025.c
    modules/motor/DMmotor/dmmotor.c
    modules/motor/step_motor/step_motor.c
    modules/motor/servo_motor/servo_motor.c
    modules/motor/motor_task.c
    modules/oled/oled.c
    modules/referee/crc_ref.c
    modules/referee/rm_referee.c
    modules/referee/referee_UI.c
    modules/referee/referee_task.c
    modules/remote/remote_control.c
    modules/super_cap/super_cap.c
    modules/can_comm/can_comm.c
    modules/message_center/message_center.c
    modules/daemon/daemon.c
    modules/alarm/buzzer.c
    application/gimbal/gimbal.c
    application/chassis/chassis.c
    application/chassis/chassis_climb.c
    application/shoot/shoot.c
    application/cmd/robot_cmd.c
    application/robot.c
)

# ASM sources
set(ASM_SOURCES
    startup_stm32h723xx.s
    Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
)
set_source_files_properties(${ASM_SOURCES} PROPERTIES
    COMPILE_OPTIONS "-x;assembler-with-cpp"
)

add_executable(${TARGET_NAME}.elf ${C_SOURCES} ${ASM_SOURCES})

target_compile_definitions(${TARGET_NAME}.elf PRIVATE
    USE_HAL_DRIVER
    STM32H723xx
    ARM_MATH_CM7
    DISABLE_LOG_SYSTEM
)

target_include_directories(${TARGET_NAME}.elf PRIVATE
    Core/Inc
    USB_DEVICE/App
    USB_DEVICE/Target
    Drivers/STM32H7xx_HAL_Driver/Inc
    Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    Drivers/CMSIS/Device/ST/STM32H7xx/Include
    Drivers/CMSIS/Include
    application/chassis
    application/shoot
    application/gimbal
    application/cmd
    application
    bsp/dwt
    bsp/can
    bsp/usart
    bsp/usb
    bsp/gpio
    bsp/spi
    bsp/iic
    bsp/log
    bsp/pwm
    bsp
    modules/algorithm
    modules/bluetooth
    modules/BMI088
    modules/imu
    modules/master_machine
    modules/motor/DJImotor
    modules/motor/LKmotor
    modules/motor/HTmotor
    modules/motor/step_motor
    modules/motor/servo_motor
    modules/motor/DMmotor
    modules/motor
    modules/oled
    modules/referee
    modules/remote
    modules/super_cap
    modules/can_comm
    modules/message_center
    modules/daemon
    modules/alarm
    modules
    Middlewares/ST/ARM/DSP/Inc
    Middlewares/ST/ARM/DSP/Include/dsp
    Middlewares/Third_Party/SEGGER/RTT
    Middlewares/Third_Party/SEGGER/Config
)

target_compile_options(${TARGET_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -Og
    -g
    -gdwarf-2
    -Wall
    -fdata-sections
    -ffunction-sections
)

set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/STM32H723VGTx_FLASH.ld)

target_link_directories(${TARGET_NAME}.elf PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC
)

target_link_options(${TARGET_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -specs=nano.specs
    -T${LINKER_SCRIPT}
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.map,--cref
    -Wl,--gc-sections
    -Wl,--print-memory-usage
)

target_link_libraries(${TARGET_NAME}.elf PRIVATE
    c
    m
    nosys
    arm_cortexM7lfdp_math
)

set_target_properties(${TARGET_NAME}.elf PROPERTIES
    LINK_DEPENDS ${LINKER_SCRIPT}
)

# Generate .hex, .bin and print size
add_custom_command(TARGET ${TARGET_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${TARGET_NAME}.elf> ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary -S $<TARGET_FILE:${TARGET_NAME}.elf> ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}.elf>
    COMMENT "Generating HEX and BIN files"
)
