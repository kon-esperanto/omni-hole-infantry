cmake_minimum_required(VERSION 3.22)

# 本工程是 arm-none-eabi-gcc 工程（编译器、-mcpu、链接脚本都在 cmake/gcc-arm-none-eabi.cmake 里）。
# 如果配置时没有显式指定工具链（例如在 CLion 里直接点构建，默认会去抓本机的 mingw/其他 gcc），
# 这里自动补上，避免用宿主编译器去编 STM32 代码。
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake"
        CACHE FILEPATH "arm-none-eabi toolchain file")
endif()

# 本工程用 GCC(arm-none-eabi) 构建：启动文件是汇编，必须启用 ASM 语言
project(StandardRobotpp_master LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 14)

set(ROBOT_BOARD_ROLE "CHASSIS" CACHE STRING "Target board role: CHASSIS (lower/0), GIMBAL (upper/1), or HEADER (use board_config.h)")
set_property(CACHE ROBOT_BOARD_ROLE PROPERTY STRINGS CHASSIS GIMBAL HEADER)
string(TOUPPER "${ROBOT_BOARD_ROLE}" ROBOT_BOARD_ROLE_UPPER)
if(ROBOT_BOARD_ROLE_UPPER STREQUAL "CHASSIS" OR ROBOT_BOARD_ROLE_UPPER STREQUAL "0")
    set(ROBOT_BOARD_ROLE_VALUE 0)
    set(ROBOT_BOARD_ROLE_DEF "ROBOT_BOARD_ROLE=${ROBOT_BOARD_ROLE_VALUE}")
    message(STATUS "Configuring firmware for ROBOT_BOARD_ROLE=${ROBOT_BOARD_ROLE_UPPER} (${ROBOT_BOARD_ROLE_VALUE})")
elseif(ROBOT_BOARD_ROLE_UPPER STREQUAL "GIMBAL" OR ROBOT_BOARD_ROLE_UPPER STREQUAL "1")
    set(ROBOT_BOARD_ROLE_VALUE 1)
    set(ROBOT_BOARD_ROLE_DEF "ROBOT_BOARD_ROLE=${ROBOT_BOARD_ROLE_VALUE}")
    message(STATUS "Configuring firmware for ROBOT_BOARD_ROLE=${ROBOT_BOARD_ROLE_UPPER} (${ROBOT_BOARD_ROLE_VALUE})")
elseif(ROBOT_BOARD_ROLE_UPPER STREQUAL "HEADER")
    set(ROBOT_BOARD_ROLE_DEF "")
    message(STATUS "Configuring firmware using ROBOT_BOARD_ROLE from application/board_config.h")
else()
    message(FATAL_ERROR "Invalid ROBOT_BOARD_ROLE='${ROBOT_BOARD_ROLE}'. Expected CHASSIS (0), GIMBAL (1), or HEADER.")
endif()

# 芯片型号 + HAL 使能 + CMSIS-DSP + FPU + 上下板角色开关
# 注意：__CC_ARM 是 ARMCC 专用宏，GCC 下绝不能定义
add_compile_definitions(USE_HAL_DRIVER STM32F407xx ARM_MATH_CM4 __FPU_PRESENT=1U ${ROBOT_BOARD_ROLE_DEF})
if(DEFINED PC_LINK_ENABLE)
    if(NOT PC_LINK_ENABLE MATCHES "^[01]$")
        message(FATAL_ERROR "PC_LINK_ENABLE must be 0 or 1")
    endif()
    add_compile_definitions(PC_LINK_ENABLE=${PC_LINK_ENABLE})
endif()

# 三层架构头文件路径：application -> modules -> bsp
include_directories(application)
include_directories(application/app_test)
include_directories(application/assist)
include_directories(application/chassis)
include_directories(application/communication)
include_directories(application/gimbal)
include_directories(application/other)
include_directories(application/robot_cmd)
include_directories(application/shoot)
include_directories(application/test)
include_directories(application/typedef)
include_directories(modules/alarm)
include_directories(modules/algorithm)
include_directories(modules/algorithm/Include)
include_directories(modules/can_comm)
include_directories(modules/imu)
include_directories(modules/led)
include_directories(modules/master_machine)
include_directories(modules/message_center)
include_directories(modules/motor)
include_directories(modules/oled)
include_directories(modules/referee)
include_directories(modules/remote)
include_directories(modules/super_cap)
include_directories(bsp/boards)
include_directories(Drivers/CMSIS)
include_directories(Drivers/CMSIS/Device)
include_directories(Drivers/CMSIS/Device/ST)
include_directories(Drivers/CMSIS/Device/ST/STM32F4xx)
include_directories(Drivers/CMSIS/Device/ST/STM32F4xx/Include)
include_directories(Drivers/CMSIS/Include)
include_directories(Drivers/STM32F4xx_HAL_Driver/Inc)
include_directories(Drivers/STM32F4xx_HAL_Driver/Inc/Legacy)
include_directories(Inc)
include_directories(Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc)
include_directories(Middlewares/ST/STM32_USB_Device_Library/Core/Inc)
include_directories(Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS)
include_directories(Middlewares/Third_Party/FreeRTOS/Source/include)
# FreeRTOS 使用 GCC Cortex-M4F 端口
include_directories(Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F)
# SEGGER RTT（J-Link 实时日志）
include_directories(Middlewares/Third_Party/SEGGER/RTT)
include_directories(Middlewares/Third_Party/SEGGER/Config)

add_executable(StandardRobotpp_master
        application/assist/data_exchange.c
        application/assist/data_exchange.h
        application/assist/detect_task.c
        application/assist/detect_task.h
        application/assist/develop_task.c
        application/assist/develop_task.h
        application/test/move_test.c
        application/test/move_test.h
        application/test/supcap_test.c
        application/test/supcap_test.h
        application/calibrate/calibrate.h.unuse
        application/calibrate/calibrate_task.c.unuse
        application/calibrate/calibrate_task.h.unuse
        # .m 是 MATLAB 脚本，不是 Objective-C 源文件，不能进编译列表
        # application/chassis/matlab_balance/display_polynomial.m
        # application/chassis/matlab_balance/get_k.m
        # application/chassis/matlab_balance/get_k_length.m
        # application/chassis/matlab_balance/polynomial_to_c.m
        application/chassis/chassis.c
        application/chassis/chassis.h
        # 纯全向轮底盘配置：其他底盘类型的源文件不参与编译（文件仍保留在磁盘上）
        # application/chassis/chassis_balance.c
        # application/chassis/chassis_balance.h
        # application/chassis/chassis_balance_extras.c
        # application/chassis/chassis_balance_extras.h
        # application/chassis/chassis_mecanum.c
        # application/chassis/chassis_mecanum.h
        application/chassis/chassis_omni.c
        application/chassis/chassis_omni.h
        application/chassis/chassis_telemetry.c
        application/chassis/chassis_telemetry.h
        application/chassis/chassis_power_control.c
        application/chassis/chassis_power_control.h
        # application/chassis/chassis_steering.c
        # application/chassis/chassis_steering.h
        application/chassis/chassis_task.c
        application/chassis/chassis_task.h
        application/communication/communication_task.c
        application/communication/communication_task.h
        # 云台模块：单大 Yaw 过洞步兵（上板 GM6020 Pitch + 下板 DM4310 大 Yaw）
        application/gimbal/gimbal.h
        application/gimbal/gimbal.c
        application/gimbal/gimbal_task.c
        application/gimbal/gimbal_task.h
        application/gimbal/single_yaw_gimbal.c
        application/gimbal/single_yaw_gimbal.h
        application/gimbal/world_yaw.c
        application/gimbal/world_yaw.h
        application/gimbal/world_pitch.c
        application/gimbal/world_pitch.h
        # 强中心化命令仲裁应用（岳麓 robot_cmd）
        application/robot_cmd/robot_cmd.c
        application/robot_cmd/robot_cmd.h
        application/robot_cmd/robot_cmd_app.c
        application/robot_cmd/robot_cmd_app.h
        application/robot_topics.h
        application/other/test_task.c
        application/other/test_task.h
        # 中间件与外设模块层（modules/，岳麓三层架构）
        modules/message_center/message_center.c
        modules/message_center/message_center.h
        modules/can_comm/CAN_communication.c
        modules/can_comm/CAN_communication.h
        modules/can_comm/dual_yaw_can.c
        modules/can_comm/dual_yaw_can.h
        modules/master_machine/pc_usb_link.c
        modules/master_machine/pc_usb_link.h
        modules/master_machine/sp_vision_protocol.c
        modules/master_machine/sp_vision_protocol.h
        modules/master_machine/supervisory_computer_cmd.h
        modules/master_machine/usb_debug.h
        modules/master_machine/usb_task.c
        modules/master_machine/usb_task.h
        modules/imu/IMU.h
        modules/imu/IMU_solve.c
        modules/imu/IMU_solve.h
        modules/imu/imu_heading.c
        modules/imu/IMU_task.c
        modules/imu/IMU_task.h
        modules/imu/BMI088driver.c
        modules/imu/BMI088driver.h
        modules/imu/BMI088Middleware.c
        modules/imu/BMI088Middleware.h
        modules/imu/BMI088reg.h
        modules/imu/ist8310driver.c
        modules/imu/ist8310driver.h
        modules/imu/ist8310driver_middleware.c
        modules/imu/ist8310driver_middleware.h
        modules/motor/CAN_cmd_cybergear.c
        modules/motor/CAN_cmd_cybergear.h
        modules/motor/CAN_cmd_damiao.c
        modules/motor/CAN_cmd_damiao.h
        modules/motor/CAN_cmd_dji.c
        modules/motor/CAN_cmd_dji.h
        modules/motor/CAN_cmd_lingkong.c
        modules/motor/CAN_cmd_lingkong.h
        modules/motor/CAN_receive.c
        modules/motor/CAN_receive.h
        modules/motor/motor.c
        modules/motor/motor.h
        modules/motor/pitch_actuator.c
        modules/motor/pitch_actuator.h
        modules/motor/PWM_cmd_pump.c
        modules/motor/PWM_cmd_pump.h
        modules/motor/PWM_cmd_servo.c
        modules/motor/PWM_cmd_servo.h
        modules/super_cap/CAN_cmd_SupCap.c
        modules/super_cap/CAN_cmd_SupCap.h
        modules/super_cap/SupCap.c
        modules/super_cap/SupCap.h
        modules/super_cap/power.c
        modules/super_cap/power.h
        modules/referee/protocol.h
        modules/referee/referee.c
        modules/referee/referee.h
        modules/referee/referee_usart_task.c
        modules/referee/referee_usart_task.h
        modules/remote/control_input.c
        modules/remote/control_input.h
        modules/remote/remote_control.c
        modules/remote/remote_control.h
        modules/remote/ps2.h
        modules/remote/ps2_task.c
        modules/remote/ps2_task.h
        modules/led/led_flow_task.c
        modules/led/led_flow_task.h
        modules/led/voltage_task.c
        modules/led/voltage_task.h
        modules/oled/OLED.c
        modules/oled/OLED.h
        modules/oled/oledfont.h
        modules/oled/oled_task.c
        modules/oled/oled_task.h
        modules/alarm/music.c
        modules/alarm/music.h
        modules/alarm/music_calibrate.h
        modules/alarm/music_canon.c
        modules/alarm/music_canon.h
        modules/alarm/music_castle_in_the_sky.c
        modules/alarm/music_castle_in_the_sky.h
        modules/alarm/music_deja_vu.c
        modules/alarm/music_deja_vu.h
        modules/alarm/music_error.c
        modules/alarm/music_error.h
        modules/alarm/music_gong_xi_fa_cai.c
        modules/alarm/music_gong_xi_fa_cai.h
        modules/alarm/music_hao_yun_lai.c
        modules/alarm/music_hao_yun_lai.h
        modules/alarm/music_meow.c
        modules/alarm/music_meow.h
        modules/alarm/music_motor_offline.c
        modules/alarm/music_motor_offline.h
        modules/alarm/music_rc_offline.c
        modules/alarm/music_rc_offline.h
        modules/alarm/music_referee.c
        modules/alarm/music_referee.h
        modules/alarm/music_see_you_again.c
        modules/alarm/music_see_you_again.h
        modules/alarm/music_start.c
        modules/alarm/music_start.h
        modules/alarm/music_task.c
        modules/alarm/music_task.h
        modules/alarm/music_typedef.h
        modules/alarm/music_unity.c
        modules/alarm/music_unity.h
        modules/alarm/music_you.c
        modules/alarm/music_you.h
        modules/algorithm/Include/arm_common_tables.h
        modules/algorithm/Include/arm_const_structs.h
        modules/algorithm/Include/arm_math.h
        modules/algorithm/Include/core_sc000.h
        modules/algorithm/Include/core_sc300.h
        modules/algorithm/AHRS.h
        modules/algorithm/AHRS_middleware.c
        modules/algorithm/AHRS_middleware.h
        modules/algorithm/user_lib.c
        modules/algorithm/user_lib.h
        modules/algorithm/pid.c
        modules/algorithm/pid.h
        modules/algorithm/clist.c
        modules/algorithm/clist.h
        modules/algorithm/CRC8_CRC16.c
        modules/algorithm/CRC8_CRC16.h
        modules/algorithm/fifo.c
        modules/algorithm/fifo.h
        modules/algorithm/kalman_filter.c
        modules/algorithm/kalman_filter.h
        modules/algorithm/linux_list.h
        modules/algorithm/macro_mutex.h
        modules/algorithm/mem_mang.h
        modules/algorithm/mem_mang4.c
        modules/algorithm/signal_generator.c
        modules/algorithm/signal_generator.h
        # 发射机构模块：由 SHOOT_TYPE 条件编译（上板启用，下板自动编译为空）
        application/shoot/shoot.c
        application/shoot/shoot.h
        application/shoot/shoot_fric_trigger.c
        application/shoot/shoot_fric_trigger.h
        application/shoot/shoot_task.c
        application/shoot/shoot_task.h
        application/app_test/shoot_test.c
        application/app_test/shoot_test.h
        application/typedef/attribute_typedef.h
        application/typedef/can_typedef.h
        application/typedef/custom_typedef.h
        application/typedef/macro_typedef.h
        application/typedef/ps2_typedef.h
        application/typedef/robot_typedef.h
        application/typedef/struct_typedef.h
        application/typedef/usb_typdef.h
        application/board_config.h
        application/robot_param.h
        application/robot_param_omni_gimbal.h
        application/robot_param_omni_infantry.h
        bsp/boards/bsp_adc.c
        bsp/boards/bsp_adc.h
        bsp/boards/bsp_buzzer.c
        bsp/boards/bsp_buzzer.h
        bsp/boards/bsp_can.c
        bsp/boards/bsp_can.h
        bsp/boards/bsp_crc32.c
        bsp/boards/bsp_crc32.h
        bsp/boards/bsp_delay.c
        bsp/boards/bsp_delay.h
        bsp/boards/bsp_dwt.c
        bsp/boards/bsp_dwt.h
        bsp/boards/bsp_flash.c
        bsp/boards/bsp_flash.h
        bsp/boards/bsp_fric.c
        bsp/boards/bsp_fric.h
        bsp/boards/bsp_i2c.c
        bsp/boards/bsp_i2c.h
        bsp/boards/bsp_imu_pwm.c
        bsp/boards/bsp_imu_pwm.h
        bsp/boards/bsp_laser.c
        bsp/boards/bsp_laser.h
        bsp/boards/bsp_led.c
        bsp/boards/bsp_led.h
        bsp/boards/bsp_log.c
        bsp/boards/bsp_log.h
        bsp/boards/bsp_pwm.c
        bsp/boards/bsp_pwm.h
        bsp/boards/bsp_rc.c
        bsp/boards/bsp_rc.h
        bsp/boards/bsp_rng.c
        bsp/boards/bsp_rng.h
        bsp/boards/bsp_spi.c
        bsp/boards/bsp_spi.h
        bsp/boards/bsp_usart.c
        bsp/boards/bsp_usart.h
        doc/pic/balance_id.drawio
        doc/pic/balance_id.svg
        doc/pic/chassis_framework.drawio
        doc/pic/chassis_framework.svg
        doc/pic/Logo6.png
        doc/pic/mainframework.drawio
        doc/pic/mainframework.svg
        doc/pic/mecanum_id.drawio
        doc/pic/mecanum_id.svg
        doc/pic/omni_id.drawio
        doc/pic/omni_id.svg
        doc/pic/qrcode_1743387096263.jpg
        doc/线路拓扑/balance.drawio
        doc/组合使用文档/全向轮步兵.md
        doc/组合使用文档/平衡步兵.md
        doc/API.md
        doc/appendix.md
        doc/framework.md
        doc/LOG.md
        doc/questions.md
        doc/reference.md
        doc/TODO.md
        doc/代码编写指南.md
        doc/注意事项.md
        doc/碎碎念.md
        Drivers/CMSIS/Device/ST/STM32F4xx/Include/stm32f407xx.h
        Drivers/CMSIS/Device/ST/STM32F4xx/Include/stm32f4xx.h
        Drivers/CMSIS/Device/ST/STM32F4xx/Include/system_stm32f4xx.h
        Drivers/CMSIS/Include/cmsis_armcc.h
        Drivers/CMSIS/Include/cmsis_armclang.h
        Drivers/CMSIS/Include/cmsis_compiler.h
        Drivers/CMSIS/Include/cmsis_gcc.h
        Drivers/CMSIS/Include/cmsis_iccarm.h
        Drivers/CMSIS/Include/cmsis_version.h
        Drivers/CMSIS/Include/core_armv8mbl.h
        Drivers/CMSIS/Include/core_armv8mml.h
        Drivers/CMSIS/Include/core_cm0.h
        Drivers/CMSIS/Include/core_cm0plus.h
        Drivers/CMSIS/Include/core_cm1.h
        Drivers/CMSIS/Include/core_cm23.h
        Drivers/CMSIS/Include/core_cm3.h
        Drivers/CMSIS/Include/core_cm33.h
        Drivers/CMSIS/Include/core_cm4.h
        Drivers/CMSIS/Include/core_cm7.h
        Drivers/CMSIS/Include/core_sc000.h
        Drivers/CMSIS/Include/core_sc300.h
        Drivers/CMSIS/Include/mpu_armv7.h
        Drivers/CMSIS/Include/mpu_armv8.h
        Drivers/CMSIS/Include/tz_context.h
        Drivers/STM32F4xx_HAL_Driver/Inc/Legacy/stm32_hal_legacy.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_adc.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_adc_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_can.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_cortex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_crc.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_def.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_dma.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_dma_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_exti.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_flash.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_flash_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_flash_ramfunc.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_gpio.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_gpio_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_i2c.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_i2c_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_pcd.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_pcd_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_pwr.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_pwr_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_rcc.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_rcc_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_rng.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_rtc.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_rtc_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_spi.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_tim.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_tim_ex.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_uart.h
        Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_ll_usb.h
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_crc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rng.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rtc.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rtc_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c
        Inc/adc.h
        Inc/can.h
        Inc/crc.h
        Inc/dma.h
        Inc/FreeRTOSConfig.h
        Inc/gpio.h
        Inc/i2c.h
        Inc/main.h
        Inc/rng.h
        Inc/rtc.h
        Inc/spi.h
        Inc/stm32f4xx_hal_conf.h
        Inc/stm32f4xx_it.h
        Inc/tim.h
        Inc/usart.h
        Inc/usb_device.h
        Inc/usbd_cdc_if.h
        Inc/usbd_conf.h
        Inc/usbd_desc.h
        Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc/usbd_cdc.h
        Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
        Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_core.h
        Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_ctlreq.h
        Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_def.h
        Middlewares/ST/STM32_USB_Device_Library/Core/Inc/usbd_ioreq.h
        Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
        Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
        Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
        Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
        Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.h
        Middlewares/Third_Party/FreeRTOS/Source/include/croutine.h
        Middlewares/Third_Party/FreeRTOS/Source/include/deprecated_definitions.h
        Middlewares/Third_Party/FreeRTOS/Source/include/event_groups.h
        Middlewares/Third_Party/FreeRTOS/Source/include/FreeRTOS.h
        Middlewares/Third_Party/FreeRTOS/Source/include/list.h
        Middlewares/Third_Party/FreeRTOS/Source/include/message_buffer.h
        Middlewares/Third_Party/FreeRTOS/Source/include/mpu_prototypes.h
        Middlewares/Third_Party/FreeRTOS/Source/include/mpu_wrappers.h
        Middlewares/Third_Party/FreeRTOS/Source/include/portable.h
        Middlewares/Third_Party/FreeRTOS/Source/include/projdefs.h
        Middlewares/Third_Party/FreeRTOS/Source/include/queue.h
        Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h
        Middlewares/Third_Party/FreeRTOS/Source/include/stack_macros.h
        Middlewares/Third_Party/FreeRTOS/Source/include/StackMacros.h
        Middlewares/Third_Party/FreeRTOS/Source/include/stream_buffer.h
        Middlewares/Third_Party/FreeRTOS/Source/include/task.h
        Middlewares/Third_Party/FreeRTOS/Source/include/timers.h
        Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
        Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
        Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/portmacro.h
        Middlewares/Third_Party/FreeRTOS/Source/croutine.c
        Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
        Middlewares/Third_Party/FreeRTOS/Source/list.c
        Middlewares/Third_Party/FreeRTOS/Source/queue.c
        Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
        Middlewares/Third_Party/FreeRTOS/Source/tasks.c
        Middlewares/Third_Party/FreeRTOS/Source/timers.c
        # SEGGER RTT：内核 + printf 实现 + ARMv7M 汇编加速版（RTT_USE_ASM=1 时必须一起编）
        Middlewares/Third_Party/SEGGER/Config/SEGGER_RTT_Conf.h
        Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.c
        Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.h
        Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_printf.c
        Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
        Src/adc.c
        Src/can.c
        Src/crc.c
        Src/dma.c
        Src/freertos.c
        Src/gpio.c
        Src/i2c.c
        Src/main.c
        Src/rng.c
        Src/rtc.c
        Src/spi.c
        Src/stm32f4xx_hal_msp.c
        Src/stm32f4xx_it.c
        Src/system_stm32f4xx.c
        Src/tim.c
        Src/usart.c
        Src/usb_device.c
        Src/usbd_cdc_if.c
        Src/usbd_conf.c
        Src/usbd_desc.c
        # GCC/newlib 使用的内存与系统调用桩
        Src/sysmem.c
        Src/syscalls.c
        # 启动文件（向量表 / Reset_Handler），链接脚本由 cmake/gcc-arm-none-eabi.cmake 指定
        startup_stm32f407xx.s
)

# 链接库：
#   AHRS.lib / arm_cortexM4lf_math.lib 是随工程提供的 ARMCC 编译好的静态库（ELF32 ARM EABI，Cortex-M4 Thumb-2）。
#   ARMCC 给这些库打的是 Tag_nodefaults 属性，GNU ld 会把未列出的段当成 "Pre v4"，
#   直接链接会报：conflicting CPU architectures ARM v7E-M vs Pre v4。
#   处理办法：在构建目录里生成一份去掉 .ARM.attributes 的副本用来链接（保留预编译原库，仅适配供 GCC 链接的副本）。
#   m 用于 sqrtf/atanf 等数学函数。
set(ARMCC_PREBUILT_LIBS AHRS arm_cortexM4lf_math)
set(ARMCC_LIBS_FOR_GCC "")
foreach(lib_name ${ARMCC_PREBUILT_LIBS})
    set(lib_src ${CMAKE_SOURCE_DIR}/modules/algorithm/${lib_name}.lib)
    set(lib_dst ${CMAKE_BINARY_DIR}/${lib_name}_for_gcc.lib)
    add_custom_command(
            OUTPUT  ${lib_dst}
            COMMAND ${CMAKE_OBJCOPY} -R .ARM.attributes ${lib_src} ${lib_dst}
            DEPENDS ${lib_src}
            COMMENT "strip .ARM.attributes for GNU ld: ${lib_name}.lib"
            VERBATIM)
    list(APPEND ARMCC_LIBS_FOR_GCC ${lib_dst})
endforeach()
add_custom_target(armcc_libs_for_gcc DEPENDS ${ARMCC_LIBS_FOR_GCC})
add_dependencies(StandardRobotpp_master armcc_libs_for_gcc)

target_link_libraries(StandardRobotpp_master ${ARMCC_LIBS_FOR_GCC} m)

# Each role keeps its artifacts inside its own CMake preset directory.
add_custom_command(TARGET StandardRobotpp_master POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:StandardRobotpp_master>
                $<TARGET_FILE_DIR:StandardRobotpp_master>/StandardRobotpp_master.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:StandardRobotpp_master>
                $<TARGET_FILE_DIR:StandardRobotpp_master>/StandardRobotpp_master.hex
        COMMENT "Generate BIN and HEX firmware for ${ROBOT_BOARD_ROLE_UPPER}"
        VERBATIM)

# OpenOCD download targets. The actual adapter/target selection remains in the
# corresponding .cfg file.
# Override these cache entries when OpenOCD is installed elsewhere:
#   -DOPENOCD_EXECUTABLE=C:/path/to/openocd.exe
#   -DOPENOCD_SCRIPTS=C:/path/to/openocd/share/openocd/scripts
find_program(OPENOCD_EXECUTABLE
        NAMES openocd openocd.exe
        HINTS
            "D:/Program Files (x86)/clion/DevEnv/openocd-v0.12.0-i686-w64-mingw32/bin"
        DOC "Path to the OpenOCD executable")
if(NOT OPENOCD_EXECUTABLE)
    set(OPENOCD_EXECUTABLE "openocd" CACHE FILEPATH "Path to the OpenOCD executable" FORCE)
endif()

set(OPENOCD_SCRIPTS "" CACHE PATH "Optional path to the OpenOCD scripts directory")
if(NOT OPENOCD_SCRIPTS AND EXISTS "${OPENOCD_EXECUTABLE}")
    get_filename_component(_openocd_bin_dir "${OPENOCD_EXECUTABLE}" DIRECTORY)
    get_filename_component(_openocd_root_dir "${_openocd_bin_dir}" DIRECTORY)
    if(EXISTS "${_openocd_root_dir}/share/openocd/scripts")
        set(OPENOCD_SCRIPTS "${_openocd_root_dir}/share/openocd/scripts"
            CACHE PATH "Optional path to the OpenOCD scripts directory" FORCE)
    endif()
endif()

set(OPENOCD_SEARCH_ARGS "")
if(OPENOCD_SCRIPTS)
    list(APPEND OPENOCD_SEARCH_ARGS -s "${OPENOCD_SCRIPTS}")
endif()

add_custom_target(flash_dap
        COMMAND "${OPENOCD_EXECUTABLE}" ${OPENOCD_SEARCH_ARGS}
                -f "${CMAKE_SOURCE_DIR}/openocd_dap.cfg"
                -c "program $<TARGET_FILE:StandardRobotpp_master> verify reset exit"
        DEPENDS StandardRobotpp_master
        USES_TERMINAL
        COMMENT "Flash StandardRobotpp_master with CMSIS-DAP over SWD"
        VERBATIM)

add_custom_target(flash_jlink
        COMMAND "${OPENOCD_EXECUTABLE}" ${OPENOCD_SEARCH_ARGS}
                -f "${CMAKE_SOURCE_DIR}/openocd_jlink.cfg"
                -c "program $<TARGET_FILE:StandardRobotpp_master> verify reset exit"
        DEPENDS StandardRobotpp_master
        USES_TERMINAL
        COMMENT "Flash StandardRobotpp_master with J-Link over SWD at 4 MHz"
        VERBATIM)
