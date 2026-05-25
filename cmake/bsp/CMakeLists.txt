cmake_minimum_required(VERSION 3.22)

enable_language(C ASM)

set(BSP_DIR "${CMAKE_SOURCE_DIR}/BSP/${BOARD_NAME}")

if(TARGET_BOARD STREQUAL "A_BOARD")
    set(LINKER_SCRIPT "${BSP_DIR}/STM32F427XX_FLASH.ld")
elseif(TARGET_BOARD STREQUAL "C_BOARD")
    set(LINKER_SCRIPT "${BSP_DIR}/STM32F407XX_FLASH.ld")
endif()

message(STATUS "LINKER_SCRIPT: ${LINKER_SCRIPT}")
message(STATUS "BSP_DIR: ${BSP_DIR}")

if(TARGET_BOARD STREQUAL "A_BOARD")
    set(MX_Defines_Syms 
        USE_HAL_DRIVER 
        STM32F427xx
        $<$<CONFIG:Debug>:DEBUG>
    )
elseif(TARGET_BOARD STREQUAL "C_BOARD")
    set(MX_Defines_Syms 
        USE_HAL_DRIVER 
        STM32F407xx
        CMSIS_RTOS_V2
        $<$<CONFIG:Debug>:DEBUG>
    )
endif()

set(MX_Include_Dirs
    ${BSP_DIR}/Core/Inc
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/include
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    ${BSP_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${BSP_DIR}/Drivers/CMSIS/Include
)

if(TARGET_BOARD STREQUAL "A_BOARD")
    list(APPEND MX_Include_Dirs
        ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS
    )
elseif(TARGET_BOARD STREQUAL "C_BOARD")
    list(APPEND MX_Include_Dirs
        ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    )
endif()

if(TARGET_BOARD STREQUAL "A_BOARD")
    set(MX_Application_Src
        ${BSP_DIR}/Core/Src/main.cpp
        ${BSP_DIR}/Core/Src/gpio.c
        ${BSP_DIR}/Core/Src/freertos.c
        ${BSP_DIR}/Core/Src/can.c
        ${BSP_DIR}/Core/Src/dma.c
        ${BSP_DIR}/Core/Src/tim.c
        ${BSP_DIR}/Core/Src/usart.c
        ${BSP_DIR}/Core/Src/stm32f4xx_it.c
        ${BSP_DIR}/Core/Src/stm32f4xx_hal_msp.c
        ${BSP_DIR}/Core/Src/stm32f4xx_hal_timebase_tim.c
        ${BSP_DIR}/Core/Src/sysmem.c
        ${BSP_DIR}/Core/Src/syscalls.c
        ${BSP_DIR}/Core/Src/EasyRobot_Plot.c
        ${STARTUP_FILE}
    )
elseif(TARGET_BOARD STREQUAL "C_BOARD")
    set(MX_Application_Src
        ${BSP_DIR}/Core/Src/main.cpp
        ${BSP_DIR}/Core/Src/gpio.c
        ${BSP_DIR}/Core/Src/freertos.c
        ${BSP_DIR}/Core/Src/can.c
        ${BSP_DIR}/Core/Src/crc.c
        ${BSP_DIR}/Core/Src/dma.c
        ${BSP_DIR}/Core/Src/iwdg.c
        ${BSP_DIR}/Core/Src/tim.c
        ${BSP_DIR}/Core/Src/usart.c
        ${BSP_DIR}/Core/Src/stm32f4xx_it.c
        ${BSP_DIR}/Core/Src/stm32f4xx_hal_msp.c
        ${BSP_DIR}/Core/Src/stm32f4xx_hal_timebase_tim.c
        ${BSP_DIR}/Core/Src/sysmem.c
        ${BSP_DIR}/Core/Src/syscalls.c
        ${BSP_DIR}/Core/Src/EasyRobot_Plot.c
        ${STARTUP_FILE}
    )
endif()

set(STM32_Drivers_Src
    ${BSP_DIR}/Core/Src/system_stm32f4xx.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
)

if(TARGET_BOARD STREQUAL "C_BOARD")
    list(APPEND STM32_Drivers_Src
        ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_crc.c
        ${BSP_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_iwdg.c
    )
endif()

set(FreeRTOS_Src
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/list.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/queue.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/timers.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
)

if(TARGET_BOARD STREQUAL "A_BOARD")
    list(APPEND FreeRTOS_Src
        ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c
    )
elseif(TARGET_BOARD STREQUAL "C_BOARD")
    list(APPEND FreeRTOS_Src
        ${BSP_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c
    )
endif()

add_library(bsp_lib INTERFACE)
target_include_directories(bsp_lib INTERFACE ${MX_Include_Dirs})
target_compile_definitions(bsp_lib INTERFACE ${MX_Defines_Syms})

add_library(STM32_Drivers OBJECT)
target_sources(STM32_Drivers PRIVATE ${STM32_Drivers_Src})
target_link_libraries(STM32_Drivers PUBLIC bsp_lib)

add_library(FreeRTOS OBJECT)
target_sources(FreeRTOS PRIVATE ${FreeRTOS_Src})
target_link_libraries(FreeRTOS PUBLIC bsp_lib)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${MX_Application_Src})

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T${LINKER_SCRIPT}
    -Wl,-Map=${CMAKE_PROJECT_NAME}.map
)

target_link_libraries(${CMAKE_PROJECT_NAME} 
    STM32_Drivers
    FreeRTOS
    ${TOOLCHAIN_LINK_LIBRARIES}
)

set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES 
    ADDITIONAL_CLEAN_FILES ${CMAKE_PROJECT_NAME}.map
    SUFFIX ".elf"
)

if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()
