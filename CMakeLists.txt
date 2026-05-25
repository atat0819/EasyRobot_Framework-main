cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(TARGET_BOARD "C_BOARD" CACHE STRING "Select Target Board: A_BOARD or C_BOARD")
set(ROBOT_CONFIG_FILE "robot.yaml" CACHE STRING "Robot configuration file name")

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

if(TARGET_BOARD STREQUAL "A_BOARD")
    set(CMAKE_PROJECT_NAME "EasyRobot_ABoard")
    set(BOARD_NAME "Board_A_F427")
    set(STM32_CHIP "STM32F427xx")
    set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/BSP/${BOARD_NAME}/STM32F427XX_FLASH.ld")
    set(STARTUP_FILE "${CMAKE_SOURCE_DIR}/BSP/${BOARD_NAME}/startup_stm32f427xx.s")
elseif(TARGET_BOARD STREQUAL "C_BOARD")
    set(CMAKE_PROJECT_NAME "EasyRobot_CBoard")
    set(BOARD_NAME "Board_C_F407")
    set(STM32_CHIP "STM32F407xx")
    set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/BSP/${BOARD_NAME}/STM32F407XX_FLASH.ld")
    set(STARTUP_FILE "${CMAKE_SOURCE_DIR}/BSP/${BOARD_NAME}/startup_stm32f407xx.s")
else()
    message(FATAL_ERROR "Invalid TARGET_BOARD: ${TARGET_BOARD}. Must be A_BOARD or C_BOARD")
endif()

project(${CMAKE_PROJECT_NAME})
message(STATUS "Building for: ${TARGET_BOARD} (${STM32_CHIP})")
message(STATUS "Board directory: ${BOARD_NAME}")

enable_language(C ASM)

find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_executable(${CMAKE_PROJECT_NAME})

add_subdirectory(cmake/bsp)

set(ROBOT_CONFIG "${CMAKE_SOURCE_DIR}/config/${ROBOT_CONFIG_FILE}")
set(GENERATED_DIR "${CMAKE_BINARY_DIR}/Generated")
set(CODEGEN_SCRIPT "${CMAKE_SOURCE_DIR}/tools/codegen.py")

set(GENERATED_SOURCES
    ${GENERATED_DIR}/robot_factory.cpp
)

set(GENERATED_HEADERS
    ${GENERATED_DIR}/robot_factory.hpp
    ${GENERATED_DIR}/hardware_pool.hpp
    ${GENERATED_DIR}/topics.hpp
    ${GENERATED_DIR}/robot_config.hpp
    ${GENERATED_DIR}/bridge.hpp
)

add_custom_command(
    OUTPUT ${GENERATED_SOURCES} ${GENERATED_HEADERS}
    COMMAND ${Python3_EXECUTABLE} ${CODEGEN_SCRIPT} --config ${ROBOT_CONFIG} --output-dir ${GENERATED_DIR}
    DEPENDS ${ROBOT_CONFIG} ${CODEGEN_SCRIPT}
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    COMMENT "Generating robot factory code from YAML..."
    VERBATIM
)

add_custom_target(generate_code DEPENDS ${GENERATED_SOURCES} ${GENERATED_HEADERS})

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    EasyRobot/Core/BaseModule.cpp
    EasyRobot/Core/Scheduler.cpp
    EasyRobot/Core/CPUMonitor.cpp
    EasyRobot/Core/HALCallbacks.cpp
    
    EasyRobot/Modules/Commander.cpp
    
    EasyRobot/Examples/ExampleMotor.cpp
    EasyRobot/Examples/ExampleChassis.cpp
    
    EasyRobot/Tests/TestRunner.cpp
    EasyRobot/Tests/TestEventSystem.cpp
    EasyRobot/Tests/TestEventHook.cpp
    EasyRobot/Tests/TestTelemetry.cpp
    
    ${GENERATED_SOURCES}
    
    BSP/${BOARD_NAME}/Drivers/RTT/SEGGER_RTT.c
    BSP/${BOARD_NAME}/Drivers/RTT/SEGGER_RTT_printf.c
)

if(TARGET_BOARD STREQUAL "C_BOARD")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        EasyRobot/Modules/MotorTest.cpp
    )
endif()

if(TARGET_BOARD STREQUAL "A_BOARD")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        EasyRobot/Tests/Chassis3508Test.cpp
        EasyRobot/Modules/MotorTest.cpp
    )
endif()

add_dependencies(${CMAKE_PROJECT_NAME} generate_code)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/EasyRobot
    ${CMAKE_SOURCE_DIR}/EasyRobot/Core
    ${CMAKE_SOURCE_DIR}/EasyRobot/Modules
    ${CMAKE_SOURCE_DIR}/EasyRobot/Tests
    ${CMAKE_SOURCE_DIR}/EasyRobot/Drivers
    ${CMAKE_SOURCE_DIR}/EasyRobot/Algorithms
    ${GENERATED_DIR}
    ${CMAKE_SOURCE_DIR}/BSP/${BOARD_NAME}/Drivers/RTT
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ${STM32_CHIP}
    EASY_LOG_LEVEL=0
    EASY_LOG_OUTPUT=0
    EASY_LOG_USE_RTT
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    bsp_lib
    STM32_Drivers
    FreeRTOS
)
