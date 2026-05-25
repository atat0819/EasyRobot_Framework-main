cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME 2026OmniChassis_A_board)

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

add_executable(${CMAKE_PROJECT_NAME})

add_subdirectory(cmake/stm32cubemx)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Core/BaseModule.cpp
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Core/Scheduler.cpp
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Core/CPUMonitor.cpp
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Core/HALCallbacks.cpp
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Tests/Chassis3508Test.cpp
    ${CMAKE_SOURCE_DIR}/robot_factory.cpp
    
    ${CMAKE_SOURCE_DIR}/Core/Src/EasyRobot_Plot.c
    ${CMAKE_SOURCE_DIR}/Drivers/RTT/SEGGER_RTT.c
    ${CMAKE_SOURCE_DIR}/Drivers/RTT/SEGGER_RTT_printf.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/../../EasyRobot
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Core
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Modules
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Tests
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Drivers
    ${CMAKE_SOURCE_DIR}/../../EasyRobot/Algorithms
    ${CMAKE_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/Drivers/RTT
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
)
