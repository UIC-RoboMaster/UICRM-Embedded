cmake_minimum_required(VERSION 3.8)

# This directory is normally added by the repository's top-level CMake project.
# Also support CLion configuring the gimbal directory directly.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    include(${CMAKE_CURRENT_LIST_DIR}/../../../cmake/arm_toolchain.cmake)
    include(${CMAKE_CURRENT_LIST_DIR}/../../../cmake/build_helper.cmake)
endif()

project(Thanos_gimbal ASM C CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    add_subdirectory(
            ${CMAKE_CURRENT_LIST_DIR}/../../../boards
            ${CMAKE_CURRENT_BINARY_DIR}/boards
    )
endif()

uicrm_add_arm_executable(${PROJECT_NAME}_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES
        src/main.cpp
        src/public_port.cpp
        src/imu_task.cpp
        src/gimbal_task.cpp
        #src/minipc_task.cpp
        #src/shoot_task.cpp
        #src/remote_task.cpp
        src/remote_task_automata.cpp
        src/chassis_task.cpp
        src/referee_task.cpp
#        src/ui_task.cpp
        src/buzzer_task.cpp
        INCLUDES include
        #DEFINES HAS_REFEREE
)
