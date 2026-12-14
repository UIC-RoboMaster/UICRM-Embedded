project(Thanos_gimbal ASM C CXX)

# 仅用于独立构建目录的行程测量，不编入遥控和云台运动代码。
if(THANOS_LOCK_MEASURE)
    uicrm_add_arm_executable(${PROJECT_NAME}_typeC
            TARGET DJI_Board_TypeC_general
            SOURCES src/lock_measure.cpp src/public_port.cpp
            INCLUDES include
    )
    return()
endif()

# 相机云台台架沿用原目标，整车任务暂不参与构建。
uicrm_add_arm_executable(${PROJECT_NAME}_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES
        src/camera_bench.cpp
        src/buzzer_task.cpp
        src/public_port.cpp
        INCLUDES include
)
