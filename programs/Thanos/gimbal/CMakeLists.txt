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

# 相机云台台架使用原任务模块构建；camera_bench.cpp 保留作台架参考实现。
uicrm_add_arm_executable(${PROJECT_NAME}_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES
        src/main.cpp
        src/public_port.cpp
        src/gimbal_task.cpp
        src/lift_task.cpp
        src/lock_task.cpp
        src/remote_task.cpp
        src/referee_task.cpp
        src/buzzer_task.cpp
        INCLUDES include
)
