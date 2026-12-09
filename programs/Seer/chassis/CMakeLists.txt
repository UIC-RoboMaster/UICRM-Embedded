project(Seer_chasiss ASM C CXX)

uicrm_add_arm_executable(${PROJECT_NAME}_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES
        src/main.cpp
        src/imu_task.cpp
        src/buzzer_task.cpp
        INCLUDES include ../gimbal/include
)


uicrm_add_arm_executable(${PROJECT_NAME}_typeC_example
        TARGET DJI_Board_TypeC_general
        SOURCES
        src/chassis_example.cpp
        INCLUDES include
)
