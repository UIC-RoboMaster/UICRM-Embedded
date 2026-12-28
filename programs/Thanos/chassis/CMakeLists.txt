project(Thanos_chassis ASM C CXX)

uicrm_add_arm_executable(${PROJECT_NAME}_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES src/main.cpp
        SOURCES src/buzzer_task.cpp
        SOURCES src/lift_task.cpp
        INCLUDES include
)

uicrm_add_arm_executable(${PROJECT_NAME}_example_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES src/chassis_example.cpp
        INCLUDES include
)

uicrm_add_arm_executable(${PROJECT_NAME}_lift_typeC
        TARGET DJI_Board_TypeC_general
        SOURCES src/chassis_lift_example.cpp
        INCLUDES include
)
