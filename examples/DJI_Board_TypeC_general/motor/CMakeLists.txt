project(example_motor_${BOARD_NAME} ASM C CXX)

uicrm_add_arm_executable(${PROJECT_NAME}_pwm
    TARGET ${BOARD_NAME}
    SOURCES pwm.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m2006
    TARGET ${BOARD_NAME}
    SOURCES m2006.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m2006_theta
        TARGET ${BOARD_NAME}
        SOURCES m2006_theta.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m3508
        TARGET ${BOARD_NAME}
        SOURCES m3508.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m3508_vofa
        TARGET ${BOARD_NAME}
        SOURCES m3508_vofa.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m3508_theta
        TARGET ${BOARD_NAME}
        SOURCES m3508_theta.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m3508_theta_vofa
        TARGET ${BOARD_NAME}
        SOURCES m3508_theta_vofa.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m3508_torque_ff
        TARGET ${BOARD_NAME}
        SOURCES m3508_torque_ff.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m3508_flywheel
        TARGET ${BOARD_NAME}
        SOURCES m3508_flywheel.cpp)


uicrm_add_arm_executable(${PROJECT_NAME}_m2305
        TARGET ${BOARD_NAME}
        SOURCES m2305.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m6020
        TARGET ${BOARD_NAME}
        SOURCES m6020.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m6020_vofa
        TARGET ${BOARD_NAME}
        SOURCES m6020_vofa.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m6020_theta
        TARGET ${BOARD_NAME}
        SOURCES m6020_theta.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_m6020_theta_vofa
        TARGET ${BOARD_NAME}
        SOURCES m6020_theta_vofa.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_dm4310_mit
        TARGET ${BOARD_NAME}
        SOURCES J4310_mit.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_dm4310_vel
        TARGET ${BOARD_NAME}
        SOURCES J4310_vel.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_dm4310_pos_vel
        TARGET ${BOARD_NAME}
        SOURCES J4310_pos_vel.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_J4310_1to4
        TARGET ${BOARD_NAME}
        SOURCES J4310_1to4.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_servo_m2006
        TARGET ${BOARD_NAME}
        SOURCES servo_m2006.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_servo_m3508
        TARGET ${BOARD_NAME}
        SOURCES servo_m3508.cpp)

uicrm_add_arm_executable(${PROJECT_NAME}_pid_adjust
        TARGET ${BOARD_NAME}
        SOURCES pid_adjust.cpp)
