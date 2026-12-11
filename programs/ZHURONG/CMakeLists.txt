project(ZHURONG ASM C CXX)

find_package(Python3 3.11 REQUIRED COMPONENTS Interpreter)
file(GLOB DEVICE_CONFIGS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/device_cfg/*.toml")
set(CONFIG_HEADER "${CMAKE_CURRENT_BINARY_DIR}/generated/device_cfg_table.h")
add_custom_command(
        OUTPUT "${CONFIG_HEADER}"
        COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_device_cfg.py"
                --cfg-dir "${CMAKE_CURRENT_SOURCE_DIR}/device_cfg" --out "${CONFIG_HEADER}"
        DEPENDS ${DEVICE_CONFIGS} tools/gen_device_cfg.py tools/zr_serial.py
        VERBATIM
)
uicrm_add_arm_executable(ZHURONG
        TARGET F334_SCPW_general
        SOURCES src/main.cpp src/analog_frontend.cpp src/device_config.cpp
                src/serial_number.cpp src/can_comm.cpp "${CONFIG_HEADER}"
        INCLUDES include "${CMAKE_CURRENT_BINARY_DIR}/generated"
)
