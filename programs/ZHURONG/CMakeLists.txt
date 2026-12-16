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
# Bench-only DCDC test firmware: same sources + bench_control, commanded over SWD.
uicrm_add_arm_executable(ZHURONG_bench
        TARGET F334_SCPW_general
        SOURCES src/main.cpp src/analog_frontend.cpp src/device_config.cpp
                src/serial_number.cpp src/can_comm.cpp src/bench_control.cpp "${CONFIG_HEADER}"
        INCLUDES include "${CMAKE_CURRENT_BINARY_DIR}/generated"
        DEFINES ZHURONG_BENCH=1
)
# Bench ISR budget (27.8 us @ 36 kHz MREP) is not met at -Og. Affects only this target's own
# sources; board OBJECT libraries keep the build-type flags. Comes after CMAKE_CXX_FLAGS_DEBUG, so it wins.
target_compile_options(ZHURONG_bench.elf PRIVATE -O2)
