option(UICRM_GENERATE_CLION_OPENOCD
    "Regenerate CLion OpenOCD configurations when CMake is reloaded" OFF)
set(UICRM_CLION_CMAKE_PROFILE "Debug" CACHE STRING
    "CLion CMake profile used by generated OpenOCD configurations")
set(UICRM_CLION_CONFIG_DIR "${CMAKE_SOURCE_DIR}/.idea/runConfigurations" CACHE PATH
    "Directory for generated CLion OpenOCD configurations")
set(UICRM_CLION_TEMPLATE_DIR "${CMAKE_CURRENT_LIST_DIR}/templates")

function(uicrm_register_clion_openocd name board config reset)
    set(config_error "")
    if(NOT config)
        get_target_property(board_definitions ${board}_interface INTERFACE_COMPILE_DEFINITIONS)
        if(NOT board_definitions)
            set(board_definitions "")
        endif()
        if(board_definitions MATCHES "STM32F1[0-9]")
            set(config "openocd/stm32f1/daplink.cfg")
        elseif(board_definitions MATCHES "STM32F4[0-9]")
            set(config "openocd/stm32f4/daplink.cfg")
        elseif(board_definitions MATCHES "STM32H7[0-9]")
            set(config "openocd/stm32h7/daplink.cfg")
        else()
            set(config_error
                "No OpenOCD configuration for target '${name}' (board '${board}'); pass OPENOCD_CONFIG (defaults support STM32F1/F4/H7)")
        endif()
    endif()
    if(config MATCHES "\\|")
        set(config_error "OPENOCD_CONFIG for target '${name}' must not contain '|': ${config}")
        set(config "")
    endif()
    if(config AND IS_ABSOLUTE "${config}")
        file(RELATIVE_PATH config "${CMAKE_SOURCE_DIR}" "${config}")
    endif()

    file(RELATIVE_PATH source_relative "${CMAKE_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}")
    if(NOT reset)
        if(source_relative MATCHES "^programs(/|$)")
            set(reset "RUN")
        else()
            set(reset "INIT")
        endif()
    endif()

    set(folder "")
    if(source_relative MATCHES "^examples(/|$)")
        set(folder "example_${board}")
    elseif(source_relative MATCHES "^programs/([^/]+)(/|$)")
        set(folder "${CMAKE_MATCH_1}")
    endif()

    set_property(GLOBAL APPEND PROPERTY UICRM_CLION_OPENOCD_TARGETS
        "${name}|${config}|${reset}|${folder}|${config_error}")
endfunction()

# Call once after all firmware targets have been declared.
function(uicrm_configure_clion_openocd)
    get_property(UICRM_CLION_OPENOCD_TARGETS GLOBAL PROPERTY UICRM_CLION_OPENOCD_TARGETS)
    set(generator_dir "${CMAKE_BINARY_DIR}/clion-openocd")
    file(MAKE_DIRECTORY "${generator_dir}")
    configure_file("${UICRM_CLION_TEMPLATE_DIR}/generate_clion_openocd.cmake.in"
        "${generator_dir}/generate.cmake" @ONLY)
    add_custom_target(generate-clion-openocd
        COMMAND "${CMAKE_COMMAND}" -P "${generator_dir}/generate.cmake"
        COMMENT "Generating CLion OpenOCD configurations for all firmware targets"
        VERBATIM)
    add_custom_target(clean-clion-openocd
        COMMAND "${CMAKE_COMMAND}" -DUICRM_CLION_OPENOCD_CLEAN=ON -P "${generator_dir}/generate.cmake"
        COMMENT "Removing generated CLion OpenOCD configurations"
        VERBATIM)
    if(UICRM_GENERATE_CLION_OPENOCD)
        execute_process(COMMAND "${CMAKE_COMMAND}" -P "${generator_dir}/generate.cmake"
            RESULT_VARIABLE generation_result)
        if(NOT generation_result EQUAL 0)
            message(FATAL_ERROR "CLion OpenOCD configuration generation failed")
        endif()
    elseif(EXISTS "${UICRM_CLION_CONFIG_DIR}/.uicrm-generated-configs.txt")
        message(STATUS
            "Generated CLion OpenOCD configurations already exist in ${UICRM_CLION_CONFIG_DIR}; build clean-clion-openocd to remove them")
    endif()
endfunction()
