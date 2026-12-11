file(GLOB_RECURSE PRINTF_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/printf/src/*.c)
file(GLOB_RECURSE STM32F3_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/*.*)
set(STM32F3_INCLUDES
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/printf/include)

uicrm_add_board_specific_library(F334_SCPW_general_platform
        TARGET F334_SCPW_general
        SOURCES ${STM32F3_SOURCES} ${PRINTF_SOURCES}
        INCLUDES ${STM32F3_INCLUDES})
