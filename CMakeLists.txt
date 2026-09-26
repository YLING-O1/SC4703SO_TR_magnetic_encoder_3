cmake_minimum_required(VERSION 3.21)

# Select the cross compiler before project() enables any languages.
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi-gcc.cmake"
        CACHE FILEPATH "ARM GCC toolchain")
endif()

project(SC4703SO_TR_magnetic_encoder_3 LANGUAGES C ASM)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

file(GLOB APP_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.c")
file(GLOB PERIPHERAL_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Firmware/GD32E23x_standard_peripheral/Source/*.c")

add_executable(${PROJECT_NAME}
    ${APP_SOURCES}
    ${PERIPHERAL_SOURCES}
    Firmware/CMSIS/GD/GD32E23x/Source/system_gd32e23x.c
    Firmware/CMSIS/GD/GD32E23x/Source/syscalls.c
    gcc_startup/startup_gd32e23x.S
        HLY/Inc/drv_uart.h
        HLY/Inc/drv_adc.h
        HLY/Inc/drv_gpio.h
        HLY/Inc/drv_rs485.h
        HLY/Src/drv_uart.c
        HLY/Src/drv_adc.c
        HLY/Src/drv_gpio.c
        HLY/Src/drv_rs485.c
        HLY/Inc/drv_time.h
        HLY/Src/drv_time.c
        HLY/Inc/hall3_encoder.h
        HLY/Src/hall3_encoder.c
)
set_target_properties(${PROJECT_NAME} PROPERTIES SUFFIX ".elf")
target_include_directories(${PROJECT_NAME} PRIVATE
    inc
    Firmware/CMSIS
    Firmware/CMSIS/GD/GD32E23x/Include
    Firmware/GD32E23x_standard_peripheral/Include
        HLY/Inc
)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    GD32E230 GD_ECLIPSE_GCC USE_STDPERIPH_DRIVER)
target_compile_options(${PROJECT_NAME} PRIVATE
    -mcpu=cortex-m23 -mthumb -mfloat-abi=soft
    -ffunction-sections -fdata-sections -fsigned-char
    $<$<CONFIG:Debug>:-O0;-g3>
    $<$<CONFIG:Release>:-Os>
)

# GD32E230G6U6TR: 32 KiB FLASH / 6 KiB RAM; keep the vendor memory layout.
set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/ldscripts/gd32e23x_flash.ld")
set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${LINKER_SCRIPT}")
target_link_options(${PROJECT_NAME} PRIVATE
    -mcpu=cortex-m23 -mthumb -mfloat-abi=soft
    --specs=nano.specs --specs=nosys.specs
    "-T${LINKER_SCRIPT}"
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.map"
)

target_link_libraries(${PROJECT_NAME} PRIVATE m)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>"
        "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${PROJECT_NAME}>"
        "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin"
    COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:${PROJECT_NAME}>"
    BYPRODUCTS "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex"
        "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin"
    COMMENT "Generate HEX/BIN and report firmware size"
    VERBATIM
)
