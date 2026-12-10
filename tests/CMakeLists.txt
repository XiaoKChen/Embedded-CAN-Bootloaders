# =============================================================================
# tests/CMakeLists.txt — Host-side Unity tests for the bootloader's pure logic
# =============================================================================
# Standalone:  cmake -S tests -B build-host && cmake --build build-host
#              && ctest --test-dir build-host --output-on-failure
# (The ESP-IDF firmware projects build separately; host tests build alone.)
# =============================================================================

cmake_minimum_required(VERSION 3.20)

project(bootloader_host_tests LANGUAGES C)

set(CMAKE_C_STANDARD          11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS       OFF)

enable_testing()

if(MSVC)
    add_compile_options(/W4)
else()
    add_compile_options(-Wall -Wextra)
endif()

set(BOOT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../src/boot)

# Vendored Unity (v2.6.1: unity.c + unity.h + unity_internals.h).
add_library(unity STATIC ${CMAKE_CURRENT_SOURCE_DIR}/unity/unity.c)
target_include_directories(unity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/unity)

# Pure-logic bootloader core under test — zero hardware includes by contract.
add_library(boot_core STATIC
    ${BOOT_DIR}/update_pkg.c
    ${BOOT_DIR}/boot_counter.c
    ${BOOT_DIR}/crc32.c
    ${BOOT_DIR}/image_validate.c
    ${BOOT_DIR}/can_update.c
    ${BOOT_DIR}/dfu_config.c
    ${BOOT_DIR}/serial_record.c
    ${BOOT_DIR}/board_profile.c
    ${BOOT_DIR}/i2c_bitbang.c
    ${BOOT_DIR}/app_control.c
    ${BOOT_DIR}/ota_select.c
)
target_include_directories(boot_core PUBLIC ${BOOT_DIR})

# Pure-logic SLCAN codec used by the brain's USB-CAN bridge (examples/slcan_bridge).
set(SLCAN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../components/slcan_codec)
add_library(slcan_codec STATIC ${SLCAN_DIR}/slcan_codec.c)
target_include_directories(slcan_codec PUBLIC ${SLCAN_DIR}/include)

function(add_host_test name)
    add_executable(${name} ${CMAKE_CURRENT_SOURCE_DIR}/${name}.c)
    target_link_libraries(${name} PRIVATE boot_core slcan_codec unity)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

add_host_test(test_update_pkg)
target_compile_definitions(test_update_pkg PRIVATE
    UPDATE_PKG_VECTOR="${CMAKE_CURRENT_SOURCE_DIR}/vectors/sample.ecbpkg")
add_host_test(test_boot_counter)
add_host_test(test_crc32)
add_host_test(test_image_validate)
add_host_test(test_can_update)
add_host_test(test_dfu_config)
add_host_test(test_serial_record)
add_host_test(test_board_profile)
target_compile_definitions(test_board_profile PRIVATE
    BOARD_PROFILE_VECTORS="${CMAKE_CURRENT_SOURCE_DIR}/vectors/board_profile_v2.txt")
add_host_test(test_i2c_bitbang)
add_host_test(test_slcan_codec)
add_host_test(test_app_control)
add_host_test(test_ota_select)

set(CAN_FLASH_HOST_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../components/can_flash_host)
add_library(can_flash_host STATIC ${CAN_FLASH_HOST_DIR}/can_flash_host.c)
target_include_directories(can_flash_host PUBLIC ${CAN_FLASH_HOST_DIR}/include)
target_link_libraries(can_flash_host PUBLIC boot_core)
add_host_test(test_can_flash_host)
target_link_libraries(test_can_flash_host PRIVATE can_flash_host)
