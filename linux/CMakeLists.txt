cmake_minimum_required(VERSION 3.10)
project(robot_linux LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_SKIP_BUILD_RPATH ON)

# 产物按类型归档，安装位置仍由下方 install 规则指定。
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "Build on Ubuntu, or select cmake/riscv64-licheerv-nano.cmake with the existing Linux-hosted toolchain")
endif()
find_package(Threads REQUIRED)
option(ROBOT_BUILD_BLE "Build the existing BLE provisioning process" ON)
if(CMAKE_CROSSCOMPILING)
    if(NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "riscv64" OR NOT VOICE_TARGET_SYSROOT)
        message(FATAL_ERROR "Use the supplied LicheeRV Nano toolchain and target sysroot")
    endif()
    include(cmake/BoardDependencies.cmake)
endif()

# 两端共用同一份 C99 协议源码。
add_library(robot_protocol STATIC ../protocol/protocol.c)
target_include_directories(robot_protocol PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../protocol)
set_target_properties(robot_protocol PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
target_compile_options(robot_protocol PRIVATE -Wall -Wextra)
add_library(robot_common STATIC
    common/logger.cc common/gateway_client.cc common/network_snapshot.cc)
target_include_directories(robot_common PUBLIC common)
target_compile_options(robot_common PRIVATE -Wall -Wextra)
target_link_libraries(robot_common PUBLIC Threads::Threads)
if(CMAKE_CROSSCOMPILING)
    target_link_libraries(robot_common PUBLIC atomic)
endif()
add_executable(robot_gateway robot_gateway/main.cc robot_gateway/gateway.cc
    robot_gateway/io.cc robot_gateway/tcp_protocol.cc)
target_include_directories(robot_gateway PRIVATE robot_gateway)
target_compile_definitions(robot_gateway PRIVATE _GNU_SOURCE)
target_compile_options(robot_gateway PRIVATE -Wall -Wextra)
target_link_libraries(robot_gateway PRIVATE robot_protocol robot_common)
install(TARGETS robot_gateway RUNTIME DESTINATION bin)

# 只构建网关时无需 GLib。默认仍构建双进程。
if(NOT ROBOT_BUILD_BLE)
    return()
endif()
if(CMAKE_CROSSCOMPILING)
    voice_import_glib()
    voice_import_library(gio gio-2.0)
    voice_import_library(gobject gobject-2.0)
    set(robot_glib sdk_gio sdk_gobject sdk_glib)
else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(GLIB REQUIRED IMPORTED_TARGET gio-2.0 gobject-2.0 glib-2.0)
    set(robot_glib PkgConfig::GLIB)
endif()

add_library(robot_provisioning STATIC
    ble_provisioner/wifi_provisioning.cc
    ble_provisioner/board_wifi_backend.cc
    ble_provisioner/ble_wifi_service.cc ble_provisioner/ble_wifi_status.cc
    ble_provisioner/wifi_provisioning_task.cc)
target_include_directories(robot_provisioning PUBLIC common ble_provisioner)
target_compile_options(robot_provisioning PRIVATE -Wall -Wextra)
target_link_libraries(robot_provisioning PUBLIC robot_common Threads::Threads ${robot_glib})
if(CMAKE_CROSSCOMPILING)
    target_compile_options(robot_provisioning PRIVATE -O2)
    target_link_libraries(robot_provisioning PUBLIC atomic)
endif()

add_executable(ble_provisioner ble_provisioner/ble_wifi_autostart.c)
set_target_properties(ble_provisioner PROPERTIES LINKER_LANGUAGE CXX C_EXTENSIONS OFF)
target_compile_options(ble_provisioner PRIVATE -Wall -Wextra)
target_link_libraries(ble_provisioner PRIVATE robot_provisioning)
install(TARGETS ble_provisioner RUNTIME DESTINATION bin)
