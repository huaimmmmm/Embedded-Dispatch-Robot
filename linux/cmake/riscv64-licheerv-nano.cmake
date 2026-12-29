# 此文件由 Ubuntu 上的 CMake 在读取 CMakeLists.txt 的 project() 前使用。
# 编译器本身运行在 Ubuntu，产物却要在 RISC-V Linux 板上运行，这就是交叉编译。
# 保留现有工具链参数，并使用 Ubuntu 18.04 自带的 CMake 3.10 可识别的写法。
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR riscv64)

# 默认 SDK 位置与原构建脚本一致；-D 参数可覆盖 SDK、sysroot 和编译器位置。
# staging 是目标系统头文件与库的目录，不能替换为 Ubuntu 的 /usr。
if(NOT DEFINED VOICE_SDK_ROOT)
    set(VOICE_SDK_ROOT "$ENV{HOME}/licheerv-nano/LicheeRV-Nano-Build-main" CACHE PATH "LicheeRV Nano SDK")
endif()
if(NOT DEFINED VOICE_TARGET_SYSROOT)
    set(VOICE_TARGET_SYSROOT "${VOICE_SDK_ROOT}/buildroot/output/staging" CACHE PATH "Target staging sysroot")
endif()
if(NOT DEFINED VOICE_CXX_COMPILER)
    set(VOICE_CXX_COMPILER
        "${VOICE_SDK_ROOT}/host-tools/gcc/riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-g++"
        CACHE FILEPATH "RISC-V C++ compiler")
endif()
if(NOT DEFINED VOICE_C_COMPILER)
    set(VOICE_C_COMPILER
        "${VOICE_SDK_ROOT}/host-tools/gcc/riscv64-linux-musl-x86_64/bin/riscv64-unknown-linux-musl-gcc"
        CACHE FILEPATH "RISC-V C compiler")
endif()

# 先报告缺失的具体路径，避免 CMake 后续误选本机 g++ 或给出模糊的编译错误。
if(NOT EXISTS "${VOICE_CXX_COMPILER}")
    message(FATAL_ERROR "Missing RISC-V C++ compiler: ${VOICE_CXX_COMPILER}")
endif()
if(NOT EXISTS "${VOICE_C_COMPILER}")
    message(FATAL_ERROR "Missing RISC-V C compiler: ${VOICE_C_COMPILER}")
endif()
if(NOT EXISTS "${VOICE_TARGET_SYSROOT}/usr/include")
    message(FATAL_ERROR "Missing target sysroot: ${VOICE_TARGET_SYSROOT}")
endif()
# CMake 的编译器探测只需编成静态库，避免探测阶段因目标链接依赖不全而失败。
set(CMAKE_CXX_COMPILER "${VOICE_CXX_COMPILER}")
set(CMAKE_C_COMPILER "${VOICE_C_COMPILER}")
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
# CMake 探测编译器时会创建临时子项目；把用户指定的路径传给它，
# 否则子项目可能重新使用默认 SDK 路径。
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES
    VOICE_SDK_ROOT VOICE_TARGET_SYSROOT VOICE_CXX_COMPILER VOICE_C_COMPILER)

# 查找编译工具（如生成器）仍看 Ubuntu；查找库、头文件和包则只看目标 sysroot。
# 这样生成的 RISC-V 程序不会误链接 Ubuntu 的 x86 库。
set(CMAKE_FIND_ROOT_PATH "${VOICE_TARGET_SYSROOT}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
