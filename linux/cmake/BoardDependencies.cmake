# 本文件仅用于板端构建。SDK 和编译器位置由 riscv64-licheerv-nano.cmake 提供。
set(sdk_include "${VOICE_TARGET_SYSROOT}/usr/include")
set(sdk_lib "${VOICE_TARGET_SYSROOT}/usr/lib")
set(cpu_options -mcpu=c906fdv -march=rv64imafdcv0p7xthead -mcmodel=medany -mabi=lp64d)
add_compile_options(${cpu_options})
# CMake 3.10 没有 target_link_options。这里同时设置可执行文件的 ABI 和间接依赖路径。
string(REPLACE ";" " " cpu_flags "${cpu_options}")
set(CMAKE_EXE_LINKER_FLAGS
    "${CMAKE_EXE_LINKER_FLAGS} ${cpu_flags} -L${sdk_lib} -Wl,-rpath-link,${sdk_lib}")

# 报告缺少的目标文件，避免误用 Ubuntu 主机的库。
function(voice_require_path path)
    if(NOT EXISTS "${path}")
        message(FATAL_ERROR "Missing board dependency: ${path}")
    endif()
endfunction()

# 根据 SDK 的实际文件名导入共享库，只在需要该库的构建中检查。
function(voice_import_library name filename)
    set(path "${sdk_lib}/lib${filename}.so")
    voice_require_path("${path}")
    add_library(sdk_${name} SHARED IMPORTED)
    set_target_properties(sdk_${name} PROPERTIES IMPORTED_LOCATION "${path}")
endfunction()

# GLib 的常规头文件和针对目标平台生成的 glibconfig.h 位于不同目录。
function(voice_import_glib)
    voice_import_library(glib glib-2.0)
    voice_require_path("${sdk_include}/glib-2.0/glib.h")
    voice_require_path("${sdk_lib}/glib-2.0/include/glibconfig.h")
    set_target_properties(sdk_glib PROPERTIES INTERFACE_INCLUDE_DIRECTORIES
        "${sdk_include}/glib-2.0;${sdk_lib}/glib-2.0/include")
endfunction()

