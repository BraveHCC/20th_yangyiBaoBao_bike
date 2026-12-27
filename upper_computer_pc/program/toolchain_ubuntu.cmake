# ===== Ubuntu 原生 C/C++ 编译工具链 =====
# 保存为：toolchain_ubuntu.cmake
# 用法示例：
#   cmake -DCMAKE_TOOLCHAIN_FILE=toolchain_ubuntu.cmake -B build

# 设置编译器（Ubuntu 原生）
set(CMAKE_C_COMPILER   "/usr/bin/gcc")
set(CMAKE_CXX_COMPILER "/usr/bin/g++")

# 设置链接器（GNU ld 或 LLD）
set(CMAKE_LINKER "/usr/bin/ld")

# 设置默认构建类型
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Ubuntu 等价于 MSVC 的运行时库设置不需要
# （Linux 没有 /MD /MT 等概念）

# ===== 编译选项 =====
# /arch:AVX → -mavx
add_compile_options(
    -march=native
    -mavx
    -O2
    -fPIC
)

# ===== 包含目录 =====
# Ubuntu 标准头文件路径无需手动设置
# 但如要保持结构，可显式声明：
set(LINUX_INC
    "/usr/include"
    "/usr/local/include"
    "/usr/include/opencv4"
)

include_directories(
    ${LINUX_INC}
)

# ===== 库目录 =====
set(LINUX_LIB
    "/usr/lib"
    "/usr/lib/x86_64-linux-gnu"
    "/usr/local/lib"
)

link_directories(
    ${LINUX_LIB}
)

# ===== 库搜索路径 =====
set(CMAKE_LIBRARY_PATH
    ${LINUX_LIB}
)

# ===== PATH 环境变量（一般无需修改）=====
# Linux 无 rc.exe / mt.exe 这类工具，因此无需额外 PATH
# 如需添加自定义工具路径，可启用：
# set(ENV{PATH} "/usr/local/bin:$ENV{PATH}")
