cmake_minimum_required(VERSION 3.16)

project(MyProgram VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
set(OPENNI2_DIR "${CMAKE_SOURCE_DIR}/OpenNI2") 

# 4. 添加库文件搜索路径
link_directories(
    ${OPENNI2_DIR}/libs  # 这里放着 libOpenNI2.so
)

# ============================================================
#  外部参数
# ============================================================
option(TEST  "Compile test_program instead of program" OFF)
option(DEBUG "Enable debug mode" OFF)

message(STATUS "TEST  flag  = ${TEST}")
message(STATUS "DEBUG flag  = ${DEBUG}")

# ============================================================
#  构建类型 & 输出目录
# ============================================================
if(DEBUG)
    set(BUILD_TYPE debug)
    add_compile_definitions(DEBUG)
    set(CMAKE_BUILD_TYPE Debug)
else()
    set(BUILD_TYPE release)
    set(CMAKE_BUILD_TYPE Release)
endif()

# 可执行文件输出
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY
    ${CMAKE_CURRENT_SOURCE_DIR}/bin
)

# ============================================================
#  公共编译选项
# ============================================================
# set(COMMON_COMPILE_OPTIONS
#     -Wall
#     -Wextra
#     -march=native
# )

# ============================================================
# 公共编译选项 - 禁用 SIMD，通用 x86-64
# ============================================================
set(COMMON_COMPILE_OPTIONS
    -Wall
    -Wextra
    -march=x86-64      # 基础 x86-64 指令
    -msse4.2           # 保留 SSE 指令支持（标准库需要）
    -mno-avx           # 禁用 AVX
    -mno-avx2          # 禁用 AVX2
)

# set (CMAKE_CXX_FLAGS "$[CMAKE_CXX_FLAGS -msse4.1 -msse4.2" )

set(DEBUG_COMPILE_OPTIONS
    -O0
    -g
)

set(RELEASE_COMPILE_OPTIONS
    -O0
    -g
)

# set(RELEASE_COMPILE_OPTIONS
#     -O2
#     
# )

# ============================================================
#  包含目录
# ============================================================
include_directories(
    ${OPENNI2_DIR}/Include
    ${OpenCV_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/car_robot
)

# ============================================================
#  目标选择
# ============================================================
if(TEST)
    message(STATUS "Compiling test_program (${BUILD_TYPE})")

    add_executable(test_program_${BUILD_TYPE}
        ${CMAKE_CURRENT_SOURCE_DIR}/code/main_test.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/uvc_camera.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/IPM.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/debug_visualization.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/videofile_camera.cpp
    )

    target_link_libraries(test_program_${BUILD_TYPE}
        ${OpenCV_LIBS}
        Threads::Threads
    )

    target_compile_options(test_program_${BUILD_TYPE} PRIVATE
        ${COMMON_COMPILE_OPTIONS}
        $<$<BOOL:${DEBUG}>:${DEBUG_COMPILE_OPTIONS}>
        $<$<NOT:$<BOOL:${DEBUG}>>:${RELEASE_COMPILE_OPTIONS}>
    )

else()
    message(STATUS "Compiling program (${BUILD_TYPE})")

    set(PROGRAM_SRC
        ${CMAKE_CURRENT_SOURCE_DIR}/code/car_controller.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/car_object.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/main.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/screen_car_planner.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/debug_visualization.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/yam_reader.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/uvc_camera.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/DepthCameraOpenNI.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/car_camera_manager.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/videofile_camera.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/jsoncpp.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/code/serial_port.cpp
    )

    add_executable(program_${BUILD_TYPE} ${PROGRAM_SRC})

    target_link_libraries(program_${BUILD_TYPE}
        OpenNI2
        ${OpenCV_LIBS}
        Threads::Threads
    )

    target_compile_options(program_${BUILD_TYPE} PRIVATE
        ${COMMON_COMPILE_OPTIONS}
        $<$<BOOL:${DEBUG}>:${DEBUG_COMPILE_OPTIONS}>
        $<$<NOT:$<BOOL:${DEBUG}>>:${RELEASE_COMPILE_OPTIONS}>
    )
endif()
