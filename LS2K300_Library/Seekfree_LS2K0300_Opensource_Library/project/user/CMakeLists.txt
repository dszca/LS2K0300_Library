# 包含交叉编译工具链
include(cross.cmake)

cmake_minimum_required(VERSION 3.5.0)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -pthread -Wall")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -Wall")

set(CURRENT_DIR ${CMAKE_CURRENT_LIST_DIR})
get_filename_component(PARENT_PARENT_DIR ${CURRENT_DIR}/.. ABSOLUTE)
get_filename_component(PARENT_PARENT_FOLDER_NAME ${PARENT_PARENT_DIR} NAME)
message("Parent parent folder name: ${PARENT_PARENT_FOLDER_NAME}")

project(${PARENT_PARENT_FOLDER_NAME} VERSION 0.1.0 LANGUAGES C CXX)

# OpenCV
set(CMAKE_PREFIX_PATH "/opt/ls_2k0300_env/opencv_4_10_build")
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
message(STATUS "OpenCV_INCLUDE_DIRS: ${OpenCV_INCLUDE_DIRS}")
message(STATUS "OpenCV_LIBS: ${OpenCV_LIBS}")

# 工程头文件目录
include_directories(../user)
include_directories(../code)
include_directories(../model)
include_directories(../../libraries/zf_common)
include_directories(../../libraries/zf_device)
include_directories(../../libraries/zf_driver)
include_directories(../../libraries/zf_components)
include_directories(../../libraries/zf_components/seekfree_assistant)
include_directories(../../libraries/zf_components/tflm)
include_directories(../../libraries/zf_components/tflm/third_party/flatbuffers/include)
include_directories(../../libraries/zf_components/tflm/third_party/gemmlowp)
include_directories(../../libraries/zf_components/tflm/third_party/gemmlowp/fixedpoint)
include_directories(../../libraries/zf_components/tflm/third_party/ruy)
include_directories(../../libraries/zf_components/tflm/third_party/ruy/ruy)
include_directories(../../libraries/zf_components/tflm/tensorflow/lite/micro)
include_directories(../../libraries/zf_components/tflm/tensorflow/lite/micro/kernels)
include_directories(../../libraries/zf_components/tflm/tensorflow/lite/kernels/internal)
include_directories(../../libraries/zf_components/tflm/tensorflow/lite/core/api)
include_directories(../../libraries/zf_components/tflm/tensorflow/lite/core/c)
include_directories(../../libraries/zf_components/tflm/tensorflow/lite/schema)
include_directories(../../libraries/zf_components/ncnn/include/ncnn)

link_directories(../../libraries/zf_components/tflm/lib)

# ===================== NCNN 推理开关与路径 =====================
option(USE_NCNN_INFER "Enable NCNN inference in main program" ON)
set(NCNN_ROOT "" CACHE PATH "NCNN install root (contains include/ and lib/)")
set(NCNN_INCLUDE_DIR "" CACHE PATH "NCNN include directory")
set(NCNN_LIBRARY "" CACHE FILEPATH "NCNN runtime library path")

# 默认优先使用工程内 deps 目录
set(_NCNN_DEFAULT_ROOT "${CMAKE_CURRENT_LIST_DIR}/../deps/ncnn/install")
if(NCNN_ROOT STREQUAL "" AND EXISTS "${_NCNN_DEFAULT_ROOT}/include/ncnn/net.h")
    set(NCNN_ROOT "${_NCNN_DEFAULT_ROOT}" CACHE PATH "NCNN install root" FORCE)
endif()
if(NCNN_INCLUDE_DIR STREQUAL "" AND NCNN_ROOT AND EXISTS "${NCNN_ROOT}/include/ncnn/net.h")
    set(NCNN_INCLUDE_DIR "${NCNN_ROOT}/include" CACHE PATH "NCNN include directory" FORCE)
endif()
if(NCNN_LIBRARY STREQUAL "" AND NCNN_ROOT AND EXISTS "${NCNN_ROOT}/lib/libncnn.so")
    set(NCNN_LIBRARY "${NCNN_ROOT}/lib/libncnn.so" CACHE FILEPATH "NCNN runtime library" FORCE)
endif()

# 源码收集
set(CODE_DIR ${CURRENT_DIR}/../code)
aux_source_directory(../user DIR_SRCS)
aux_source_directory(../code DIR_SRCS)
aux_source_directory(../model DIR_SRCS)
aux_source_directory(../../libraries/zf_common DIR_SRCS)
aux_source_directory(../../libraries/zf_device DIR_SRCS)
aux_source_directory(../../libraries/zf_driver DIR_SRCS)
aux_source_directory(../../libraries/zf_components DIR_SRCS)
aux_source_directory(../../libraries/zf_components/seekfree_assistant DIR_SRCS)

# 固定把 Rot.c 纳入构建，避免仅 make 时因缓存未重配导致 Rot.c 丢失
if(EXISTS "${CODE_DIR}/Rot.c")
    list(FIND DIR_SRCS "${CODE_DIR}/Rot.c" ROT_SRC_INDEX)   # Rot.c 在源列表中的索引（-1 表示不存在）
    if(ROT_SRC_INDEX EQUAL -1)
        list(APPEND DIR_SRCS "${CODE_DIR}/Rot.c")           # 补充 Rot.c 源文件，确保逆透视实现参与链接
    endif()
endif()

# 推理运行时按开关接入，避免关闭时依赖 NCNN
list(REMOVE_ITEM DIR_SRCS ${CODE_DIR}/ncnn_runtime.cpp)
list(REMOVE_ITEM DIR_SRCS ../code/ncnn_runtime.cpp)

add_executable(${PROJECT_NAME} ${DIR_SRCS})
target_link_libraries(${PROJECT_NAME} ${CMAKE_CURRENT_LIST_DIR}/../../libraries/zf_device/liblq_camera_ex.a ${OpenCV_LIBS})

if(USE_NCNN_INFER)
    if(NOT EXISTS "${NCNN_INCLUDE_DIR}/ncnn/net.h")
        message(FATAL_ERROR "NCNN include not found: ${NCNN_INCLUDE_DIR}/ncnn/net.h")
    endif()
    if(NOT EXISTS "${NCNN_LIBRARY}")
        message(FATAL_ERROR "NCNN library not found: ${NCNN_LIBRARY}")
    endif()
    target_compile_definitions(${PROJECT_NAME} PRIVATE USE_NCNN_INFER=1)
    target_sources(${PROJECT_NAME} PRIVATE ${CODE_DIR}/ncnn_runtime.cpp)
    target_include_directories(${PROJECT_NAME} PRIVATE ${NCNN_INCLUDE_DIR})
    target_include_directories(${PROJECT_NAME} PRIVATE ${NCNN_INCLUDE_DIR}/ncnn)
    target_link_libraries(${PROJECT_NAME} ${NCNN_LIBRARY})
    set_target_properties(${PROJECT_NAME} PROPERTIES
        BUILD_RPATH "\$ORIGIN"
        INSTALL_RPATH "\$ORIGIN"
    )
endif()
