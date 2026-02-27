cmake_minimum_required(VERSION 3.10.0)

project(powerflow_test)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "arm64")
    message(STATUS "Building for Linux-ARM architecture")
    add_definitions(-DARM_ARCH)
    set(ARCH_ARM64 TRUE)
else() 
    message(STATUS "Building for Linux-x86 architecture")
    set(ARCH_ARM64 FALSE)
endif()

if(NOT DEFINED CANFD_LIB_PATH)
    if(ARCH_ARM64)
        message(STATUS "ARM64 architecture detected, using arm64 library path")
        set(CANFD_LIB_PATH ${PROJECT_SOURCE_DIR}/lib/arm64)
    else()
        message(STATUS "x86 architecture detected, using x86 library path")
        set(CANFD_LIB_PATH ${PROJECT_SOURCE_DIR}/lib/x86)
    endif()
endif()


if(ARCH_ARM64)
    # ARM64架构：优先包含arm64目录
    include_directories(
        ${PROJECT_SOURCE_DIR}/include/arm64  # 架构专用头文件
        ${PROJECT_SOURCE_DIR}/include        # 通用头文件
    )
else()
    # 其他架构：标准包含路径
    include_directories(
        ${PROJECT_SOURCE_DIR}/include/x86  # 架构专用头文件
        ${PROJECT_SOURCE_DIR}/include 
    )
endif()
find_package(yaml-cpp)
function(add_custom_demo demo_name) 
    add_executable(${demo_name}
                    ${PROJECT_SOURCE_DIR}/src/usb_to_can/can_fd.c
                    ${PROJECT_SOURCE_DIR}/src/motor_sensor/L28.cpp
                    ${PROJECT_SOURCE_DIR}/src/demo/${demo_name}.cpp
                )
    target_link_libraries(${demo_name} ${CANFD_LIB_PATH}/libusbcanfd.so -lm -lpthread -lrt -Wall)
    target_link_libraries(${demo_name} yaml-cpp)
    target_compile_definitions(${demo_name} PRIVATE PROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
endfunction()

function(add_custom_test test_name) 
    add_executable(${test_name}
                    ${PROJECT_SOURCE_DIR}/src/usb_to_can/can_fd.c
                    ${PROJECT_SOURCE_DIR}/src/motor_sensor/L28.cpp
                    ${PROJECT_SOURCE_DIR}/src/kinematic/differential_wrist.cpp
                    ${PROJECT_SOURCE_DIR}/src/plan_control/polynomial_trajectory.cpp
                    ${PROJECT_SOURCE_DIR}/src/test/${test_name}.cpp

                )
    target_link_libraries(${test_name} ${CANFD_LIB_PATH}/libusbcanfd.so -lm -lpthread -lrt -Wall)
    target_link_libraries(${test_name} yaml-cpp)
    target_compile_definitions(${test_name} PRIVATE PROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
endfunction()

add_custom_test(test_PF28)
add_custom_test(test_kinematic)
add_custom_test(test_interpolation)