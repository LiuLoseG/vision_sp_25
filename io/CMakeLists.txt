cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)

# 创建目标 io
add_library(io STATIC 
    hikrobot/hikrobot.cpp    
    mindvision/mindvision.cpp  
    irayple/irayple.cpp
    usbcamera/usbcamera.cpp  
    camera.cpp
    cboard.cpp
    dm_imu/dm_imu.cpp
    gimbal/gimbal.cpp
    sim/sim_client.cpp
)

# hikrobot
target_include_directories(io PUBLIC hikrobot/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(io PUBLIC hikrobot/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(io PUBLIC hikrobot/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

# mindvision
target_include_directories(io PUBLIC mindvision/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(io PUBLIC mindvision/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(io PUBLIC mindvision/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

# irayple（大华华睿 iRAYPLE MVSDK，GigE 面阵相机如 A3138CG000）
target_include_directories(io PUBLIC irayple/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(IRAYPLE_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/irayple/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(IRAYPLE_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/irayple/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()
set(IRAYPLE_SDK_LIB ${IRAYPLE_LIB_DIR}/libIRAYPLE_MVSDK.so)
if(NOT EXISTS ${IRAYPLE_SDK_LIB})
  message(FATAL_ERROR "iRAYPLE SDK library not found: ${IRAYPLE_SDK_LIB}. See io/irayple/README.md for how to vendor the MVviewer Linux SDK libs.")
endif()
# 注意：iRAYPLE 的库没有 SONAME，且与 MindVision 的 libMVSDK.so 同名。CMake 会把完整路径
# 改写成 -lMVSDK，那样会链到 MindVision 的同名库。这里链接独立的别名
# libIRAYPLE_MVSDK.so -> libMVSDK.so.2.7.0.1.422704（DT_NEEDED 即 libIRAYPLE_MVSDK.so），
# 两个库可以在同一个进程里共存、互不覆盖。
target_link_directories(io PUBLIC ${IRAYPLE_LIB_DIR})
target_link_libraries(io ${IRAYPLE_SDK_LIB})
# iRAYPLE SDK 的二级依赖（GenICam 等）与它放在同一目录：默认的 DT_RUNPATH 只对直接
# 依赖生效，必须用旧式 DT_RPATH（可传递）才能让可执行文件自动找到这些库。
target_link_options(io INTERFACE "-Wl,--disable-new-dtags")

target_link_libraries(io MvCameraControl MVSDK usb-1.0 yaml-cpp serial)

################## 检查 ROS 环境 ##################
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)

# 如果找不到 ROS 环境，则跳过 ROS 相关的部分（ROS2 为可选依赖，不作为警告）
if(NOT ament_cmake_FOUND OR NOT rclcpp_FOUND OR NOT std_msgs_FOUND OR NOT rosidl_typesupport_cpp_FOUND OR NOT sp_msgs_FOUND)
    message(STATUS "ROS2 not found, skipping ROS2 specific code.")
else()
    message(STATUS "ROS2 environment found, compiling ROS2-related code.")
    
    # 添加 ROS2 相关的文件
    target_sources(io PRIVATE ros2/publish2nav.cpp ros2/ros2.cpp ros2/subscribe2nav.cpp)

    # 设置 ROS2 依赖
    include_directories(${std_msgs_INCLUDE_DIRS})
    ament_target_dependencies(io rclcpp std_msgs sp_msgs)
endif()
