cmake_minimum_required(VERSION 3.16)

# 新 ABI OpenVINO，与系统库一致
set(OpenVINO_DIR "$ENV{HOME}/.local/opt/l_openvino_toolkit_ubuntu24_2024.6.0.17404.4c0f47d2335_x86_64/runtime/cmake")

find_package(OpenVINO REQUIRED COMPONENTS Runtime)

add_library(omniperception OBJECT 
    decider.cpp
    perceptron.cpp
)
target_link_libraries(omniperception openvino::runtime)