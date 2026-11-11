cmake_minimum_required(VERSION 3.10)

project(m20arm_deploy)

set(CMAKE_BUILD_TYPE Release)
# set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-fPIC)
add_definitions(-w)

# ============  控制选项  ==============
option(BUILD_SIM OFF)
option(SEND_REMOTE OFF)
set(BUILD_PLATFORM "" CACHE STRING "select build cpu type (x86 or arm).")

if (SEND_REMOTE)
    set(BUILD_SIM OFF)
endif()
if (BUILD_SIM)
    add_definitions(-DUSE_SIMULATION)
    find_package(mujoco CONFIG QUIET)
    message(STATUS "MuJoCo found: ${mujoco_VERSION} (${mujoco_DIR})")
endif()

# 检测当前系统架构
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" ARCH)
if(ARCH MATCHES "x86_64|amd64|i386|i686")
    set(CURRENT_PLATFORM "x86")
    message(STATUS "当前系统架构是 x86")
elseif(ARCH MATCHES "arm|aarch64")
    set(CURRENT_PLATFORM "arm")
    message(STATUS "当前系统架构是 ARM")
else()
    set(CURRENT_PLATFORM "unknown")
    message("未知系统架构: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# 如果没有传入 BUILD_PLATFORM，则使用当前平台
if("${BUILD_PLATFORM}" STREQUAL "")
    set(BUILD_PLATFORM "${CURRENT_PLATFORM}")
    message(STATUS "未指定 BUILD_PLATFORM，使用当前平台: ${BUILD_PLATFORM}")
else()
    message(STATUS "指定 BUILD_PLATFORM: ${BUILD_PLATFORM}")
endif()
# 检查是否需要交叉编译
if(NOT "${BUILD_PLATFORM}" STREQUAL "${CURRENT_PLATFORM}")
    message(STATUS "交叉编译: 从 ${CURRENT_PLATFORM} 编译到 ${BUILD_PLATFORM}")
    set(BUILD_SIM OFF)
    if(BUILD_PLATFORM STREQUAL "arm")
        set(CMAKE_C_COMPILER "aarch64-linux-gnu-gcc")
        set(CMAKE_CXX_COMPILER "aarch64-linux-gnu-g++")
        message(STATUS "设置 ARM 交叉编译器")
    endif()
else()
    message(STATUS "原生编译: ${BUILD_PLATFORM}")
endif()

# 平台特定设置
if (BUILD_PLATFORM STREQUAL arm)
    message("目标平台: ARM")
else ()
    message("目标平台: x86")
endif ()

# 模型文件
set(ARM_MODEL_NAME "CM1")
set(ARM_URDF_RELATIVE_PATH "model/CM1/urdf/CM1.urdf")
set(ARM_URDF_PATH "../model/CM1/urdf/CM1.urdf")
set(ARM_TOOL_PARENT_FRAME "J6_Link")
set(ARM_LOCKED_JOINT_NAME "J7")
set(ARM_EE_OFFSET_X "0.123")
set(ARM_EE_OFFSET_Y "0.0")
set(ARM_EE_OFFSET_Z "0.0")

get_filename_component(WORKSPACE_DIR ./ ABSOLUTE)
set(THIRD_PARTY ${WORKSPACE_DIR}/third_party)

include(config.cmake)

# ============  第三方库  ==============
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED)
# find_package(realsense2 QUIET)
# if(realsense2_FOUND)
#     message(STATUS "RealSense2 found: ${realsense2_INCLUDE_DIR}")
#     include_directories(${realsense2_INCLUDE_DIR})
#     add_definitions(-DHAVE_REALSENSE2)
# else()
#     message(WARNING "RealSense2 NOT found — camera recording disabled")
# endif()
find_package(HDF5 REQUIRED COMPONENTS CXX)
find_package(drdds REQUIRED)
find_package(log4cplus REQUIRED)
find_package(orocos_kdl REQUIRED)

include_directories(
    ${drdds_INCLUDE_DIRS}
    ${LOG4CPLUS_INCLUDE_DIR}
    ${EIGEN3_INCLUDE_DIRS}
    ${HDF5_INCLUDE_DIRS}
    ${orocos_kdl_INCLUDE_DIRS}

    state_machine
    state_machine/mani_data_collect
    utils
    types
    run_policy

    interface/robot
    interface/user_command
    interface/data_upload

    ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/include
    ${THIRD_PARTY}/pinocchio/include
    ${THIRD_PARTY}/XRoboToolkit/include
    ${THIRD_PARTY}/highfive/include
    ${THIRD_PARTY}/gamepad/include
    ${THIRD_PARTY}/toml
)

set(core_libs)
list(APPEND core_libs pinocchio)
list(APPEND core_libs urdfdom_model)
list(APPEND core_libs tinyxml)
list(APPEND core_libs console_bridge)
set(XROBO_SDK_LIB "${THIRD_PARTY}/XRoboToolkit/lib/${BUILD_PLATFORM}/libPXREARobotSDK.so")

link_directories(
    ${THIRD_PARTY}/urdfdom/lib/${BUILD_PLATFORM}
    ${THIRD_PARTY}/pinocchio/lib/${BUILD_PLATFORM}
    ${THIRD_PARTY}/XRoboToolkit/lib/${BUILD_PLATFORM}
    ${THIRD_PARTY}/onnxruntime/${BUILD_PLATFORM}/lib/
)


add_subdirectory(interface)
add_subdirectory(manipulation)
add_subdirectory(skill_stack)

file(GLOB_RECURSE STATE_MACHINE_SRC "state_machine/*.c*")
file(GLOB UTILS_SRC "utils/*.cpp")


add_library(vla_client STATIC
    run_policy/vla_client/vla_protocol.cpp
    run_policy/vla_client/vla_websocket_client.cpp
    run_policy/vla_client/vla_observation.cpp
)
target_include_directories(vla_client PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vla_client PUBLIC interface Boost::system Threads::Threads Eigen3::Eigen ${OpenCV_LIBS})
target_compile_options(vla_client PRIVATE -Wall -Wextra -Wpedantic)

add_executable(m20arm_deploy main.cpp ${STATE_MACHINE_SRC} ${UTILS_SRC})

target_link_libraries(m20arm_deploy
    vla_client interface manipulation skill_stack -lpthread -lm -lrt -ldl -lstdc++
    onnxruntime
    ${core_libs} 
    ${XROBO_SDK_LIB} 
    ${HDF5_CXX_LIBRARIES}
    ${OpenCV_LIBS} 
    # ${realsense2_LIBRARY}
    ${drdds_LIBRARIES} 
    log4cplus
    orocos-kdl
)

if (BUILD_SIM)
  message("build simulation")
  target_link_libraries(m20arm_deploy mujoco::mujoco GL glfw)
endif()

install(TARGETS m20arm_deploy RUNTIME DESTINATION bin)
install(FILES config/config.toml config/log.properties config/wrist_cam_tf.json DESTINATION config)
install(DIRECTORY scripts DESTINATION .)
install(DIRECTORY model/CM1 DESTINATION model)
