cmake_minimum_required(VERSION 3.10)

# project(interface)

set(CMAKE_BUILD_TYPE Release)
add_definitions(-w) # warning ignore
add_compile_options(-fPIC)
set(CMAKE_CXX_STANDARD 17)

include_directories(
    ./robot
    ./user_command
)
if (BUILD_SIM)
    file(GLOB_RECURSE SIMULATION_SRC "${CMAKE_CURRENT_SOURCE_DIR}/robot/simulation/*.cpp")
endif()
file(GLOB_RECURSE UTILS_SRC "${CMAKE_CURRENT_SOURCE_DIR}/utils/*.cpp")
file(GLOB_RECURSE USER_COMMAND_SRC "user_command/*.cpp")

set(GAMEPAD_SDK_PATH "${THIRD_PARTY}/gamepad")
include_directories(${GAMEPAD_SDK_PATH}/include)
file(GLOB_RECURSE GAMEPAD_SDK_SRC "${GAMEPAD_SDK_PATH}/src/*.cpp")

set(X30_MOTION_SDK_PATH "${THIRD_PARTY}/x30_motion_sdk")
include_directories(${X30_MOTION_SDK_PATH}/include)
file(GLOB_RECURSE X30_MOTION_SDK_SRC "${X30_MOTION_SDK_PATH}/src/*.cpp")

set(LITE3_MOTION_SDK_PATH "${THIRD_PARTY}/Lite3_MotionSDK")
include_directories(${LITE3_MOTION_SDK_PATH}/include)
file(GLOB_RECURSE LITE3_MOTION_SDK_SRC "${LITE3_MOTION_SDK_PATH}/src/*.cpp")

# set(ECAN_SDK_PATH "${THIRD_PARTY}/ecan_master")
# include_directories(${ECAN_SDK_PATH})
# file(GLOB_RECURSE ECAN_SDK_SRC "${ECAN_SDK_PATH}/motor/*.cpp" "${ECAN_SDK_PATH}/network/*.cpp")

add_library(interface STATIC ${UTILS_SRC} ${USER_COMMAND_SRC} ${GAMEPAD_SDK_SRC} ${X30_MOTION_SDK_SRC} ${LITE3_MOTION_SDK_SRC} ${SIMULATION_SRC})
target_link_libraries(interface PUBLIC Eigen3::Eigen ${drdds_LIBRARIES} -lpthread -lm -lrt -ldl -lstdc++)
if (BUILD_SIM)
    target_link_libraries(interface PUBLIC mujoco::mujoco)
endif()

target_include_directories(interface
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/robot
    ${CMAKE_CURRENT_SOURCE_DIR}/robot/hardware
    ${CMAKE_CURRENT_SOURCE_DIR}/robot/camera
    ${CMAKE_CURRENT_SOURCE_DIR}/robot/simulation
    ${CMAKE_CURRENT_SOURCE_DIR}/user_command
    ${CMAKE_CURRENT_SOURCE_DIR}/types
    ${CMAKE_CURRENT_SOURCE_DIR}/utils
    ${GAMEPAD_SDK_PATH}/include
    ${X30_MOTION_SDK_PATH}/include
    ${LITE3_MOTION_SDK_PATH}/include
)



# add_library(user_command SHARED ${USER_COMMAND_SRC})
# target_link_libraries(user_command gamepad_sdk)

# add_executable(test ./test.cpp)
# target_link_libraries(test  simulation gamepad_sdk)
# add_subdirectory(simulation)
