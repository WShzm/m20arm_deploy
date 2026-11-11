add_library(skill_stack STATIC
  arm_analytical_ik.cpp
  arm_kinematics.cpp
  arm_control.cpp
  hand_control.cpp
  manipulation.cpp
  motion_plan.cpp
  planning_worker.cpp
  motion_control_worker.cpp
  skill_executor.cpp
  perception.cpp
  cm1_control_parameters.cpp
  trajectory_base.cpp
  trajectory_cir.cpp
  trajectory_hand.cpp
  trajectory_jog.cpp
  trajectory_joint_replay.cpp
  trajectory_lin.cpp
  trajectory_ptp.cpp
  trajectory_rot.cpp
)
target_include_directories(skill_stack PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
