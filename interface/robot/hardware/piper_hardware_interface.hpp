#ifndef PIPER_HARDWARE_INTERFACE_HPP_
#define PIPER_HARDWARE_INTERFACE_HPP_

#include "drdds/utils/nodectl.h"
#include <atomic>
#include <chrono>
#include <thread>
#include <iostream>
#include <Eigen/Dense>
#include <mutex>

struct PiperStatus {
    uint8_t ctrl_mode;
    uint8_t arm_status;
    uint8_t mode_feedback;
    uint8_t teach_status;
    uint8_t motion_status;
    uint8_t trajectory_num;
    int64_t err_code;
    bool joint_1_angle_limit;
    bool joint_2_angle_limit;
    bool joint_3_angle_limit;
    bool joint_4_angle_limit;
    bool joint_5_angle_limit;
    bool joint_6_angle_limit;
    bool communication_status_joint_1;
    bool communication_status_joint_2;
    bool communication_status_joint_3;
    bool communication_status_joint_4;
    bool communication_status_joint_5;
    bool communication_status_joint_6;
};

class PiperArm_node {
private:
    // 订阅话题
    ChannelJointState sub_jointstate_;
    ChannelPose sub_pose_;
    ChannelPiperStatusMsg sub_piperstatus_;
    // 发布
    ChannelJointState pub_jointctrl_;
    ChannelBool pub_enable_;
    ChannelPosCmd pub_poscmd_;

    sensor_msgs::msg::JointState jointstates_msg_;
    geometry_msgs::msg::Pose pose_msg_;
    piper_msgs::msg::PiperStatusMsg piperstatus_msg_;

    sensor_msgs::msg::JointState jointctrl_msg_;
    std_msgs::msg::Bool enable_msg_;
    piper_msgs::msg::PosCmd poscmd_msg_;

    std::mutex joint_mutex_;
    std::mutex enable_mutex_;
    std::mutex pos_mutex_;

    std::thread puball_thread_;
    std::atomic<bool> thread_running_{false};

public:
    PiperArm_node()
        : sub_jointstate_(std::bind(&PiperArm_node::JointStateHandler, this, std::placeholders::_1), "/joint_states_single", 0),
        sub_pose_(std::bind(&PiperArm_node::PoseHandler, this, std::placeholders::_1), "/end_pose", 0),
        sub_piperstatus_(std::bind(&PiperArm_node::PiperStatusHandler, this, std::placeholders::_1), "/piper_status", 0),

        pub_poscmd_("/pos_cmd", 0),
        pub_jointctrl_("/joint_ctrl_single", 0),
        pub_enable_("/enable_flag", 0) {
        // 初始化关节状态
        jointctrl_msg_.name() = {"joint0", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
        jointctrl_msg_.position() = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        jointctrl_msg_.velocity() = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        jointctrl_msg_.effort() = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        // 初始化使能
        enable_msg_.data() = false;

        thread_running_ = true;
        puball_thread_ = std::thread(&PiperArm_node::publish_all, this);
    }
    ~PiperArm_node() {
        thread_running_ = false;
        if (puball_thread_.joinable()) {
            puball_thread_.join();
        }
    }

    // 订阅回调函数
    void JointStateHandler(const sensor_msgs::msg::JointState* msg) {
        jointstates_msg_ = *msg;
        // std::cout << "JointState received: " << std::endl;
        // std::cout << "  names: ";
        // for (const auto &n : jointstates_msg_.name()) std::cout << n << " ";
        // std::cout << "\n  positions: ";
        // for (const auto &p : jointstates_msg_.position()) std::cout << p << " ";
        // std::cout << "\n  velocities: ";
        // for (const auto &v : jointstates_msg_.velocity()) std::cout << v << " ";
        // std::cout << "\n  efforts: ";
        // for (const auto &e : jointstates_msg_.effort()) std::cout << e << " ";
        // std::cout << std::endl;
    }
    void PoseHandler(const geometry_msgs::msg::Pose* msg) {
        pose_msg_ = *msg;
        // std::cout << "Pose received: " << std::endl;
        // std::cout << std::endl;
    }
    void PiperStatusHandler(const piper_msgs::msg::PiperStatusMsg* msg) {
        piperstatus_msg_ = *msg;
        // std::cout << "PiperStatusMsg received: " << std::endl;
        // std::cout << std::endl;
    }

    // 话题发布函数
    void set_jointstate_Matrix(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
        // int dof = input.rows();
        const int dof = 7;
        Eigen::Matrix<float, dof, 5> arm_data = input.bottomRows(dof);
        std::vector<double> positions(dof);
        std::vector<double> velocities(dof);
        std::vector<double> efforts(dof);

        for (int i = 0; i < dof; ++i) {
            positions[i] = static_cast<double>(arm_data(i, 1));   // 位置
            velocities[i] = static_cast<double>(arm_data(i, 3));  // 速度
            efforts[i] = static_cast<double>(arm_data(i, 4));     // 力矩
        }

        // std::lock_guard<std::mutex> lock1(joint_mutex_);
        // 填充控制消息
        jointctrl_msg_.position() = positions;
        jointctrl_msg_.velocity() = velocities;
        jointctrl_msg_.effort() = efforts;
    }  // 设置关节状态（矩阵）
    void set_jointstate(const std::vector<double>& positions, const std::vector<double>& velocities,
        const std::vector<double>& efforts) {
        // std::lock_guard<std::mutex> lock1(joint_mutex_);
        jointctrl_msg_.position() = positions;
        jointctrl_msg_.velocity() = velocities;
        jointctrl_msg_.effort() = efforts;
    }  // 设置关节状态（数组）
    void set_enable_flag(bool flag) {
        // std::lock_guard<std::mutex> lock2(enable_mutex_);
        if (!flag) {
            PiperArm_node::set_jointstate({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        }
        enable_msg_.data() = flag;
    }
    void set_poscmd() {
        // std::lock_guard<std::mutex> lock3(pos_mutex_);
        poscmd_msg_.x(0.0);
        poscmd_msg_.y(0.0);
        poscmd_msg_.z(0.0);
        poscmd_msg_.roll(0.0);
        poscmd_msg_.pitch(0.0);
        poscmd_msg_.yaw(0.0);
        poscmd_msg_.gripper(0.0);
        poscmd_msg_.mode1(0);
        poscmd_msg_.mode2(0);
    }
    void publish_all() {
        // 使用精准定时器（50Hz）
        std::chrono::steady_clock::time_point next_time = std::chrono::steady_clock::now();
        std::chrono::microseconds period(20000);  // 20ms
        while (thread_running_) {
            // 记录Write开始时间
            auto write_start = std::chrono::high_resolution_clock::now();

            // std::scoped_lock lock(joint_mutex_, enable_mutex_, pos_mutex_);
            // 发布当前关节状态
            pub_jointctrl_.Write(&jointctrl_msg_);
            // 发布使能标志
            pub_enable_.Write(&enable_msg_);
            // // 发布末端位置控制
            // pub_poscmd_.Write(&poscmd_msg_);

            // 等待下一个周期
            next_time += period;
            std::this_thread::sleep_until(next_time);
        }
    }
    bool get_enable_flag() { return enable_msg_.data(); }
    std::vector<std::vector<double>> get_jointstate() {
        std::vector<std::vector<double>> jointstates(3);
        jointstates[0] = jointstates_msg_.position();
        jointstates[1] = jointstates_msg_.velocity();
        jointstates[2] = jointstates_msg_.effort();
        return jointstates;
    }
    std::vector<double> get_endpos() {
        std::vector<double> endpos(10);
        endpos[0] = pose_msg_.position().x();
        endpos[1] = pose_msg_.position().y();
        endpos[2] = pose_msg_.position().z();

        // 四元数转欧拉角
        double qx = pose_msg_.orientation().x();
        double qy = pose_msg_.orientation().y();
        double qz = pose_msg_.orientation().z();
        double qw = pose_msg_.orientation().w();
        endpos[3] = qx;
        endpos[4] = qy;
        endpos[5] = qz;
        endpos[6] = qw;
        // 计算滚转角（roll）
        double sinr_cosp = 2 * (qw * qx + qy * qz);
        double cosr_cosp = 1 - 2 * (qx * qx + qy * qy);
        endpos[7] = std::atan2(sinr_cosp, cosr_cosp);
        // 计算俯仰角（pitch）
        double sinp = 2 * (qw * qy - qz * qx);
        if (std::abs(sinp) >= 1)
        endpos[8] = std::copysign(M_PI / 2, sinp);  // 使用90度
        else
        endpos[8] = std::asin(sinp);
        // 计算偏航角（yaw）
        double siny_cosp = 2 * (qw * qz + qx * qy);
        double cosy_cosp = 1 - 2 * (qy * qy + qz * qz);
        endpos[9] = std::atan2(siny_cosp, cosy_cosp);

        return endpos;
    }
    PiperStatus get_piperstatus() {
        PiperStatus status;
        status.ctrl_mode = piperstatus_msg_.ctrl_mode();
        status.arm_status = piperstatus_msg_.arm_status();
        status.mode_feedback = piperstatus_msg_.mode_feedback();
        status.teach_status = piperstatus_msg_.teach_status();
        status.motion_status = piperstatus_msg_.motion_status();
        status.trajectory_num = piperstatus_msg_.trajectory_num();
        status.err_code = piperstatus_msg_.err_code();
        status.joint_1_angle_limit = piperstatus_msg_.joint_1_angle_limit();
        status.joint_2_angle_limit = piperstatus_msg_.joint_2_angle_limit();
        status.joint_3_angle_limit = piperstatus_msg_.joint_3_angle_limit();
        status.joint_4_angle_limit = piperstatus_msg_.joint_4_angle_limit();
        status.joint_5_angle_limit = piperstatus_msg_.joint_5_angle_limit();
        status.joint_6_angle_limit = piperstatus_msg_.joint_6_angle_limit();
        status.communication_status_joint_1 = piperstatus_msg_.communication_status_joint_1();
        status.communication_status_joint_2 = piperstatus_msg_.communication_status_joint_2();
        status.communication_status_joint_3 = piperstatus_msg_.communication_status_joint_3();
        status.communication_status_joint_4 = piperstatus_msg_.communication_status_joint_4();
        status.communication_status_joint_5 = piperstatus_msg_.communication_status_joint_5();
        status.communication_status_joint_6 = piperstatus_msg_.communication_status_joint_6();
        return status;
    }
    Eigen::VectorXf GetJointPosition() {
        Eigen::VectorXf joint_pos;
        joint_pos.resize(7);
        for (int i = 0; i < joint_pos.rows(); i++) {
            joint_pos(i) = jointstates_msg_.position()[i];
        }
        return joint_pos;
    }
    Eigen::VectorXf GetJointVelocity() {
        Eigen::VectorXf joint_vel;
        joint_vel.resize(7);
        for (int i = 0; i < joint_vel.rows(); i++) {
            joint_vel(i) = jointstates_msg_.velocity()[i];
        }
        return joint_vel;
    }
    Eigen::VectorXf GetJointTorque() {
        Eigen::VectorXf joint_tau;
        joint_tau.resize(7);
        for (int i = 0; i < joint_tau.rows(); i++) {
            joint_tau(i) = jointstates_msg_.effort()[i];
        }
        return joint_tau;
    }
    void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
        const int dof = 7;
        std::vector<double> positions(dof, 0.0);
        std::vector<double> velocities(dof, 0.0);
        std::vector<double> efforts(dof, 0.0);
        for (int i = 0; i < dof; ++i) {
            positions[i] = static_cast<double>(input(i, 1));   // 位置
            velocities[i] = static_cast<double>(input(i, 3));  // 速度
            efforts[i] = static_cast<double>(input(i, 4));     // 力矩
        }
        // std::lock_guard<std::mutex> lock1(joint_mutex_);
        jointctrl_msg_.position() = positions;
        jointctrl_msg_.velocity() = velocities;
        jointctrl_msg_.effort() = efforts;
    }
};

#endif  // PIPER_HARDWARE_INTERFACE_HPP_
