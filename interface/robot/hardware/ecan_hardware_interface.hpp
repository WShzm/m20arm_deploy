/**
 * @file ecan_hardware_interface.hpp
 * @brief hardware interface for ecan
 * @author mazunwang
 * @version 1.0
 * @date 2024-08-19
 *
 * @copyright Copyright (c) 2024  DeepRobotics
 *
 */
#ifndef ECAN_HARDWARE_INTERFACE_HPP_
#define ECAN_HARDWARE_INTERFACE_HPP_

#include "basic_function.hpp"
#include "common_types.h"
#include "dds_types.h"
#include "robot_interface.h"
#include "drdds/core/drdds_core.h"

#include <algorithm>
#include <array>
#include <cmath>

class EcanHardwareInterface : public interface::RobotInterface {
protected:
    static constexpr std::array<float, 7> kArmMaxKp = {
        500.0f, 500.0f, 450.0f, 200.0f, 200.0f, 150.0f, 80.0f};
    static constexpr std::array<float, 7> kArmMaxKd = {
        7.0f, 6.0f, 6.0f, 3.0f, 3.0f, 3.0f, 1.0f};
    // J1-J3 use the verified 126 Nm envelope; J4-J6 use 50 Nm; J7 uses 8 Nm.
    static constexpr std::array<float, 7> kMaxTotalCommandTorque = {
        126.0f, 126.0f, 126.0f, 50.0f, 50.0f, 50.0f, 8.0f};

    static float ComputeTorqueLimitedGainScale(float pd_torque,
        float feedforward_torque,
        float max_total_torque) {
        const float requested_total = pd_torque + feedforward_torque;
        const float limited_total =
            std::clamp(requested_total, -max_total_torque, max_total_torque);
        if (std::fabs(requested_total - limited_total) <= 1.0e-5f ||
            std::fabs(pd_torque) <= 1.0e-5f) {
            return 1.0f;
        }
        return std::clamp((limited_total - feedforward_torque) / pd_torque,
            0.0f, 1.0f);
    }

    double ri_ts_, imu_ts_;
    Vec3f omega_body_, rpy_, acc_;
    VecXf joint_pos_, joint_vel_, joint_tau_;
    VecXf motor_temperture_, driver_temperture_;
    float* pos_offset_;
    float* joint_dir_;
    bool* data_updated_;
    dds::JointConfig* joint_config_;
    std::vector<uint16_t> driver_status_;
    std::vector<uint16_t> joint_data_id_;
    dds::BatteryInfo_dds battery_info_[2];
    std::vector<uint16_t> battery_data_;

    double time_stamp_;

    ChannelJointsDataCmd* joint_cmd_pub_;
    ChannelJointsData* joint_data_sub_;
    ChannelImuData* imu_data_sub_;

    bool IsDataUpdatedFinished() {
        bool res = data_updated_[0];
        for (int i = 0; i < dof_num_; ++i) {
            res = res & data_updated_[i];
        }
        return res;
    }

    void ResetPositionOffset() {
        memset(data_updated_, 0, dof_num_ * sizeof(bool));
        this->SetJointCommand(MatXf::Zero(dof_num_, 5));
        usleep(100 * 1000);
        VecXf last_joint_pos = this->GetJointPosition();
        VecXf current_joint_pos = this->GetJointPosition();
        int cnt = 0;
        while (!IsDataUpdatedFinished()) {
            ++cnt;
            this->RefreshRobotData();
            current_joint_pos = this->GetJointPosition();

            for (int i = 0; i < dof_num_; ++i) {
                if (!data_updated_[i] && current_joint_pos(i) != last_joint_pos(i)) {
                    data_updated_[i] = true;
                    std::cout << "joint " << i << " data updated at " << cnt << " cnt!" << std::endl;
                }
            }
            last_joint_pos = current_joint_pos;
            usleep(1000);
            if (cnt > 10000) {
                std::cout << "joint data update is not finished\n";
            }
        }
        for (int i = 1; i < dof_num_; i += 4) {
            if (current_joint_pos(i) < -210. / 180. * M_PI) {
                pos_offset_[i] = pos_offset_[i] + 360.;
                std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
            } else if (current_joint_pos(i) > 90. / 180. * M_PI) {
                pos_offset_[i] = pos_offset_[i] - 360.;
                std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
            }
        }
        for (int i = 0; i < dof_num_; ++i) {
            joint_config_[i].dir = joint_dir_[i];
            joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
        }
    }

public:
    int run_cnt_ = 0;
    EcanHardwareInterface(const std::string& robot_name, const int& dof_num)
        : RobotInterface(robot_name, dof_num) {
        std::cout << robot_name << " is using Ecan Hardware Interface" << std::endl;
        joint_pos_ = VecXf::Zero(dof_num_);
        joint_vel_ = VecXf::Zero(dof_num_);
        joint_tau_ = VecXf::Zero(dof_num_);
        motor_temperture_ = VecXf::Zero(dof_num_);
        driver_temperture_ = VecXf::Zero(dof_num_);

        pos_offset_ = new float[dof_num_];
        joint_dir_ = new float[dof_num_];
        data_updated_ = new bool[dof_num_];
        joint_config_ = new dds::JointConfig[dof_num_];

        driver_status_.resize(dof_num_);
        joint_data_id_.resize(dof_num_);
        battery_data_.resize(interface::BATTERY_DATA_SIZE);

        joint_cmd_pub_ = new ChannelJointsDataCmd("/JOINTS_CMD_K7", 0);
        joint_data_sub_ = new ChannelJointsData(std::bind(&EcanHardwareInterface::Handler, this, std::placeholders::_1), "/JOINTS_DATA_K7", 0);
        imu_data_sub_ = new ChannelImuData(std::bind(&EcanHardwareInterface::HandlerIMU, this, std::placeholders::_1), "/IMU_DATA", 0);

        sleep(1);

        uint16_t control_word[] = {dds::kIndexDisable, dds::kIndexErrorReset, dds::kIndexEnable};
        // uint16_t control_word[] = {kIndexDisable, kIndexDisable, kIndexDisable};

        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < dof_num_; ++i) {
                joint_cmd_pub_->data_->data().joints_data()[i].position() = 0;
                joint_cmd_pub_->data_->data().joints_data()[i].velocity() = 0;
                joint_cmd_pub_->data_->data().joints_data()[i].torque() = 0;
                joint_cmd_pub_->data_->data().joints_data()[i].kp(0);
                joint_cmd_pub_->data_->data().joints_data()[i].kd(0);
                joint_cmd_pub_->data_->data().joints_data()[i].control_word(control_word[j]);
            }
            joint_cmd_pub_->Write();
            usleep(10 * 1000);
        }
    }
    virtual ~EcanHardwareInterface() {
        delete[] pos_offset_;
        delete[] joint_dir_;
        delete[] data_updated_;
        delete[] joint_config_;
    }
    virtual void Start() {}
    virtual void Stop() {}
    virtual double GetInterfaceTimeStamp() { return ri_ts_; }
    virtual VecXf GetJointPosition() { return joint_pos_; }
    virtual VecXf GetJointVelocity() { return joint_vel_; }
    virtual VecXf GetJointTorque() { return joint_tau_; }
    virtual Vec3f GetImuRpy() { return rpy_; }
    virtual Vec3f GetImuAcc() { return acc_; }
    virtual Vec3f GetImuOmega() { return omega_body_; }
    virtual VecXf GetContactForce() { return VecXf::Zero(4); }
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) {
        if (input.rows() < dof_num_ || input.cols() < 5) {
            std::cerr << "[ECAN] rejected invalid joint command shape rows="
            << input.rows() << " cols=" << input.cols()
            << " expected at least " << dof_num_ << "x5\n";
            return;
        }

        Eigen::Matrix<float, Eigen::Dynamic, 5> safe = input;
        const int limited_dof = std::min(
            dof_num_, static_cast<int>(kMaxTotalCommandTorque.size()));
        for (int i = 0; i < limited_dof; ++i) {
            safe(i, 0) = std::clamp(safe(i, 0), 0.0f, kArmMaxKp[i]);
            safe(i, 2) = std::clamp(safe(i, 2), 0.0f, kArmMaxKd[i]);
            safe(i, 4) = std::clamp(safe(i, 4), -kMaxTotalCommandTorque[i],
                kMaxTotalCommandTorque[i]);

            if (joint_pos_.size() > i && joint_vel_.size() > i &&
                std::isfinite(joint_pos_(i)) && std::isfinite(joint_vel_(i))) {
                const float pd_torque =
                    safe(i, 0) * (safe(i, 1) - joint_pos_(i)) +
                safe(i, 2) * (safe(i, 3) - joint_vel_(i));
                const float gain_scale = ComputeTorqueLimitedGainScale(
                    pd_torque, safe(i, 4), kMaxTotalCommandTorque[i]);
                // Preserve target position, target velocity and feed-forward torque.
                // Exceeding the predicted envelope only reduces the PD gains.
                safe(i, 0) *= gain_scale;
                safe(i, 2) *= gain_scale;
            }
        }

        // Expose the command that is actually sent, not the pre-limit request.
        joint_cmd_ = safe;

        for (int i = 0; i < dof_num_; ++i) {
            joint_cmd_pub_->data_->data().joints_data()[i].position() = (safe(i, 1) - joint_config_[i].offset) * joint_config_[i].dir;
            joint_cmd_pub_->data_->data().joints_data()[i].velocity() = safe(i, 3) * joint_dir_[i];
            joint_cmd_pub_->data_->data().joints_data()[i].torque() = safe(i, 4) * joint_dir_[i];
            joint_cmd_pub_->data_->data().joints_data()[i].kp(safe(i, 0));
            joint_cmd_pub_->data_->data().joints_data()[i].kd(safe(i, 2));
            joint_cmd_pub_->data_->data().joints_data()[i].control_word(dds::kIndexMotorControl);
        }
        joint_cmd_pub_->Write();
    }
    virtual VecXf GetMotorTemperture() { return motor_temperture_; }
    virtual VecXf GetDriverTemperture() { return driver_temperture_; }
    virtual double GetImuTimestamp() { return imu_ts_; }
    virtual std::vector<uint16_t> GetBatteryData() { return battery_data_; }
    virtual std::vector<uint16_t> GetDriverStatusWord() { return driver_status_; }
    virtual std::vector<uint16_t> GetJointDataID() { return joint_data_id_; }
    virtual void RefreshRobotData() {}
    virtual void ResetJointError() {}

    virtual void Handler(const drdds::msg::JointsData* data) {
        ++run_cnt_;
        for (int i = 0; i < dof_num_; ++i) {
            joint_pos_(i) = data->data().joints_data().at(i).position() * joint_dir_[i] + pos_offset_[i] / 180. * M_PI;
            joint_vel_(i) = data->data().joints_data().at(i).velocity() * joint_dir_[i];
            joint_tau_(i) = data->data().joints_data().at(i).torque() * joint_dir_[i];
            motor_temperture_(i) = float(data->data().joints_data().at(i).motion_temp());
            driver_temperture_(i) = float(data->data().joints_data().at(i).driver_temp());
            driver_status_[i] = data->data().joints_data().at(i).status_word();
            joint_data_id_[i] = uint16_t(run_cnt_);
        }
        // std::cout<<"pp:"<< data->data().joints_data().at(7).position()<<std::endl;
        // std::cout<<"qq:"<<joint_pos_.transpose()<<std::endl;
        ri_ts_ = GetTimestampMs() / 1000.;
    }
    void HandlerIMU(const drdds::msg::ImuData* data) {
        rpy_ = Vec3f(Deg2Rad(data->data().roll()), Deg2Rad(data->data().pitch()), Deg2Rad(data->data().yaw()));
        acc_ << data->data().acc_x(), data->data().acc_y(), data->data().acc_z();
        omega_body_ << data->data().omega_x(), data->data().omega_y(), data->data().omega_z();
        imu_ts_ = GetTimestampMs();
    }

    // void HandlerHealth(const drdds::msg::ExeHealth* data) {
    //     // 电量
    //     battery_data_[0] = uint8_t(data->data().battery_info().at(0).battery_level());
    // }
};

#endif  // ECAN_HARDWARE_INTERFACE_HPP_
