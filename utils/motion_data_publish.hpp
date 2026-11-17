/**
 * @file motion_data_publish.hpp
 * @brief
 * @author huangtaotao
 * @version 1.0
 * @date 2024-12-23
 *
 * @copyright Copyright (c) 2024  DeepRobotics
 *
 */

#ifndef MOTION_DATA_PUBLISH_HPP_
#define MOTION_DATA_PUBLISH_HPP_

#include "common_types.h"
#include "motion_state_feedback.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"
#include "drdds/core/drdds_core.h"
#include "safe_controller.h"

class MotionDataPublish {
 private:
  std::thread publish_thread_;
  MotionStateFeedback* msfb_;
  std::shared_ptr<interface::RobotInterface> ri_ptr_;
  std::shared_ptr<interface::UserCommandInterface> uc_ptr_;
  std::shared_ptr<SafeController> sc_ptr_;
  bool start_thread_flag_ = false;
  int run_cnt_;

  // int sockfd_;
  // sockaddr_in remote_addr_;
  // const int remote_port_ = 43897;
  // const std::string remote_ip_ = "127.0.0.1";
 protected:
  ChannelMotionStatus* motion_data_pub;

 public:
  MotionDataPublish(/* args */) { motion_data_pub = new ChannelMotionStatus("/MOTION_STATUS", 0); }
  ~MotionDataPublish() {}

  void SetMotionStateFeedbackSource(MotionStateFeedback* msfb) { msfb_ = msfb; }

  void SetRobotInterfaceSource(std::shared_ptr<interface::RobotInterface> ri_ptr) { ri_ptr_ = ri_ptr; }

  void SetUserCommandInfaceSource(std::shared_ptr<interface::UserCommandInterface> uc_ptr) { uc_ptr_ = uc_ptr; }

  void SetSafeControllerSource(std::shared_ptr<SafeController> sc_ptr) { sc_ptr_ = sc_ptr; }

  void Start() {
    start_thread_flag_ = true;
    publish_thread_ = std::thread(std::bind(&MotionDataPublish::Run, this));
  }

  char* WrapperMotionData() {
    char* buffer = new char[4];
    uint32_t state = msfb_->GetCurrentState();

    memcpy(buffer, &state, sizeof(uint32_t));
    return buffer;
  }

  void PubMotionData() {
    // motion_data_pub->data_->data().max_forward_vel() = 1.0;
    // motion_data_pub->data_->data().max_backward_vel() = 1.0;
    // motion_data_pub->data_->data().actual_charge_signal() = 1;
    // // MotionActionValue
    // motion_data_pub->data_->data().action_state().action() = 1;
    // motion_data_pub->data_->data().action_state().subaction() = 1;
    // motion_data_pub->data_->data().action_state().value() = 1;

    // motion_data_pub->data_->data().motion_state().state() = msfb_->GetCurrentState();

    /*
    uint32_t imu_num_error : 1;
    uint32_t imu_update_overtime: 1;
    uint32_t heatbeat_overtime : 1;
    uint32_t driver_error: 1; //???
    uint32_t motor_heat_warn : 1;
    uint32_t joint_num_error : 1;
    uint32_t joint_update_error : 1;
    uint32_t battery_low_warn : 1;
    uint32_t battery_heat_warn : 1;//???
    uint32_t cpu_heat_warn : 1;//???
    uint32_t cpu_freq_warn : 1;//???
    uint32_t driver_heat_warn : 1;//???
     */

    // motion_data_pub->data_->data().gait_state().gait() = msfb_->GetCurrentGait();
    // motion_data_pub->data_->data().motion_state().state() = msfb_->GetCurrentState();
    // motion_data_pub->data_->data().vel_x() = msfb_->GetCurrentVelX();
    // motion_data_pub->data_->data().vel_y() = msfb_->GetCurrentVelY();
    // motion_data_pub->data_->data().height() = 0.47;
    // uint32_t error_code = sc_ptr_->GetErrorCode();
    // uint16_t index = 0;
    // for (char ch : std::to_string(error_code)) {
    //     index++;
    //     if(ch == '1'){
    //         if(index == 1 || index == 2){
    //             motion_data_pub->data_->data().fault_status().imu_error() = true;
    //         }else if(index == 3){
    //             std::cout << "heatbeat_overtime none!!!" << std::endl;
    //         }else if(index == 4){
    //             motion_data_pub->data_->data().fault_status().driver_error() = true;
    //         }else if(index == 5){
    //             motion_data_pub->data_->data().fault_status().motor_heat_warn() = true;
    //         }else if(index == 6 || index == 7){
    //             std::cout << "joint_num_error, joint_update_error none!!!" << std::endl;
    //         }else if(index == 8){
    //             motion_data_pub->data_->data().fault_status().battery_low_warn() = true;
    //         }else if(index == 9){
    //             motion_data_pub->data_->data().fault_status().battery_heat_warn() = true;
    //         }else if(index == 10){
    //             motion_data_pub->data_->data().fault_status().cpu_heat_warn() = true;
    //         }else if(index == 11){
    //             motion_data_pub->data_->data().fault_status().cpu_freq_warn() = true;
    //         }else if(index == 12){
    //             motion_data_pub->data_->data().fault_status().driver_heat_warn() = true;
    //         }
    //     }
    // }
    // std::to_string(error_code)
    // MotionParamSetValue
    // motion_data_pub->data_->data().motion_param_set().operating_mode() = 1;

    // motion_data_pub->data_->data().motion_param_set().load_config().is_enable() = 1;
    // motion_data_pub->data_->data().motion_param_set().load_config().load() = 1;
    // motion_data_pub->data_->data().motion_param_set().load_config().x() = 1;
    // motion_data_pub->data_->data().motion_param_set().load_config().y() = 1;
    // motion_data_pub->data_->data().motion_param_set().load_config().z() = 1;

    // motion_data_pub->data_->data().motion_param_set().charge_signal() = 1;
    // motion_data_pub->data_->data().motion_param_set().creeping_mode() = 1;
    // motion_data_pub->data_->data().motion_param_set().spread_leg() = 1;
    // FaultStatusValue
    // motion_data_pub->data_->data().fault_status().imu_error() = false;
    // motion_data_pub->data_->data().fault_status().wifi_error() = false;
    // motion_data_pub->data_->data().fault_status().driver_heat_warn() = false;
    // motion_data_pub->data_->data().fault_status().driver_error() = false;
    // motion_data_pub->data_->data().fault_status().motor_heat_warn() = false;
    // motion_data_pub->data_->data().fault_status().battery_low_warn() = false;
    // motion_data_pub->data_->data().fault_status().battery_heat_warn() = false;
    // motion_data_pub->data_->data().fault_status().gpio_error() = false;
    // motion_data_pub->data_->data().fault_status().cpu_heat_warn() = false;
    // motion_data_pub->data_->data().fault_status().cpu_freq_warn() = false;
    // AppStatusValue
    // motion_data_pub->data_->data().status().code() = 1;
    // motion_data_pub->data_->data().status().info() = "1";
    // motion_data_pub->data_->data().status().suggest() = "1";

    motion_data_pub->Write();
  }

  void Run() {
    int tfd;  //定时器描述符
    int efd;  // epoll描述符
    int fds;
    uint64_t value;
    struct epoll_event ev, *evptr;
    struct itimerspec time_intv;  //用来存储时间

    tfd = timerfd_create(CLOCK_MONOTONIC, 0);  //创建定时器
    if (tfd == -1) return;

    // it_value表示定时器第一次到期的时间
    time_intv.it_value.tv_sec = 1.;
    time_intv.it_value.tv_nsec = 0;
    // it_interval定义了定时器的周期(5Hz, 0.2s触发一次)
    time_intv.it_interval.tv_sec = 0;
    time_intv.it_interval.tv_nsec = 200 * 1000 * 1000;  // 200ms执行一次

    timerfd_settime(tfd, 0, &time_intv, NULL);  //启动定时器

    efd = epoll_create1(0);  //创建epoll实例
    if (efd == -1) close(tfd);

    evptr = (struct epoll_event*)calloc(1, sizeof(struct epoll_event));
    if (evptr == NULL) {
      close(tfd);
      close(efd);
    }

    ev.data.fd = tfd;
    ev.events = EPOLLIN;                      //监听定时器读事件，当定时器超时时，定时器描述符可读。
    epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev);  //添加到epoll监听队列中
    while (start_thread_flag_) {
      fds = epoll_wait(efd, evptr, 1, -1);  //阻塞监听，直到有事件发生
      if (evptr[0].events & EPOLLIN) {
        int ret = read(evptr->data.fd, &value, sizeof(uint64_t));
        if (ret == -1) {
          continue;
        } else {
        }
      }
      run_cnt_++;
      PubMotionData();

      // uint32_t state = msfb_->GetCurrentState();
      // std::cout << "state: " << state << std::endl;
      // int nbytes = sendto(sockfd_, WrapperMotionData(), 4, 0,
      //                     (struct sockaddr*)&remote_addr_, sizeof(remote_addr_));
      // if(nbytes < 0){
      //     std::cerr << "Error: Could not send message" << std::endl;
      // }
    }
  }
};

#endif