/**
 * @file m20_navi_flat_policy_runner.hpp
 * @brief m20 navi flat policy runner
 * @author hjt
 * @version 1.0
 * @date 2025-08-05
 * 
 * @copyright Copyright (c) 2025 DeepRobotics
 * 
 */

 #ifndef M20_NAVI_FLAT_POLICY_RUNNER_HPP_
 #define M20_NAVI_FLAT_POLICY_RUNNER_HPP_
 
 #include "policy_runner_base.hpp"
 
 class M20NaviFlatPolicyRunner : public PolicyRunnerBase
 {
 private:
    VecXf kp_, kd_;
    VecXf dof_pos_default_, dof_pos_default_2, dof_pos_lower, dof_pos_upper;
    Vec3f max_cmd_vel_;

    // Model configuration
    const std::string policy_path_; ///< File system path to ONNX policy model

    float action_scale_ = 0.25;
    float wheel_action_scale_ = 10;
    float omega_scale_ = 0.25;
    float dof_vel_scale_ = 0.05;
    float wheel_vel_scale_ = 0.01;
    Vec3f cmd_vel_scale_ = Vec3f(1., 1., 0.25);

    int obs_dim_ = 54, obs_history_num_ = 5, act_dim_ = 16;
    int obs_total_dim_;
    bool first_stop = true;

    VecXf current_observation_, observation_history_, observation_total_;
    VecXf action_, last_action_, action_trans;
    Vec3f vel_;
    VecXf reflect;
    VecXf stop_pos = VecXf::Zero(act_dim_);
    int stop_cnt = 0;
    int run_cnt = 0;

    Ort::SessionOptions session_options_;
    Ort::Session session1_{nullptr};
    Ort::MemoryInfo memory_info_{nullptr};
    Ort::Env env_;
    std::vector<Ort::Value> ort_inputs_;

    const char* input_names_[1] = {"state"};
    const char* output_names_[2] = {"output", "vel"};
 
 public:
    M20NaviFlatPolicyRunner(const std::string& policy_name,
                            const std::string& policy_path)
    : PolicyRunnerBase(policy_name),
      policy_path_(policy_path) {
        obs_total_dim_ = obs_dim_ + obs_dim_*obs_history_num_;

        kp_ = Vec4f(60, 60, 60, 0.).replicate(4, 1);
        kd_ = Vec4f(1.5, 1.5, 1.5, 0.6).replicate(4, 1);

        dof_pos_default_.setZero(12); 
        dof_pos_default_ << 0.0, -0.8, 1.6, 0.0, -0.8, 1.6, 0.0, 0.8, -1.6, 0.0, 0.8, -1.6;
        dof_pos_default_2.setZero(12); 
        dof_pos_default_2 << 0.0, 0.0, 0.0, 0.0, -0.8, -0.8, 0.8, 0.8, 1.6, 1.6, -1.6, -1.6;

        dof_pos_lower.setZero(16);
        dof_pos_lower << -0.436332, -2.2864, -2.81, -79.3, -0.610865, -2.2864, -2.81, -79.3, -0.436332, -2.583, -2.793, -79.3, -0.610865, -2.583, -2.793, -79.3;
        dof_pos_upper.setZero(16);
        dof_pos_upper << 0.610865, 2.583, 2.793, 79.3, 0.436332, 2.583, 2.793, 79.3, 0.610865, 2.2864, 2.81, 79.3, 0.436332, 2.2864, 2.81, 79.3;

        this->SetCmdMaxVel(Vec3f(2.0, 1.0, 1.5));

        // Configure control frequency (20 = 50Hz @ 1kHz update rate)
        decimation_ = 20;

        // Configure ONNX runtime
        session_options_.SetIntraOpNumThreads(4);       // Use 4 threads
        session_options_.SetGraphOptimizationLevel(ORT_ENABLE_ALL); // Enable optimizations

        //初始化设置ONNXRUNTIME的环境
        env_ = Ort::Env(ORT_LOGGING_LEVEL_ERROR, policy_name.data());
        memory_info_ = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);

        try {
            session1_ = Ort::Session(env_, policy_path_.data(), session_options_);
        }
        catch (const std::exception& e) { std::cerr << "error loading policy at " << policy_path_ << "\n" << e.what(); }

        for (int i = 0; i < 10; i++){
            VecXf state_eigen;
            state_eigen.setRandom(obs_total_dim_);
            const std::vector<int64_t> state_shpae = {1, obs_total_dim_};
            auto state_tensor = Ort::Value::CreateTensor<float>(memory_info_, state_eigen.data(),
                                                                state_eigen.size(), state_shpae.data(), state_shpae.size());
            ort_inputs_.clear();
            ort_inputs_.push_back(std::move(state_tensor));

            auto output_tensors = session1_.Run(Ort::RunOptions{ nullptr },
                                            input_names_,
                                            ort_inputs_.data(),
                                            ort_inputs_.size(),
                                            output_names_, 2);

            Eigen::Matrix<float, 12, 1> tVec{output_tensors[0].GetTensorMutableData<float>()};

            if(i==9) std::cout << policy_path_ << " "<< policy_name_ << "policy1 network test success" << std::endl;
        }
    }
 
    ~M20NaviFlatPolicyRunner(){}

    void DisplayPolicyInfo(){
        std::cout << "name : " << policy_name_ << std::endl; 
        std::cout << "path : " << policy_path_ << std::endl;
        std::cout << "dim  : " << obs_dim_ << " " << obs_history_num_ << " " << obs_total_dim_ << " " << act_dim_ << std::endl;
        std::cout << "dof  : " << dof_pos_default_.transpose() << std::endl;
        std::cout << "kp   : " << kp_.transpose() << std::endl;
        std::cout << "kd   : " << kd_.transpose() << std::endl;
        std::cout << "max_v: " << max_cmd_vel_.transpose() << std::endl;
    }
 
    void OnEnter(const RobotBasicState& rbs){
        action_.setZero(act_dim_); 
        last_action_.setZero(act_dim_); 
        action_trans.setZero(act_dim_);

        current_observation_.setZero(obs_dim_);
        observation_history_.setZero(obs_dim_*obs_history_num_);
        observation_total_.setZero(obs_total_dim_); 

        stop_cnt = 0;
        first_stop = true;
        run_cnt = 0;
        cmd_vel_input_.setZero();
    }
 
    RobotAction GetRobotAction(const RobotBasicState& ro, const UserCommand& uc){
        Vec3f user_cmd_vel = Vec3f( uc.forward_vel_scale, 
                                    uc.side_vel_scale, 
                                    uc.turnning_vel_scale);
          
        Vec3f cmd_vel;
        cmd_vel = user_cmd_vel.cwiseProduct(max_cmd_vel_);
        // float height = 0.50 + 0.10 * uc.height_scale;

        VecXf dof_pos = VecXf::Zero(12), dof_vel = VecXf::Zero(12);
        Vec4f wheel_vel = Vec4f::Zero();

        for(int leg=0;leg<4;++leg){
            if(leg < 3){
                dof_pos(4*leg) = ro.joint_pos(leg);
                dof_pos(4*leg+1) = ro.joint_pos(leg+4);
                dof_pos(4*leg+2) = ro.joint_pos(leg+8);
                dof_pos(4*leg+3) = ro.joint_pos(leg+12);

                dof_vel(4*leg) = ro.joint_vel(leg);
                dof_vel(4*leg+1) = ro.joint_vel(leg+4);
                dof_vel(4*leg+2) = ro.joint_vel(leg+8);
                dof_vel(4*leg+3) = ro.joint_vel(leg+12);
            }
            wheel_vel(leg) = ro.joint_vel(4*leg+3);
        }

        current_observation_.setZero(obs_dim_);
        Vec3f project_gravity = ro.base_rot_mat.transpose() * Vec3f(0., 0., -1);

        current_observation_ << omega_scale_*ro.base_omega,
                                project_gravity,
                                cmd_vel.cwiseProduct(cmd_vel_scale_),
                                0.4,
                                dof_pos - dof_pos_default_2,
                                dof_vel_scale_*dof_vel,
                                wheel_vel_scale_*wheel_vel,
                                last_action_; // 0.56
                            
        VecXf obs_history_record = observation_history_.segment(obs_dim_, (obs_history_num_-1)*obs_dim_).eval();
        observation_history_.segment(0, (obs_history_num_-1)*obs_dim_) = obs_history_record;
        observation_history_.segment((obs_history_num_-1)*obs_dim_, obs_dim_) = current_observation_;

        observation_total_.segment(0, obs_dim_) = current_observation_;
        observation_total_.segment(obs_dim_, obs_dim_*obs_history_num_) = observation_history_;
    
        const std::vector<int64_t> state_shape = {1, obs_total_dim_};
        auto state_tensor = Ort::Value::CreateTensor<float>(memory_info_, observation_total_.data(),
                                                            observation_total_.size(), state_shape.data(), state_shape.size());
        ort_inputs_.clear();
        ort_inputs_.push_back(std::move(state_tensor));

        auto output_tensors = session1_.Run(Ort::RunOptions{ nullptr },
                                        input_names_,
                                        ort_inputs_.data(),
                                        ort_inputs_.size(),
                                        output_names_, 2);

        action_ = Eigen::Map<VecXf>(output_tensors[0].GetTensorMutableData<float>(), act_dim_);
        vel_ = Eigen::Map<Vec3f>(output_tensors[1].GetTensorMutableData<float>(), 3);

        for(int i=0; i < act_dim_; i++){
            LimitNumber(action_(i), -100, 100);
        }

        last_action_ = action_;

        for(int i=0; i < 4; i++){
            action_trans(i) = action_(4*i);
            action_trans(i+4) = action_(4*i+1);
            action_trans(i+8) = action_(4*i+2);
            action_trans(i+12) = action_(4*i+3);
        }

        RobotAction ra;
        ra.goal_joint_pos = VecXf::Zero(act_dim_);
        ra.goal_joint_vel = VecXf::Zero(act_dim_);
        ra.tau_ff = VecXf::Zero(act_dim_);
        ra.kp = kp_;
        ra.kd = kd_;
        static bool stop_flag = false;
        for(int i=0;i<4;++i){
            ra.goal_joint_pos.segment(4*i, 3) = (action_scale_ * action_trans.segment(4*i, 3) + dof_pos_default_.segment(3*i, 3));
            ra.goal_joint_vel(4*i+3) = (wheel_action_scale_ * action_trans(4*i+3));

            LimitNumber(ra.goal_joint_pos(4*i), 1.25*dof_pos_lower(4*i)-0.25*dof_pos_upper(4*i), 1.25*dof_pos_upper(4*i)-0.25*dof_pos_lower(4*i));
            LimitNumber(ra.goal_joint_pos(4*i+1), dof_pos_lower(4*i+1), dof_pos_upper(4*i+1));
            LimitNumber(ra.goal_joint_pos(4*i+2), dof_pos_lower(4*i+2), dof_pos_upper(4*i+2)); 
            LimitNumber(ra.goal_joint_vel(4*i+3), dof_pos_lower(4*i+3), dof_pos_upper(4*i+3));
        }
        
        run_cnt++;
        // if(uc.last_target_gait == uint8_t(RobotGaitType::BackKnee)){
        if(run_cnt < 15){
            for (int i = 0; i < 4; ++i){
                ra.kp.segment(4*i,3) = 0.3 * kp_.segment(4*i,3);
                ra.kd.segment(4*i,3) = 3 * kd_.segment(4*i,3);
                ra.kd(4*i+3) = 2.0 * ra.kd(4*i+3);
            }
        }
        // }
        if(run_cnt > 100){
            run_cnt = 50;
        }

        return ra;
    }

        /**
     * @brief Set maximum allowed command velocities
     * @param vel Maximum velocities [x, y, yaw]
     */
    void SetCmdMaxVel(const Vec3f& vel) {
        for (int i = 0; i < 3; ++i) {
            if (vel(i) < 0) {
                std::cerr << policy_name_ << " invalid velocity at axis " 
                          << i << ": " << vel(i) << std::endl;
            }
        }
        max_cmd_vel_ = vel;
    }
 };
 
 #endif