#ifndef DDS_INTERFACE_HPP_
#define DDS_INTERFACE_HPP_

#include "user_command_interface.h"
#include "custom_types.h"
#include "drdds/core/drdds_core.h"
#include <functional>
#include <memory>
#include <mutex>

using namespace interface;
using namespace types;

class DdsInterface : public UserCommandInterface {
private:
    std::mutex task_mutex_;
    bool accepting_task_ = false;
    std::optional<TaskId> pending_task_id_;
    bool task_running_ = false;
    bool stop_requested_ = false;

    std::unique_ptr<ChannelMotionState> state_sub_;
    std::unique_ptr<ChannelStdMsgInt32> task_sub_;

    void SubmitTask(types::TaskId task_id) {
        std::lock_guard<std::mutex> lock(task_mutex_);
        if (task_id == types::TaskId::kStop) {
            if (task_running_) stop_requested_ = true;
            return;
        }
        if (!accepting_task_ || static_cast<int>(task_id) <= 0) return;
        accepting_task_ = false;
        pending_task_id_ = task_id;
    }

    void HandleState(const drdds::msg::MotionState* message) {
        if (!message) return;
        const auto mode = message->data().state();
        switch (mode) {
            case RobotMotionState::WaitingForStand:
            case RobotMotionState::Reset:
            case RobotMotionState::JointDamping:
            case RobotMotionState::ChunkControl:
            case RobotMotionState::SkillBridge:
                usr_cmd_->target_mode = static_cast<uint8_t>(mode);
                std::cout << "[DDS] target_mode=" << int(usr_cmd_->target_mode) << std::endl;
                break;
            default:
                std::cout << "[DDS] 不支持的状态码=" << int(mode) << std::endl;
                break;
        }
    }

    void HandleTask(const drdds::msg::StdMsgInt32* message) {
        if (!message) return;
        const auto task_id = static_cast<TaskId>(message->value());
        switch (task_id) {
            case TaskId::kStop:
            case TaskId::kVlaTask64:
            case TaskId::kVlaTask65:
            case TaskId::kVlaLongTask:
                SubmitTask(task_id);
                std::cout << "[DDS] task_id=" << int(task_id) << std::endl;
                break;
            default:
                std::cout << "[DDS] 不支持的状态码=" << int(task_id) << std::endl;
                break;
        }
    }

public:
    DdsInterface(RobotName robot_name) : UserCommandInterface(robot_name) {
        std::cout << "Using DDS Command Interface" << std::endl;
    }

    void Start() {
        state_sub_ = std::make_unique<ChannelMotionState>(
            std::bind(&DdsInterface::HandleState, this, std::placeholders::_1), "/ARM_STATE", 0);
        task_sub_ = std::make_unique<ChannelStdMsgInt32>(
            std::bind(&DdsInterface::HandleTask, this, std::placeholders::_1), "/atomic_action_kind", 0);
    }

    void Stop() {
        SetTaskRunning(false);
        SetTaskInputEnabled(false);
        task_sub_.reset();
        state_sub_.reset();
    }

    ~DdsInterface() { Stop(); }

    UserCommand* GetUserCommand() { return usr_cmd_; }

    // 控制线程开关任务入口；关闭时丢弃尚未执行的请求。
    virtual void SetTaskInputEnabled(bool enabled) {
        std::lock_guard<std::mutex> lock(task_mutex_);
        accepting_task_ = enabled;
        if (!enabled) pending_task_id_.reset();
    }

    virtual std::optional<types::TaskId> TakeTaskRequest() {
        std::lock_guard<std::mutex> lock(task_mutex_);
        const auto task_id = pending_task_id_;
        pending_task_id_.reset();
        return task_id;
    }

    // 只在任务执行期间接收中止，避免指令残留到下一次任务。
    virtual void SetTaskRunning(bool running) {
        std::lock_guard<std::mutex> lock(task_mutex_);
        task_running_ = running;
        stop_requested_ = false;
    }

    virtual bool TakeTaskStopRequest() {
        std::lock_guard<std::mutex> lock(task_mutex_);
        const bool requested = stop_requested_;
        stop_requested_ = false;
        return requested;
    }
};

#endif  // DDS_INTERFACE_HPP_
