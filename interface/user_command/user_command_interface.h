#ifndef _USER_COMMAND_INTERFACE_H_
#define _USER_COMMAND_INTERFACE_H_

#include "common_types.h"
#include "custom_types.h"
#include "motion_state_feedback.hpp"
#include <optional>

namespace interface {

class UserCommandInterface {
public:
    MotionStateFeedback* msfb_;
    types::RobotName robot_name_;
    types::UserCommand* usr_cmd_;

    UserCommandInterface(types::RobotName robot_name = types::RobotName::Lite3) {
        robot_name_ = robot_name;
        usr_cmd_ = new types::UserCommand();
        std::memset(usr_cmd_, 0, sizeof(types::UserCommand));
    }

    virtual ~UserCommandInterface() { delete usr_cmd_; }

    /**
     * @brief start the thread to process user command
     */
    virtual void Start() = 0;

    /**
     * @brief stop the thread
     */
    virtual void Stop() = 0;

    /**
     * @brief return your user command
     * @return UserCommand ptr
     */
    virtual types::UserCommand* GetUserCommand() = 0;

    /**
     * @brief set the motion state feedback
     * @param  msfb motion state feedback
     */
    virtual void SetMotionStateFeedback(MotionStateFeedback* msfb) { msfb_ = msfb; }

    // 默认无外部任务输入，DDS 子类提供任务交接实现。
    virtual void SetTaskInputEnabled(bool) {}
    virtual std::optional<types::TaskId> TakeTaskRequest() { return std::nullopt; }
    virtual void SetTaskRunning(bool) {}
    virtual bool TakeTaskStopRequest() { return false; }

};
};  // namespace interface

#endif  // _USER_COMMAND_INTERFACE_H_
