#pragma once
#include "vla_data.h"
#include "common_types.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

namespace manipulator {
struct VlaChunkConfig {
    double step_s = 1.0 / 15.0;             // 策略步长。
    double max_age_s = 1.2;                 // 接收后在邮箱中的最大等待时间。
    double starvation_timeout_s = 15.0;     // 无当前动作时，距最近成功合并的超时阈值。
    // 当前步起最多保留 tail_steps 个目标，剩余不超过 lead_steps 时请求补充。
    int tail_steps = 32, lead_steps = 16, commit_steps = 3, blend_steps = 2;
    int startup_steps = 4;
    float max_start_error = 0.60f, max_action_step = 0.35f;
};
struct VlaExecutionResult {
    bool has_action = false;
    bool timed_out = false;
    // 本周期当前会话的响应与合并结果。
    bool chunk_received = false;
    bool chunk_accepted = false;
    bool fatal_error = false;
    std::string error;
    VlaAction action = VlaAction::Zero();
};

class VlaChunkExecutor {
private:
    types::VecXf lower_, upper_;
    VlaAction start_ = VlaAction::Zero();   // 首个有效 chunk 到达时的实测动作。
    VlaChunkConfig config_;
    std::map<int64_t, VlaAction> actions_;  // 策略步序号到目标动作的时间轴。
    uint64_t session_ = 0, last_request_ = 0;
    int64_t tick_ = 0, startup_tick_ = 0;   // 当前策略步、启动平滑的起始步。
    // 当前步起始时间、上次推进时间、最近成功合并时间，均为控制接口时间。
    double origin_ = 0, last_now_ = 0, last_progress_ = 0;
    bool started_ = false, timed_out_ = false;
    std::string error_;
public:
    VlaChunkExecutor(const types::VecXf& lower, const types::VecXf& upper, double step_timeout_s = 15.0)
        : lower_(lower), upper_(upper) {
        config_.starvation_timeout_s = step_timeout_s;
        if (lower.size() != 7 || upper.size() != 7 || !lower.allFinite() || !upper.allFinite() ||
            (lower.array() >= upper.array()).any())
            throw std::invalid_argument("VLA 关节限位配置无效");
    }
    void ResetPlan(uint64_t id, double now, const VlaAction& measured) {
        // 新会话不沿用旧动作；夹爪 measured[6] 应已归一化为 1 开、0 关。
        ClearPlan();
        if (!id || !std::isfinite(now)) 
            throw std::invalid_argument("VLA 会话参数无效");
        if (!measured.allFinite()) 
            throw std::invalid_argument("VLA 实测关节数据无效");
        session_ = id;
        origin_ = last_now_ = last_progress_ = now;
        start_ = measured;
    }
    void ClearPlan() {
        session_ = last_request_ = 0;
        tick_ = 0;
        actions_.clear();
        started_ = false;
        timed_out_ = false;
        error_.clear();
    }
    // 先推进旧计划，再合并新结果并计算本周期的插值目标。
    VlaExecutionResult Update(double now, const VlaAction& measured, const std::optional<VlaChunk>& chunk) {
        auto result = Advance(now);
        if (!chunk || !session_ || chunk->session_id != session_) return result;

        if (!chunk->error.empty() && chunk->fatal_error) {
            result.fatal_error = true;
            result.error = chunk->error;
        } else if (MergeChunk(*chunk, now, measured)) {
            // 同一时刻重算新计划的目标，不代表再执行一个策略步。
            result = Advance(now);
            result.chunk_accepted = true;
        } else {
            result.error = error_;
            if (!chunk->error.empty()) result.error += ": " + chunk->error;
        }
        result.chunk_received = true;  // 收到当前会话响应，不等于合并成功。
        return result;
    }
    bool NeedsChunk() const { return session_ && !timed_out_ && actions_.size() <= size_t(config_.lead_steps); }
    double StepSeconds() const { return config_.step_s; }
    int64_t CurrentTick() const { return tick_; }
    size_t FutureActionCount() const { return actions_.size(); }  // 包含当前步。
private:
    bool MergeChunk(const VlaChunk& chunk, double now, const VlaAction& measured) {
        error_.clear();
        auto reject = [this, &chunk](const std::string& reason) {
                        error_ = reason + " 请求号=" + std::to_string(chunk.request_id) +
                            " 观测步=" + std::to_string(chunk.obs_control_tick) + " 当前步=" + std::to_string(tick_);
                        return false; 
                    };
        // 过滤旧会话、重复请求和错误响应，拒绝时不覆盖已有动作。
        if (!session_ || chunk.session_id != session_) 
            return reject("会话不匹配：收到=" + std::to_string(chunk.session_id) + " 期望=" + std::to_string(session_));
        if (!chunk.request_id || chunk.request_id <= last_request_) 
            return reject("请求已过期或重复：上次请求号=" + std::to_string(last_request_));
        if (timed_out_) 
            return reject("会话已超时");
        if (!chunk.error.empty()) 
            return reject("观测或收发异常");
        // 邮箱年龄使用单调时钟，不与控制接口时间混算。
        const double age_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - chunk.received_at).count();
        if (!std::isfinite(now) || age_s < 0 || age_s > config_.max_age_s)
            return reject("chunk 已过期：等待时长(秒)=" + std::to_string(age_s) + " 阈值(秒)=" + std::to_string(config_.max_age_s) +
                          " 当前时间(秒)=" + std::to_string(now));
        if (chunk.obs_control_tick < 0 || chunk.obs_control_tick > tick_ || chunk.actions.empty() || chunk.actions.size() > 4096) 
            return reject("chunk 行数或控制步无效：行数=" + std::to_string(chunk.actions.size()));

        // row 对应 obs_control_tick + row；丢掉推理等待期间已执行的部分。
        const int64_t end = tick_ + config_.tail_steps - 1;
        const auto first = static_cast<size_t>(tick_ - chunk.obs_control_tick);
        if (first >= chunk.actions.size()) 
            return reject("chunk 已全部过期：行数=" + std::to_string(chunk.actions.size()) + " 首个可用行=" + std::to_string(first));

        // 仅采用当前窗口内的动作；全部校验通过后才修改时间轴。
        const auto last = std::min(chunk.actions.size() - 1, static_cast<size_t>(end - chunk.obs_control_tick));
        for (size_t row = first; row <= last; ++row) {
            const auto& q = chunk.actions[row];
            for (size_t j = 0; j < 7; ++j) {
                if (!std::isfinite(q[j]) ||
                    (j < 6 ? (q[j] < lower_[j] || q[j] > upper_[j]) : (q[j] < 0.f || q[j] > 1.f)))
                    return reject("目标无效或越界：行=" + std::to_string(row) + " J" + std::to_string(j + 1) +
                                  " 值=" + std::to_string(q[j]) + " 范围=[" +
                                  std::to_string(j < 6 ? lower_[j] : 0.f) + "," +
                                  std::to_string(j < 6 ? upper_[j] : 1.f) + "]");
                // 前六关节检查首个目标与实测位置的偏差，以及相邻目标跳变。
                if (j < 6 && (!std::isfinite(measured[j]) ||
                    (row == first && std::abs(q[j] - measured[j]) > config_.max_start_error)))
                    return reject("起始位置偏差过大：行=" + std::to_string(row) + " J" + std::to_string(j + 1) +
                                  " 目标=" + std::to_string(q[j]) + " 实测=" + std::to_string(measured[j]) +
                                  " 阈值(弧度)=" + std::to_string(config_.max_start_error));
                if (j < 6 && row > first &&
                    std::abs(q[j] - chunk.actions[row - 1][j]) > config_.max_action_step)
                    return reject("相邻动作跳变过大：行=" + std::to_string(row) + " J" + std::to_string(j + 1) +
                                  " 变化量(弧度)=" + std::to_string(std::abs(q[j] - chunk.actions[row - 1][j])) +
                                  " 阈值(弧度)=" + std::to_string(config_.max_action_step));
            }
        }
        const bool empty = actions_.empty();
        for (size_t row = first; row <= last; ++row) {
            const int64_t target_tick = chunk.obs_control_tick + static_cast<int64_t>(row);
            auto q = chunk.actions[row];
            auto existing = actions_.find(target_tick);
            if (existing != actions_.end()) {
                // 保留当前步及后续 commit_steps 个已有目标，避免临近执行时突变。
                if (target_tick <= tick_ + config_.commit_steps) continue;
                // 紧接保留区的 blend_steps 步混合新旧目标，再往后采用新目标。
                if (target_tick <= tick_ + config_.commit_steps + config_.blend_steps) {
                    float alpha = float(target_tick - tick_ - config_.commit_steps) / float(config_.blend_steps + 1);
                    alpha = alpha * alpha * (3.f - 2.f * alpha);
                    q = existing->second * (1.f - alpha) + q * alpha;
                }
            }
            actions_[target_tick] = q;  // 新 chunk 未覆盖的旧尾部不主动删除。
        }
        if (empty) origin_ = now;  // 断粮期间不累计策略时间
        // 每次会话只初始化一次启动平滑，不因后续 chunk 到达而重置。
        if (!started_) { 
            start_ = measured; 
            startup_tick_ = tick_; 
            started_ = true; 
        }
        last_request_ = chunk.request_id;
        last_progress_ = now;
        return true;
    }
    // 按时间推进并插值
    VlaExecutionResult Advance(double now) {
        VlaExecutionResult result;
        if (!session_) return result;
        if (!std::isfinite(now) || now < last_now_) {
            timed_out_ = true;
            error_ = "控制时间无效或回退：当前时间(秒)=" + std::to_string(now) + " 上次时间(秒)=" + std::to_string(last_now_);
        }
        if (timed_out_) { result.timed_out = true; result.error = error_; return result; }
        last_now_ = now;
        if (actions_.count(tick_)) {
            // 不跨越未收到的动作，长间隔时也不跳过队列空洞。
            while (now - origin_ + 1e-10 >= config_.step_s && actions_.count(tick_)) {
                actions_.erase(tick_++);
                origin_ += config_.step_s;
            }
        }
        const auto current = actions_.find(tick_);
        if (current == actions_.end()) {
            // 缺动作时冻结策略时间；超时从最近成功合并计起，并非从断粮时计起。
            origin_ = now;
            timed_out_ = now - last_progress_ >= config_.starvation_timeout_s;
            result.timed_out = timed_out_;
            if (timed_out_) {
                error_ = "等待动作 chunk 超时：未更新时长(秒)=" + std::to_string(now - last_progress_) +
                    " 阈值(秒)=" + std::to_string(config_.starvation_timeout_s) + " 当前步=" + std::to_string(tick_);
                result.error = error_;
            }
            return result;
        }
        auto next = actions_.find(tick_ + 1);
        if (next == actions_.end()) next = current;  // 没有下一步时保持当前目标。
        // alpha 表示本策略步已过去的比例，供相邻目标之间的线性插值使用。
        const float alpha = std::clamp(float((now - origin_) / config_.step_s), 0.f, 1.f);
        // 前 startup_steps 个策略步从实测起点平滑进入轨迹。
        const float startup = std::clamp(float(tick_ - startup_tick_ + alpha) / config_.startup_steps, 0.f, 1.f);
        const float blend = startup * startup * (3.f - 2.f * startup);
        const VlaAction q = current->second * (1.f - alpha) + next->second * alpha;
        result.action = start_ * (1.f - blend) + q * blend;
        result.has_action = true;
        return result;
    }
};
}  // namespace manipulator
