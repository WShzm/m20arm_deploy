// WebSocket 结构参考 full_body_inference。
#include "vla_websocket_client.hpp"
#include "vla_observation.hpp"
#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <iostream>
#include <mutex>
#include <thread>
#include <utility>

namespace manipulator {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace websocket = beast::websocket;
using tcp = net::ip::tcp;

namespace {
class VlaChunkMailbox {
public:
    void OpenSession(uint64_t id) {
        std::lock_guard<std::mutex> lock(mutex_);
        session_ = id;
        latest_.reset();
        request_.reset();
        last_request_ = 0;
    }
    void CloseSession() { OpenSession(0); }
    bool PublishChunk(VlaChunk chunk) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!session_ || chunk.session_id != session_ || !chunk.request_id ||
            chunk.request_id <= last_request_ || (chunk.actions.empty() && chunk.error.empty()) ||
            chunk.actions.size() > 4096) return false;
        last_request_ = chunk.request_id;
        latest_ = std::move(chunk);
        return true;
    }
    std::optional<VlaChunk> TakeChunk() {
        std::lock_guard<std::mutex> lock(mutex_);
        auto result = std::move(latest_);
        latest_.reset();
        return result;
    }
    void SubmitRequest(VlaChunkRequest request) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (session_ && request.session_id == session_) request_ = request;
    }
    std::optional<VlaChunkRequest> TakeRequest() {
        std::lock_guard<std::mutex> lock(mutex_);
        auto result = request_;
        request_.reset();
        return result;
    }
private:
    std::mutex mutex_;
    uint64_t session_ = 0, last_request_ = 0;
    std::optional<VlaChunk> latest_;
    std::optional<VlaChunkRequest> request_;
};
}  // namespace

class VlaWebSocketClient::Impl {
public:
    Impl(VlaClientConfig config, VlaObservationConfig observation_config, VlaObservationSources sources)
        : config_(std::move(config)), observation_(std::move(observation_config), std::move(sources)) {
        if (!config_.port || config_.request_timeout_ms <= 0 ||
            !std::isfinite(config_.max_observation_age_s) || config_.max_observation_age_s <= 0)
            throw std::invalid_argument("VLA 客户端配置无效");
        address_ = net::ip::make_address(config_.host);
        thread_ = std::thread(&Impl::Loop, this);
    }
    ~Impl() {
        running_ = false;
        wake_.notify_all();
        if (thread_.joinable()) thread_.join();
    }
    void Open(uint64_t id) {
        mailbox_.OpenSession(id);
        session_ = id;
        wake_.notify_all();
    }
    void Close() {
        session_ = 0;
        mailbox_.CloseSession();
        wake_.notify_all();
    }
    void Submit(VlaChunkRequest request) {
        mailbox_.SubmitRequest(std::move(request));
        wake_.notify_all();
    }
    std::optional<VlaChunk> Take() { return mailbox_.TakeChunk(); }
private:
    bool Current(uint64_t id) const { return running_ && session_.load() == id; }
    void Disconnect() {
        if (socket_) {
            boost::system::error_code ignored;
            beast::get_lowest_layer(*socket_).socket().cancel(ignored);
            beast::get_lowest_layer(*socket_).socket().close(ignored);
            socket_.reset();
        }
        connected_session_ = 0;
    }
    // 异步 I/O 只在工作线程推进，控制线程仅更新取消标记。
    template<class Start>
    void RunOperation(Start start, uint64_t id) {
        boost::system::error_code error;
        bool done = false, cancelled = false;
        io_.restart();
        start([&](boost::system::error_code result) { error = result; done = true; });
        while (!done) {
            if (!cancelled && (!Current(id) || std::chrono::steady_clock::now() >= deadline_)) {
                cancelled = true;
                boost::system::error_code ignored;
                beast::get_lowest_layer(*socket_).socket().cancel(ignored);
                beast::get_lowest_layer(*socket_).socket().close(ignored);
            }
            io_.run_for(std::chrono::milliseconds(20));
            io_.restart();
        }
        if (cancelled) throw std::runtime_error("VLA 请求已取消或超时");
        if (error) throw std::runtime_error("VLA WebSocket 通信异常：" + error.message());
    }
    std::vector<uint8_t> Read(uint64_t id) {
        beast::flat_buffer buffer;
        RunOperation([&](auto done) {
            socket_->async_read(buffer, [done](auto error, size_t) { done(error); });
        }, id);
        std::vector<uint8_t> payload(buffer.size());
        net::buffer_copy(net::buffer(payload), buffer.data());
        if (socket_->got_text())
            throw std::runtime_error("VLA 服务端错误：" + std::string(payload.begin(), payload.end()));
        return payload;
    }
    void Connect(uint64_t id, int action_code) {
        Disconnect();
        socket_ = std::make_unique<websocket::stream<beast::tcp_stream>>(io_);
        socket_->read_message_max(8 * 1024 * 1024);
        socket_->binary(true);
        RunOperation([&](auto done) {
            beast::get_lowest_layer(*socket_).async_connect(tcp::endpoint(address_, config_.port), done);
        }, id);
        const auto host_header = config_.host + ":" + std::to_string(config_.port);
        RunOperation([&](auto done) {
            socket_->async_handshake(host_header, "/", done);
        }, id);
        const auto metadata = Read(id);
        try {
            server_ = DecodeVlaMetadata(metadata, action_code,
                action_code == config_.action_code ? config_.prompt : std::string{});
        } catch (const VlaProtocolError&) {
            throw;
        } catch (const std::exception& error) {
            throw VlaProtocolError(std::string("服务端元数据无效：") + error.what());
        }
        connected_session_ = id;
        std::cout << "[VLA WS] connected " << config_.host << ':' << config_.port
                  << " horizon=" << server_.action_horizon
                  << " invert_gripper=" << server_.invert_action_gripper << std::endl;
    }
    void Loop() {
        uint64_t request_id = 0;
        while (running_) {
            auto request = mailbox_.TakeRequest();
            if (!request) {
                if (socket_ && !Current(connected_session_)) Disconnect();
                std::unique_lock<std::mutex> lock(wait_mutex_);
                wake_.wait_for(lock, std::chrono::milliseconds(20));
                continue;
            }
            const auto id = request->session_id;
            if (!Current(id)) continue;
            VlaChunk result;
            result.session_id = id;
            result.request_id = ++request_id;
            result.obs_control_tick = request->control_tick;
            deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.request_timeout_ms);
            try {
                if (!socket_ || connected_session_ != id)
                    Connect(id, request->action_code ? request->action_code : config_.action_code);
                auto observation = observation_.BuildObservation(*request);
                observation.prompt = server_.prompt;
                observation.control_tick = request->control_tick;
                const auto bytes = EncodeVlaObservation(observation);
                RunOperation([&](auto done) {
                    socket_->async_write(net::buffer(bytes), [done](auto error, size_t) { done(error); });
                }, id);
                const auto response = Read(id);
                result.received_at = std::chrono::steady_clock::now();
                result.roundtrip_ms = std::chrono::duration<double, std::milli>(
                    result.received_at - request->sampled_at).count();
                const double age = std::chrono::duration<double>(
                    result.received_at - request->sampled_at).count();
                if (!std::isfinite(age) || age < 0 || age > config_.max_observation_age_s)
                    throw std::runtime_error("VLA 观测已过期：年龄(秒)=" + std::to_string(age) +
                        " 阈值(秒)=" + std::to_string(config_.max_observation_age_s));
                auto decoded = DecodeVlaActions(response, server_);
                result.actions = std::move(decoded.actions);
                result.server_infer_ms = decoded.server_infer_ms;
            } catch (const VlaObservationUnavailable& error) {
                result.error = error.what();
            } catch (const VlaProtocolError& error) {
                result.error = error.what();
                result.fatal_error = true;
                Disconnect();
            } catch (const std::exception& error) {
                result.error = error.what();
                Disconnect();
            }
            if (result.received_at == std::chrono::steady_clock::time_point{}) {
                result.received_at = std::chrono::steady_clock::now();
                result.roundtrip_ms = std::chrono::duration<double, std::milli>(
                    result.received_at - request->sampled_at).count();
            }
            const bool failed = !result.error.empty();
            if (Current(id)) mailbox_.PublishChunk(std::move(result));
            if (failed) {
                std::unique_lock<std::mutex> lock(wait_mutex_);
                wake_.wait_for(lock, std::chrono::milliseconds(200));
            }
        }
        Disconnect();
    }
    VlaClientConfig config_;
    VlaObservationAssembler observation_;
    VlaChunkMailbox mailbox_;
    std::atomic<bool> running_{true};
    std::atomic<uint64_t> session_{0};
    net::ip::address address_;
    net::io_context io_;
    std::unique_ptr<websocket::stream<beast::tcp_stream>> socket_;
    VlaServerInfo server_;
    uint64_t connected_session_ = 0;
    std::chrono::steady_clock::time_point deadline_;
    std::mutex wait_mutex_;
    std::condition_variable wake_;
    std::thread thread_;
};

VlaWebSocketClient::VlaWebSocketClient(VlaClientConfig config, VlaObservationConfig observation_config,
                                     VlaObservationSources sources)
    : impl_(std::make_unique<Impl>(std::move(config), std::move(observation_config), std::move(sources))) {}
VlaWebSocketClient::~VlaWebSocketClient() = default;
void VlaWebSocketClient::OpenSession(uint64_t id) { impl_->Open(id); }
void VlaWebSocketClient::CloseSession() { impl_->Close(); }
std::optional<VlaChunk> VlaWebSocketClient::TakeChunk() { return impl_->Take(); }
void VlaWebSocketClient::SubmitRequest(VlaChunkRequest request) { impl_->Submit(std::move(request)); }
}  // namespace manipulator
