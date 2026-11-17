#pragma once

#include <vector>
#include <cassert>
#include <numeric>
#include <cmath>
#include <iostream>

class WeightedMovingFilter {
public:
    WeightedMovingFilter(const std::vector<double>& weights, int data_size = 14)
        : window_size_(weights.size()),
          weights_(weights),
          data_size_(data_size),
          filtered_data_(data_size, 0.0) {

    }

    void reset(const std::vector<double>& init_data) {
        data_queue_.clear();
        for (size_t i = 0; i < window_size_; ++i) {
            data_queue_.push_back(init_data);
        }
        filtered_data_ = init_data;
    }

    void addData(const std::vector<double>& new_data) {
        if (data_queue_.size() >= window_size_) {
            data_queue_.erase(data_queue_.begin());
        }

        data_queue_.push_back(new_data);
        filtered_data_ = applyFilter();
    }

    std::vector<double>& filteredData() {
        return filtered_data_;
    }

private:
    int window_size_;
    std::vector<double> weights_;
    int data_size_;
    std::vector<std::vector<double>> data_queue_;
    std::vector<double> filtered_data_;

    double convolveLast(const std::vector<double>& signal)
    {
        double sum = 0.0;
        int offset = signal.size() - weights_.size();
        for (size_t i = 0; i < weights_.size(); ++i) {
            sum += signal[offset + i] * weights_[i];
        }
        return sum;
    }

    std::vector<double> applyFilter() {
        if (data_queue_.size() < window_size_) {
            return data_queue_.back();
        }
        std::vector<double> output(data_size_, 0.0);
        for (int i = 0; i < data_size_; ++i) {
            std::vector<double> signal;
            signal.reserve(window_size_);
            for (const auto& frame : data_queue_) {
                signal.push_back(frame[i]);
            }
            output[i] = convolveLast(signal);
        }
        return output;
    }
};

class Smoother {
private:
    double dt_;
    double omega_;
    bool initialized_;
    int data_size_;

    Eigen::VectorXd q_;
    Eigen::VectorXd v_;

public:
    Smoother(double dt, double omega, int data_size = 14)
        : dt_(dt), omega_(omega), data_size_(data_size), initialized_(false) {
        
        q_ = Eigen::VectorXd::Zero(data_size);
        v_ = Eigen::VectorXd::Zero(data_size);
    }

    void reset(const Eigen::VectorXd& q_init) {
        q_ = q_init;
        v_.setZero();
        initialized_ = true;
    }

    void update(Eigen::VectorXd q_raw, Eigen::VectorXd& q_out, Eigen::VectorXd& v_out) {
        if (!initialized_) {
            q_ = q_raw;
            v_.setZero();
            initialized_ = true;
        }

        for(int i = 0; i < data_size_; i++) {
            double q_err = q_raw(i) - q_(i);
            double k = omega_ * omega_;
            double b = 2.0 * omega_;

            double acceleration = k * q_err - b * v_(i);

            v_[i] += acceleration * dt_;
            q_[i] += v_[i] * dt_;
        }
        q_out = q_;
        v_out = v_;
    }
};
