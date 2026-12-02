#include "cloud_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace mapping {
namespace {

cv::Vec3d rotate(const cv::Vec4d& q, const cv::Vec3d& v) {
    const cv::Vec3d xyz(q[0], q[1], q[2]);
    const cv::Vec3d t = 2.0 * xyz.cross(v);
    return v + q[3] * t + xyz.cross(t);
}

cv::Vec4d multiply(const cv::Vec4d& a, const cv::Vec4d& b) {
    return {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
            a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
            a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
            a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
}

cv::Vec4d rotationStep(const cv::Vec3d& omega, double dt) {
    const double angle = cv::norm(omega) * dt;
    if (angle < 1e-12) {
        return {0.5 * omega[0] * dt, 0.5 * omega[1] * dt,
                0.5 * omega[2] * dt, 1.0};
    }
    const double scale = std::sin(angle / 2.0) * dt / angle;
    return {omega[0] * scale, omega[1] * scale, omega[2] * scale,
            std::cos(angle / 2.0)};
}

cv::Vec3d viewerCoordinates(const cv::Vec3d& local) {
    return {local[1], -local[2], -local[0]};
}

}  // namespace

std::array<float, 3> viewerPosition(const Pose& pose, const Pose& reference) {
    const cv::Vec4d inverse(-reference.quaternion[0], -reference.quaternion[1],
                             -reference.quaternion[2], reference.quaternion[3]);
    const cv::Vec3d point = viewerCoordinates(
        rotate(inverse, pose.position - reference.position));
    return {static_cast<float>(point[0]), static_cast<float>(point[1]),
            static_cast<float>(point[2])};
}

CloudMapper::CloudMapper(Config config)
    : config_(std::move(config)), pose_(config_.initial_pose),
      velocity_(config_.initial_velocity), time_(config_.initial_time) {}

std::optional<cv::Vec3d> CloudMapper::integrate(const cv::Vec3d& first_acceleration,
                            const cv::Vec3d& last_acceleration,
                            const cv::Vec3d& first_gyro,
                            const cv::Vec3d& last_gyro, double dt) {
    if (dt <= 0.0) {
        return std::nullopt;
    }
    const cv::Vec3d mean_gyro = (first_gyro + last_gyro) * 0.5;
    cv::Vec4d next_quaternion = multiply(pose_.quaternion,
                                         rotationStep(mean_gyro, dt));
    next_quaternion /= cv::norm(next_quaternion);
    const cv::Vec3d first_world =
        rotate(pose_.quaternion, first_acceleration) + config_.gravity;
    const cv::Vec3d last_world =
        rotate(next_quaternion, last_acceleration) + config_.gravity;
    const cv::Vec3d mean_world = (first_world + last_world) * 0.5;
    if (at_rest_) {
        velocity_ = {};
    } else {
        pose_.position += velocity_ * dt + mean_world * (0.5 * dt * dt);
        velocity_ += mean_world * dt;
    }
    pose_.quaternion = next_quaternion;
    time_ += dt;
    return mean_world;
}

std::optional<cv::Vec3d> CloudMapper::processImu(ImuSample sample) {
    if (have_previous_ && sample.time <= previous_.time) {
        throw std::runtime_error("IMU timestamps must increase");
    }
    if (initializing()) {
        // startup tolerances in m/s^2 and rad/s, not a stop detector during tracking
        constexpr double accel_change = 0.30, gyro_change = 0.025;
        if (startup_count_ > 0 &&
            (cv::norm(sample.acceleration - accel_sum_ / startup_count_) > accel_change ||
             cv::norm(sample.angular_velocity - gyro_bias_ / startup_count_) > gyro_change)) {
            startup_count_ = 0;
            accel_sum_ = {};
            gyro_bias_ = {};
        }
        if (cv::norm(sample.angular_velocity) > 0.05 ||
            std::abs(cv::norm(sample.acceleration) - 9.80665) > 0.6) {
            startup_count_ = 0;
            accel_sum_ = {};
            gyro_bias_ = {};
            previous_ = sample;
            have_previous_ = true;
            return std::nullopt;
        }
        accel_sum_ += sample.acceleration;
        gyro_bias_ += sample.angular_velocity;
        ++startup_count_;
        previous_ = sample;
        have_previous_ = true;
        if (initializing()) return std::nullopt;
        config_.gravity = -rotate(pose_.quaternion, accel_sum_ / stationary_samples);
        gyro_bias_ /= stationary_samples;
        time_ = sample.time;
    }
    sample.angular_velocity -= gyro_bias_;
    if (config_.zero_velocity_updates) {
        const bool gap = !have_previous_ || sample.time - previous_.time > 0.05;
        if (gap) detector_accelerations_.clear();
        detector_accelerations_.push_back(sample.acceleration);
        if (detector_accelerations_.size() > 5) detector_accelerations_.pop_front();

        // average only for stop detection; integrate the original samples
        cv::Vec3d detector_mean{};
        for (const auto& acceleration : detector_accelerations_) detector_mean += acceleration;
        detector_mean /= static_cast<double>(detector_accelerations_.size());
        if (!quiet_since_ || gap || cv::norm(detector_mean - quiet_acceleration_) > 0.18) {
            quiet_count_ = 0;
            quiet_since_ = sample.time;
            quiet_acceleration_ = detector_mean;
        }
        if (cv::norm(sample.angular_velocity) > 0.025 ||
            std::abs(cv::norm(sample.acceleration) - cv::norm(config_.gravity)) > 0.20)
            quiet_since_.reset();
        if (config_.rest_tilt && quiet_since_) {
            ++quiet_count_;
            quiet_mean_ += (sample.acceleration - quiet_mean_) / static_cast<double>(quiet_count_);
        }
        at_rest_ = quiet_since_ && sample.time - *quiet_since_ >= 0.5;
    }
    std::optional<cv::Vec3d> world_acceleration;
    if (config_.imu_pose && have_previous_ && sample.time > time_) {
        const double start = std::max(time_, previous_.time);
        const double fraction = (start - previous_.time) /
                                (sample.time - previous_.time);
        const cv::Vec3d acceleration = previous_.acceleration * (1.0 - fraction) +
                                       sample.acceleration * fraction;
        const cv::Vec3d gyro = previous_.angular_velocity * (1.0 - fraction) +
                               sample.angular_velocity * fraction;
        world_acceleration = integrate(acceleration, sample.acceleration, gyro,
                  sample.angular_velocity, sample.time - start);
    }
    if (config_.rest_gyro_bias && at_rest_ && have_previous_) {
        constexpr double bias_settle_seconds = 5.0;
        const double gain = -std::expm1(-(sample.time - previous_.time) / bias_settle_seconds);
        gyro_bias_ += gain * sample.angular_velocity;
    }
    if (config_.rest_tilt && at_rest_ && have_previous_) {
        // apply a gradual correction in map axes, perpendicular to gravity
        const cv::Vec3d measured = rotate(pose_.quaternion, cv::normalize(quiet_mean_));
        const cv::Vec3d target = -cv::normalize(config_.gravity);
        const cv::Vec3d error = measured.cross(target);
        constexpr double settle_seconds = 1.0;
        const double gain = -std::expm1(-(sample.time - previous_.time) / settle_seconds);
        pose_.quaternion = multiply(rotationStep(error, gain), pose_.quaternion);
        pose_.quaternion /= cv::norm(pose_.quaternion);
    }
    previous_ = sample;
    have_previous_ = true;
    return world_acceleration;
}

FrameResult CloudMapper::processFrame(const Frame& frame) {
    if (frame.left.empty() || frame.left.type() != CV_8UC3) {
        throw std::runtime_error("Frame requires an 8-bit color left image");
    }
    if (config_.imu_pose) {
        if (frame.time < time_ - 1e-9) {
            throw std::runtime_error("Frame timestamp precedes the current IMU pose");
        }
        if (frame.time > time_) {
            if (!have_previous_) {
                throw std::runtime_error("No IMU sample before frame timestamp");
            }
            integrate(previous_.acceleration, previous_.acceleration,
                      previous_.angular_velocity, previous_.angular_velocity,
                      frame.time - time_);
        }
    }

    FrameResult result;
    if (!config_.imu_pose && !frame.truth_pose) {
        throw std::runtime_error("Frame requires ground-truth pose in truth mode");
    }
    result.pose = config_.imu_pose ? pose_ : *frame.truth_pose;
    result.point_begin = points_.size();
    const int depth_sources = static_cast<int>(!frame.right.empty()) +
        static_cast<int>(!frame.disparity.empty()) +
        static_cast<int>(!frame.depth.empty());
    if (depth_sources != 1) {
        throw std::runtime_error("Frame requires exactly one depth source");
    }
    if (!frame.disparity.empty() || !frame.right.empty()) {
        if (!frame.disparity.empty()) {
            if (frame.disparity.type() != CV_32F ||
                frame.disparity.size() != frame.left.size()) {
                throw std::runtime_error("Frame requires matching float disparity");
            }
            result.disparity.pixels = frame.disparity;
            cv::compare(frame.disparity, 0.0, result.disparity.invalidMask,
                        cv::CMP_LE);
        } else {
            if (frame.right.size() != frame.left.size() ||
                (frame.right.type() != CV_8UC1 &&
                 frame.right.type() != CV_8UC3)) {
                throw std::runtime_error("Frame requires a matching right image");
            }
            cv::Mat left_gray, right_gray;
            cv::cvtColor(frame.left, left_gray, cv::COLOR_BGR2GRAY);
            if (frame.right.type() == CV_8UC1) {
                right_gray = frame.right;
            } else {
                cv::cvtColor(frame.right, right_gray, cv::COLOR_BGR2GRAY);
            }
            result.disparity = stereo::computeDisparity(
                left_gray, right_gray, stereo::ReferenceView::Left,
                config_.matcher, config_.disparities, config_.block_size);
        }
        result.depth = cv::Mat::zeros(frame.left.size(), CV_32F);
        for (int y = 0; y < result.depth.rows; ++y) {
            for (int x = 0; x < result.depth.cols; ++x) {
                if (result.disparity.invalidMask.at<unsigned char>(y, x)) {
                    continue;
                }
                const float disparity = result.disparity.pixels.at<float>(y, x);
                if (std::isfinite(disparity) && disparity > 0.0f) {
                    result.depth.at<float>(y, x) =
                        static_cast<float>(config_.camera.fx *
                                           config_.camera.baseline / disparity);
                }
            }
        }
    } else {
        if (frame.depth.type() != CV_32F ||
            frame.depth.size() != frame.left.size()) {
            throw std::runtime_error("Frame requires matching float depth");
        }
        result.depth = frame.depth;
    }

    const Pose& reference = config_.initial_pose;
    const cv::Vec4d inverse(-reference.quaternion[0], -reference.quaternion[1],
                             -reference.quaternion[2], reference.quaternion[3]);
    for (int y = 0; y < frame.left.rows; ++y) {
        for (int x = 0; x < frame.left.cols; ++x) {
            const float depth = result.depth.at<float>(y, x);
            if (!std::isfinite(depth) || depth <= 0.0f ||
                depth > config_.max_depth_m) {
                continue;
            }
            const cv::Vec3d camera(depth,
                (x - config_.camera.cx) * depth / config_.camera.fx,
                (y - config_.camera.cy) * depth / config_.camera.fy);
            const cv::Vec3d world =
                rotate(result.pose.quaternion, camera) + result.pose.position;
            const cv::Vec3d point = viewerCoordinates(
                rotate(inverse, world - reference.position));
            const cv::Vec3b bgr = frame.left.at<cv::Vec3b>(y, x);
            points_.push_back({static_cast<float>(point[0]),
                               static_cast<float>(point[1]),
                               static_cast<float>(point[2]),
                               bgr[2], bgr[1], bgr[0]});
        }
    }
    result.point_count = points_.size() - result.point_begin;
    return result;
}

}  // namespace mapping
