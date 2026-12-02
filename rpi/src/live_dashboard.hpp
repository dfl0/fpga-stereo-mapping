#pragma once

#include <deque>
#include <optional>

#include "cloud_mapper.hpp"
#include "display_window.hpp"

struct DashboardFrame {
    cv::Mat left, right, depth;
    stereo::DisparityResult disparity;
};

class LiveDashboard {
    static constexpr char stereo_window[] = "Stereo and depth";
    std::optional<cv::Point> probe_;
    cv::Size size_;
    int scale_ = 1;
    std::optional<DashboardFrame> displayed_;
    bool probe_changed_ = false;

    static cv::Mat plot(const std::deque<mapping::ImuSample>& samples, bool acceleration) {
        cv::Mat image(160, 800, CV_8UC3, cv::Scalar(24, 24, 24));
        const cv::Scalar colors[] = {{80, 90, 250}, {100, 215, 100}, {255, 170, 75}};
        const double end = samples.back().time;
        const double start = end - 4;
        double limit = acceleration ? 10.0 : 0.1;
        for (const auto& s : samples) {
            if (s.time < start) continue;
            const auto& v = acceleration ? s.acceleration : s.angular_velocity;
            limit = std::max(limit, cv::norm(v, cv::NORM_INF));
        }
        cv::line(image, {0, 96}, {image.cols - 1, 96}, {70, 70, 70});
        std::array<std::vector<cv::Point>, 3> traces;
        for (const auto& s : samples) {
            if (s.time < start) continue;
            const auto& v = acceleration ? s.acceleration : s.angular_velocity;
            int x = cvRound((s.time - start) * (image.cols - 1) / 4);
            for (int axis = 0; axis < 3; ++axis) {
                traces[axis].emplace_back(x, 96 - cvRound(56 * v[axis] / limit));
            }
        }
        for (int axis = 0; axis < 3; ++axis)
            cv::polylines(image, traces[axis], false, colors[axis], 1, cv::LINE_AA);
        drawImageLabel(image, cv::format("%s  +/-%.2f  |  last 4 s",
                       acceleration ? "Accel (m/s^2)" : "Gyro (rad/s)", limit), {8, 26}, 0.65);
        for (int i = 0; i < 3; ++i)
            cv::putText(image, std::string(1, "xyz"[i]), {680 + 36 * i, 26},
                        cv::FONT_HERSHEY_SIMPLEX, 0.65, colors[i], 1, cv::LINE_AA);
        return image;
    }

public:
    void open(cv::Size input) {
        const char* hint = "Press Space in the cloud window to start";
        auto placeholder = [&](const char* name, cv::Size size) {
            cv::Mat image(size, CV_8UC3, cv::Scalar(24, 24, 24));
            drawImageLabel(image, hint, {10, 28}, 0.55);
            cv::namedWindow(name, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
            cv::imshow(name, image);
            resizeForImagePixels(name, size);
        };
        if (!input.empty()) {
            scale_ = std::clamp(320 / input.width, 1, 3);
            placeholder(stereo_window, input * (2 * scale_));
        }
        placeholder("Mapper IMU input", {800, 320});
    }

    void showImu(const std::deque<mapping::ImuSample>& samples) {
        cv::Mat both;
        cv::vconcat(plot(samples, true), plot(samples, false), both);
        cv::imshow("Mapper IMU input", both);
    }

    void updateStereo(std::optional<DashboardFrame> frame, int disparities) {
        if (!frame && !probe_changed_) return;
        if (frame) displayed_ = std::move(frame);
        probe_changed_ = false;
        const DashboardFrame& f = *displayed_;
        cv::Mat right, depth, pair, estimates, panel;
        cv::cvtColor(f.right, right, cv::COLOR_GRAY2BGR);
        cv::hconcat(f.left, right, pair);
        cv::Mat disp = stereo::colorizeDisparity(f.disparity, disparities);
        f.depth.convertTo(depth, CV_8U, -255.0 / 3, 255);
        cv::applyColorMap(depth, depth, cv::COLORMAP_MAGMA);
        depth.setTo(cv::Scalar::all(0), f.depth <= 0);
        cv::hconcat(disp, depth, estimates);
        cv::vconcat(pair, estimates, panel);
        const int w = f.depth.cols, h = f.depth.rows;
        if (scale_ > 1)
            cv::resize(panel, panel, {}, scale_, scale_, cv::INTER_NEAREST);
        const int tile_w = w * scale_, tile_h = h * scale_;
        const char* labels[] = {"Left", "Right", "Disparity", "Depth 0-3 m"};
        for (int i = 0; i < 4; ++i) {
            drawImageLabel(panel, labels[i], {5 + (i % 2) * tile_w, 22 + (i / 2) * tile_h}, 0.62);
        }
        const cv::Point p = probe_.value_or(cv::Point(w / 2, h / 2));
        const cv::Rect patch = cv::Rect(p.x - 3, p.y - 3, 7, 7) & cv::Rect({}, f.depth.size());
        std::vector<float> values;
        for (int y = patch.y; y < patch.br().y; ++y)
            for (int x = patch.x; x < patch.br().x; ++x)
                if (f.depth.at<float>(y, x) > 0) values.push_back(f.depth.at<float>(y, x));
        std::string reading = "No depth";
        if (!values.empty()) {
            std::sort(values.begin(), values.end());
            const size_t n = values.size();
            reading = cv::format("%.2f m", (values[(n - 1) / 2] + values[n / 2]) / 2);
        }
        cv::rectangle(panel, {(w + patch.x) * scale_, (h + patch.y) * scale_,
                              patch.width * scale_, patch.height * scale_}, {255, 255, 255});
        drawImageLabel(panel, reading, {tile_w + 5, 2 * tile_h - 7}, 0.65);
        cv::imshow(stereo_window, panel);
        if (size_.empty()) {
            size_ = f.depth.size();
            cv::setMouseCallback(stereo_window, [](int event, int x, int y, int, void* data) {
                auto& self = *static_cast<LiveDashboard*>(data);
                if (event == cv::EVENT_LBUTTONDOWN && x >= 0 && y >= 0) {
                    self.probe_ = {(x / self.scale_) % self.size_.width, (y / self.scale_) % self.size_.height};
                    self.probe_changed_ = true;
                }
            }, this);
        }
    }
};
