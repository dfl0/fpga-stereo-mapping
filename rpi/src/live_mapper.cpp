#include <atomic>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <mutex>
#include <string>
#include <thread>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include "cloud_mapper.hpp"
#include "cloud_viewer.hpp"
#include "live_dashboard.hpp"
#include "stdin_source.hpp"

namespace {

std::string detectorStatus(double elapsed, bool at_rest) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << elapsed << " s | IMU: "
        << (at_rest ? "presumed stop" : "tracking");
    return out.str();
}

int runLiveMapping(StdinSource& source, mapping::Config config, bool show_dashboard) {
    mapping::CloudMapper mapper(config);
    CloudViewer viewer;
    std::mutex mutex;
    std::atomic<bool> stop{false};
    std::vector<CloudViewer::FramePose> pending_frames;
    LiveDashboard dashboard;
    std::deque<mapping::ImuSample> recent_imu;
    std::optional<DashboardFrame> latest_frame;
    bool imu_changed = false;
    std::size_t processed_frames = 0;
    int imu_count = 0;
    bool finished = false, failed = false;
    std::string error;

    if (mapper.initializing())
        std::cerr << "Keep the IMU still for " << mapper.stationary_samples << " consecutive quiet samples\n";
    std::atomic<bool> started{!show_dashboard};
    struct stat input_stat{};
    const bool recording = fstat(STDIN_FILENO, &input_stat) == 0 && S_ISREG(input_stat.st_mode);
    viewer.open();
    if (show_dashboard) dashboard.open(source.imageSize());
    std::thread worker([&]() {
        try {
            std::optional<double> first_time;
            std::optional<bool> last_rest;
            mapping::StreamEvent event;
            std::string source_error;
            std::chrono::steady_clock::time_point replay_start;
            bool need_live_imu = show_dashboard && !recording;
            while (!stop) {
                if (!started && recording) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
                const auto status = source.poll(event, source_error);
                if (status == StdinSource::Poll::Waiting) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    continue;
                }
                if (status == StdinSource::Poll::Finished ||
                    status == StdinSource::Poll::Error) {
                    std::lock_guard<std::mutex> lock(mutex);
                    finished = status == StdinSource::Poll::Finished;
                    if (finished && mapper.initializing()) {
                        finished = false;
                        source_error = "Stream ended during stationary initialization";
                    }
                    failed = !finished;
                    error = source_error;
                    break;
                }

                // drain a live pipe during setup instead of building a stale UART backlog
                if (!started) continue;
                if (need_live_imu && event.kind != mapping::StreamEvent::Kind::Imu) continue;
                const bool is_imu = event.kind == mapping::StreamEvent::Kind::Imu;
                const double time = is_imu ? event.imu.time : event.frame.time;
                if (!first_time) {
                    first_time = time;
                    replay_start = std::chrono::steady_clock::now();
                }
                const double elapsed = time - *first_time;
                if (show_dashboard && recording) {
                    const auto due = replay_start + std::chrono::duration<double>(elapsed);
                    while (!stop && std::chrono::steady_clock::now() < due)
                        std::this_thread::sleep_for(std::chrono::milliseconds(2));
                    if (stop) break;
                }
                std::lock_guard<std::mutex> lock(mutex);
                if (need_live_imu) {
                    auto start_config = config;
                    start_config.initial_time = time;
                    mapper = mapping::CloudMapper(start_config);
                    need_live_imu = false;
                }
                if (is_imu) {
                    if (show_dashboard) {
                        recent_imu.push_back(event.imu);
                        while (recent_imu.size() > 1 && recent_imu.front().time < time - 4)
                            recent_imu.pop_front();
                        imu_changed = true;
                    }
                    const bool initializing = mapper.initializing();
                    mapper.processImu(event.imu);
                    ++imu_count;
                    if (mapper.initializing()) continue;
                    if (initializing) std::cerr << "Stationary initialization complete; tracking motion\n";
                    std::string status;
                    if (config.zero_velocity_updates) {
                        const bool rest = mapper.atRest();
                        if (source.imuOnly() || last_rest != rest)
                            status = detectorStatus(elapsed, rest);
                        if (last_rest != rest) std::cerr << status << '\n';
                        last_rest = rest;
                    }
                    if (source.imuOnly()) {
                        pending_frames.push_back({imu_count, mapping::viewerPosition(
                            mapper.pose(), config.initial_pose), std::nullopt, status});
                    }
                    continue;
                }
                if (mapper.initializing()) continue;
                const mapping::FrameResult result = mapper.processFrame(event.frame);
                if (show_dashboard)
                    latest_frame = DashboardFrame{event.frame.left, event.frame.right,
                                                  result.depth, result.disparity};
                CloudViewer::FramePose frame;
                frame.number = event.frame_number;
                if (config.zero_velocity_updates && last_rest.has_value())
                    frame.status = detectorStatus(elapsed, *last_rest);
                frame.position = mapping::viewerPosition(result.pose,
                                                         config.initial_pose);
                if (config.imu_pose && event.frame.truth_pose) {
                    frame.truth_position = mapping::viewerPosition(
                        *event.frame.truth_pose, config.initial_pose);
                }
                pending_frames.push_back(frame);
                ++processed_frames;
            }
        } catch (const std::exception& exception) {
            std::lock_guard<std::mutex> lock(mutex);
            failed = true;
            error = exception.what();
        }
    });

    std::size_t displayed_points = 0;
    std::size_t viewer_updates = 0;
    bool reported = false, viewer_failed = false;
    auto next_dashboard_draw = std::chrono::steady_clock::now();
    const auto update_viewer = [&]() {
        try {
            if (show_dashboard) {
                const auto now = std::chrono::steady_clock::now();
                if (now < next_dashboard_draw) return;
                next_dashboard_draw = now + std::chrono::milliseconds(100);
                cv::waitKey(1);
            }
            std::deque<mapping::ImuSample> imu;
            std::optional<DashboardFrame> preview;
            std::vector<mapping::CloudPoint> new_points;
            std::vector<CloudViewer::FramePose> frames;
            bool stream_finished = false, stream_failed = false;
            std::size_t total_points = 0, frame_count = 0;
            int sample_count = 0;
            std::string stream_error;
            {
                std::unique_lock<std::mutex> lock(mutex, std::try_to_lock);
                if (!lock.owns_lock()) return;
                if (imu_changed) {
                    imu = recent_imu;
                    imu_changed = false;
                }
                preview.swap(latest_frame);
                if (!pending_frames.empty()) {
                    const auto& points = mapper.points();
                    new_points.assign(points.begin() + displayed_points,
                                      points.end());
                    displayed_points = points.size();
                    frames.swap(pending_frames);
                }
                stream_finished = finished;
                stream_failed = failed;
                stream_error = error;
                total_points = mapper.points().size();
                frame_count = processed_frames;
                sample_count = imu_count;
            }
            if (show_dashboard) {
                if (!imu.empty()) dashboard.showImu(imu);
                dashboard.updateStereo(std::move(preview), config.disparities);
            }
            if (!frames.empty()) {
                for (const auto& point : new_points) {
                    viewer.addPoint(point.x, point.y, point.z,
                                    point.red, point.green, point.blue);
                }
                viewer.appendFrames(viewer_updates++, frames, source.imuOnly());
            }
            if (stream_failed) {
                std::cerr << stream_error << '\n';
                reported = true;
                viewer.close();
            } else if (stream_finished && !reported) {
                if (source.imuOnly()) std::cout << "Stream finished: " << sample_count << " IMU samples.\n";
                else std::cout << "Stream finished: " << frame_count << " frames, "
                               << total_points << " points.\n";
                reported = true;
            }
        } catch (const std::exception& exception) {
            std::cerr << exception.what() << '\n';
            viewer_failed = true;
            stop = true;
            viewer.close();
        }
    };

    if (show_dashboard) std::cout << "Arrange the windows, then press Space in the cloud window to start.\n";
    std::cout << "Press q or Esc in the cloud window to close.\n";
    viewer.runInteractive(
        [&](const std::string& key) {
            if (key == "space") started = true;
            if (key == "q" || key == "Q" || key == "Escape") viewer.close();
        }, update_viewer);
    stop = true;
    worker.join();
    if (!reported) {
        if (failed) {
            std::cerr << error << '\n';
        } else if (finished) {
            std::cout << "Stream finished: " << processed_frames << " frames, "
                      << mapper.points().size() << " points.\n";
        }
    }
    return failed || viewer_failed ? 1 : 0;
}

int writeImuTrace(StdinSource& source, const mapping::Config& config) {
    mapping::CloudMapper mapper(config);
    std::optional<double> start;
    std::cout << "elapsed_s,ax,ay,az,at_rest\n" << std::setprecision(12);
    mapping::StreamEvent event;
    std::string error;
    for (;;) {
        switch (source.poll(event, error)) {
        case StdinSource::Poll::Waiting:
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        case StdinSource::Poll::Error:
            throw std::runtime_error(error);
        case StdinSource::Poll::Finished:
            if (mapper.initializing()) throw std::runtime_error("Stream ended during initialization");
            return 0;
        case StdinSource::Poll::Ready:
            break;
        }
        if (!start) start = event.kind == mapping::StreamEvent::Kind::Imu ? event.imu.time : event.frame.time;
        if (event.kind == mapping::StreamEvent::Kind::Frame) {
            if (!mapper.initializing()) mapper.processFrame(event.frame);
            continue;
        }
        const auto acceleration = mapper.processImu(event.imu);
        if (!acceleration) continue;
        std::cout << event.imu.time - *start;
        for (double axis : acceleration->val) std::cout << ',' << axis;
        std::cout << ',' << (config.zero_velocity_updates ? int(mapper.atRest()) : -1) << '\n';
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    bool imu_trace = false, dashboard = false;
    bool stationary_start = false, zero_velocity_updates = false, rest_tilt = false, rest_gyro_bias = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--imu-trace") imu_trace = true;
        else if (arg == "--dashboard") dashboard = true;
        else if (arg == "--stationary-start") stationary_start = true;
        else if (arg == "--zupt") zero_velocity_updates = true;
        else if (arg == "--rest-tilt") rest_tilt = true;
        else if (arg == "--rest-gyro-bias") rest_gyro_bias = true;
        else if (arg == "--source" && i + 1 < argc && std::string(argv[i + 1]) == "stdin") ++i;
        else {
            std::cerr << "Usage: live_mapper [--source stdin] [--imu-trace | --dashboard] [--stationary-start] [--zupt] [--rest-tilt] [--rest-gyro-bias] < data-stream\n";
            return 1;
        }
    }

    if (imu_trace && dashboard) {
        std::cerr << "--dashboard and --imu-trace cannot be used together\n";
        return 1;
    }
    StdinSource source;
    mapping::Config config;
    std::string error;
    if (!source.open(config, error)) {
        std::cerr << error << '\n';
        return 1;
    }
    if (stationary_start) {
        config.stationary_start = true;
        config.initial_pose = {};
        config.initial_velocity = {};
    }
    config.zero_velocity_updates = zero_velocity_updates || rest_tilt || rest_gyro_bias;
    config.rest_gyro_bias = rest_gyro_bias;
    config.rest_tilt = rest_tilt;
    if (imu_trace) {
        try {
            return writeImuTrace(source, config);
        } catch (const std::exception& error) {
            std::cerr << error.what() << '\n';
            return 1;
        }
    }
    return runLiveMapping(source, config, dashboard);
}
