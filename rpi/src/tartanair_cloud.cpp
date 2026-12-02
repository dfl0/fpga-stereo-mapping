#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "cloud_mapper.hpp"
#include "display_window.hpp"
#include "tartanair_source.hpp"
#ifdef HAVE_VTK
#include "cloud_viewer.hpp"
#endif

namespace {

constexpr double kBaseline = 0.25;
constexpr float kMaxDepth = 20.0f;
constexpr char kPreviewWindow[] = "Frame preview";

enum class ImageMode { Original, Baseline, Crop, Downsample };

struct ImageGeometry {
    cv::Rect source_region;
    cv::Size size;
    mapping::StereoGeometry camera;
    int disparities;
    int bm_block_size, sgbm_block_size;
    int preview_scale;
};

cv::Rect centeredRegion(cv::Size source, cv::Size size) {
    return {(source.width - size.width) / 2, (source.height - size.height) / 2,
            size.width, size.height};
}

cv::Rect largestRegionWithAspect(cv::Size source, cv::Size aspect) {
    cv::Size size = source;
    if (static_cast<double>(source.width) / source.height >
        static_cast<double>(aspect.width) / aspect.height) {
        size.width = static_cast<int>(static_cast<double>(source.height) *
                                      aspect.width / aspect.height);
    } else {
        size.height = static_cast<int>(static_cast<double>(source.width) *
                                       aspect.height / aspect.width);
    }
    return centeredRegion(source, size);
}

ImageGeometry geometryFor(ImageMode mode, cv::Size source, cv::Size target) {
    cv::Rect region;
    cv::Size output;
    if (mode == ImageMode::Original) {
        region = {0, 0, source.width, source.height};
        output = source;
    } else if (mode == ImageMode::Baseline) {
        region = largestRegionWithAspect(source, target);
        output = region.size();
    } else if (mode == ImageMode::Crop) {
        region = centeredRegion(source, target);
        output = target;
    } else {
        region = largestRegionWithAspect(source, target);
        output = target;
    }

    const double sx = static_cast<double>(output.width) / region.width;
    const double sy = static_cast<double>(output.height) / region.height;
    const auto oddBlockSize = [](double value, int minimum) {
        int size = std::max(minimum, static_cast<int>(std::lround(value)));
        return size % 2 == 0 ? size + 1 : size;
    };
    const double fx = source.width * 0.5 * sx;
    const double nearest_depth = mode == ImageMode::Original ? 0.625 : 1.25;
    const int desired_disparities = 16 * static_cast<int>(
        std::ceil(fx * kBaseline / nearest_depth / 16.0));
    const int width_limit = 16 * ((output.width / 2) / 16);
    return {region, output,
            {fx, source.height * 0.5 * sy,
             (source.width * 0.5 - region.x) * sx,
             (source.height * 0.5 - region.y) * sy, kBaseline},
            std::min(desired_disparities, width_limit),
            oddBlockSize(15.0 * sx, 5), oddBlockSize(5.0 * sx, 3),
            std::max(1, static_cast<int>(std::ceil(
                static_cast<double>(source.width) / output.width)))};
}

cv::Mat prepareImage(const cv::Mat& source, const ImageGeometry& geometry,
                     int interpolation) {
    const cv::Mat region = source(geometry.source_region);
    if (region.size() == geometry.size) {
        return region.clone();
    }
    cv::Mat result;
    cv::resize(region, result, geometry.size, 0, 0, interpolation);
    return result;
}

mapping::Frame prepareFrame(const mapping::Frame& source,
                            const ImageGeometry& geometry) {
    mapping::Frame frame = source;
    frame.left = prepareImage(source.left, geometry, cv::INTER_AREA);
    if (!source.right.empty()) {
        frame.right = prepareImage(source.right, geometry, cv::INTER_AREA);
    }
    if (!source.depth.empty()) {
        frame.depth = prepareImage(source.depth, geometry,
                                         cv::INTER_NEAREST);
    }
    return frame;
}

bool parseFrame(const char* text, int& frame) {
    try {
        std::size_t end;
        frame = std::stoi(text, &end);
        return text[end] == '\0' && frame >= 0 && frame <= 999999;
    } catch (const std::exception&) {
        return false;
    }
}

bool parseSize(const std::string& text, cv::Size& size) {
    const std::size_t separator = text.find('x');
    if (separator == std::string::npos) {
        return false;
    }
    try {
        std::size_t width_end, height_end;
        const int width = std::stoi(text.substr(0, separator), &width_end);
        const std::string height_text = text.substr(separator + 1);
        const int height = std::stoi(height_text, &height_end);
        if (width_end != separator || height_end != height_text.size() ||
            width <= 0 || height <= 0) {
            return false;
        }
        size = {width, height};
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

cv::Mat colorizeDepth(const cv::Mat& depth) {
    cv::Mat visible = depth.clone();
    for (int y = 0; y < visible.rows; ++y) {
        for (int x = 0; x < visible.cols; ++x) {
            float& value = visible.at<float>(y, x);
            if (!std::isfinite(value) || value <= 0.0f || value > kMaxDepth) {
                value = 0.0f;
            }
        }
    }
    cv::Mat gray, color;
    visible.convertTo(gray, CV_8U, -255.0 / kMaxDepth, 255.0);
    cv::applyColorMap(gray, color, cv::COLORMAP_MAGMA);
    color.setTo(cv::Scalar(0, 0, 0), visible <= 0.0f);
    return color;
}

bool showPreview(const TartanAirSource& source, int index,
                 const ImageGeometry& geometry, bool stereo_depth,
                 stereo::MatcherAlgorithm algorithm) {
    std::string error;
    mapping::Frame raw;
    if (!source.readFrame(index, true, !stereo_depth, raw, error)) {
        std::cerr << error << '\n';
        return false;
    }
    const mapping::Frame frame = prepareFrame(raw, geometry);
    cv::Mat preview;
    if (stereo_depth) {
        cv::Mat left_gray, right_gray;
        cv::cvtColor(frame.left, left_gray, cv::COLOR_BGR2GRAY);
        cv::cvtColor(frame.right, right_gray, cv::COLOR_BGR2GRAY);
        const stereo::DisparityResult disparity = stereo::computeDisparity(
            left_gray, right_gray, stereo::ReferenceView::Left, algorithm,
            geometry.disparities,
            algorithm == stereo::MatcherAlgorithm::Bm
                ? geometry.bm_block_size : geometry.sgbm_block_size);
        cv::Mat depth = cv::Mat::zeros(frame.left.size(), CV_32F);
        for (int y = 0; y < depth.rows; ++y) {
            for (int x = 0; x < depth.cols; ++x) {
                if (disparity.invalidMask.at<unsigned char>(y, x)) {
                    continue;
                }
                const float d = disparity.pixels.at<float>(y, x);
                if (std::isfinite(d) && d > 0.0f) {
                    depth.at<float>(y, x) =
                        static_cast<float>(geometry.camera.fx * kBaseline / d);
                }
            }
        }
        cv::Mat top, bottom;
        cv::hconcat(frame.left, frame.right, top);
        cv::hconcat(stereo::colorizeDisparity(disparity, geometry.disparities),
                    colorizeDepth(depth), bottom);
        cv::vconcat(top, bottom, preview);
    } else {
        cv::hconcat(std::vector<cv::Mat>{frame.left, frame.right,
                                         colorizeDepth(frame.depth)}, preview);
    }
    if (geometry.preview_scale > 1) {
        cv::resize(preview, preview, cv::Size(), geometry.preview_scale,
                   geometry.preview_scale, cv::INTER_NEAREST);
    }
    const int panel_width = frame.left.cols * geometry.preview_scale;
    drawImageLabel(preview, "Left", {12, 36});
    drawImageLabel(preview, "Right", {panel_width + 12, 36});
    if (stereo_depth) {
        const int panel_height = frame.left.rows * geometry.preview_scale;
        drawImageLabel(preview, "Disparity", {12, panel_height + 36});
        drawImageLabel(preview, "Depth", {panel_width + 12,
                                             panel_height + 36});
    } else {
        drawImageLabel(preview, "Ground-truth depth",
                         {2 * panel_width + 12, 36});
    }
    drawImageLabel(preview, "Frame " + std::to_string(index), {12, 70});
    cv::imshow(kPreviewWindow, preview);
    return true;
}

bool writeCloud(const std::filesystem::path& path,
                const std::vector<mapping::CloudPoint>& points) {
    std::ofstream output(path);
    if (!output) {
        std::cerr << "Could not open output file: " << path << '\n';
        return false;
    }
    output << "ply\nformat ascii 1.0\n"
           << "element vertex " << points.size() << '\n'
           << "property float x\nproperty float y\nproperty float z\n"
           << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
           << "end_header\n";
    output << std::fixed << std::setprecision(5);
    for (const auto& point : points) {
        output << point.x << ' ' << point.y << ' ' << point.z << ' '
               << static_cast<int>(point.red) << ' '
               << static_cast<int>(point.green) << ' '
               << static_cast<int>(point.blue) << '\n';
    }
    if (!output) {
        std::cerr << "Failed while writing output file: " << path << '\n';
        return false;
    }
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0]
                  << " <trajectory-directory> <output.ply>"
                  << " [first-frame [last-frame [step]]]"
                  << " [--image original|baseline|crop|downsample]"
                  << " [--size WIDTHxHEIGHT]"
                  << " [--depth truth|stereo] [--pose truth|imu]"
                  << " [--matcher bm|sgbm] [--view | --live]\n";
        return 1;
    }

    int first_frame = 0, last_frame = 0, step = 1;
    bool stereo_depth = false, imu_pose = false, view = false, live = false;
    bool size_given = false;
    ImageMode image_mode = ImageMode::Original;
    std::string image_mode_name = "original";
    cv::Size target_size(160, 120);
    stereo::MatcherAlgorithm algorithm = stereo::MatcherAlgorithm::Bm;
    std::vector<const char*> frame_args;
    for (int i = 3; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--view") {
            view = true;
        } else if (arg == "--live") {
            live = true;
        } else if (arg == "--image" && i + 1 < argc) {
            image_mode_name = argv[++i];
            if (image_mode_name == "original") image_mode = ImageMode::Original;
            else if (image_mode_name == "baseline") image_mode = ImageMode::Baseline;
            else if (image_mode_name == "crop") image_mode = ImageMode::Crop;
            else if (image_mode_name == "downsample") image_mode = ImageMode::Downsample;
            else {
                std::cerr << "--image requires original, baseline, crop, or downsample.\n";
                return 1;
            }
        } else if (arg == "--size" && i + 1 < argc) {
            if (!parseSize(argv[++i], target_size)) {
                std::cerr << "--size requires positive WIDTHxHEIGHT.\n";
                return 1;
            }
            size_given = true;
        } else if (arg == "--depth" && i + 1 < argc) {
            const std::string value = argv[++i];
            if (value != "truth" && value != "stereo") {
                std::cerr << "--depth requires truth or stereo.\n";
                return 1;
            }
            stereo_depth = value == "stereo";
        } else if (arg == "--pose" && i + 1 < argc) {
            const std::string value = argv[++i];
            if (value != "truth" && value != "imu") {
                std::cerr << "--pose requires truth or imu.\n";
                return 1;
            }
            imu_pose = value == "imu";
        } else if (arg == "--matcher" && i + 1 < argc) {
            const std::string value = argv[++i];
            if (value != "bm" && value != "sgbm") {
                std::cerr << "--matcher requires bm or sgbm.\n";
                return 1;
            }
            algorithm = value == "bm" ? stereo::MatcherAlgorithm::Bm
                                       : stereo::MatcherAlgorithm::Sgbm;
        } else if (arg.rfind("--", 0) == 0 || frame_args.size() == 3) {
            std::cerr << "Unexpected argument: " << arg << '\n';
            return 1;
        } else {
            frame_args.push_back(argv[i]);
        }
    }
    if ((!frame_args.empty() && !parseFrame(frame_args[0], first_frame)) ||
        (frame_args.size() >= 2 && !parseFrame(frame_args[1], last_frame)) ||
        (frame_args.size() == 3 && !parseFrame(frame_args[2], step))) {
        std::cerr << "Frame numbers and step must be integers from 0 to 999999.\n";
        return 1;
    }
    if (frame_args.size() < 2) last_frame = first_frame;
    if (last_frame < first_frame || step == 0) {
        std::cerr << "Last frame must be at least first frame, and step must be positive.\n";
        return 1;
    }
    if (view && live) {
        std::cerr << "Choose either --view or --live.\n";
        return 1;
    }
    if (size_given && image_mode != ImageMode::Crop &&
        image_mode != ImageMode::Downsample) {
        std::cerr << "--size applies to --image crop or downsample.\n";
        return 1;
    }
#ifndef HAVE_VTK
    if (view || live) {
        std::cerr << "--view/--live requires a build with VTK.\n";
        return 1;
    }
#endif

    std::string error;
    TartanAirSource source(argv[1]);
    if (!source.open(imu_pose, error)) {
        std::cerr << error << '\n';
        return 1;
    }
    if (static_cast<std::size_t>(last_frame) >= source.poses().size()) {
        std::cerr << "Frame number exceeds the dataset trajectory.\n";
        return 1;
    }
    mapping::Frame first_raw;
    if (!source.readFrame(first_frame, false, false, first_raw, error)) {
        std::cerr << error << '\n';
        return 1;
    }
    const cv::Size source_size = first_raw.left.size();
    if (image_mode == ImageMode::Crop &&
        (target_size.width > source_size.width ||
         target_size.height > source_size.height)) {
        std::cerr << "Crop size exceeds the source image.\n";
        return 1;
    }
    if (image_mode == ImageMode::Downsample) {
        const cv::Rect region = largestRegionWithAspect(source_size, target_size);
        if (target_size.width > region.width ||
            target_size.height > region.height) {
            std::cerr << "Downsample size exceeds the source region.\n";
            return 1;
        }
    }
    const ImageGeometry geometry = geometryFor(image_mode, source_size, target_size);
    const int block_size = algorithm == stereo::MatcherAlgorithm::Bm
        ? geometry.bm_block_size : geometry.sgbm_block_size;
    if (stereo_depth && (geometry.disparities < 16 ||
        geometry.size.width <= geometry.disparities + block_size ||
        geometry.size.height < block_size)) {
        std::cerr << "Image size is too small for the stereo matcher.\n";
        return 1;
    }

    std::vector<int> frames;
    for (int frame = first_frame; frame <= last_frame; frame += step) {
        frames.push_back(frame);
    }
    const double first_time = source.frameTime(first_frame);
    if (imu_pose) {
        const auto& imu = source.imuSamples();
        const double last_interval = imu.back().time - imu[imu.size() - 2].time;
        if (first_time < imu.front().time ||
            source.frameTime(frames.back()) > imu.back().time + last_interval + 1e-6) {
            std::cerr << "Selected camera frames are outside the IMU time range.\n";
            return 1;
        }
    }
    mapping::Config config;
    config.camera = geometry.camera;
    config.imu_pose = imu_pose;
    config.matcher = algorithm;
    config.disparities = geometry.disparities;
    config.block_size = block_size;
    config.max_depth_m = kMaxDepth;
    config.gravity = {0.0, 0.0, 9.8};  // TartanAir world Z points down
    config.initial_pose = source.poses()[first_frame];
    config.initial_velocity = imu_pose ? source.initialVelocity(first_time)
                                       : cv::Vec3d(0, 0, 0);
    config.initial_time = first_time;
    mapping::CloudMapper mapper(config);

#ifdef HAVE_VTK
    std::unique_ptr<CloudViewer> live_viewer;
    std::vector<std::array<float, 3>> active_path, truth_path;
    if (view || live) {
        live_viewer = std::make_unique<CloudViewer>();
        active_path.reserve(frames.size());
        if (imu_pose) truth_path.reserve(frames.size());
    }
#endif

    std::vector<mapping::Pose> estimated_poses;
    try {
        if (!source.stream(frames, stereo_depth, !stereo_depth,
            [&](const mapping::ImuSample& sample) {
                mapper.processImu(sample);
            },
            [&](int, const mapping::Frame& raw) {
                const mapping::Frame prepared = prepareFrame(raw, geometry);
                const mapping::FrameResult result = mapper.processFrame(prepared);
                if (imu_pose) estimated_poses.push_back(result.pose);
#ifdef HAVE_VTK
                if (live_viewer) {
                    active_path.push_back(mapping::viewerPosition(result.pose,
                                                                   config.initial_pose));
                    if (imu_pose) {
                        truth_path.push_back(mapping::viewerPosition(*raw.truth_pose,
                                                                     config.initial_pose));
                    }
                    const auto& points = mapper.points();
                    for (std::size_t i = result.point_begin;
                         i < result.point_begin + result.point_count; ++i) {
                        const auto& point = points[i];
                        live_viewer->addPoint(point.x, point.y, point.z,
                                              point.red, point.green, point.blue);
                    }
                    live_viewer->finishFrame();
                }
#endif
            }, error)) {
            std::cerr << error << '\n';
            return 1;
        }
    } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        return 1;
    }

#ifdef HAVE_VTK
    if (live_viewer) {
        live_viewer->setTrajectories(std::move(active_path), std::move(truth_path));
    }
#endif
    if (!writeCloud(argv[2], mapper.points())) {
        return 1;
    }
    std::cout << "Wrote " << mapper.points().size() << " points from "
              << frames.size() << (frames.size() == 1 ? " frame" : " frames")
              << " using " << (stereo_depth ? "stereo" : "ground-truth")
              << " depth and " << (imu_pose ? "IMU" : "ground-truth")
              << " poses and " << image_mode_name << " images ("
              << geometry.size.width << 'x' << geometry.size.height
              << "), aligned to frame " << first_frame << " in " << argv[2] << '\n';
    if (imu_pose) {
        std::cout << "Final position error against ground truth: "
                  << cv::norm(estimated_poses.back().position -
                              source.poses()[frames.back()].position) << " m\n";
    }

#ifdef HAVE_VTK
    if (view) {
        live_viewer->showThroughFrame(frames.size() - 1, frames.back());
        std::cout << "Close the point-cloud window to finish.\n";
        live_viewer->waitUntilClosed();
    }
    if (live) {
        cv::namedWindow(kPreviewWindow, cv::WINDOW_NORMAL);
        std::cout << "Either window: Left/A = previous, Right/D = next, q/Esc = close.\n";
        std::size_t index = 0;
        bool sized = false, failed = false;
        const auto show_frame = [&]() {
            live_viewer->showThroughFrame(index, frames[index]);
            if (!showPreview(source, frames[index], geometry, stereo_depth,
                             algorithm)) {
                failed = true;
                live_viewer->close();
                return;
            }
            if (!sized) {
                resizeForImagePixels(kPreviewWindow,
                    (stereo_depth ? cv::Size(2 * geometry.size.width,
                                             2 * geometry.size.height)
                                  : cv::Size(3 * geometry.size.width,
                                             geometry.size.height)) *
                        geometry.preview_scale);
                sized = true;
            }
        };
        const auto navigate = [&](int direction) {
            if (direction < 0 && index > 0) {
                --index;
                show_frame();
            } else if (direction > 0 && index + 1 < frames.size()) {
                ++index;
                show_frame();
            }
        };
        const auto handle_image_key = [&](int key) {
            if (key == 27 || key == 'q' || key == 'Q') {
                live_viewer->close();
            } else if (key == 'a' || key == 'A' || key == 63234 ||
                       key == 65361 || key == 16777234 || key == 2424832) {
                navigate(-1);
            } else if (key == 'd' || key == 'D' || key == 63235 ||
                       key == 65363 || key == 16777236 || key == 2555904) {
                navigate(1);
            }
        };
        show_frame();
        if (!failed) {
            live_viewer->runInteractive(
                [&](const std::string& key) {
                    if (key == "Escape" || key == "q" || key == "Q") {
                        live_viewer->close();
                    } else if (key == "Left" || key == "a" || key == "A") {
                        navigate(-1);
                    } else if (key == "Right" || key == "d" || key == "D") {
                        navigate(1);
                    }
                },
                [&]() {
                    const int key = cv::pollKey();
                    if (key >= 0) handle_image_key(key);
                });
        }
        cv::destroyWindow(kPreviewWindow);
        if (failed) return 1;
    }
#endif
    return 0;
}
