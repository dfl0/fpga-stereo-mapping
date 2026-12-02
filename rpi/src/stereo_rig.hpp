#pragma once

#include <cmath>
#include <stdexcept>
#include <string>

#include <opencv2/imgproc.hpp>
#if CV_VERSION_MAJOR < 5
#include <opencv2/calib3d.hpp>
#endif

namespace stereo {

class Rig {
    struct Camera {
        int rotation;
        cv::Matx33d rectification;
        cv::Mat map_x, map_y;
    };
    Camera left_, right_;

    static cv::Mat matrix(const cv::FileStorage& file, const std::string& key, int rows, int cols) {
        const auto node = file[key];
        if (!node.isSeq() || node.size() != static_cast<size_t>(rows))
            throw std::runtime_error("Invalid rig matrix: " + key);
        cv::Mat result(rows, cols, CV_64F);
        for (int y = 0; y < rows; ++y) {
            const auto row = node[y];
            if (!row.isSeq() || row.size() != static_cast<size_t>(cols))
                throw std::runtime_error("Invalid rig matrix: " + key);
            for (int x = 0; x < cols; ++x) {
                const auto value = row[x];
                if (!(value.isReal() || value.isInt()) || !std::isfinite(double(value)))
                    throw std::runtime_error("Invalid rig value: " + key);
                result.at<double>(y, x) = double(value);
            }
        }
        return result;
    }

    Camera camera(const cv::FileStorage& file, const std::string& side, const cv::Mat& projection,
                  cv::Size raw_size) const {
        const std::string rotation = file["rotate_" + side].string();
        Camera cam{};
        if (rotation == "cw") cam.rotation = cv::ROTATE_90_CLOCKWISE;
        else if (rotation == "ccw") cam.rotation = cv::ROTATE_90_COUNTERCLOCKWISE;
        else if (rotation == "none") cam.rotation = -1;
        else throw std::runtime_error("Invalid rig rotation: " + side);
        if (cam.rotation >= 0) std::swap(raw_size.width, raw_size.height);
        if (raw_size != size) throw std::runtime_error("Image dimensions do not match rig: " + side);
        cam.rectification = cv::Matx33d(matrix(file, "R_" + side, 3, 3));
        cv::initUndistortRectifyMap(matrix(file, "K_" + side, 3, 3), matrix(file, "D_" + side, 1, 5),
                                    cam.rectification, projection, size,
                                    CV_32FC1, cam.map_x, cam.map_y);
        return cam;
    }

    static cv::Mat rectify(const cv::Mat& raw, const Camera& cam) {
        cv::Mat oriented = raw, result;
        if (cam.rotation >= 0) cv::rotate(raw, oriented, cam.rotation);
        cv::remap(oriented, result, cam.map_x, cam.map_y, cv::INTER_LINEAR);
        return result;
    }

public:
    cv::Size size;
    double fx, fy, cx, cy, baseline;

    Rig(const std::string& path, cv::Size left_size, cv::Size right_size) {
        cv::FileStorage file(path, cv::FileStorage::READ);
        if (!file.isOpened()) throw std::runtime_error("Cannot open rig: " + path);
        const auto dims = file["image_size"];
        if (!dims.isSeq() || dims.size() != 2) throw std::runtime_error("Missing rig image size");
        size = {int(dims[0]), int(dims[1])};
        const auto pl = matrix(file, "P_left", 3, 4), pr = matrix(file, "P_right", 3, 4);
        fx = pl.at<double>(0, 0);
        fy = pl.at<double>(1, 1);
        cx = pl.at<double>(0, 2);
        cy = pl.at<double>(1, 2);
        if (fx <= 0 || fy <= 0 || pr.at<double>(0, 0) <= 0 ||
            pr.at<double>(0, 3) >= 0 || pr.at<double>(1, 3) != 0 || pr.at<double>(0, 2) != cx)
            throw std::runtime_error("Expected a rectified horizontal stereo rig with positive disparity");
        baseline = -pr.at<double>(0, 3) / pr.at<double>(0, 0);
        left_ = camera(file, "left", pl, left_size);
        right_ = camera(file, "right", pr, right_size);
    }

    cv::Vec3d imuInMapperAxes(const cv::Vec3d& sensor) const {
        // measured mount: upright left-camera optical axes (right, down, forward) = (-X, -Z, -Y)
        const cv::Vec3d optical(-sensor[0], -sensor[2], -sensor[1]);
        const cv::Vec3d rectified = left_.rectification * optical;
        return {rectified[2], rectified[0], rectified[1]};  // mapper: forward, right, down
    }

    cv::Mat left(const cv::Mat& raw) const { return rectify(raw, left_); }
    cv::Mat right(const cv::Mat& raw) const { return rectify(raw, right_); }
};

}  // namespace stereo
