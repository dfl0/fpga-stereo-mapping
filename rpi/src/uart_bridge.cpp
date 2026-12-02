// Bridge between the FPGA UART stream and the mapper (live_mapper reads our stdout).
//
// FPGA packets (fpga/rtl/uart_controller.v, all multi-byte fields MSB first):
//   IMU: MAGIC(4) | 0x01 | imu_ts(8) | accel xyz, gyro xyz (6 x int16)            = 25 bytes
//   CAM: MAGIC(4) | 0x02 (cam1) / 0x03 (cam2) | frame_ts(8) | row(1) | Y row(160) = 174 bytes
//   MAGIC = A5 5A C3 3C, timestamps are microseconds since FPGA reset
//   cameras send Y (brightness) only, one row per packet
//
// What the bridge does:
//   1. stationary start: averages the first STATIONARY_SAMPLES IMU samples (keep the device
//      still) to get gravity and gyro bias, then writes the FVIO_STREAM header
//   2. builds each camera's frames from row packets (frames missing rows are dropped)
//   3. pairs cam1 (left) and cam2 (right) frames whose timestamps are close
//   4. writes IMU samples and stereo frames to stdout in timestamp order
//      (the mapper rejects a frame older than an IMU sample it already processed, and a frame
//      finishes arriving well after its timestamp, so IMU samples are held back IMU_DELAY_S)
//
// Usage:
//   uart_bridge DEVICE [options]        live, e.g. /dev/ttyUSB1
//   uart_bridge --capture FILE [options] replay a raw byte dump of the UART
// Options (camera values are placeholders until the cameras are calibrated):
//   --fx F --fy F --cx F --cy F   intrinsics in pixels at 160x120
//   --baseline M                  distance between the cameras in meters
//   --disparities N --block N     stereo matcher settings (N multiple of 16 / odd)
//   --sgbm                        use SGBM instead of BM
//   --max-skew-ms T               max timestamp difference for a left/right pair
//   --swap                        cam2 is the left camera
//   --baud B                      serial baud rate (default 12000000)

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include <asm/termbits.h>  // termios2 / BOTHER: custom baud rates like 12 Mbaud
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include "stream_writer.hpp"
#include "stereo_rig.hpp"

namespace {

constexpr std::array<uint8_t, 4> MAGIC{0xA5, 0x5A, 0xC3, 0x3C};
constexpr uint8_t TYPE_IMU = 0x01, TYPE_CAM1 = 0x02, TYPE_CAM2 = 0x03;
constexpr int WIDTH = 160, HEIGHT = 120;
constexpr size_t HEADER_BYTES = 4 + 1 + 8;               // magic | type | ts
constexpr size_t IMU_PACKET_BYTES = HEADER_BYTES + 12;   // + imu data
constexpr size_t CAM_PACKET_BYTES = HEADER_BYTES + 1 + WIDTH;  // + row | Y row

// ICM-20948 full-scale ranges: +/-2 g, +/-250 deg/s
constexpr double ACCEL_SCALE = 9.80665 / 16384.0;       // LSB -> m/s^2
constexpr double GYRO_SCALE = CV_PI / (180.0 * 131.0);  // LSB -> rad/s

constexpr int STATIONARY_SAMPLES = 100;   // ~1 s at 100 Hz
constexpr double IMU_DELAY_S = 0.25;      // hold IMU samples until earlier camera frames can arrive
constexpr double STATS_PERIOD_S = 5.0;

struct Options {
    std::string device;
    std::string pair_dir, rig_path;
    bool capture = false;
    int baud = 12'000'000;
    // fallback geometry for streams without a rig calibration
    double fx = 140, fy = 140, cx = WIDTH / 2.0, cy = HEIGHT / 2.0;
    double baseline = 0.06;
    int disparities = 32, block = 11;
    bool sgbm = false, swap = false;
    double max_skew_s = 0.020;
};

void systemError(const char* operation) {
    throw std::system_error(errno, std::generic_category(), operation);
}

// termios2 is used so any baud rate works (plain termios stops at 4 Mbaud)
void configureSerial(int fd, int baud) {
    termios2 tio{};
    if (ioctl(fd, TCGETS2, &tio) < 0) systemError("read serial settings");
    tio.c_iflag = 0;                                 // raw input
    tio.c_oflag = 0;                                 // raw output
    tio.c_lflag = 0;                                 // no echo / line editing
    tio.c_cflag = CS8 | CREAD | CLOCAL | BOTHER;     // 8N1, no flow control, custom baud
    tio.c_ispeed = tio.c_ospeed = static_cast<speed_t>(baud);
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;
    if (ioctl(fd, TCSETS2, &tio) < 0) systemError("set serial settings");
    if (ioctl(fd, TCFLSH, TCIFLUSH) < 0) systemError("flush serial input");
}

uint64_t readU64(const uint8_t* p) {
    uint64_t value = 0;
    for (int i = 0; i < 8; ++i) value = (value << 8) | p[i];
    return value;
}

int16_t readI16(const uint8_t* p) {
    return static_cast<int16_t>((p[0] << 8) | p[1]);
}

struct CameraFrame {
    uint64_t ts = 0;
    cv::Mat y;  // HEIGHT x WIDTH, CV_8UC1
};

class CameraAssembler {
public:
    CameraAssembler() : rows_(HEIGHT, WIDTH, CV_8UC1) {}

    std::optional<CameraFrame> addRow(uint64_t ts, int row, const uint8_t* data) {
        std::optional<CameraFrame> done;
        if (collecting_ && ts != ts_) done = finish();  // new frame started
        if (!collecting_) {
            collecting_ = true;
            ts_ = ts;
            seen_.assign(HEIGHT, false);
            seen_count_ = 0;
        }
        if (row < HEIGHT) {
            std::memcpy(rows_.ptr(row), data, WIDTH);
            if (!seen_[row]) ++seen_count_;
            seen_[row] = true;
        }
        if (row == HEIGHT - 1) {
            auto last = finish();
            if (last) done = last;
        }
        return done;
    }

    int incomplete = 0;  // frames dropped for missing rows

private:
    std::optional<CameraFrame> finish() {
        collecting_ = false;
        if (seen_count_ != HEIGHT) {
            ++incomplete;
            return std::nullopt;
        }
        return CameraFrame{ts_, rows_.clone()};
    }

    cv::Mat rows_;
    std::vector<bool> seen_;
    int seen_count_ = 0;
    uint64_t ts_ = 0;
    bool collecting_ = false;
};

class Bridge {
public:
    explicit Bridge(const Options& options) : opt_(options) {
        if (!opt_.rig_path.empty() && opt_.pair_dir.empty()) {
            cv::Size raw(WIDTH, HEIGHT);
            rig_.emplace(opt_.rig_path, raw, raw);
            if (rig_->size.width <= opt_.disparities + opt_.block)
                throw std::runtime_error("Matcher settings do not fit the rectified image");
        }
    }

    bool pairSaved() const { return !opt_.pair_dir.empty() && pairs_ != 0; }

    void parse(std::vector<uint8_t>& buffer) {
        size_t pos = 0;
        for (;;) {
            auto magic = std::search(buffer.begin() + pos, buffer.end(), MAGIC.begin(), MAGIC.end());
            size_t start = magic - buffer.begin();
            if (magic == buffer.end()) {
                // keep a possible partial magic at the end
                start = buffer.size() >= MAGIC.size() - 1 ? buffer.size() - (MAGIC.size() - 1) : 0;
                skipped_ += start - pos;
                pos = start;
                break;
            }
            if (start > pos) {
                skipped_ += start - pos;
                ++resyncs_;
            }
            pos = start;
            if (buffer.size() - pos < MAGIC.size() + 1) break;  // wait for the type byte
            const uint8_t type = buffer[pos + MAGIC.size()];
            size_t size = 0;
            if (type == TYPE_IMU) size = IMU_PACKET_BYTES;
            else if (type == TYPE_CAM1 || type == TYPE_CAM2) size = CAM_PACKET_BYTES;
            if (!size) {  // not a real packet start
                ++pos;
                ++skipped_;
                ++resyncs_;
                continue;
            }
            if (buffer.size() - pos < size) break;  // wait for the rest of the packet
            handlePacket(type, buffer.data() + pos);
            pos += size;
            if (pairSaved()) break;
        }
        buffer.erase(buffer.begin(), buffer.begin() + pos);
    }

    // end of a capture: write the IMU samples still held back
    void finish() {
        if (started_) flushImu(latest_imu_s_);
    }

    void printStats(bool force = false) {
        if (!force && latest_imu_s_ - last_stats_s_ < STATS_PERIOD_S) return;
        last_stats_s_ = latest_imu_s_;
        std::cerr << "[bridge] t=" << latest_imu_s_ << "s  imu " << imu_count_
                  << "  frames cam1 " << frames_[0] << " cam2 " << frames_[1]
                  << "  pairs " << pairs_ << "  dropped: incomplete "
                  << cams_[0].incomplete + cams_[1].incomplete << " unpaired " << unpaired_
                  << " late " << late_ << "  resyncs " << resyncs_ << '\n';
    }

private:
    void handlePacket(uint8_t type, const uint8_t* p) {
        const uint64_t ts = readU64(p + MAGIC.size() + 1);
        const uint8_t* body = p + HEADER_BYTES;
        if (type == TYPE_IMU) {
            if (opt_.pair_dir.empty()) handleImu(ts, body);
        } else {
            const int cam = (type == TYPE_CAM1) ? 0 : 1;
            if (auto frame = cams_[cam].addRow(ts, body[0], body + 1)) {
                ++frames_[cam];
                handleFrame(cam, std::move(*frame));
            }
        }
    }

    void handleImu(uint64_t ts, const uint8_t* body) {
        const double t = ts * 1e-6;
        if (have_imu_ && t <= latest_imu_s_) return;  // out of order / FPGA reset
        have_imu_ = true;
        latest_imu_s_ = t;
        ++imu_count_;

        mapping::ImuSample s{};
        s.time = t;
        for (int i = 0; i < 3; ++i) {
            s.acceleration[i] = readI16(body + 2 * i) * ACCEL_SCALE;
            s.angular_velocity[i] = readI16(body + 6 + 2 * i) * GYRO_SCALE;
        }

        if (rig_) {
            s.acceleration = rig_->imuInMapperAxes(s.acceleration);
            s.angular_velocity = rig_->imuInMapperAxes(s.angular_velocity);
        }

        if (!started_) {
            accel_sum_ += s.acceleration;
            gyro_sum_ += s.angular_velocity;
            if (++stationary_count_ < STATIONARY_SAMPLES) return;
            writeHeader(t);
            return;
        }

        s.angular_velocity -= gyro_bias_;
        imu_queue_.push_back(s);
        flushImu(t - IMU_DELAY_S);
        printStats();
    }

    void writeHeader(double t) {
        mapping::Config config;
        config.camera = {opt_.fx, opt_.fy, opt_.cx, opt_.cy, opt_.baseline};
        if (rig_) config.camera = {rig_->fx, rig_->fy, rig_->cx, rig_->cy, rig_->baseline};
        config.imu_pose = true;
        config.matcher = opt_.sgbm ? stereo::MatcherAlgorithm::Sgbm : stereo::MatcherAlgorithm::Bm;
        config.disparities = opt_.disparities;
        config.block_size = opt_.block;
        config.max_depth_m = 20.0f;
        // at rest the accelerometer measures -gravity in the initial pose
        config.gravity = -accel_sum_ / STATIONARY_SAMPLES;
        config.initial_time = t;
        gyro_bias_ = gyro_sum_ / STATIONARY_SAMPLES;
        last_out_s_ = t;
        started_ = true;
        if (!writeStreamHeader(std::cout, config, rig_ ? rig_->size : cv::Size(WIDTH, HEIGHT)) || !std::cout.flush())
            throw std::runtime_error("Cannot write mapper stream header");
        std::cerr << "[bridge] stationary start done: |g| = " << cv::norm(config.gravity)
                  << " m/s^2 (expect ~9.8), gyro bias = " << gyro_bias_ << " rad/s\n";
    }

    void flushImu(double t) {
        while (!imu_queue_.empty() && imu_queue_.front().time <= t) {
            mapping::StreamEvent event{};
            event.kind = mapping::StreamEvent::Kind::Imu;
            event.imu = imu_queue_.front();
            imu_queue_.pop_front();
            last_out_s_ = event.imu.time;
            if (!writeStreamEvent(std::cout, event))
                throw std::runtime_error("Cannot write mapper stream");
        }
        if (!std::cout.flush()) throw std::runtime_error("Cannot write mapper stream");
    }

    void handleFrame(int cam, CameraFrame frame) {
        const int other = 1 - cam;
        if (latest_[cam]) ++unpaired_;  // previous frame of this camera never got a partner
        latest_[cam] = std::move(frame);
        if (!latest_[other]) return;
        const double t_this = latest_[cam]->ts * 1e-6;
        const double t_other = latest_[other]->ts * 1e-6;
        if (std::abs(t_this - t_other) > opt_.max_skew_s) {
            // too far apart: the older one will never get a partner, drop it
            if (t_other < t_this) latest_[other].reset();
            else latest_[cam].reset();
            ++unpaired_;
            return;
        }
        const int left = opt_.swap ? 1 : 0;
        writePair(*latest_[left], *latest_[1 - left], std::max(t_this, t_other));
        latest_[0].reset();
        latest_[1].reset();
    }

    void writePair(const CameraFrame& left, const CameraFrame& right, double t) {
        if (!opt_.pair_dir.empty()) {
            const std::filesystem::path dir(opt_.pair_dir);
            if (!std::filesystem::create_directory(dir))
                throw std::runtime_error("Pair directory already exists: " + opt_.pair_dir);
            if (!cv::imwrite((dir / "left.png").string(), left.y) ||
                !cv::imwrite((dir / "right.png").string(), right.y))
                throw std::runtime_error("Cannot save stereo pair");
            std::ofstream times(dir / "timestamps.csv");
            times << "left_us,right_us\n" << left.ts << ',' << right.ts << '\n';
            times.close();
            if (!times) throw std::runtime_error("Cannot save pair timestamps");
            ++pairs_;
            return;
        }
        if (!started_ || t < last_out_s_) {  // before the header, or IMU already written past it
            ++late_;
            return;
        }
        flushImu(t);  // IMU samples before the frame go first
        mapping::StreamEvent event{};
        event.kind = mapping::StreamEvent::Kind::Frame;
        event.frame_number = pairs_++;
        event.frame.time = t;
        cv::cvtColor(rig_ ? rig_->left(left.y) : left.y, event.frame.left, cv::COLOR_GRAY2BGR);
        event.frame.right = rig_ ? rig_->right(right.y) : right.y;
        last_out_s_ = t;
        if (!writeStreamEvent(std::cout, event) || !std::cout.flush())
            throw std::runtime_error("Cannot write mapper stream");
    }

    Options opt_;
    std::optional<stereo::Rig> rig_;
    CameraAssembler cams_[2];
    std::optional<CameraFrame> latest_[2];
    std::deque<mapping::ImuSample> imu_queue_;

    bool started_ = false, have_imu_ = false;
    int stationary_count_ = 0;
    cv::Vec3d accel_sum_{}, gyro_sum_{}, gyro_bias_{};
    double latest_imu_s_ = 0, last_out_s_ = 0, last_stats_s_ = 0;

    long imu_count_ = 0, frames_[2] = {0, 0};
    int pairs_ = 0, unpaired_ = 0, late_ = 0, resyncs_ = 0;
    size_t skipped_ = 0;
};

Options parseOptions(int argc, char** argv) {
    Options o;
    bool manual_geometry = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error("Missing value for " + arg);
            return argv[++i];
        };
        if (arg == "--fx" || arg == "--fy" || arg == "--cx" || arg == "--cy" || arg == "--baseline")
            manual_geometry = true;
        if (arg == "--capture") { o.capture = true; o.device = value(); }
        else if (arg == "--rig") o.rig_path = value();
        else if (arg == "--save-pair") o.pair_dir = value();
        else if (arg == "--baud") o.baud = std::stoi(value());
        else if (arg == "--fx") o.fx = std::stod(value());
        else if (arg == "--fy") o.fy = std::stod(value());
        else if (arg == "--cx") o.cx = std::stod(value());
        else if (arg == "--cy") o.cy = std::stod(value());
        else if (arg == "--baseline") o.baseline = std::stod(value());
        else if (arg == "--disparities") o.disparities = std::stoi(value());
        else if (arg == "--block") o.block = std::stoi(value());
        else if (arg == "--max-skew-ms") o.max_skew_s = std::stod(value()) * 1e-3;
        else if (arg == "--sgbm") o.sgbm = true;
        else if (arg == "--swap") o.swap = true;
        else if (!arg.empty() && arg[0] != '-' && o.device.empty()) o.device = arg;
        else throw std::runtime_error("Unknown option " + arg);
    }
    if (manual_geometry && !o.rig_path.empty())
        throw std::runtime_error("Use either --rig or manual camera geometry");
    if (o.device.empty()) throw std::runtime_error("No UART device or capture file given");
    if (o.disparities < 16 || o.disparities % 16 || o.block < 5 || o.block % 2 == 0 ||
        WIDTH <= o.disparities + o.block)
        throw std::runtime_error("Matcher settings don't fit a 160x120 image");
    return o;
}

}  // namespace

int main(int argc, char** argv) {
    std::ios::sync_with_stdio(false);
    try {
        const Options options = parseOptions(argc, argv);
        const int fd = open(options.device.c_str(), O_RDONLY | O_NOCTTY);
        if (fd < 0) systemError("open UART input");
        if (!options.capture) configureSerial(fd, options.baud);
        std::cerr << "[bridge] reading " << options.device
                  << (options.capture ? " (capture)" : "");
        if (!options.pair_dir.empty())
            std::cerr << "; saving one raw stereo pair to " << options.pair_dir << '\n';
        else std::cerr << "; keep the device still for the first " << STATIONARY_SAMPLES
                  << " IMU samples\n";

        Bridge bridge(options);
        std::vector<uint8_t> buffer;
        uint8_t chunk[65536];
        while (!bridge.pairSaved()) {
            const ssize_t n = read(fd, chunk, sizeof(chunk));
            if (n < 0 && errno == EINTR) continue;
            if (n < 0) systemError("read UART");
            if (n == 0) {
                if (!options.capture) throw std::runtime_error("Serial device disconnected");
                break;  // end of capture file
            }
            buffer.insert(buffer.end(), chunk, chunk + n);
            bridge.parse(buffer);
        }
        bridge.finish();
        bridge.printStats(true);
        if (!options.pair_dir.empty() && !bridge.pairSaved())
            throw std::runtime_error("Input ended without a complete stereo pair");
        close(fd);
    } catch (const std::exception& error) {
        std::cerr << "Usage: uart_bridge DEVICE | --capture FILE [--rig FILE --save-pair NEW_DIR --fx F --fy F --cx F --cy F "
                     "--baseline M --disparities N --block N --sgbm --max-skew-ms T --swap --baud B]\n"
                  << error.what() << '\n';
        return 1;
    }
}
