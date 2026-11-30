#include "front/rvio_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "front/extrinsic_report.h"
#include "front/video_time.h"
#include "io/session_io.h"
#include "rvio2/InputBuffer.h"
#include "rvio2/System.h"

namespace front {
namespace {

std::string shell_quote(const std::string& value) {
    std::string quoted = "'";
    for (char c : value) {
        if (c == '\'')
            quoted += "'\\''";
        else
            quoted.push_back(c);
    }
    quoted += "'";
    return quoted;
}

std::vector<int64_t> read_frame_times_ns(const std::string& video_path) {
    const std::string command =
        "ffprobe -v error -select_streams v:0 -show_entries frame=pts_time "
        "-of csv=p=0 " + shell_quote(video_path) + " 2>/dev/null";

    std::vector<int64_t> stamps;
    FILE* pipe = ::popen(command.c_str(), "r");
    if (!pipe)
        return stamps;

    char line[256];
    while (std::fgets(line, sizeof(line), pipe)) {
        double seconds = 0.0;
        if (std::sscanf(line, "%lf", &seconds) == 1)
            stamps.push_back(static_cast<int64_t>(seconds * 1e9 + 0.5));
    }
    ::pclose(pipe);

    if (stamps.empty())
        return stamps;
    const int64_t origin = stamps.front();
    for (int64_t& stamp : stamps)
        stamp -= origin;
    return stamps;
}

bool probe_geometry(const std::string& video_path, int* width, int* height,
                    double* fps) {
    const std::string command =
        "ffprobe -v error -select_streams v:0 "
        "-show_entries stream=width,height,avg_frame_rate -of csv=p=0 " +
        shell_quote(video_path) + " 2>/dev/null";

    FILE* pipe = ::popen(command.c_str(), "r");
    if (!pipe)
        return false;

    char line[128] = {};
    const bool read = std::fgets(line, sizeof(line), pipe) != nullptr;
    ::pclose(pipe);
    if (!read)
        return false;

    int probed_width = 0;
    int probed_height = 0;
    int numerator = 0;
    int denominator = 1;
    if (std::sscanf(line, "%d,%d,%d/%d", &probed_width, &probed_height,
                    &numerator, &denominator) < 2)
        return false;
    if (probed_width <= 0 || probed_height <= 0)
        return false;

    *width = probed_width;
    *height = probed_height;
    if (fps && numerator > 0 && denominator > 0)
        *fps = static_cast<double>(numerator) / static_cast<double>(denominator);
    return true;
}

void sort_by_stamp(std::vector<session_io::ImuSample>* rows, const char* name) {
    const auto ordered = [](const session_io::ImuSample& a,
                            const session_io::ImuSample& b) {
        return a.ts_ntp_ns < b.ts_ntp_ns;
    };
    if (std::is_sorted(rows->begin(), rows->end(), ordered))
        return;

    std::stable_sort(rows->begin(), rows->end(), ordered);
    std::fprintf(stderr,
                 "[p4-vio] warning: %s rows were not time ordered; sorted by "
                 "ts_ntp_ns\n", name);
}

std::string escape_json(const std::string& text) {
    std::string out;
    for (char c : text) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
            out.push_back(c);
        } else if (c == '\n') {
            out += "\\n";
        } else {
            out.push_back(c);
        }
    }
    return out;
}

void write_static_init_report(const std::string& directory,
                              const RVIO2::StaticInitReport& report) {
    const std::string path = directory + "/vio_init.json";
    FILE* file = std::fopen(path.c_str(), "w");
    if (!file)
        return;

    std::fprintf(
        file,
        "{\n"
        "  \"attempted\": %s,\n"
        "  \"static_ok\": %s,\n"
        "  \"disabled\": %s,\n"
        "  \"window_s\": %.6f,\n"
        "  \"window_rot_deg\": %.4f,\n"
        "  \"mean_rate_dps\": %.4f,\n"
        "  \"accel_norm_ms2\": %.4f,\n"
        "  \"elapsed_s\": %.3f,\n"
        "  \"bg_norm_dps\": %.4f\n"
        "}\n",
        report.attempted ? "true" : "false",
        report.ok ? "true" : "false",
        report.disabled ? "true" : "false",
        report.window_seconds, report.window_rotation_deg,
        report.mean_rate_dps, report.accel_norm, report.elapsed_seconds,
        report.bg_norm_dps);
    std::fclose(file);
}

void write_calibration_report(const std::string& directory,
                              RVIO2::System& system) {
    Eigen::Vector4f q_ci;
    Eigen::Vector4f q_seed;
    Eigen::Vector3f t_ci;
    Eigen::Vector3f t_seed;
    double td = 0.0;
    double td_seed = 0.0;
    system.GetCalib(&q_ci, &t_ci, &td);
    system.GetSeed(&q_seed, &t_seed, &td_seed);

    ExtrinsicEstimate estimate;
    for (int i = 0; i < 4; ++i) {
        estimate.q_ci[i] = static_cast<double>(q_ci(i));
        estimate.q_seed[i] = static_cast<double>(q_seed(i));
    }
    for (int i = 0; i < 3; ++i) {
        estimate.t_ci[i] = static_cast<double>(t_ci(i));
        estimate.td_s = td;
        estimate.td_seed_s = td_seed;
    }

    ExtrinsicReport report = evaluate_extrinsic(estimate);
    const int clamps = system.PoseStepClampCount();
    const float max_clamped = system.MaxPoseStepClampedDeg();
    const float limit = system.PoseStepLimitDeg();

    if (clamps > 0) {
        char warning[256];
        std::snprintf(warning, sizeof(warning),
                      "rotation trust region clamped %d update(s) "
                      "(largest %.2f deg, limit %.2f deg)",
                      clamps, max_clamped, limit);
        report.warnings.emplace_back(warning);
    }

    std::string warnings = "[";
    for (size_t i = 0; i < report.warnings.size(); ++i) {
        if (i)
            warnings += ", ";
        warnings += "\"" + escape_json(report.warnings[i]) + "\"";
    }
    warnings += "]";

    const std::string path = directory + "/t_bc0_online.json";
    FILE* file = std::fopen(path.c_str(), "w");
    if (!file)
        return;

    std::fprintf(
        file,
        "{\n"
        "  \"q_ci_xyzw\": [%.9f, %.9f, %.9f, %.9f],\n"
        "  \"seed_q_ci_xyzw\": [%.9f, %.9f, %.9f, %.9f],\n"
        "  \"t_ci\": [%.6f, %.6f, %.6f],\n"
        "  \"t_ci_seed\": [%.6f, %.6f, %.6f],\n"
        "  \"td_s\": %.9f,\n"
        "  \"td_seed_s\": %.9f,\n"
        "  \"t_ci_norm_m\": %.6f,\n"
        "  \"q_ci_from_seed_deg\": %.3f,\n"
        "  \"q_ci_from_identity_deg\": %.3f,\n"
        "  \"warnings\": %s,\n"
        "  \"pose_step_clamps\": %d,\n"
        "  \"max_pose_step_clamped_deg\": %.3f,\n"
        "  \"pose_step_limit_deg\": %.3f,\n"
        "  \"rejected_nonfinite_updates\": %d,\n"
        "  \"calib_frozen\": %s\n"
        "}\n",
        q_ci(0), q_ci(1), q_ci(2), q_ci(3),
        q_seed(0), q_seed(1), q_seed(2), q_seed(3),
        t_ci(0), t_ci(1), t_ci(2),
        t_seed(0), t_seed(1), t_seed(2),
        td, td_seed,
        report.translation_norm_m, report.seed_angle_deg,
        report.identity_angle_deg, warnings.c_str(),
        clamps, max_clamped, limit,
        system.RejectedNonFiniteUpdateCount(),
        system.CalibFrozen() ? "true" : "false");
    std::fclose(file);

    for (const std::string& warning : report.warnings)
        std::fprintf(stderr, "[p4-vio] warning: %s\n", warning.c_str());
}

session_io::PoseSample convert_pose(const RVIO2::PoseOutput& pose) {
    session_io::PoseSample output;
    output.ts_ns = static_cast<int64_t>(pose.Timestamp * 1e9);
    // qkG is (x, y, z, w) and already world-from-body. The GT file is
    // scalar-first; do not conjugate.
    output.q[0] = pose.qkG(3);
    output.q[1] = pose.qkG(0);
    output.q[2] = pose.qkG(1);
    output.q[3] = pose.qkG(2);
    output.p[0] = pose.pGk(0);
    output.p[1] = pose.pGk(1);
    output.p[2] = pose.pGk(2);
    return output;
}

std::string parent_directory(const std::string& path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? std::string(".") : path.substr(0, slash);
}

}  // namespace

int run_rvio(const RvioOptions& options) {
    std::vector<session_io::ImuSample> rows;
    std::string error;
    if (!session_io::read_imu_csv(options.imu_csv, &rows, &error)) {
        std::fprintf(stderr, "[p4-vio] %s\n", error.c_str());
        return 1;
    }

    std::vector<session_io::ImuSample> gyro_rows;
    std::vector<session_io::ImuSample> accel_rows;
    for (const session_io::ImuSample& row : rows) {
        if (row.has_gyro)
            gyro_rows.push_back(row);
        if (row.has_accel)
            accel_rows.push_back(row);
    }
    if (gyro_rows.size() < 2 || accel_rows.size() < 2) {
        std::fprintf(stderr, "[p4-vio] too few gyro or accel rows in %s\n",
                     options.imu_csv.c_str());
        return 1;
    }
    sort_by_stamp(&gyro_rows, "gyro");
    sort_by_stamp(&accel_rows, "accel");

    std::printf("[p4-vio] IMU rows: %zu gyro, %zu accel\n",
                gyro_rows.size(), accel_rows.size());

    cv::FileStorage settings(options.settings_file, cv::FileStorage::READ);
    if (!settings.isOpened()) {
        std::fprintf(stderr, "[p4-vio] cannot open settings: %s\n",
                     options.settings_file.c_str());
        return 1;
    }
    const int expected_width = static_cast<int>(settings["Camera.width"]);
    const int expected_height = static_cast<int>(settings["Camera.height"]);
    const double expected_fps = static_cast<double>(settings["Camera.fps"]);
    if (expected_width <= 0 || expected_height <= 0 || expected_fps <= 0.0) {
        std::fprintf(stderr, "[p4-vio] settings must define Camera.width, "
                             "Camera.height and Camera.fps\n");
        return 1;
    }

    int video_width = 0;
    int video_height = 0;
    double video_fps = expected_fps;
    if (probe_geometry(options.video_path, &video_width, &video_height,
                       &video_fps)) {
        if (video_width != expected_width || video_height != expected_height) {
            std::fprintf(stderr,
                         "[p4-vio] video is %dx%d but settings expect %dx%d; "
                         "intrinsics are capture-mode specific\n",
                         video_width, video_height, expected_width,
                         expected_height);
            return 1;
        }
        if (std::fabs(video_fps - expected_fps) > 1.0) {
            std::fprintf(stderr,
                         "[p4-vio] warning: container averages %.3f fps, "
                         "settings say %.3f\n", video_fps, expected_fps);
        }
    } else {
        std::fprintf(stderr, "[p4-vio] warning: could not probe video "
                             "geometry; using settings\n");
    }

    const int64_t t0_ns = resolve_video_t0_ns(options, gyro_rows.front().ts_ntp_ns);
    std::printf("[p4-vio] frame zero at %lld ns\n",
                static_cast<long long>(t0_ns));

    const std::vector<int64_t> frame_times = read_frame_times_ns(options.video_path);
    if (frame_times.empty()) {
        std::fprintf(stderr, "[p4-vio] warning: no frame PTS available; using "
                             "the nominal %.3f fps grid\n", expected_fps);
    } else {
        std::printf("[p4-vio] %zu frame timestamps, %.3f s span\n",
                    frame_times.size(), frame_times.back() * 1e-9);
    }

    std::unique_ptr<RVIO2::System> system;
    try {
        system.reset(new RVIO2::System(options.settings_file));
    } catch (const std::exception& exception) {
        std::fprintf(stderr, "[p4-vio] %s\n", exception.what());
        return 1;
    }

    const std::string decode_command =
        "ffmpeg -v error -nostdin -i " + shell_quote(options.video_path) +
        " -fps_mode passthrough -f rawvideo -pix_fmt gray -";
    FILE* video = ::popen(decode_command.c_str(), "r");
    if (!video) {
        std::fprintf(stderr, "[p4-vio] cannot start ffmpeg\n");
        return 1;
    }

    const size_t frame_bytes =
        static_cast<size_t>(expected_width) * static_cast<size_t>(expected_height);
    std::vector<uint8_t> frame_buffer(frame_bytes);
    std::vector<session_io::PoseSample> poses;

    size_t accel_index = 0;
    size_t gyro_index = 0;
    double last_imu_time = -1.0;
    int frame_count = 0;

    const auto accel_at = [&](int64_t stamp_ns, double out[3]) {
        while (accel_index + 1 < accel_rows.size() &&
               accel_rows[accel_index + 1].ts_ntp_ns <= stamp_ns)
            ++accel_index;

        const session_io::ImuSample& first = accel_rows[accel_index];
        if (accel_index + 1 >= accel_rows.size()) {
            for (int i = 0; i < 3; ++i)
                out[i] = first.accel_g[i];
            return;
        }

        const session_io::ImuSample& second = accel_rows[accel_index + 1];
        const double span = static_cast<double>(second.ts_ntp_ns - first.ts_ntp_ns);
        const double fraction = span > 0.0
            ? static_cast<double>(stamp_ns - first.ts_ntp_ns) / span
            : 0.0;
        for (int i = 0; i < 3; ++i)
            out[i] = first.accel_g[i] +
                     fraction * (second.accel_g[i] - first.accel_g[i]);
    };

    const auto push_imu_until = [&](double end_time) {
        for (; gyro_index < gyro_rows.size(); ++gyro_index) {
            const session_io::ImuSample& row = gyro_rows[gyro_index];
            const double stamp = static_cast<double>(row.ts_ntp_ns) * 1e-9;
            if (stamp > end_time)
                break;

            double accel[3];
            accel_at(row.ts_ntp_ns, accel);

            auto* sample = new RVIO2::ImuData();
            sample->AngularVel = Eigen::Vector3f(
                static_cast<float>(row.gyro_dps[0] * M_PI / 180.0),
                static_cast<float>(row.gyro_dps[1] * M_PI / 180.0),
                static_cast<float>(row.gyro_dps[2] * M_PI / 180.0));
            sample->LinearAccel = Eigen::Vector3f(
                static_cast<float>(accel[0] * 9.80665),
                static_cast<float>(accel[1] * 9.80665),
                static_cast<float>(accel[2] * 9.80665));
            sample->Timestamp = stamp;
            sample->TimeInterval = last_imu_time >= 0.0
                ? stamp - last_imu_time
                : 0.0;
            last_imu_time = stamp;
            system->PushImuData(sample);
        }
    };

    const auto drain_poses = [&]() {
        while (true) {
            RVIO2::PoseOutput pose;
            if (!system->run(&pose))
                break;
            if (pose.qkG.norm() > 0.5f)
                poses.push_back(convert_pose(pose));
        }
    };

    while (true) {
        const size_t read = std::fread(frame_buffer.data(), 1, frame_bytes, video);
        if (read < frame_bytes)
            break;

        const int64_t relative_ns =
            static_cast<size_t>(frame_count) < frame_times.size()
                ? frame_times[static_cast<size_t>(frame_count)]
                : static_cast<int64_t>(frame_count * 1e9 / expected_fps);
        const double frame_time =
            static_cast<double>(t0_ns + relative_ns) * 1e-9;
        ++frame_count;

        push_imu_until(frame_time + 0.005);

        auto* image = new RVIO2::ImageData();
        image->Image = cv::Mat(expected_height, expected_width, CV_8UC1,
                               frame_buffer.data()).clone();
        image->Timestamp = frame_time;
        system->PushImageData(image);

        drain_poses();
        if (system->Fatal())
            break;
        if (frame_count % 480 == 0) {
            std::printf("[p4-vio] %d frames, %zu poses\n",
                        frame_count, poses.size());
        }
    }

    if (system->Fatal()) {
        std::fprintf(stderr, "[p4-vio] estimator stopped on a non-finite "
                             "state; no GT written\n");
        ::pclose(video);
        return 1;
    }

    const int decode_status = ::pclose(video);
    if (decode_status != 0) {
        std::fprintf(stderr, "[p4-vio] warning: ffmpeg exited with status %d\n",
                     decode_status);
    }
    if (!frame_times.empty() &&
        static_cast<size_t>(frame_count) != frame_times.size()) {
        std::fprintf(stderr,
                     "[p4-vio] warning: decoded %d frames but ffprobe listed "
                     "%zu timestamps\n", frame_count, frame_times.size());
    }

    push_imu_until(1e18);
    drain_poses();

    const std::string output_directory = parent_directory(options.out_csv);
    {
        std::error_code directory_error;
        std::filesystem::create_directories(output_directory, directory_error);
    }
    write_static_init_report(output_directory, system->GetInit());
    if (!poses.empty())
        write_calibration_report(output_directory, *system);

    if (!session_io::write_gt_csv(options.out_csv, poses, &error)) {
        std::fprintf(stderr, "[p4-vio] %s\n", error.c_str());
        return 1;
    }

    std::printf("[p4-vio] %d frames -> %zu poses -> %s\n",
                frame_count, poses.size(), options.out_csv.c_str());
    return poses.empty() ? 2 : 0;
}

}  // namespace front
