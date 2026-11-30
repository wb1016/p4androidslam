// p4-vio: file front-end that turns a recorded session into a GT trajectory.
//
// Only the R-VIO2 estimator is supported. The IMU input must be the P4 stream
// already mapped onto the camera timeline by the clock-alignment stage; the
// phone IMU is a clock reference, not a GT sensor.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>

#include "front/rvio_runner.h"

namespace {

constexpr const char* kVersion = "0.1.0";

void print_usage(FILE* stream) {
    std::fprintf(stream,
        "usage: p4-vio --vio rvio2 --settings FILE --session DIR\n"
        "              [--out FILE] [--video FILE] [--imu FILE]\n"
        "              [--video-t0-ns NS] [--help] [--version]\n"
        "\n"
        "  --vio rvio2       estimator (the only supported mode)\n"
        "  --settings FILE   R-VIO2 settings (OpenCV FileStorage YAML)\n"
        "  --session DIR     session root containing phone/ and composer/\n"
        "  --out FILE        default: DIR/composer/gt_orientation.csv\n"
        "  --video FILE      default: the video_*.mp4 under DIR/phone\n"
        "  --imu FILE        default: DIR/composer/vio_imu.csv\n"
        "  --video-t0-ns NS  UTC stamp of frame zero; default: phone meta\n");
}

bool file_exists(const std::string& path) {
    std::error_code error;
    return std::filesystem::is_regular_file(path, error);
}

std::string find_phone_video(const std::string& phone_directory) {
    std::error_code error;
    if (!std::filesystem::is_directory(phone_directory, error))
        return std::string();

    for (const auto& entry :
         std::filesystem::directory_iterator(phone_directory, error)) {
        const std::string name = entry.path().filename().string();
        if (name.rfind("video_", 0) == 0 && name.size() > 4 &&
            name.compare(name.size() - 4, 4, ".mp4") == 0) {
            return entry.path().string();
        }
    }
    return std::string();
}

}  // namespace

int main(int argc, char** argv) {
    std::string mode;
    std::string session;
    std::string settings;
    std::string output;
    std::string video;
    std::string imu;
    int64_t video_t0_ns = 0;

    for (int i = 1; i < argc; ++i) {
        const char* argument = argv[i];
        if (!std::strcmp(argument, "--help") || !std::strcmp(argument, "-h")) {
            print_usage(stdout);
            return 0;
        }
        if (!std::strcmp(argument, "--version")) {
            std::printf("p4-vio %s\n", kVersion);
            return 0;
        }
        if (!std::strcmp(argument, "--vio") && i + 1 < argc) {
            mode = argv[++i];
        } else if (!std::strcmp(argument, "--session") && i + 1 < argc) {
            session = argv[++i];
        } else if (!std::strcmp(argument, "--settings") && i + 1 < argc) {
            settings = argv[++i];
        } else if (!std::strcmp(argument, "--out") && i + 1 < argc) {
            output = argv[++i];
        } else if (!std::strcmp(argument, "--video") && i + 1 < argc) {
            video = argv[++i];
        } else if (!std::strcmp(argument, "--imu") && i + 1 < argc) {
            imu = argv[++i];
        } else if (!std::strcmp(argument, "--video-t0-ns") && i + 1 < argc) {
            video_t0_ns = std::strtoll(argv[++i], nullptr, 10);
        } else {
            std::fprintf(stderr, "p4-vio: unknown or incomplete argument: %s\n",
                         argument);
            print_usage(stderr);
            return 2;
        }
    }

    if (mode != "rvio2") {
        std::fprintf(stderr, "p4-vio: --vio rvio2 is required\n");
        return 2;
    }
    if (settings.empty() || session.empty()) {
        std::fprintf(stderr, "p4-vio: --settings and --session are required\n");
        return 2;
    }
    if (!file_exists(settings)) {
        std::fprintf(stderr, "p4-vio: settings file not found: %s\n",
                     settings.c_str());
        return 2;
    }

    if (output.empty())
        output = session + "/composer/gt_orientation.csv";

    if (video.empty())
        video = find_phone_video(session + "/phone");
    if (video.empty()) {
        std::fprintf(stderr, "p4-vio: no video_*.mp4 under %s/phone\n",
                     session.c_str());
        return 2;
    }

    if (imu.empty())
        imu = session + "/composer/vio_imu.csv";
    if (!file_exists(imu)) {
        std::fprintf(stderr,
                     "p4-vio: clock-mapped IMU input not found: %s\n"
                     "Run the clock-alignment stage first; the phone IMU is "
                     "not a GT input.\n", imu.c_str());
        return 2;
    }

    front::RvioOptions options;
    options.settings_file = settings;
    options.video_path = video;
    options.imu_csv = imu;
    options.meta_json_path = session + "/phone/meta.json";
    options.out_csv = output;
    options.video_t0_ns = video_t0_ns;

    std::printf("[p4-vio] session: %s\n", session.c_str());
    std::printf("[p4-vio] imu:     %s\n", imu.c_str());
    std::printf("[p4-vio] video:   %s\n", video.c_str());
    std::printf("[p4-vio] output:  %s\n", output.c_str());
    return front::run_rvio(options);
}
