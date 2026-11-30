// Frame-anchor resolution: an explicit CLI value wins, then the phone's video
// start, then the recording-start boundary, then the first IMU sample.

#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

#include "front/rvio_runner.h"
#include "front/video_time.h"

namespace fs = std::filesystem;

namespace {

int failures = 0;

void write_text(const fs::path& path, const std::string& contents) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path);
    output << contents;
}

void expect_equal(int64_t actual, int64_t expected, const char* label) {
    if (actual == expected)
        return;
    std::fprintf(stderr, "FAIL %s: got %lld, expected %lld\n", label,
                 static_cast<long long>(actual),
                 static_cast<long long>(expected));
    ++failures;
}

}  // namespace

int main() {
    const fs::path root = fs::temp_directory_path() /
        ("p4-vio-anchor-" + std::to_string(static_cast<long long>(::getpid())));
    fs::remove_all(root);
    fs::create_directories(root / "phone");
    fs::create_directories(root / "composer");

    const int64_t video_start = 1794742388534045363LL;
    const int64_t boundary = video_start - 650000000LL;
    const int64_t first_imu = video_start + 936700000LL;

    write_text(root / "phone" / "meta.json",
               "{\n  \"video_start_utc_ns\": " + std::to_string(video_start) +
               ",\n  \"start_boundary_utc_ns\": " + std::to_string(boundary) +
               "\n}\n");
    write_text(root / "composer" / "vio_imu.csv", "ts_ntp_ns,ts_mono_ns\n");

    front::RvioOptions options;
    options.imu_csv = (root / "composer" / "vio_imu.csv").string();
    options.meta_json_path = (root / "phone" / "meta.json").string();

    expect_equal(front::resolve_video_t0_ns(options, first_imu), video_start,
                 "phone video start");

    options.video_t0_ns = video_start + 123;
    expect_equal(front::resolve_video_t0_ns(options, first_imu),
                 video_start + 123, "explicit --video-t0-ns");
    options.video_t0_ns = 0;

    write_text(root / "phone" / "boundary.json",
               "{\"start_boundary_utc_ns\": " + std::to_string(boundary) + "}\n");
    options.meta_json_path = (root / "phone" / "boundary.json").string();
    expect_equal(front::resolve_video_t0_ns(options, first_imu), boundary,
                 "start boundary fallback");

    options.meta_json_path = (root / "phone" / "missing.json").string();
    expect_equal(front::resolve_video_t0_ns(options, first_imu), first_imu,
                 "first IMU fallback");

    write_text(root / "composer" / "meta.json",
               "{\"video_start_utc_ns\": " + std::to_string(video_start) + "}\n");
    options.meta_json_path.clear();
    expect_equal(front::resolve_video_t0_ns(options, first_imu), video_start,
                 "metadata beside the IMU file");

    write_text(root / "phone" / "invalid.json",
               "{\"video_start_utc_ns\": 0, \"start_boundary_utc_ns\": -5}\n");
    options.meta_json_path = (root / "phone" / "invalid.json").string();
    expect_equal(front::resolve_video_t0_ns(options, first_imu), first_imu,
                 "non-positive metadata ignored");

    fs::remove_all(root);
    if (failures) {
        std::fprintf(stderr, "%d frame-anchor check(s) failed\n", failures);
        return 1;
    }
    std::printf("frame anchor: all checks passed\n");
    return 0;
}
