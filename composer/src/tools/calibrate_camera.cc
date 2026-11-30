// Checkerboard intrinsic calibration for the recorder's capture mode.
//
// Frames are decoded through ffmpeg (gray, presentation-timestamp passthrough)
// and only frames on which the full board is visible contribute a view. The
// output is the set of Camera.* lines for the settings file plus an optional
// JSON summary.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#if defined(__has_include)
#if __has_include(<opencv2/objdetect.hpp>)
#include <opencv2/objdetect.hpp>  // chessboard detector moved here in OpenCV 5
#endif
#endif

namespace {

std::string quote(const std::string& text) {
    std::string out = "'";
    for (char c : text) {
        if (c == '\'')
            out += "'\\''";
        else
            out.push_back(c);
    }
    out += "'";
    return out;
}

void usage() {
    std::fprintf(stderr,
        "usage: p4-calib --video FILE [options]\n"
        "  --board WxH      inner corners (default 9x6)\n"
        "  --stride N       use every Nth frame (default 4)\n"
        "  --square M       square edge in metres (default 0.01775)\n"
        "  --max-views N    uniformly keep at most N views (0 = all)\n"
        "  --trim PX        drop views above PX mean reprojection error\n"
        "  --model M        full | k1k2p12 | k1k2 (default full)\n"
        "  --out FILE       write a JSON summary\n");
}

struct Options {
    std::string video;
    std::string output_json;
    std::string model = "full";
    int board_width = 9;
    int board_height = 6;
    int stride = 4;
    int max_views = 0;
    double square = 0.01775;
    double trim = 0.0;
};

bool parse_options(int argc, char** argv, Options* options) {
    for (int i = 1; i < argc; ++i) {
        const char* argument = argv[i];
        if (!std::strcmp(argument, "--video") && i + 1 < argc) {
            options->video = argv[++i];
        } else if (!std::strcmp(argument, "--board") && i + 1 < argc) {
            if (std::sscanf(argv[++i], "%dx%d", &options->board_width,
                            &options->board_height) != 2)
                return false;
        } else if (!std::strcmp(argument, "--stride") && i + 1 < argc) {
            options->stride = std::atoi(argv[++i]);
        } else if (!std::strcmp(argument, "--square") && i + 1 < argc) {
            options->square = std::atof(argv[++i]);
        } else if (!std::strcmp(argument, "--max-views") && i + 1 < argc) {
            options->max_views = std::atoi(argv[++i]);
        } else if (!std::strcmp(argument, "--trim") && i + 1 < argc) {
            options->trim = std::atof(argv[++i]);
        } else if (!std::strcmp(argument, "--model") && i + 1 < argc) {
            options->model = argv[++i];
        } else if (!std::strcmp(argument, "--out") && i + 1 < argc) {
            options->output_json = argv[++i];
        } else {
            return false;
        }
    }
    return !options->video.empty() && options->stride > 0 &&
           options->board_width > 2 && options->board_height > 2 &&
           options->max_views >= 0 && options->trim >= 0.0;
}

bool probe_size(const std::string& video, int* width, int* height) {
    const std::string command =
        "ffprobe -v error -select_streams v:0 -show_entries stream=width,height "
        "-of csv=p=0 " + quote(video) + " 2>/dev/null";
    FILE* pipe = ::popen(command.c_str(), "r");
    if (!pipe)
        return false;

    char line[64] = {};
    const bool read = std::fgets(line, sizeof(line), pipe) != nullptr;
    ::pclose(pipe);
    if (!read)
        return false;

    return std::sscanf(line, "%d,%d", width, height) == 2 && *width > 0 &&
           *height > 0;
}

bool parse_model(const std::string& name, int* flags) {
    if (name == "full") {
        *flags = 0;
        return true;
    }
    if (name == "k1k2p12") {
        *flags = cv::CALIB_FIX_K3;
        return true;
    }
    if (name == "k1k2") {
        *flags = cv::CALIB_FIX_K3 | cv::CALIB_ZERO_TANGENT_DIST;
        return true;
    }
    return false;
}

void per_view_errors(const std::vector<std::vector<cv::Point3f>>& objects,
                     const std::vector<std::vector<cv::Point2f>>& corners,
                     const std::vector<cv::Mat>& rotations,
                     const std::vector<cv::Mat>& translations,
                     const cv::Mat& camera, const cv::Mat& distortion,
                     std::vector<double>* errors) {
    errors->assign(rotations.size(), 0.0);
    for (size_t view = 0; view < rotations.size(); ++view) {
        std::vector<cv::Point2f> projected;
        cv::projectPoints(objects[view], rotations[view], translations[view],
                          camera, distortion, projected);

        double sum = 0.0;
        size_t count = 0;
        for (size_t point = 0;
             point < projected.size() && point < corners[view].size(); ++point) {
            const double dx = projected[point].x - corners[view][point].x;
            const double dy = projected[point].y - corners[view][point].y;
            sum += std::sqrt(dx * dx + dy * dy);
            ++count;
        }
        (*errors)[view] = count ? sum / static_cast<double>(count) : 0.0;
    }
}

double percentile(std::vector<double> values, double fraction) {
    if (values.empty())
        return 0.0;
    std::sort(values.begin(), values.end());
    const size_t index = static_cast<size_t>(
        fraction * static_cast<double>(values.size() - 1));
    return values[index];
}

}  // namespace

int main(int argc, char** argv) {
    Options options;
    if (!parse_options(argc, argv, &options)) {
        usage();
        return 2;
    }

    int flags = 0;
    if (!parse_model(options.model, &flags)) {
        std::fprintf(stderr, "p4-calib: unknown --model '%s'\n",
                     options.model.c_str());
        return 2;
    }

    int width = 0;
    int height = 0;
    if (!probe_size(options.video, &width, &height)) {
        std::fprintf(stderr, "p4-calib: cannot read video geometry\n");
        return 1;
    }

    const cv::Size board(options.board_width, options.board_height);
    std::vector<cv::Point3f> lattice;
    for (int row = 0; row < options.board_height; ++row) {
        for (int column = 0; column < options.board_width; ++column) {
            lattice.emplace_back(static_cast<float>(column * options.square),
                                 static_cast<float>(row * options.square),
                                 0.0f);
        }
    }

    const std::string decode_command =
        "ffmpeg -v error -nostdin -i " + quote(options.video) +
        " -fps_mode passthrough -f rawvideo -pix_fmt gray -";
    FILE* video = ::popen(decode_command.c_str(), "r");
    if (!video) {
        std::fprintf(stderr, "p4-calib: cannot start ffmpeg\n");
        return 1;
    }

    const size_t frame_bytes =
        static_cast<size_t>(width) * static_cast<size_t>(height);
    std::vector<uint8_t> frame(frame_bytes);
    std::vector<std::vector<cv::Point3f>> objects;
    std::vector<std::vector<cv::Point2f>> corners;
    long frame_number = 0;
    long selected = 0;

    while (std::fread(frame.data(), 1, frame_bytes, video) == frame_bytes) {
        ++frame_number;
        if ((frame_number - 1) % options.stride != 0)
            continue;
        ++selected;

        cv::Mat image(height, width, CV_8UC1, frame.data());
        std::vector<cv::Point2f> detected;
        if (!cv::findChessboardCorners(
                image, board, detected,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE))
            continue;

        cv::cornerSubPix(image, detected, cv::Size(11, 11), cv::Size(-1, -1),
                         cv::TermCriteria(cv::TermCriteria::EPS +
                                              cv::TermCriteria::COUNT,
                                          30, 0.001));
        corners.push_back(detected);
        objects.push_back(lattice);
        if (frame_number % 1200 == 0) {
            std::printf("[p4-calib] %ld frames, %zu views\n",
                        frame_number, corners.size());
            std::fflush(stdout);
        }
    }
    const int decode_status = ::pclose(video);
    if (decode_status != 0)
        std::fprintf(stderr, "p4-calib: warning: ffmpeg exited %d\n",
                     decode_status);

    const double hit_rate = selected > 0
        ? 100.0 * static_cast<double>(corners.size()) / static_cast<double>(selected)
        : 0.0;
    std::printf("[p4-calib] %ld frames, %ld selected, %zu views (%.0f%%)\n",
                frame_number, selected, corners.size(), hit_rate);

    if (corners.size() < 10) {
        std::fprintf(stderr,
                     "p4-calib: need at least 10 complete board views; "
                     "record more of the frame and more tilt\n");
        return 1;
    }

    if (options.max_views > 0 &&
        static_cast<int>(corners.size()) > options.max_views) {
        const size_t total = corners.size();
        const size_t keep = static_cast<size_t>(options.max_views);
        std::vector<std::vector<cv::Point2f>> kept_corners;
        std::vector<std::vector<cv::Point3f>> kept_objects;
        for (size_t i = 0; i < keep; ++i) {
            const size_t index = i * total / keep;
            kept_corners.push_back(corners[index]);
            kept_objects.push_back(objects[index]);
        }
        corners.swap(kept_corners);
        objects.swap(kept_objects);
    }

    cv::Mat camera = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat distortion;
    std::vector<cv::Mat> rotations;
    std::vector<cv::Mat> translations;
    std::vector<double> errors;
    double rms = 0.0;

    const int passes = options.trim > 0.0 ? 2 : 1;
    for (int pass = 0; pass < passes; ++pass) {
        rms = cv::calibrateCamera(objects, corners, cv::Size(width, height),
                                  camera, distortion, rotations, translations,
                                  flags);
        per_view_errors(objects, corners, rotations, translations, camera,
                        distortion, &errors);

        if (pass + 1 >= passes)
            break;

        std::vector<std::vector<cv::Point2f>> kept_corners;
        std::vector<std::vector<cv::Point3f>> kept_objects;
        for (size_t i = 0; i < errors.size(); ++i) {
            if (errors[i] <= options.trim) {
                kept_corners.push_back(corners[i]);
                kept_objects.push_back(objects[i]);
            }
        }
        if (kept_corners.size() < 10 ||
            kept_corners.size() == corners.size())
            break;
        corners.swap(kept_corners);
        objects.swap(kept_objects);
    }

    cv::Mat coefficients = cv::Mat::zeros(5, 1, CV_64F);
    const int count = distortion.rows * distortion.cols;
    for (int i = 0; i < count && i < 5; ++i)
        coefficients.at<double>(i) = distortion.at<double>(i);

    const double fx = camera.at<double>(0, 0);
    const double fy = camera.at<double>(1, 1);
    const double cx = camera.at<double>(0, 2);
    const double cy = camera.at<double>(1, 2);
    const double k1 = coefficients.at<double>(0);
    const double k2 = coefficients.at<double>(1);
    const double p1 = coefficients.at<double>(2);
    const double p2 = coefficients.at<double>(3);
    const double k3 = coefficients.at<double>(4);

    double tilt_min = 1e9;
    double tilt_max = -1e9;
    double distance_min = 1e18;
    double distance_max = -1e18;
    for (size_t i = 0; i < rotations.size(); ++i) {
        cv::Matx33d rotation;
        cv::Rodrigues(rotations[i], rotation);
        const double tilt = std::acos(std::min(1.0, std::fabs(rotation(2, 2)))) *
                            180.0 / M_PI;
        tilt_min = std::min(tilt_min, tilt);
        tilt_max = std::max(tilt_max, tilt);
        const double z = translations[i].at<double>(2);
        distance_min = std::min(distance_min, z);
        distance_max = std::max(distance_max, z);
    }

    const double median_error = percentile(errors, 0.5);
    const double p95_error = percentile(errors, 0.95);
    std::printf("[p4-calib] %zu views, rms %.4f px, per-view median %.3f / "
                "p95 %.3f, tilt %.1f..%.1f deg, distance %.2f..%.2f m\n",
                corners.size(), rms, median_error, p95_error, tilt_min,
                tilt_max, distance_min, distance_max);

    struct Gate {
        bool failed;
        const char* message;
    };
    const Gate gates[] = {
        {std::fabs(fx - fy) / std::max(fx, 1.0) > 0.05,
         "fx and fy differ by more than 5%"},
        {std::fabs(cx - width / 2.0) > 0.10 * width,
         "principal point cx is far from the image centre"},
        {std::fabs(cy - height / 2.0) > 0.10 * height,
         "principal point cy is far from the image centre"},
        {std::fabs(k1) > 1.0 || std::fabs(k2) > 1.0,
         "radial distortion is outside |k| <= 1"},
        {std::fabs(p1) > 0.1 || std::fabs(p2) > 0.1,
         "tangential distortion is outside |p| <= 0.1"},
        {fx < 400.0 || fx > 3000.0 || fy < 400.0 || fy > 3000.0,
         "focal length is outside 400..3000 px"},
        {p95_error > 2.0,
         "95th percentile reprojection error exceeds 2 px"},
        {tilt_max - tilt_min < 20.0,
         "board tilt range is under 20 deg"},
    };

    bool rejected = false;
    for (const Gate& gate : gates) {
        if (gate.failed) {
            std::fprintf(stderr, "p4-calib: reject: %s\n", gate.message);
            rejected = true;
        }
    }
    if (rejected)
        std::fprintf(stderr, "p4-calib: do not copy these values\n");

    std::printf(
        "\nCamera.fx: %.4f\n"
        "Camera.fy: %.4f\n"
        "Camera.cx: %.4f\n"
        "Camera.cy: %.4f\n"
        "Camera.k1: %.9g\n"
        "Camera.k2: %.9g\n"
        "Camera.k3: %.9g\n"
        "Camera.p1: %.9g\n"
        "Camera.p2: %.9g\n",
        fx, fy, cx, cy, k1, k2, k3, p1, p2);

    if (!options.output_json.empty()) {
        FILE* output = std::fopen(options.output_json.c_str(), "w");
        if (output) {
            std::fprintf(output,
                "{\n"
                "  \"rms_px\": %.6f,\n"
                "  \"views\": %zu,\n"
                "  \"width\": %d,\n"
                "  \"height\": %d,\n"
                "  \"fx\": %.6f,\n"
                "  \"fy\": %.6f,\n"
                "  \"cx\": %.6f,\n"
                "  \"cy\": %.6f,\n"
                "  \"k1\": %.12g,\n"
                "  \"k2\": %.12g,\n"
                "  \"k3\": %.12g,\n"
                "  \"p1\": %.12g,\n"
                "  \"p2\": %.12g\n"
                "}\n",
                rms, corners.size(), width, height, fx, fy, cx, cy,
                k1, k2, k3, p1, p2);
            std::fclose(output);
        }
    }

    return (rms > 2.0 || rejected) ? 1 : 0;
}
