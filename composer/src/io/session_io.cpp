#include "io/session_io.h"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace session_io {
namespace {

bool parse_i64(const std::string& field, int64_t* value) {
    if (field.empty())
        return false;
    errno = 0;
    char* end = nullptr;
    const long long parsed = std::strtoll(field.c_str(), &end, 10);
    if (end == field.c_str() || *end != '\0' || errno == ERANGE)
        return false;
    *value = static_cast<int64_t>(parsed);
    return true;
}

bool parse_f64(const std::string& field, double* value) {
    if (field.empty())
        return false;
    errno = 0;
    char* end = nullptr;
    const double parsed = std::strtod(field.c_str(), &end);
    if (end == field.c_str() || *end != '\0' || errno == ERANGE)
        return false;
    *value = parsed;
    return true;
}

bool split_row(const std::string& line, std::string fields[9]) {
    int count = 0;
    std::string current;
    for (char c : line) {
        if (c == ',') {
            if (count >= 9)
                return false;
            fields[count++] = current;
            current.clear();
        } else {
            current.push_back(c);
        }
    }
    if (count >= 9)
        return false;
    fields[count++] = current;
    return count == 9;
}

bool parse_row(const std::string& line, ImuSample* sample) {
    std::string fields[9];
    if (!split_row(line, fields))
        return false;

    if (!parse_i64(fields[0], &sample->ts_ntp_ns) ||
        !parse_i64(fields[1], &sample->ts_mono_ns))
        return false;

    if (!fields[2].empty() && !parse_i64(fields[2], &sample->ts_gps_ns))
        return false;

    sample->has_gyro = !fields[3].empty() || !fields[4].empty() ||
                       !fields[5].empty();
    sample->has_accel = !fields[6].empty() || !fields[7].empty() ||
                        !fields[8].empty();

    if (sample->has_gyro) {
        for (int i = 0; i < 3; ++i) {
            if (!parse_f64(fields[3 + i], &sample->gyro_dps[i]))
                return false;
        }
    }
    if (sample->has_accel) {
        for (int i = 0; i < 3; ++i) {
            if (!parse_f64(fields[6 + i], &sample->accel_g[i]))
                return false;
        }
    }
    return true;
}

void create_parent_directories(const std::string& path) {
    const std::filesystem::path parent =
        std::filesystem::path(path).parent_path();
    if (!parent.empty()) {
        std::error_code error;
        std::filesystem::create_directories(parent, error);
    }
}

}  // namespace

bool read_imu_csv(const std::string& path, std::vector<ImuSample>* samples,
                  std::string* error) {
    std::ifstream input(path);
    if (!input) {
        if (error)
            *error = "cannot open IMU CSV: " + path;
        return false;
    }

    std::string line;
    if (!std::getline(input, line)) {
        if (error)
            *error = "empty IMU CSV: " + path;
        return false;
    }
    if (!line.empty() && line.back() == '\r')
        line.pop_back();
    static const char kHeader[] =
        "ts_ntp_ns,ts_mono_ns,ts_gps_ns,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g";
    if (line != kHeader) {
        if (error)
            *error = "unexpected IMU CSV header in " + path;
        return false;
    }

    samples->clear();
    while (std::getline(input, line)) {
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (line.empty())
            continue;

        ImuSample sample;
        if (!parse_row(line, &sample)) {
            if (error)
                *error = "malformed IMU row in " + path + ": " + line;
            return false;
        }

        samples->push_back(sample);
    }
    return true;
}

bool write_gt_csv(const std::string& path, const std::vector<PoseSample>& poses,
                  std::string* error) {
    create_parent_directories(path);

    std::ofstream output(path);
    if (!output) {
        if (error)
            *error = "cannot open GT output: " + path;
        return false;
    }

    output << "ts_ns,qw,qx,qy,qz,px,py,pz\n";
    char row[256];
    for (const PoseSample& pose : poses) {
        std::snprintf(row, sizeof(row),
                      "%lld,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%.6f\n",
                      static_cast<long long>(pose.ts_ns),
                      pose.q[0], pose.q[1], pose.q[2], pose.q[3],
                      pose.p[0], pose.p[1], pose.p[2]);
        output << row;
    }
    return static_cast<bool>(output);
}

}  // namespace session_io
