#include "front/video_time.h"

#include <cstdio>
#include <string>

#include "front/rvio_runner.h"

namespace front {
namespace {

std::string read_file(const std::string& path) {
    FILE* file = std::fopen(path.c_str(), "rb");
    if (!file)
        return std::string();

    std::string contents;
    char block[4096];
    size_t count = 0;
    while ((count = std::fread(block, 1, sizeof(block), file)) > 0)
        contents.append(block, count);
    std::fclose(file);
    return contents;
}

bool integer_field(const std::string& document, const char* name,
                   int64_t* value) {
    const std::string quoted = std::string("\"") + name + "\"";
    size_t position = document.find(quoted);
    if (position == std::string::npos)
        return false;

    position += quoted.size();
    while (position < document.size() &&
           (document[position] == ' ' || document[position] == '\t' ||
            document[position] == '\n' || document[position] == '\r'))
        ++position;
    if (position >= document.size() || document[position] != ':')
        return false;
    ++position;

    long long parsed = 0;
    if (std::sscanf(document.c_str() + position, " %lld", &parsed) != 1)
        return false;
    if (parsed <= 0)
        return false;

    *value = static_cast<int64_t>(parsed);
    return true;
}

std::string metadata_path(const RvioOptions& options) {
    if (!options.meta_json_path.empty())
        return options.meta_json_path;

    const size_t slash = options.imu_csv.find_last_of('/');
    const std::string directory =
        slash == std::string::npos ? std::string(".") : options.imu_csv.substr(0, slash);
    return directory + "/meta.json";
}

}  // namespace

int64_t resolve_video_t0_ns(const RvioOptions& options, int64_t first_imu_ns) {
    if (options.video_t0_ns != 0)
        return options.video_t0_ns;

    const std::string metadata = read_file(metadata_path(options));
    int64_t value = 0;
    if (integer_field(metadata, "video_start_utc_ns", &value))
        return value;
    if (integer_field(metadata, "start_boundary_utc_ns", &value))
        return value;
    return first_imu_ns;
}

}  // namespace front
