#ifndef RUIKANG_COMMON_PATH_UTILS_HPP
#define RUIKANG_COMMON_PATH_UTILS_HPP

#include <cstdlib>
#include <limits.h>
#include <string>
#include <unistd.h>

namespace ruikang {
namespace common {

inline std::string envOrDefault(const char* name, const char* default_value) {
    const char* value = std::getenv(name);
    return value && *value ? std::string(value) : std::string(default_value);
}

namespace path_detail {

inline bool isAbsolutePath(const std::string& path) {
    return !path.empty() && path.front() == '/';
}

inline std::string parentPath(const std::string& path) {
    const std::size_t slash = path.find_last_of('/');
    if (slash == std::string::npos || slash == 0) {
        return slash == 0 ? "/" : ".";
    }
    return path.substr(0, slash);
}

inline std::string joinPath(const std::string& base, const std::string& relative) {
    if (base.empty() || base == ".") return relative;
    if (base.back() == '/') return base + relative;
    return base + "/" + relative;
}

} // namespace path_detail

inline std::string exampleRootPath() {
    char buffer[PATH_MAX] = {};
    const ssize_t count = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
    if (count <= 0) {
        return ".";
    }
    buffer[count] = '\0';

    // RobotMain is normally built as example/cpp_core/build/RobotMain.
    const std::string exe_dir = path_detail::parentPath(std::string(buffer));
    const std::string cpp_core_dir = path_detail::parentPath(exe_dir);
    return path_detail::parentPath(cpp_core_dir);
}

inline std::string resolveExamplePath(const std::string& path) {
    if (path.empty() || path_detail::isAbsolutePath(path)) {
        return path;
    }
    return path_detail::joinPath(exampleRootPath(), path);
}

inline std::string envOrExamplePath(const char* name, const char* default_relative_path) {
    const char* value = std::getenv(name);
    if (value && *value) {
        return resolveExamplePath(value);
    }
    return resolveExamplePath(default_relative_path);
}

} // namespace common
} // namespace ruikang

#endif // RUIKANG_COMMON_PATH_UTILS_HPP
