#include "common/infrastructure/log.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <mutex>

namespace {

std::mutex g_mutex;
std::FILE *g_file = nullptr;
std::atomic<int> g_level{static_cast<int>(lcf::common::LogLevel::kInfo)};

const char *level_name(lcf::common::LogLevel level) {
    switch (level) {
        case lcf::common::LogLevel::kDebug: return "debug";
        case lcf::common::LogLevel::kInfo: return "info";
        case lcf::common::LogLevel::kWarn: return "warn";
        case lcf::common::LogLevel::kError: return "error";
    }
    return "info";
}

const char *short_name(const char *path) {
    const char *slash = path;
    for (const char *p = path; *p != '\0'; ++p) {
        if (*p == '/' || *p == '\\') slash = p + 1;
    }
    return slash;
}

}  // namespace

namespace lcf::common {

void Logger::init(const std::string &file_path, bool enable_file, int level) {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_level.store(level);
    if (g_file != nullptr) {
        std::fclose(g_file);
        g_file = nullptr;
    }
    if (enable_file && !file_path.empty()) {
        g_file = std::fopen(file_path.c_str(), "a");
        if (g_file == nullptr) {
            std::fprintf(stderr, "[warn] cannot open log file %s, console only\n",
                         file_path.c_str());
        }
    }
}

void Logger::shutdown() {
    std::lock_guard<std::mutex> lock(g_mutex);
    if (g_file != nullptr) {
        std::fflush(g_file);
        std::fclose(g_file);
        g_file = nullptr;
    }
}

bool Logger::enabled(LogLevel level) { return static_cast<int>(level) >= g_level.load(); }

void Logger::write(LogLevel level, const char *file, int line, const std::string &message) {
    char stamp[32] = {0};
    const std::time_t now = std::time(nullptr);
    std::tm broken{};
    localtime_r(&now, &broken);
    std::strftime(stamp, sizeof(stamp), "%H:%M:%S", &broken);

    std::lock_guard<std::mutex> lock(g_mutex);
    std::fprintf(stderr, "[%s][%s] %s:%d %s\n", stamp, level_name(level), short_name(file),
                 line, message.c_str());
    if (g_file != nullptr) {
        std::fprintf(g_file, "[%s][%s] %s:%d %s\n", stamp, level_name(level), short_name(file),
                     line, message.c_str());
        std::fflush(g_file);
    }
}

}  // namespace lcf::common
