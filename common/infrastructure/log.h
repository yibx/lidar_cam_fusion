#pragma once

// Process-wide logger. Levels are numeric so the TensorRT log callback can be
// compared without referencing version-specific enumerators.
#include <sstream>
#include <string>

namespace lcf::common {

enum class LogLevel : int { kDebug = 0, kInfo = 1, kWarn = 2, kError = 3 };

class Logger {
public:
    static void init(const std::string &file_path, bool enable_file, int level);
    static void shutdown();
    static bool enabled(LogLevel level);
    static void write(LogLevel level, const char *file, int line, const std::string &message);
};

}  // namespace lcf::common

#define LCF_LOG(level, message)                                                   \
    do {                                                                          \
        if (::lcf::common::Logger::enabled(level)) {                              \
            std::ostringstream lcf_log_stream__;                                  \
            lcf_log_stream__ << message;                                          \
            ::lcf::common::Logger::write(level, __FILE__, __LINE__,               \
                                         lcf_log_stream__.str());                 \
        }                                                                         \
    } while (0)

#define LOG_DEBUG(message) LCF_LOG(::lcf::common::LogLevel::kDebug, message)
#define LOG_INFO(message) LCF_LOG(::lcf::common::LogLevel::kInfo, message)
#define LOG_WARN(message) LCF_LOG(::lcf::common::LogLevel::kWarn, message)
#define LOG_ERROR(message) LCF_LOG(::lcf::common::LogLevel::kError, message)
