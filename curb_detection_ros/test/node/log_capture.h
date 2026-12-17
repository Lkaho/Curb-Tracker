#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <rcutils/logging.h>

/**
 * @file
 * @brief In-process capture of the rcutils log output, for assertions on log
 *        messages (port plan 10.1, P25).
 *
 * installLogCapture() must be called after rclcpp::init() (which installs the
 * rclcpp output handler). The capture handler records every message and then
 * calls the previous handler, so the console output is unchanged.
 */

namespace curb_detection {
namespace test {

namespace detail {

/// One captured message: logger name and formatted text.
struct LogRecord {
  std::string logger;
  std::string text;
};

inline std::mutex& logMutex() {
  static std::mutex mutex;
  return mutex;
}

inline std::vector<LogRecord>& logRecords() {
  static std::vector<LogRecord> records;
  return records;
}

inline rcutils_logging_output_handler_t& previousHandler() {
  static rcutils_logging_output_handler_t handler = nullptr;
  return handler;
}

/// Formats @p format with a copy of @p args (the caller's list stays usable).
inline std::string formatMessage(const char* format, va_list* args) {
  va_list length_args;
  va_copy(length_args, *args);
  const int length = std::vsnprintf(nullptr, 0, format, length_args);
  va_end(length_args);
  if (length <= 0) {
    return std::string();
  }
  std::string text(static_cast<std::size_t>(length) + 1, '\0');
  va_list text_args;
  va_copy(text_args, *args);
  std::vsnprintf(&text[0], text.size(), format, text_args);
  va_end(text_args);
  text.resize(static_cast<std::size_t>(length));
  return text;
}

inline void captureHandler(const rcutils_log_location_t* location, int severity, const char* name,
                           rcutils_time_point_value_t timestamp, const char* format,
                           va_list* args) {
  std::string text = formatMessage(format, args);
  {
    std::lock_guard<std::mutex> lock(logMutex());
    logRecords().push_back(LogRecord{name != nullptr ? name : "", std::move(text)});
  }
  if (previousHandler() != nullptr) {
    previousHandler()(location, severity, name, timestamp, format, args);
  }
}

}  // namespace detail

/// Installs the capture handler; calling it again has no effect.
inline void installLogCapture() {
  if (rcutils_logging_get_output_handler() == &detail::captureHandler) {
    return;
  }
  detail::previousHandler() = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(&detail::captureHandler);
}

/**
 * @brief Number of captured messages whose logger name equals @p logger (an
 *        empty string matches any logger) and whose text contains @p text.
 */
inline std::size_t countLogs(const std::string& logger, const std::string& text) {
  std::lock_guard<std::mutex> lock(detail::logMutex());
  std::size_t count = 0;
  for (const detail::LogRecord& record : detail::logRecords()) {
    if ((logger.empty() || record.logger == logger) &&
        record.text.find(text) != std::string::npos) {
      ++count;
    }
  }
  return count;
}

}  // namespace test
}  // namespace curb_detection
