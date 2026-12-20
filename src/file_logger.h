#pragma once

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>

namespace ecodrive
{

enum class FileLogSeverity
{
    info,
    warning,
    error
};

// Synchronous, bounded file logger. Informational messages are buffered in
// small batches; warnings/errors flush immediately. The current log rotates to
// one .previous backup before it can exceed the configured size.
class FileLogger
{
public:
    FileLogger() = default;
    FileLogger(const FileLogger&) = delete;
    FileLogger& operator=(const FileLogger&) = delete;
    ~FileLogger();

    bool open(
        const std::string& path,
        std::uint64_t maximum_bytes,
        bool rotate_on_limit = true);
    bool write(const char* message, FileLogSeverity severity = FileLogSeverity::info);
    void flush();
    void close();

    bool is_open() const;
    std::string path() const;
    std::string last_error() const;
    std::uint64_t bytes_written() const;
    std::size_t buffered_message_count() const;

private:
    bool rotate_locked();
    bool write_locked(const char* message, FileLogSeverity severity);
    void set_error_locked(const char* message);

    mutable std::mutex mutex_;
    std::ofstream output_;
    std::string path_;
    std::string last_error_;
    std::uint64_t maximum_bytes_ = 0;
    std::uint64_t bytes_written_ = 0;
    bool rotate_on_limit_ = true;
    std::size_t buffered_messages_ = 0;
};

} // namespace ecodrive
