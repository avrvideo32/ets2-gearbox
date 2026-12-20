#include "file_logger.h"

#include "file_path_utils.h"

#include <windows.h>

#include <algorithm>
#include <filesystem>
#include <string>
#include <system_error>

namespace ecodrive
{
namespace
{
constexpr std::size_t INFO_FLUSH_INTERVAL = 16;
constexpr const char* LOG_INITIALIZED = "=== EcoDrive Telemetry Log Initialized ===";
constexpr const char* LOG_CLOSED = "=== EcoDrive Telemetry Log Closed ===";
}

FileLogger::~FileLogger()
{
    close();
}

bool FileLogger::open(
    const std::string& path,
    std::uint64_t maximum_bytes,
    bool rotate_on_limit)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (output_.is_open())
        return true;

    const std::size_t minimum_marker_bytes =
        std::max(std::string(LOG_INITIALIZED).size(),
                 std::string(LOG_CLOSED).size()) + 1;
    if (path.empty() || maximum_bytes < minimum_marker_bytes)
    {
        set_error_locked("EcoDrive: file logger needs a valid path and a size limit large enough for its lifecycle markers.");
        return false;
    }

    path_ = path;
    maximum_bytes_ = maximum_bytes;
    rotate_on_limit_ = rotate_on_limit;
    bytes_written_ = 0;
    buffered_messages_ = 0;
    last_error_.clear();

    output_.open(
        native_path_from_utf8(path_),
        std::ios::out | std::ios::app | std::ios::binary);
    if (!output_.is_open())
    {
        set_error_locked("EcoDrive: failed to open ecodrive.log.");
        return false;
    }

    std::error_code error;
    const std::uintmax_t existing_size =
        std::filesystem::file_size(native_path_from_utf8(path_), error);
    if (error && error != std::errc::no_such_file_or_directory)
    {
        output_.close();
        set_error_locked("EcoDrive: could not determine ecodrive.log size.");
        return false;
    }

    bytes_written_ = error ? 0 : static_cast<std::uint64_t>(existing_size);
    if (bytes_written_ >= maximum_bytes_)
    {
        if (rotate_on_limit_ && rotate_locked())
        {
            // A new active file is ready.
        }
        else
        {
            if (!rotate_on_limit_)
                set_error_locked("EcoDrive: session log already reached its size limit.");
            if (output_.is_open())
                output_.close();
            return false;
        }
    }

    if (!write_locked(LOG_INITIALIZED, FileLogSeverity::warning))
    {
        if (output_.is_open())
            output_.close();
        return false;
    }
    return true;
}

bool FileLogger::write(const char* message, FileLogSeverity severity)
{
    if (!message)
        return false;

    std::lock_guard<std::mutex> lock(mutex_);
    return write_locked(message, severity);
}

bool FileLogger::write_locked(const char* message, FileLogSeverity severity)
{
    if (!message || !output_.is_open())
        return false;

    const std::string line = std::string(message) + "\n";
    if (line.size() > maximum_bytes_)
    {
        set_error_locked("EcoDrive: a log entry exceeded the configured file-size cap and was not written.");
        return false;
    }

    const std::uint64_t line_bytes = static_cast<std::uint64_t>(line.size());
    if (bytes_written_ >= maximum_bytes_ ||
        line_bytes > maximum_bytes_ - bytes_written_)
    {
        if (!rotate_on_limit_)
        {
            set_error_locked("EcoDrive: session log reached its size limit; further entries were not written.");
            return false;
        }
        if (!rotate_locked())
            return false;
    }

    output_.write(line.data(), static_cast<std::streamsize>(line.size()));
    if (!output_.good())
    {
        set_error_locked("EcoDrive: writing ecodrive.log failed.");
        return false;
    }

    bytes_written_ += static_cast<std::uint64_t>(line.size());
    ++buffered_messages_;

    if (severity != FileLogSeverity::info ||
        buffered_messages_ >= INFO_FLUSH_INTERVAL)
    {
        output_.flush();
        if (!output_.good())
        {
            set_error_locked("EcoDrive: flushing ecodrive.log failed.");
            return false;
        }
        buffered_messages_ = 0;
    }

    return true;
}

bool FileLogger::rotate_locked()
{
    if (!output_.is_open() || path_.empty())
        return false;

    output_.flush();
    const bool flush_succeeded = output_.good();
    output_.close();
    if (!flush_succeeded)
    {
        set_error_locked("EcoDrive: could not flush ecodrive.log before rotation.");
        return false;
    }

    const std::string previous_path = path_ + ".previous";
    const std::filesystem::path current_native = native_path_from_utf8(path_);
    const std::filesystem::path previous_native = native_path_from_utf8(previous_path);

    if (!MoveFileExW(
            current_native.c_str(), previous_native.c_str(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
    {
        // The rename is atomic. If it fails, leave both the current log and
        // existing backup untouched and reopen the current log in append mode.
        output_.open(
            current_native, std::ios::out | std::ios::app | std::ios::binary);
        set_error_locked("EcoDrive: log rotation failed; existing log and backup were preserved.");
        return false;
    }

    output_.open(
        current_native, std::ios::out | std::ios::trunc | std::ios::binary);
    if (!output_.is_open())
    {
        // Restore the just-rotated log if creation of the new active file fails.
        MoveFileExW(
            previous_native.c_str(), current_native.c_str(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH);
        output_.open(
            current_native, std::ios::out | std::ios::app | std::ios::binary);
        set_error_locked("EcoDrive: could not create a new ecodrive.log after rotation.");
        return false;
    }

    bytes_written_ = 0;
    buffered_messages_ = 0;
    last_error_.clear();
    return true;
}

void FileLogger::flush()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!output_.is_open())
        return;
    output_.flush();
    if (!output_.good())
        set_error_locked("EcoDrive: flushing ecodrive.log failed.");
    else
        buffered_messages_ = 0;
}

void FileLogger::close()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!output_.is_open())
        return;

    // This write may itself rotate if the final marker crosses the cap.
    write_locked(LOG_CLOSED, FileLogSeverity::warning);
    if (output_.is_open())
    {
        output_.flush();
        output_.close();
    }
    buffered_messages_ = 0;
}

bool FileLogger::is_open() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return output_.is_open();
}

std::string FileLogger::path() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return path_;
}

std::string FileLogger::last_error() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
}

std::uint64_t FileLogger::bytes_written() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return bytes_written_;
}

std::size_t FileLogger::buffered_message_count() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return buffered_messages_;
}

void FileLogger::set_error_locked(const char* message)
{
    if (message)
        last_error_ = message;
}

} // namespace ecodrive
