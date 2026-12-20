#include "file_logger.h"
#include "file_path_utils.h"
#include "persistence_store.h"

#include <windows.h>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace
{
bool check(bool condition, const char* message)
{
    if (!condition)
        std::cerr << "FAIL: " << message << '\n';
    return condition;
}
}

int main()
{
    wchar_t temporary_root[MAX_PATH]{};
    wchar_t temporary_name[MAX_PATH]{};
    if (GetTempPathW(MAX_PATH, temporary_root) == 0 ||
        GetTempFileNameW(temporary_root, L"ECD", 0, temporary_name) == 0)
    {
        std::cerr << "Could not create temporary test path.\n";
        return 1;
    }

    DeleteFileW(temporary_name);
    if (!CreateDirectoryW(temporary_name, nullptr))
    {
        std::cerr << "Could not create temporary test directory.\n";
        return 1;
    }

    const std::filesystem::path root(temporary_name);
    const std::filesystem::path module = root / L"ecodrive.dll";
    const std::string module_utf8 = module.u8string();
    bool passed = true;
    const std::filesystem::path legacy_log = root / L"ecodrive17.log";
    {
        std::ofstream legacy(legacy_log, std::ios::out | std::ios::binary);
        legacy << "legacy session log";
    }

    {
        ecodrive::PersistenceStore store(module_utf8, module_utf8);
        const std::string first = store.create_session_log_path();
        const std::string second = store.create_session_log_path();
        const std::filesystem::path first_path =
            ecodrive::native_path_from_utf8(first);
        const std::filesystem::path second_path =
            ecodrive::native_path_from_utf8(second);

        const auto has_timestamp_name = [](const std::filesystem::path& path)
        {
            const std::wstring name = path.filename().native();
            const bool base_name = name.size() == 32u;
            const bool collision_name = name.size() == 36u &&
                name[28] == L'_' && name[32] == L'.';
            return (base_name || collision_name) &&
                name.compare(0, 9, L"ecodrive_") == 0 &&
                name[17] == L'_' && name[24] == L'_' &&
                name[name.size() - 4u] == L'.' &&
                name.compare(name.size() - 3u, 3u, L"log") == 0;
        };

        passed &= check(!first.empty() && !second.empty(),
            "session log paths should be allocated");
        passed &= check(first_path.parent_path().filename() == L"logs",
            "session logs should be placed in a logs directory");
        passed &= check(has_timestamp_name(first_path) &&
                        has_timestamp_name(second_path),
            "session log names should contain date, time and milliseconds");
        passed &= check(first_path != second_path,
            "sessions created in the same millisecond must not collide");
        passed &= check(std::filesystem::exists(first_path) &&
                        std::filesystem::exists(second_path),
            "allocated names should be exclusively reserved");

        ecodrive::PersistenceStore restarted_store(module_utf8, module_utf8);
        std::filesystem::remove(first_path);
        std::filesystem::remove(second_path);
        std::filesystem::remove(legacy_log);
        const std::filesystem::path third_path =
            ecodrive::native_path_from_utf8(
                restarted_store.create_session_log_path());
        passed &= check(has_timestamp_name(third_path),
            "new session filenames must not depend on existing logs");
        passed &= check(std::filesystem::exists(third_path),
            "new timestamped session log should be exclusively reserved");

        ecodrive::FileLogger logger;
        passed &= check(logger.open(third_path.u8string(), 128, false),
            "session logger should open a reserved path without rotation");
        const std::string oversized_line(100, 'x');
        passed &= check(!logger.write(oversized_line.c_str()),
            "session logger should stop at its size cap rather than rotate");
        passed &= check(!std::filesystem::exists(third_path.string() + ".previous"),
            "a session log must not create a previous-generation file");
        logger.close();
        passed &= check(std::filesystem::exists(third_path),
            "closing a session should preserve its single log file");
    }

    std::error_code cleanup_error;
    std::filesystem::remove_all(root, cleanup_error);
    if (cleanup_error)
        passed = false;

    if (passed)
        std::cout << "Session log tests passed.\n";
    return passed ? 0 : 1;
}
