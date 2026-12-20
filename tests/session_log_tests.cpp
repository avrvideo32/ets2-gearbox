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
        const std::string first = store.create_next_session_log_path();
        const std::string second = store.create_next_session_log_path();
        const std::filesystem::path first_path =
            ecodrive::native_path_from_utf8(first);
        const std::filesystem::path second_path =
            ecodrive::native_path_from_utf8(second);

        passed &= check(!first.empty() && !second.empty(),
            "session log paths should be allocated");
        passed &= check(first_path.parent_path().filename() == L"logs",
            "session logs should be placed in a logs directory");
        passed &= check(first_path.filename() == L"ecodrive018.log",
            "first new session should continue after legacy ecodrive17.log");
        passed &= check(second_path.filename() == L"ecodrive019.log",
            "next session should increment the unique number");
        passed &= check(std::filesystem::exists(first_path) &&
                        std::filesystem::exists(second_path),
            "allocated names should be exclusively reserved");

        ecodrive::PersistenceStore restarted_store(module_utf8, module_utf8);
        const std::filesystem::path third_path =
            ecodrive::native_path_from_utf8(
                restarted_store.create_next_session_log_path());
        passed &= check(third_path.filename() == L"ecodrive020.log",
            "the next number should continue across PersistenceStore restarts");

        ecodrive::FileLogger logger;
        passed &= check(logger.open(first, 128, false),
            "session logger should open a reserved path without rotation");
        const std::string oversized_line(100, 'x');
        passed &= check(!logger.write(oversized_line.c_str()),
            "session logger should stop at its size cap rather than rotate");
        passed &= check(!std::filesystem::exists(first_path.string() + ".previous"),
            "a session log must not create a previous-generation file");
        logger.close();
        passed &= check(std::filesystem::exists(first_path),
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
