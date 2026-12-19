#pragma once

#include <filesystem>
#include <string>

namespace ecodrive
{

// Paths are exchanged with the persistence services as UTF-8 strings so the
// existing stable filename helpers remain portable and easy to test. Native
// file operations convert them to the Windows wide-character API and add the
// extended-length prefix when necessary.
std::filesystem::path native_path_from_utf8(const std::string& path);
std::string current_module_path_utf8();
std::string executable_module_path_utf8();

} // namespace ecodrive
