#include "file_path_utils.h"

#include <windows.h>

#include <algorithm>
#include <limits>
#include <vector>

namespace ecodrive
{
namespace
{

std::wstring wide_from_utf8(const std::string& value)
{
    if (value.empty() ||
        value.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
        return {};

    const int required = MultiByteToWideChar(
        CP_UTF8, MB_ERR_INVALID_CHARS, value.data(),
        static_cast<int>(value.size()), nullptr, 0);
    if (required <= 0)
        return {};

    std::wstring result(static_cast<std::size_t>(required), L'\\0');
    if (MultiByteToWideChar(
            CP_UTF8, MB_ERR_INVALID_CHARS, value.data(),
            static_cast<int>(value.size()), result.data(), required) != required)
        return {};
    return result;
}

std::string utf8_from_wide(const std::wstring& value)
{
    if (value.empty() ||
        value.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
        return {};

    const int required = WideCharToMultiByte(
        CP_UTF8, WC_ERR_INVALID_CHARS, value.data(),
        static_cast<int>(value.size()), nullptr, 0, nullptr, nullptr);
    if (required <= 0)
        return {};

    std::string result(static_cast<std::size_t>(required), '\\0');
    if (WideCharToMultiByte(
            CP_UTF8, WC_ERR_INVALID_CHARS, value.data(),
            static_cast<int>(value.size()), result.data(), required,
            nullptr, nullptr) != required)
        return {};
    return result;
}

std::wstring add_extended_length_prefix(std::wstring value)
{
    if (value.empty() || value.rfind(L"\\\\?\\", 0) == 0)
        return value;

    // The extended-length prefix disables normal Win32 path processing.
    // Normalize separators and collapse dot segments before adding it.
    std::replace(value.begin(), value.end(), L'/', L'\\');
    value = std::filesystem::path(value).lexically_normal().native();

    // MAX_PATH includes the terminating NUL. The extended path syntax is
    // required for long absolute paths even when the OS has long-path support
    // enabled, because some SDK and CRT calls still use legacy limits.
    if (value.size() < 248)
        return value;

    if (value.rfind(L"\\\\", 0) == 0)
        return L"\\\\?\\UNC\\" + value.substr(2);

    if (value.size() >= 3 && value[1] == L':' && value[2] == L'\\')
        return L"\\\\?\\" + value;

    return value;
}

std::string module_path_from_handle(HMODULE module)
{
    if (!module)
        return {};

    std::wstring buffer(32768, L'\\0');
    const DWORD length = GetModuleFileNameW(
        module, buffer.data(), static_cast<DWORD>(buffer.size()));
    if (length == 0 || length >= buffer.size())
        return {};

    buffer.resize(length);
    return utf8_from_wide(buffer);
}

} // namespace

std::filesystem::path native_path_from_utf8(const std::string& path)
{
    return std::filesystem::path(
        add_extended_length_prefix(wide_from_utf8(path)));
}

std::string current_module_path_utf8()
{
    // Resolve the module containing this code rather than relying on a DLL
    // filename. This continues to work after the user renames the plugin.
    static int module_anchor = 0;
    HMODULE module = nullptr;
    const DWORD flags =
        GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
        GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT;
    if (!GetModuleHandleExW(
            flags, reinterpret_cast<LPCWSTR>(&module_anchor), &module))
        return {};

    return module_path_from_handle(module);
}

std::string executable_module_path_utf8()
{
    return module_path_from_handle(GetModuleHandleW(nullptr));
}

} // namespace ecodrive
