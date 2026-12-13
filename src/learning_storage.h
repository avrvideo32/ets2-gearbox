#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

namespace ecodrive
{

constexpr std::uint64_t LEARNING_FNV1A64_OFFSET_BASIS = 14695981039346656037ULL;
constexpr std::uint64_t LEARNING_FNV1A64_PRIME = 1099511628211ULL;
// Offset used by earlier builds when GetModuleHandleA("ecodrive.dll") succeeded.
// Keep it read-only for migrating existing adaptive-learning files.
constexpr std::uint64_t LEARNING_LEGACY_FNV1A64_OFFSET_BASIS = 1469598103934665603ULL;

inline std::uint64_t learning_fnv1a64(
    const std::string& value,
    std::uint64_t offset_basis = LEARNING_FNV1A64_OFFSET_BASIS)
{
    std::uint64_t hash = offset_basis;
    for (unsigned char byte : value)
    {
        hash ^= byte;
        hash *= LEARNING_FNV1A64_PRIME;
    }
    return hash;
}

inline std::string learning_file_name_for_id(const std::string& id)
{
    if (id.empty())
        return {};

    char filename[64]{};
    std::snprintf(
        filename, sizeof(filename), "ecodrive-learning-%016llx.dat",
        static_cast<unsigned long long>(learning_fnv1a64(id)));
    return filename;
}

inline std::string legacy_learning_file_name_for_id(const std::string& id)
{
    if (id.empty())
        return {};

    char filename[64]{};
    std::snprintf(
        filename, sizeof(filename), "ecodrive-learning-%016llx.dat",
        static_cast<unsigned long long>(
            learning_fnv1a64(id, LEARNING_LEGACY_FNV1A64_OFFSET_BASIS)));
    return filename;
}

inline std::string learning_directory_from_module_path(const std::string& module_path)
{
    const std::size_t slash = module_path.find_last_of("\\\\/");
    if (slash == std::string::npos)
        return {};

    return module_path.substr(0, slash + 1);
}

} // namespace ecodrive
