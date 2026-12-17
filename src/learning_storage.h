#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace ecodrive
{

// Summary of the most recent persistence load. Rejected rows are skipped only
// after a supported schema header has been accepted; a file with no usable
// records is still rejected so callers never overwrite good state with empty data.
struct PersistenceLoadReport
{
    std::size_t rows_seen = 0;
    std::size_t retained_records = 0;
    std::size_t rejected_records = 0;
    std::size_t skipped_dependent_records = 0;
    bool header_valid = false;
    bool stream_error = false;

    bool needs_sanitization() const
    {
        return rejected_records != 0;
    }
};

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
    const std::size_t slash = module_path.find_last_of("\\/");
    if (slash == std::string::npos)
        return {};

    return module_path.substr(0, slash + 1);
}

inline std::string truck_knowledge_path_from_module_path(
    const std::string& module_path)
{
    const std::string directory = learning_directory_from_module_path(module_path);
    return directory.empty() ? std::string{} :
        directory + "ecodrive-trucks.dat";
}

inline std::string learning_path_from_module_path(
    const std::string& id,
    const std::string& module_path)
{
    if (id.empty())
        return {};

    const std::string directory = learning_directory_from_module_path(module_path);
    return directory.empty() ? std::string{} : directory + learning_file_name_for_id(id);
}

inline std::vector<std::string> legacy_learning_paths_from_module_paths(
    const std::string& id,
    const std::string& plugin_module_path,
    const std::string& executable_path)
{
    std::vector<std::string> paths;
    if (id.empty())
        return paths;

    const std::string plugin_directory =
        learning_directory_from_module_path(plugin_module_path);
    if (!plugin_directory.empty())
        paths.push_back(
            plugin_directory + legacy_learning_file_name_for_id(id));

    const std::string executable_directory =
        learning_directory_from_module_path(executable_path);
    if (!executable_directory.empty())
        paths.push_back(
            executable_directory + learning_file_name_for_id(id));

    return paths;
}

inline std::string learning_profile_key(
    const std::string& truck_identity,
    int forward_gears,
    float differential_ratio,
    const std::vector<float>& forward_ratios)
{
    if (truck_identity.empty())
        return {};

    std::string key = truck_identity +
        "|gears=" + std::to_string(forward_gears) +
        "|diff=" + std::to_string(differential_ratio);
    for (float ratio : forward_ratios)
        key += "|" + std::to_string(ratio);
    return key;
}

// Holds serialized learning snapshots when the destination is temporarily
// unavailable. A failed write never destroys the only in-memory copy.
class PendingLearningSaves
{
public:
    void remember(const std::string& path, const std::string& contents)
    {
        if (!path.empty())
            pending_[path] = contents;
    }

    const std::string* find(const std::string& path) const
    {
        const auto it = pending_.find(path);
        return it == pending_.end() ? nullptr : &it->second;
    }

    void discard(const std::string& path)
    {
        pending_.erase(path);
    }

    bool empty() const
    {
        return pending_.empty();
    }

    std::size_t size() const
    {
        return pending_.size();
    }

    template <typename Writer>
    std::size_t retry(Writer writer)
    {
        std::size_t saved = 0;
        for (auto it = pending_.begin(); it != pending_.end();)
        {
            if (writer(it->first, it->second))
            {
                it = pending_.erase(it);
                ++saved;
            }
            else
            {
                ++it;
            }
        }
        return saved;
    }

private:
    std::map<std::string, std::string> pending_;
};

} // namespace ecodrive
