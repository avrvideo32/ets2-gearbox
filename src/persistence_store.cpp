#include "persistence_store.h"

#include "file_path_utils.h"
#include "learning_storage.h"

#include <windows.h>

#include <atomic>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include <utility>

namespace ecodrive
{
namespace
{
std::atomic<std::uint64_t> temporary_file_sequence{0};
}

PersistenceStore::PersistenceStore(
    std::string module_path_override,
    std::string executable_path_override)
    : module_path_(
          module_path_override.empty()
              ? current_module_path_utf8()
              : std::move(module_path_override)),
      executable_path_(
          executable_path_override.empty()
              ? executable_module_path_utf8()
              : std::move(executable_path_override))
{
}

std::string PersistenceStore::log_file_path() const
{
    const std::string directory =
        learning_directory_from_module_path(module_path_);
    return directory.empty() ? std::string{} : directory + "ecodrive.log";
}

std::string PersistenceStore::learning_path_for_id(const std::string& id) const
{
    return learning_path_from_module_path(id, module_path_);
}

std::string PersistenceStore::truck_knowledge_path() const
{
    return truck_knowledge_path_from_module_path(module_path_);
}

std::vector<std::string> PersistenceStore::legacy_learning_paths_for_id(
    const std::string& id) const
{
    return legacy_learning_paths_from_module_paths(
        id, module_path_, executable_path_);
}

bool PersistenceStore::read_file(
    const std::string& path,
    std::string& contents) const
{
    contents.clear();
    if (path.empty())
        return false;

    std::ifstream input(
        native_path_from_utf8(path), std::ios::in | std::ios::binary);
    if (!input.is_open())
        return false;

    std::ostringstream buffer;
    buffer << input.rdbuf();
    if (input.bad() || buffer.bad())
        return false;

    contents = buffer.str();
    return true;
}

bool PersistenceStore::write_atomically(
    const std::string& path,
    const std::string& contents) const
{
    std::lock_guard<std::mutex> transaction_lock(snapshot_write_mutex_);
    return write_atomically_unlocked(path, contents);
}

bool PersistenceStore::write_atomically_unlocked(
    const std::string& path,
    const std::string& contents) const
{
    if (path.empty())
        return false;

    // Each concurrent save gets its own sibling temporary file. The final
    // MoveFileEx replacement remains atomic and only one complete snapshot
    // can become the destination at a time.
    const std::uint64_t sequence =
        temporary_file_sequence.fetch_add(1, std::memory_order_relaxed) + 1;
    const std::string temporary_path =
        path + ".tmp." + std::to_string(GetCurrentProcessId()) +
        "." + std::to_string(sequence);
    const std::filesystem::path native_temporary =
        native_path_from_utf8(temporary_path);
    const std::filesystem::path native_destination =
        native_path_from_utf8(path);

    {
        std::ofstream output(
            native_temporary,
            std::ios::out | std::ios::trunc | std::ios::binary);
        if (!output.is_open())
        {
            DeleteFileW(native_temporary.c_str());
            return false;
        }

        output.write(
            contents.data(), static_cast<std::streamsize>(contents.size()));
        output.flush();
        const bool write_succeeded = output.good();
        output.close();
        if (!write_succeeded || !output.good())
        {
            DeleteFileW(native_temporary.c_str());
            return false;
        }
    }

    // MoveFileEx with REPLACE_EXISTING performs a same-volume replacement.
    // On failure the previous destination remains intact and only the
    // disposable temporary file is removed.
    if (!MoveFileExW(
            native_temporary.c_str(), native_destination.c_str(),
            MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
    {
        DeleteFileW(native_temporary.c_str());
        return false;
    }

    return true;
}

bool PersistenceStore::save_snapshot(
    const std::string& path,
    const std::string& contents)
{
    std::lock_guard<std::mutex> transaction_lock(snapshot_write_mutex_);
    if (path.empty())
        return false;

    if (!write_atomically_unlocked(path, contents))
    {
        remember_pending_snapshot(path, contents);
        return false;
    }

    discard_pending_snapshot(path);
    return true;
}

void PersistenceStore::remember_pending_snapshot(
    const std::string& path,
    const std::string& contents)
{
    if (path.empty())
        return;
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_snapshots_[path] = contents;
}

bool PersistenceStore::read_pending_snapshot(
    const std::string& path,
    std::string& contents) const
{
    std::lock_guard<std::mutex> lock(pending_mutex_);
    const auto found = pending_snapshots_.find(path);
    if (found == pending_snapshots_.end())
        return false;
    contents = found->second;
    return true;
}

void PersistenceStore::discard_pending_snapshot(const std::string& path)
{
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_snapshots_.erase(path);
}

bool PersistenceStore::has_pending_snapshots() const
{
    std::lock_guard<std::mutex> lock(pending_mutex_);
    return !pending_snapshots_.empty();
}

std::size_t PersistenceStore::pending_snapshot_count() const
{
    std::lock_guard<std::mutex> lock(pending_mutex_);
    return pending_snapshots_.size();
}

std::size_t PersistenceStore::retry_pending_snapshots(SnapshotWriter writer)
{
    // Serialize the entire retry with direct saves. Otherwise a retry could
    // write an older deferred snapshot after a newer save has reached disk.
    std::lock_guard<std::mutex> transaction_lock(snapshot_write_mutex_);
    const bool use_atomic_writer = !writer;
    std::lock_guard<std::mutex> lock(pending_mutex_);
    std::size_t saved = 0;
    for (auto current = pending_snapshots_.begin();
         current != pending_snapshots_.end();)
    {
        const bool write_succeeded = use_atomic_writer
            ? write_atomically_unlocked(current->first, current->second)
            : writer(current->first, current->second);
        if (write_succeeded)
        {
            current = pending_snapshots_.erase(current);
            ++saved;
        }
        else
        {
            ++current;
        }
    }
    return saved;
}

} // namespace ecodrive
