#pragma once

#include <cstddef>
#include <functional>
#include <mutex>
#include <string>
#include <map>
#include <vector>

namespace ecodrive
{

// Owns module-relative data paths, binary reads, atomic snapshot replacement,
// and deferred save retries. Serialization/schema interpretation deliberately
// remains with AdaptiveLearner and TruckKnowledgeCatalog.
class PersistenceStore
{
public:
    using SnapshotWriter =
        std::function<bool(const std::string&, const std::string&)>;

    // Path overrides keep location and failure tests deterministic. Empty
    // values select the actual plugin module and executable paths.
    explicit PersistenceStore(
        std::string module_path_override = {},
        std::string executable_path_override = {});

    const std::string& module_path() const noexcept { return module_path_; }
    const std::string& executable_path() const noexcept { return executable_path_; }

    std::string log_file_path() const;
    std::string learning_path_for_id(const std::string& id) const;
    std::string truck_knowledge_path() const;
    std::vector<std::string> legacy_learning_paths_for_id(
        const std::string& id) const;

    bool read_file(const std::string& path, std::string& contents) const;
    bool write_atomically(
        const std::string& path,
        const std::string& contents) const;

    // Save one complete serialized snapshot. Failed writes replace the pending
    // snapshot for this path; successful writes clear any older pending copy.
    bool save_snapshot(
        const std::string& path,
        const std::string& contents);

    void remember_pending_snapshot(
        const std::string& path,
        const std::string& contents);
    bool read_pending_snapshot(
        const std::string& path,
        std::string& contents) const;
    void discard_pending_snapshot(const std::string& path);
    bool has_pending_snapshots() const;
    std::size_t pending_snapshot_count() const;

    // Retries in stable path order. A custom writer is a test seam; production
    // calls omit it and use the same atomic replacement routine as direct saves.
    std::size_t retry_pending_snapshots(SnapshotWriter writer = {});

private:
    std::string module_path_;
    std::string executable_path_;

    mutable std::mutex pending_mutex_;
    std::map<std::string, std::string> pending_snapshots_;
};

} // namespace ecodrive
