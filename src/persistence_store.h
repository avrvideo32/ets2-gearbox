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
// and crash-recoverable deferred save retries. Serialization/schema
// interpretation deliberately remains with AdaptiveLearner and TruckKnowledgeCatalog.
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
    // Reserves a never-overwritten per-session log under <module>/logs/.
    // Existing numbered logs determine the next ID, and CREATE_NEW closes
    // the race between concurrent allocators.
    std::string create_next_session_log_path() const;
    std::string learning_path_for_id(const std::string& id) const;
    std::string truck_knowledge_path() const;
    std::string pending_journal_path() const;
    std::string export_directory_path() const;
    std::vector<std::string> legacy_learning_paths_for_id(
        const std::string& id) const;

    bool read_file(const std::string& path, std::string& contents) const;
    bool write_atomically(
        const std::string& path,
        const std::string& contents) const;

    // Save one complete serialized snapshot. The write-ahead journal is
    // committed before the destination; failures remain queued for recovery.
    bool save_snapshot(
        const std::string& path,
        const std::string& contents);

    // In-memory queue insertion retained for tests and explicit recovery
    // injection. Normal profile/catalogue writes must use save_snapshot().
    void remember_pending_snapshot(
        const std::string& path,
        const std::string& contents);
    bool read_pending_snapshot(
        const std::string& path,
        std::string& contents) const;
    void discard_pending_snapshot(const std::string& path);
    bool has_pending_snapshots() const;
    std::size_t pending_snapshot_count() const;

    // Retries in stable path order, serialized with direct saves so an older
    // deferred snapshot cannot overwrite a newer successful save. A custom
    // writer is a test seam and must not re-enter this PersistenceStore.
    std::size_t retry_pending_snapshots(SnapshotWriter writer = {});

private:
    bool is_managed_snapshot_path(const std::string& path) const;
    bool serialize_pending_journal_locked(std::string& serialized) const;
    bool deserialize_pending_journal(
        const std::string& serialized,
        std::map<std::string, std::string>& snapshots) const;
    bool persist_pending_journal_locked() const;
    void load_pending_journal();

    bool write_atomically_unlocked(
        const std::string& path,
        const std::string& contents) const;

    std::string module_path_;
    std::string executable_path_;

    // Lock order: snapshot_write_mutex_ before pending_mutex_. Direct saves,
    // deferred retries and write-ahead journal updates share one total order.
    mutable std::mutex snapshot_write_mutex_;
    mutable std::mutex pending_mutex_;
    std::map<std::string, std::string> pending_snapshots_;
};

} // namespace ecodrive
