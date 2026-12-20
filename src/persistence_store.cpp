#include "persistence_store.h"

#include "file_path_utils.h"
#include "learning_storage.h"

#include <windows.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cwchar>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <system_error>
#include <utility>

namespace ecodrive
{
namespace
{
std::atomic<std::uint64_t> temporary_file_sequence{0};

constexpr char PENDING_JOURNAL_MAGIC[] = "ECDPSJ01";
constexpr std::uint32_t PENDING_JOURNAL_VERSION = 1;
constexpr std::uint32_t MAX_PENDING_JOURNAL_ENTRIES = 256;
constexpr std::size_t MAX_PENDING_JOURNAL_BYTES = 32u * 1024u * 1024u;
constexpr std::size_t MAX_PENDING_PATH_BYTES = 32u * 1024u;
constexpr std::size_t MAX_PENDING_SNAPSHOT_BYTES = 16u * 1024u * 1024u;

void append_u32(std::string& output, std::uint32_t value)
{
    for (unsigned shift = 0; shift < 32; shift += 8)
        output.push_back(static_cast<char>((value >> shift) & 0xffu));
}

void append_u64(std::string& output, std::uint64_t value)
{
    for (unsigned shift = 0; shift < 64; shift += 8)
        output.push_back(static_cast<char>((value >> shift) & 0xffu));
}

bool read_u32(const std::string& input, std::size_t& offset, std::uint32_t& value)
{
    if (offset > input.size() || input.size() - offset < 4)
        return false;
    value = 0;
    for (unsigned byte = 0; byte < 4; ++byte)
        value |= static_cast<std::uint32_t>(
            static_cast<unsigned char>(input[offset++])) << (byte * 8);
    return true;
}

bool read_u64(const std::string& input, std::size_t& offset, std::uint64_t& value)
{
    if (offset > input.size() || input.size() - offset < 8)
        return false;
    value = 0;
    for (unsigned byte = 0; byte < 8; ++byte)
        value |= static_cast<std::uint64_t>(
            static_cast<unsigned char>(input[offset++])) << (byte * 8);
    return true;
}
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
    load_pending_journal();
}

std::string PersistenceStore::log_file_path() const
{
    const std::string directory =
        learning_directory_from_module_path(module_path_);
    return directory.empty() ? std::string{} : directory + "ecodrive.log";
}

std::string PersistenceStore::create_next_session_log_path() const
{
    if (module_path_.empty())
        return {};

    const std::filesystem::path module_directory =
        native_path_from_utf8(module_path_).parent_path();
    if (module_directory.empty())
        return {};

    const std::filesystem::path log_directory = module_directory / L"logs";
    std::error_code error;
    std::filesystem::create_directories(log_directory, error);
    if (error || !std::filesystem::is_directory(log_directory, error) || error)
        return {};

    constexpr wchar_t prefix[] = L"ecodrive";
    constexpr wchar_t suffix[] = L".log";
    std::uint64_t maximum_existing_id = 0;
    const auto scan_directory = [&](const std::filesystem::path& directory) -> bool
    {
        std::error_code scan_error;
        std::filesystem::directory_iterator iterator(directory, scan_error);
        if (scan_error)
            return false;

        const std::filesystem::directory_iterator end;
        while (iterator != end)
        {
            const std::wstring filename = iterator->path().filename().native();
            if (filename.size() > 8u + 4u &&
                filename.compare(0, 8, prefix) == 0 &&
                filename.compare(filename.size() - 4u, 4u, suffix) == 0)
            {
                const std::size_t digits_begin = 8u;
                const std::size_t digits_end = filename.size() - 4u;
                std::uint64_t value = 0;
                bool valid = true;
                for (std::size_t index = digits_begin; index < digits_end; ++index)
                {
                    const wchar_t digit = filename[index];
                    if (digit < L'0' || digit > L'9')
                    {
                        valid = false;
                        break;
                    }
                    const unsigned number = static_cast<unsigned>(digit - L'0');
                    if (value > ((std::numeric_limits<std::uint64_t>::max)() - number) / 10u)
                    {
                        valid = false;
                        break;
                    }
                    value = value * 10u + number;
                }
                if (valid)
                    maximum_existing_id = (std::max)(maximum_existing_id, value);
            }

            iterator.increment(scan_error);
            if (scan_error)
                return false;
        }
        return true;
    };

    // Also recognize the old root-level ecodriveNN.log convention so the
    // first session written into logs/ continues the user's existing sequence.
    if (!scan_directory(module_directory) || !scan_directory(log_directory))
        return {};
    if (maximum_existing_id ==
        (std::numeric_limits<std::uint64_t>::max)())
        return {};

    std::uint64_t candidate_id = maximum_existing_id + 1u;
    for (;;)
    {
        std::wstring digits = std::to_wstring(candidate_id);
        if (digits.size() < 3u)
            digits.insert(0, 3u - digits.size(), L'0');
        const std::filesystem::path candidate =
            log_directory / (std::wstring(prefix) + digits + suffix);

        HANDLE reserved = CreateFileW(
            candidate.c_str(),
            GENERIC_WRITE,
            0,
            nullptr,
            CREATE_NEW,
            FILE_ATTRIBUTE_NORMAL,
            nullptr);
        if (reserved != INVALID_HANDLE_VALUE)
        {
            CloseHandle(reserved);
            return candidate.u8string();
        }

        const DWORD last_error = GetLastError();
        if (last_error != ERROR_FILE_EXISTS &&
            last_error != ERROR_ALREADY_EXISTS)
            return {};
        if (candidate_id == (std::numeric_limits<std::uint64_t>::max)())
            return {};
        ++candidate_id;
    }
}

std::string PersistenceStore::learning_path_for_id(const std::string& id) const
{
    return learning_path_from_module_path(id, module_path_);
}

std::string PersistenceStore::truck_knowledge_path() const
{
    return truck_knowledge_path_from_module_path(module_path_);
}

std::string PersistenceStore::pending_journal_path() const
{
    const std::string directory =
        learning_directory_from_module_path(module_path_);
    return directory.empty()
        ? std::string{}
        : directory + "ecodrive-pending-saves.dat";
}

std::string PersistenceStore::export_directory_path() const
{
    const std::string directory =
        learning_directory_from_module_path(module_path_);
    return directory.empty()
        ? std::string{}
        : directory + "ecodrive-exports\\";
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

    HANDLE temporary_file = CreateFileW(
        native_temporary.c_str(),
        GENERIC_WRITE,
        0,
        nullptr,
        CREATE_NEW,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);
    if (temporary_file == INVALID_HANDLE_VALUE)
        return false;

    bool write_succeeded = true;
    std::size_t offset = 0;
    while (offset < contents.size())
    {
        const DWORD chunk_size = static_cast<DWORD>(
            std::min<std::size_t>(
                contents.size() - offset,
                static_cast<std::size_t>((std::numeric_limits<DWORD>::max)())));
        DWORD bytes_written = 0;
        if (!WriteFile(
                temporary_file,
                contents.data() + offset,
                chunk_size,
                &bytes_written,
                nullptr) ||
            bytes_written == 0)
        {
            write_succeeded = false;
            break;
        }
        offset += bytes_written;
    }

    if (write_succeeded && !FlushFileBuffers(temporary_file))
        write_succeeded = false;
    if (!CloseHandle(temporary_file))
        write_succeeded = false;
    if (!write_succeeded)
    {
        DeleteFileW(native_temporary.c_str());
        return false;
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


bool PersistenceStore::is_managed_snapshot_path(const std::string& path) const
{
    if (path.empty())
        return false;

    if (module_path_.empty())
        return false;

    const std::filesystem::path destination =
        native_path_from_utf8(path).lexically_normal();
    const std::filesystem::path managed_directory =
        native_path_from_utf8(module_path_).parent_path().lexically_normal();
    if (!destination.is_absolute() || !managed_directory.is_absolute())
        return false;

    const std::wstring destination_parent =
        destination.parent_path().native();
    const std::wstring managed_parent = managed_directory.native();
    if (destination_parent.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)()) ||
        managed_parent.size() > static_cast<std::size_t>((std::numeric_limits<int>::max)()) ||
        CompareStringOrdinal(
            destination_parent.c_str(),
            static_cast<int>(destination_parent.size()),
            managed_parent.c_str(),
            static_cast<int>(managed_parent.size()),
            TRUE) != CSTR_EQUAL)
        return false;

    // Use native wide filenames: this is case-insensitive like Windows paths
    // and avoids the C++20 char8_t return type of path::u8string().
    const std::wstring filename = destination.filename().native();
    if (_wcsicmp(filename.c_str(), L"ecodrive-trucks.dat") == 0)
        return true;

    constexpr wchar_t learning_prefix[] = L"ecodrive-learning-";
    constexpr std::size_t learning_hash_digits = 16;
    constexpr wchar_t learning_suffix[] = L".dat";
    const std::size_t prefix_size = (sizeof(learning_prefix) / sizeof(wchar_t)) - 1;
    const std::size_t suffix_size = (sizeof(learning_suffix) / sizeof(wchar_t)) - 1;
    const std::size_t expected_size =
        prefix_size + learning_hash_digits + suffix_size;
    if (filename.size() != expected_size ||
        _wcsnicmp(filename.c_str(), learning_prefix, prefix_size) != 0 ||
        _wcsicmp(filename.c_str() + prefix_size + learning_hash_digits,
                 learning_suffix) != 0)
        return false;

    const std::size_t hash_offset = prefix_size;
    for (std::size_t i = 0; i < learning_hash_digits; ++i)
    {
        const wchar_t character = filename[hash_offset + i];
        const bool hexadecimal =
            (character >= L'0' && character <= L'9') ||
            (character >= L'a' && character <= L'f') ||
            (character >= L'A' && character <= L'F');
        if (!hexadecimal)
            return false;
    }
    return true;
}

bool PersistenceStore::serialize_pending_journal_locked(
    std::string& serialized) const
{
    serialized.clear();
    if (pending_snapshots_.size() > MAX_PENDING_JOURNAL_ENTRIES)
        return false;

    serialized.append(
        PENDING_JOURNAL_MAGIC, sizeof(PENDING_JOURNAL_MAGIC) - 1);
    append_u32(serialized, PENDING_JOURNAL_VERSION);
    append_u32(
        serialized, static_cast<std::uint32_t>(pending_snapshots_.size()));

    for (const auto& entry : pending_snapshots_)
    {
        const std::string& path = entry.first;
        const std::string& contents = entry.second;
        if (!is_managed_snapshot_path(path) ||
            path.size() > MAX_PENDING_PATH_BYTES ||
            contents.size() > MAX_PENDING_SNAPSHOT_BYTES)
        {
            serialized.clear();
            return false;
        }

        const std::size_t required =
            4u + 8u + path.size() + contents.size();
        if (required > MAX_PENDING_JOURNAL_BYTES ||
            serialized.size() > MAX_PENDING_JOURNAL_BYTES - required)
        {
            serialized.clear();
            return false;
        }

        append_u32(serialized, static_cast<std::uint32_t>(path.size()));
        append_u64(serialized, static_cast<std::uint64_t>(contents.size()));
        serialized.append(path);
        serialized.append(contents);
    }

    return serialized.size() <= MAX_PENDING_JOURNAL_BYTES;
}

bool PersistenceStore::deserialize_pending_journal(
    const std::string& serialized,
    std::map<std::string, std::string>& snapshots) const
{
    snapshots.clear();
    if (serialized.size() < sizeof(PENDING_JOURNAL_MAGIC) - 1 + 8 ||
        serialized.size() > MAX_PENDING_JOURNAL_BYTES ||
        serialized.compare(
            0, sizeof(PENDING_JOURNAL_MAGIC) - 1,
            PENDING_JOURNAL_MAGIC) != 0)
        return false;

    std::size_t offset = sizeof(PENDING_JOURNAL_MAGIC) - 1;
    std::uint32_t version = 0;
    std::uint32_t entry_count = 0;
    if (!read_u32(serialized, offset, version) ||
        version != PENDING_JOURNAL_VERSION ||
        !read_u32(serialized, offset, entry_count) ||
        entry_count > MAX_PENDING_JOURNAL_ENTRIES)
        return false;

    for (std::uint32_t index = 0; index < entry_count; ++index)
    {
        std::uint32_t path_size = 0;
        std::uint64_t contents_size = 0;
        if (!read_u32(serialized, offset, path_size) ||
            !read_u64(serialized, offset, contents_size) ||
            path_size == 0 ||
            path_size > MAX_PENDING_PATH_BYTES ||
            contents_size > MAX_PENDING_SNAPSHOT_BYTES ||
            offset > serialized.size() ||
            static_cast<std::uint64_t>(serialized.size() - offset) <
                static_cast<std::uint64_t>(path_size) + contents_size)
        {
            snapshots.clear();
            return false;
        }

        std::string path(serialized.data() + offset, path_size);
        offset += path_size;
        std::string contents(
            serialized.data() + offset,
            static_cast<std::size_t>(contents_size));
        offset += static_cast<std::size_t>(contents_size);

        if (!is_managed_snapshot_path(path) ||
            !snapshots.emplace(std::move(path), std::move(contents)).second)
        {
            snapshots.clear();
            return false;
        }
    }

    if (offset != serialized.size())
    {
        snapshots.clear();
        return false;
    }
    return true;
}

bool PersistenceStore::persist_pending_journal_locked() const
{
    const std::string journal_path = pending_journal_path();
    if (journal_path.empty())
        return false;

    if (pending_snapshots_.empty())
    {
        const std::filesystem::path native_journal =
            native_path_from_utf8(journal_path);
        if (DeleteFileW(native_journal.c_str()))
            return true;
        const DWORD error = GetLastError();
        return error == ERROR_FILE_NOT_FOUND || error == ERROR_PATH_NOT_FOUND;
    }

    std::string serialized;
    if (!serialize_pending_journal_locked(serialized))
        return false;
    return write_atomically_unlocked(journal_path, serialized);
}

void PersistenceStore::load_pending_journal()
{
    const std::string journal_path = pending_journal_path();
    if (journal_path.empty())
        return;

    std::error_code file_size_error;
    const std::uintmax_t file_size = std::filesystem::file_size(
        native_path_from_utf8(journal_path), file_size_error);
    if (file_size_error || file_size == 0 ||
        file_size > MAX_PENDING_JOURNAL_BYTES)
        return;

    std::string serialized;
    if (!read_file(journal_path, serialized))
        return;

    std::map<std::string, std::string> recovered;
    if (!deserialize_pending_journal(serialized, recovered))
        return;

    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_snapshots_ = std::move(recovered);
}

bool PersistenceStore::save_snapshot(
    const std::string& path,
    const std::string& contents)
{
    std::lock_guard<std::mutex> transaction_lock(snapshot_write_mutex_);
    if (path.empty() || !is_managed_snapshot_path(path) ||
        contents.size() > MAX_PENDING_SNAPSHOT_BYTES)
        return false;

    // Write-ahead ordering: the newest complete snapshot reaches the atomic
    // journal before its destination is replaced. If the process is killed
    // after a failed destination write, the next instance can retry it.
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_snapshots_[path] = contents;
        if (!persist_pending_journal_locked())
            return false;
    }

    if (!write_atomically_unlocked(path, contents))
        return false;

    // If journal cleanup fails, retain the already-committed identical
    // snapshot in memory. Replaying it after restart is idempotent and avoids
    // ever leaving an older durable entry behind a newer destination write.
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_snapshots_.erase(path);
        if (!persist_pending_journal_locked())
        {
            pending_snapshots_[path] = contents;
            return false;
        }
    }
    return true;
}

void PersistenceStore::remember_pending_snapshot(
    const std::string& path,
    const std::string& contents)
{
    if (path.empty())
        return;
    std::lock_guard<std::mutex> transaction_lock(snapshot_write_mutex_);
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_snapshots_[path] = contents;
    // This compatibility/test seam has no return value. Production saves use
    // save_snapshot(); retries still require successful journal persistence.
    (void)persist_pending_journal_locked();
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
    std::lock_guard<std::mutex> transaction_lock(snapshot_write_mutex_);
    std::lock_guard<std::mutex> lock(pending_mutex_);
    const auto found = pending_snapshots_.find(path);
    if (found == pending_snapshots_.end())
        return;

    const std::string previous = found->second;
    pending_snapshots_.erase(found);
    if (!persist_pending_journal_locked())
        pending_snapshots_[path] = previous;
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

    // Test writers deliberately operate on synthetic paths. Production retries
    // must first prove the complete pending set is durably journalled.
    if (use_atomic_writer && !persist_pending_journal_locked())
        return 0;

    std::size_t saved = 0;
    for (auto current = pending_snapshots_.begin();
         current != pending_snapshots_.end();)
    {
        const std::string path = current->first;
        const std::string contents = current->second;
        const bool write_succeeded = use_atomic_writer
            ? write_atomically_unlocked(path, contents)
            : writer(path, contents);
        if (!write_succeeded)
        {
            ++current;
            continue;
        }

        current = pending_snapshots_.erase(current);
        if (use_atomic_writer && !persist_pending_journal_locked())
        {
            // The on-disk journal still contains this exact snapshot, which
            // now also exists at its destination. Keep the memory copy until
            // the journal can be atomically cleared.
            current = pending_snapshots_.emplace(path, contents).first;
            ++current;
            continue;
        }
        ++saved;
    }
    return saved;
}

} // namespace ecodrive
