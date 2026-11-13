// ============================================================
// Agent Kernel - SQLiteMemoryProvider (Memory boundary)
// ============================================================
// SQLite-backed implementation of IMemoryProvider.
//
// Representation notes:
// - One row per MemoryObjectId. StoreObject is last-write-wins,
//   matching InProcessMemoryProvider's assignment semantics.
// - `content` is the provider-mediated object content; `metadata`
//   is a versioned, length-prefixed encoding of MemoryMetadata.
// - `integrity` is a non-cryptographic FNV-1a 64 checksum of
//   content + metadata. It detects accidental corruption and
//   tampering with a row; it is not a security signature.
// - No SQLite identifier is ever exposed through IMemoryProvider.
// ============================================================

#include <agent_kernel/memory/memory_provider_sqlite.hpp>

#include <sqlite3.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <chrono>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ak::memory {
namespace {

constexpr std::uint16_t kMetadataFormatVersion = 1;
constexpr std::uint64_t kSchemaVersion = 1;
constexpr char kMetadataMagic[4] = {'A', 'K', 'M', 'M'};

constexpr char kErrInvalidId[] = "invalid object identity";
constexpr char kErrOutOfRange[] = "object identity out of range";
constexpr char kErrContentTooLarge[] = "object content exceeds provider limit";
constexpr char kErrNotPresent[] = "object not present in provider";
constexpr char kErrStore[] = "sqlite store failed";
constexpr char kErrLoad[] = "sqlite load failed";
constexpr char kErrRemove[] = "sqlite remove failed";
constexpr char kErrCorrupt[] = "stored object failed validation";

constexpr char kCreateSchemaSql[] =
    "CREATE TABLE IF NOT EXISTS memory_objects ("
    "object_id INTEGER PRIMARY KEY,"
    "content BLOB NOT NULL,"
    "metadata BLOB NOT NULL,"
    "integrity TEXT NOT NULL,"
    "updated_utc TEXT NOT NULL"
    ");";

constexpr char kUpsertSql[] =
    "INSERT OR REPLACE INTO memory_objects"
    "(object_id, content, metadata, integrity, updated_utc)"
    "VALUES(?, ?, ?, ?, strftime('%Y-%m-%dT%H:%M:%fZ','now'));";

constexpr char kSelectSql[] =
    "SELECT content, metadata, integrity FROM memory_objects"
    " WHERE object_id = ?;";

constexpr char kSelectAllSql[] =
    "SELECT object_id, content, metadata, integrity FROM memory_objects"
    " ORDER BY object_id;";

constexpr char kSelectObjectInfoSql[] =
    "SELECT object_id, metadata FROM memory_objects"
    " ORDER BY object_id;";

constexpr char kDeleteSql[] =
    "DELETE FROM memory_objects WHERE object_id = ?;";

std::uint64_t Fnv1a(std::string_view bytes, std::uint64_t hash = 1469598103934665603ULL) {
    for (const char ch : bytes) {
        hash ^= static_cast<std::uint64_t>(static_cast<unsigned char>(ch));
        hash *= 1099511628211ULL;
    }
    return hash;
}

std::string ToHex64(std::uint64_t value) {
    char buffer[17];
    std::snprintf(buffer, sizeof(buffer), "%016llx",
                  static_cast<unsigned long long>(value));
    return std::string(buffer, 16);
}

void AppendU16(std::string& out, std::uint16_t value) {
    out.push_back(static_cast<char>(value & 0xFFu));
    out.push_back(static_cast<char>((value >> 8u) & 0xFFu));
}

void AppendU64(std::string& out, std::uint64_t value) {
    for (int shift = 0; shift < 64; shift += 8) {
        out.push_back(static_cast<char>((value >> shift) & 0xFFULL));
    }
}

void AppendI64(std::string& out, std::int64_t value) {
    AppendU64(out, static_cast<std::uint64_t>(value));
}

void AppendString(std::string& out, std::string_view value) {
    AppendU64(out, static_cast<std::uint64_t>(value.size()));
    out.append(value.data(), value.size());
}

std::string SerializeMetadata(const MemoryMetadata& metadata) {
    std::string out;
    out.append(kMetadataMagic, sizeof(kMetadataMagic));
    AppendU16(out, kMetadataFormatVersion);
    AppendU64(out, metadata.version);

    AppendString(out, metadata.core.name);
    AppendString(out, metadata.core.label);
    AppendString(out, metadata.core.description);
    AppendU64(out, static_cast<std::uint64_t>(metadata.core.tags.size()));
    for (const std::string& tag : metadata.core.tags) {
        AppendString(out, tag);
    }

    const auto creation_us = std::chrono::duration_cast<std::chrono::microseconds>(
                                 metadata.core.creationTime.time_since_epoch())
                                 .count();
    AppendI64(out, static_cast<std::int64_t>(creation_us));

    AppendString(out, metadata.classification);
    AppendString(out, metadata.retention_policy);
    AppendU64(out, static_cast<std::uint64_t>(metadata.annotations.size()));
    for (const std::string& annotation : metadata.annotations) {
        AppendString(out, annotation);
    }
    return out;
}

class MetadataReader {
public:
    explicit MetadataReader(std::string_view bytes) : bytes_(bytes) {}

    bool ReadU16(std::uint16_t& value) {
        if (!Available(2)) {
            return false;
        }
        value = static_cast<std::uint16_t>(
            static_cast<unsigned char>(bytes_[offset_]) |
            (static_cast<std::uint16_t>(
                 static_cast<unsigned char>(bytes_[offset_ + 1]))
             << 8u));
        offset_ += 2;
        return true;
    }

    bool ReadU64(std::uint64_t& value) {
        if (!Available(8)) {
            return false;
        }
        value = 0;
        for (int index = 0; index < 8; ++index) {
            value |= static_cast<std::uint64_t>(
                         static_cast<unsigned char>(bytes_[offset_ + index]))
                     << (8 * index);
        }
        offset_ += 8;
        return true;
    }

    bool ReadI64(std::int64_t& value) {
        std::uint64_t raw = 0;
        if (!ReadU64(raw)) {
            return false;
        }
        value = static_cast<std::int64_t>(raw);
        return true;
    }

    bool ReadString(std::string& value) {
        std::uint64_t length = 0;
        if (!ReadU64(length) || length > bytes_.size() - offset_) {
            return false;
        }
        value.assign(bytes_.data() + offset_, static_cast<std::size_t>(length));
        offset_ += static_cast<std::size_t>(length);
        return true;
    }

    [[nodiscard]] bool AtEnd() const noexcept { return offset_ == bytes_.size(); }

private:
    [[nodiscard]] bool Available(std::size_t count) const noexcept {
        return count <= bytes_.size() - offset_;
    }

    std::string_view bytes_;
    std::size_t offset_ = 0;
};

bool DeserializeMetadata(std::string_view bytes, MemoryMetadata& out) {
    if (bytes.size() < sizeof(kMetadataMagic) + 2) {
        return false;
    }
    if (bytes.substr(0, sizeof(kMetadataMagic)) !=
        std::string_view(kMetadataMagic, sizeof(kMetadataMagic))) {
        return false;
    }
    MetadataReader reader(bytes.substr(sizeof(kMetadataMagic)));
    std::uint16_t format = 0;
    if (!reader.ReadU16(format) || format != kMetadataFormatVersion) {
        return false;
    }

    MemoryMetadata metadata;
    if (!reader.ReadU64(metadata.version)) {
        return false;
    }
    if (!reader.ReadString(metadata.core.name) ||
        !reader.ReadString(metadata.core.label) ||
        !reader.ReadString(metadata.core.description)) {
        return false;
    }

    std::uint64_t tag_count = 0;
    if (!reader.ReadU64(tag_count) || tag_count > bytes.size()) {
        return false;
    }
    metadata.core.tags.reserve(static_cast<std::size_t>(tag_count));
    for (std::uint64_t index = 0; index < tag_count; ++index) {
        std::string tag;
        if (!reader.ReadString(tag)) {
            return false;
        }
        metadata.core.tags.push_back(std::move(tag));
    }

    std::int64_t creation_us = 0;
    if (!reader.ReadI64(creation_us)) {
        return false;
    }
    metadata.core.creationTime =
        std::chrono::system_clock::time_point(std::chrono::microseconds(creation_us));

    if (!reader.ReadString(metadata.classification) ||
        !reader.ReadString(metadata.retention_policy)) {
        return false;
    }

    std::uint64_t annotation_count = 0;
    if (!reader.ReadU64(annotation_count) || annotation_count > bytes.size()) {
        return false;
    }
    metadata.annotations.reserve(static_cast<std::size_t>(annotation_count));
    for (std::uint64_t index = 0; index < annotation_count; ++index) {
        std::string annotation;
        if (!reader.ReadString(annotation)) {
            return false;
        }
        metadata.annotations.push_back(std::move(annotation));
    }

    if (!reader.AtEnd()) {
        return false;
    }
    out = std::move(metadata);
    return true;
}

bool IsSqliteObjectId(MemoryObjectId id) {
    return id.IsValid() &&
           id.Value() <= static_cast<std::uint64_t>(
                              std::numeric_limits<sqlite3_int64>::max());
}

std::string SqliteDetail(sqlite3* db, int code) {
    const char* message = db != nullptr ? sqlite3_errmsg(db) : nullptr;
    if (message == nullptr || message[0] == '\0') {
        message = sqlite3_errstr(code);
    }
    return std::string(message);
}

}  // namespace

struct SQLiteMemoryProvider::Impl {
    sqlite3* db = nullptr;

    ~Impl() {
        if (db != nullptr) {
            sqlite3_close_v2(db);
            db = nullptr;
        }
    }
};

SQLiteMemoryProvider::SQLiteMemoryProvider(std::unique_ptr<Impl> impl,
                                           std::string database_path)
    : impl_(std::move(impl)), database_path_(std::move(database_path)) {}

SQLiteMemoryProvider::~SQLiteMemoryProvider() noexcept = default;

std::unique_ptr<SQLiteMemoryProvider> SQLiteMemoryProvider::Open(
    const std::string& database_path, std::string* error) {
    const auto fail = [error](std::string message) {
        if (error != nullptr) {
            *error = std::move(message);
        }
        return std::unique_ptr<SQLiteMemoryProvider>();
    };

    if (database_path.empty()) {
        return fail("sqlite: database path is empty");
    }

    auto impl = std::make_unique<Impl>();
    const int flags =
        SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX;
    const int opened =
        sqlite3_open_v2(database_path.c_str(), &impl->db, flags, nullptr);
    if (opened != SQLITE_OK) {
        std::string detail = SqliteDetail(impl->db, opened);
        return fail("sqlite: cannot open database: " + detail);
    }
    sqlite3_busy_timeout(impl->db, 5000);

    // Read the provider schema version first. A non-provider or
    // newer database is rejected instead of being overwritten.
    sqlite3_stmt* version_stmt = nullptr;
    int version = -1;
    if (sqlite3_prepare_v2(impl->db, "PRAGMA user_version;", -1, &version_stmt,
                           nullptr) != SQLITE_OK) {
        return fail("sqlite: cannot read schema version: " +
                    SqliteDetail(impl->db, SQLITE_ERROR));
    }
    if (sqlite3_step(version_stmt) == SQLITE_ROW) {
        version = sqlite3_column_int(version_stmt, 0);
    }
    sqlite3_finalize(version_stmt);

    if (version < 0) {
        return fail("sqlite: database is not readable");
    }
    if (version != 0 &&
        version != static_cast<int>(kSchemaVersion)) {
        return fail("sqlite: unsupported provider schema version " +
                    std::to_string(version));
    }

    char* exec_error = nullptr;
    const int created =
        sqlite3_exec(impl->db, kCreateSchemaSql, nullptr, nullptr, &exec_error);
    if (created != SQLITE_OK) {
        std::string detail =
            exec_error != nullptr ? exec_error : SqliteDetail(impl->db, created);
        sqlite3_free(exec_error);
        return fail("sqlite: cannot initialize schema: " + detail);
    }
    if (version == 0) {
        const int tagged =
            sqlite3_exec(impl->db, "PRAGMA user_version = 1;", nullptr, nullptr,
                         &exec_error);
        if (tagged != SQLITE_OK) {
            std::string detail = exec_error != nullptr
                                     ? exec_error
                                     : SqliteDetail(impl->db, tagged);
            sqlite3_free(exec_error);
            return fail("sqlite: cannot tag schema version: " + detail);
        }
    }

    return std::unique_ptr<SQLiteMemoryProvider>(
        new SQLiteMemoryProvider(std::move(impl), database_path));
}

ProviderResult SQLiteMemoryProvider::StoreObject(
    MemoryObjectId id, std::string_view content, const MemoryMetadata& metadata) {
    last_error_.clear();
    if (!id.IsValid()) {
        last_error_ = "object identity 0 is invalid";
        return {ProviderStatus::kFailure, kErrInvalidId};
    }
    if (!IsSqliteObjectId(id)) {
        last_error_ = "object identity exceeds the SQLite integer range";
        return {ProviderStatus::kFailure, kErrOutOfRange};
    }
    if (content.size() >
        static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        last_error_ = "content byte length exceeds the SQLite bind limit";
        return {ProviderStatus::kFailure, kErrContentTooLarge};
    }

    const std::string metadata_blob = SerializeMetadata(metadata);
    const std::uint64_t integrity_hash = Fnv1a(metadata_blob, Fnv1a(content));
    const std::string integrity = ToHex64(integrity_hash);

    sqlite3_stmt* stmt = nullptr;
    int rc = sqlite3_prepare_v2(impl_->db, kUpsertSql, -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        return {ProviderStatus::kFailure, kErrStore};
    }
    rc = sqlite3_bind_int64(stmt, 1, static_cast<sqlite3_int64>(id.Value()));
    if (rc == SQLITE_OK) {
        rc = sqlite3_bind_blob(stmt, 2, content.data(),
                               static_cast<int>(content.size()),
                               SQLITE_TRANSIENT);
    }
    if (rc == SQLITE_OK) {
        rc = sqlite3_bind_blob(stmt, 3, metadata_blob.data(),
                               static_cast<int>(metadata_blob.size()),
                               SQLITE_TRANSIENT);
    }
    if (rc == SQLITE_OK) {
        rc = sqlite3_bind_text(stmt, 4, integrity.c_str(), -1, SQLITE_TRANSIENT);
    }
    if (rc == SQLITE_OK) {
        const int stepped = sqlite3_step(stmt);
        if (stepped != SQLITE_DONE) {
            rc = stepped;
        }
    }
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        sqlite3_finalize(stmt);
        return {ProviderStatus::kFailure, kErrStore};
    }
    sqlite3_finalize(stmt);
    last_error_.clear();
    return {ProviderStatus::kSuccess, "stored"};
}

ProviderResult SQLiteMemoryProvider::LoadObject(MemoryObjectId id,
                                               std::string& out_content,
                                               MemoryMetadata& out_metadata) {
    last_error_.clear();
    if (!id.IsValid()) {
        last_error_ = "object identity 0 is invalid";
        return {ProviderStatus::kFailure, kErrInvalidId};
    }
    if (!IsSqliteObjectId(id)) {
        last_error_ = "object identity exceeds the SQLite integer range";
        return {ProviderStatus::kFailure, kErrOutOfRange};
    }

    sqlite3_stmt* stmt = nullptr;
    int rc = sqlite3_prepare_v2(impl_->db, kSelectSql, -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        return {ProviderStatus::kFailure, kErrLoad};
    }
    rc = sqlite3_bind_int64(stmt, 1, static_cast<sqlite3_int64>(id.Value()));
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        sqlite3_finalize(stmt);
        return {ProviderStatus::kFailure, kErrLoad};
    }

    const int stepped = sqlite3_step(stmt);
    if (stepped == SQLITE_DONE) {
        sqlite3_finalize(stmt);
        last_error_ = "no row for object identity " + std::to_string(id.Value());
        return {ProviderStatus::kNotFound, kErrNotPresent};
    }
    if (stepped != SQLITE_ROW) {
        last_error_ = SqliteDetail(impl_->db, stepped);
        sqlite3_finalize(stmt);
        return {ProviderStatus::kFailure, kErrLoad};
    }

    const void* content_blob = sqlite3_column_blob(stmt, 0);
    const int content_size = sqlite3_column_bytes(stmt, 0);
    const void* metadata_blob = sqlite3_column_blob(stmt, 1);
    const int metadata_size = sqlite3_column_bytes(stmt, 1);
    const auto* integrity_text = reinterpret_cast<const char*>(
        sqlite3_column_text(stmt, 2));
    const int integrity_size = sqlite3_column_bytes(stmt, 2);

    if (content_size < 0 || metadata_size <= 0 || integrity_text == nullptr ||
        integrity_size != 16) {
        sqlite3_finalize(stmt);
        last_error_ = "row has a missing or malformed column";
        return {ProviderStatus::kFailure, kErrCorrupt};
    }

    std::string content;
    if (content_size > 0) {
        if (content_blob == nullptr) {
            sqlite3_finalize(stmt);
            last_error_ = "row content pointer is null";
            return {ProviderStatus::kFailure, kErrCorrupt};
        }
        content.assign(static_cast<const char*>(content_blob),
                       static_cast<std::size_t>(content_size));
    }
    std::string metadata_bytes(static_cast<const char*>(metadata_blob),
                               static_cast<std::size_t>(metadata_size));
    const std::string stored_integrity(integrity_text,
                                       static_cast<std::size_t>(integrity_size));
    sqlite3_finalize(stmt);

    const std::string computed =
        ToHex64(Fnv1a(metadata_bytes, Fnv1a(content)));
    if (computed != stored_integrity) {
        last_error_ = "content/metadata checksum mismatch";
        return {ProviderStatus::kFailure, kErrCorrupt};
    }

    MemoryMetadata metadata;
    if (!DeserializeMetadata(metadata_bytes, metadata)) {
        last_error_ = "metadata encoding is malformed";
        return {ProviderStatus::kFailure, kErrCorrupt};
    }

    out_content = std::move(content);
    out_metadata = std::move(metadata);
    last_error_.clear();
    return {ProviderStatus::kSuccess, "loaded"};
}

ProviderResult SQLiteMemoryProvider::RemoveObject(MemoryObjectId id) {
    last_error_.clear();
    if (!id.IsValid()) {
        last_error_ = "object identity 0 is invalid";
        return {ProviderStatus::kFailure, kErrInvalidId};
    }
    if (!IsSqliteObjectId(id)) {
        last_error_ = "object identity exceeds the SQLite integer range";
        return {ProviderStatus::kFailure, kErrOutOfRange};
    }

    sqlite3_stmt* stmt = nullptr;
    int rc = sqlite3_prepare_v2(impl_->db, kDeleteSql, -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        return {ProviderStatus::kFailure, kErrRemove};
    }
    rc = sqlite3_bind_int64(stmt, 1, static_cast<sqlite3_int64>(id.Value()));
    if (rc == SQLITE_OK) {
        const int stepped = sqlite3_step(stmt);
        if (stepped != SQLITE_DONE) {
            rc = stepped;
        }
    }
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        sqlite3_finalize(stmt);
        return {ProviderStatus::kFailure, kErrRemove};
    }
    const int removed = sqlite3_changes(impl_->db);
    sqlite3_finalize(stmt);
    if (removed == 0) {
        last_error_ = "no row for object identity " + std::to_string(id.Value());
        return {ProviderStatus::kNotFound, kErrNotPresent};
    }
    last_error_.clear();
    return {ProviderStatus::kSuccess, "removed"};
}

ProviderResult SQLiteMemoryProvider::LoadAll(
    std::vector<SQLiteMemoryRecord>& out) {
    last_error_.clear();
    out.clear();

    sqlite3_stmt* stmt = nullptr;
    int rc = sqlite3_prepare_v2(impl_->db, kSelectAllSql, -1, &stmt, nullptr);
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        return {ProviderStatus::kFailure, kErrLoad};
    }

    while (true) {
        const int stepped = sqlite3_step(stmt);
        if (stepped == SQLITE_DONE) {
            break;
        }
        if (stepped != SQLITE_ROW) {
            last_error_ = SqliteDetail(impl_->db, stepped);
            sqlite3_finalize(stmt);
            out.clear();
            return {ProviderStatus::kFailure, kErrLoad};
        }
        const sqlite3_int64 raw_id = sqlite3_column_int64(stmt, 0);
        const void* content_blob = sqlite3_column_blob(stmt, 1);
        const int content_size = sqlite3_column_bytes(stmt, 1);
        const void* metadata_blob = sqlite3_column_blob(stmt, 2);
        const int metadata_size = sqlite3_column_bytes(stmt, 2);
        const auto* integrity_text =
            reinterpret_cast<const char*>(sqlite3_column_text(stmt, 3));
        const int integrity_size = sqlite3_column_bytes(stmt, 3);
        if (raw_id <= 0 || content_size < 0 || metadata_size <= 0 ||
            integrity_text == nullptr || integrity_size != 16) {
            last_error_ = "row has a missing or malformed column";
            sqlite3_finalize(stmt);
            out.clear();
            return {ProviderStatus::kFailure, kErrCorrupt};
        }
        std::string content;
        if (content_size > 0) {
            if (content_blob == nullptr) {
                last_error_ = "row content pointer is null";
                sqlite3_finalize(stmt);
                out.clear();
                return {ProviderStatus::kFailure, kErrCorrupt};
            }
            content.assign(static_cast<const char*>(content_blob),
                           static_cast<std::size_t>(content_size));
        }
        std::string metadata_bytes(static_cast<const char*>(metadata_blob),
                                   static_cast<std::size_t>(metadata_size));
        const std::string stored_integrity(
            integrity_text, static_cast<std::size_t>(integrity_size));
        if (ToHex64(Fnv1a(metadata_bytes, Fnv1a(content))) != stored_integrity) {
            last_error_ = "content/metadata checksum mismatch";
            sqlite3_finalize(stmt);
            out.clear();
            return {ProviderStatus::kFailure, kErrCorrupt};
        }
        MemoryMetadata metadata;
        if (!DeserializeMetadata(metadata_bytes, metadata)) {
            last_error_ = "metadata encoding is malformed";
            sqlite3_finalize(stmt);
            out.clear();
            return {ProviderStatus::kFailure, kErrCorrupt};
        }
        SQLiteMemoryRecord record;
        record.object_id =
            MakeMemoryObjectId(static_cast<std::uint64_t>(raw_id));
        record.content = std::move(content);
        record.metadata = std::move(metadata);
        out.push_back(std::move(record));
    }
    sqlite3_finalize(stmt);
    last_error_.clear();
    return {ProviderStatus::kSuccess, "loaded"};
}

ProviderResult SQLiteMemoryProvider::ListObjects(
    std::vector<SQLiteMemoryObjectInfo>& out, std::size_t& skipped) {
    last_error_.clear();
    out.clear();
    skipped = 0;

    sqlite3_stmt* stmt = nullptr;
    int rc = sqlite3_prepare_v2(impl_->db, kSelectObjectInfoSql, -1, &stmt,
                                nullptr);
    if (rc != SQLITE_OK) {
        last_error_ = SqliteDetail(impl_->db, rc);
        return {ProviderStatus::kFailure, kErrLoad};
    }

    while (true) {
        const int stepped = sqlite3_step(stmt);
        if (stepped == SQLITE_DONE) {
            break;
        }
        if (stepped != SQLITE_ROW) {
            last_error_ = SqliteDetail(impl_->db, stepped);
            sqlite3_finalize(stmt);
            out.clear();
            return {ProviderStatus::kFailure, kErrLoad};
        }
        const sqlite3_int64 raw_id = sqlite3_column_int64(stmt, 0);
        const void* metadata_blob = sqlite3_column_blob(stmt, 1);
        const int metadata_size = sqlite3_column_bytes(stmt, 1);
        if (raw_id <= 0 || metadata_size <= 0 || metadata_blob == nullptr) {
            ++skipped;
            continue;
        }
        std::string metadata_bytes(static_cast<const char*>(metadata_blob),
                                   static_cast<std::size_t>(metadata_size));
        MemoryMetadata metadata;
        if (!DeserializeMetadata(metadata_bytes, metadata)) {
            ++skipped;
            continue;
        }
        SQLiteMemoryObjectInfo info;
        info.object_id = MakeMemoryObjectId(static_cast<std::uint64_t>(raw_id));
        info.metadata = std::move(metadata);
        out.push_back(std::move(info));
    }
    sqlite3_finalize(stmt);
    last_error_.clear();
    return {ProviderStatus::kSuccess, "listed"};
}

}  // namespace ak::memory
