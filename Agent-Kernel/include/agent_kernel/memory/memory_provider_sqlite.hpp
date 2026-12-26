// ============================================================
// Agent Kernel - SQLiteMemoryProvider (Memory boundary)
// ============================================================
// Persistent Memory Provider backed by SQLite.
//
// Scope (CAP-09A-01):
// - Implements the existing IMemoryProvider contract only:
//   StoreObject / LoadObject / RemoveObject keyed by architectural
//   MemoryObjectId. It owns no Memory lifecycle, no operational
//   state, and no peer coordination.
// - Persists the provider-mediated object representation as one
//   SQLite row: content, MemoryMetadata, an integrity check and a
//   write timestamp.
// - Uses only the SQLite C API in the implementation. This header
//   deliberately includes no SQLite header, so the core Memory
//   boundary does not gain a SQLite compile dependency.
//
// NON-responsibilities:
// - No Memory-owned organization (Domains/Entries) is stored here.
//   Rehydration of Memory organization is a Memory-owned operation
//   (MemoryService::RestoreEntry).
// - No schema migration framework, connection pool, or background
//   writer. This is a single-process, single-threaded provider for
//   the existing Memory lifecycle.
// ============================================================

#pragma once

#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <agent_kernel/memory/memory_provider.hpp>

namespace ak::memory {

// A provider-mediated object record stored by the SQLite provider.
// This is provider-level information only; Memory never exposes it
// through the service boundary.
struct SQLiteMemoryRecord {
    MemoryObjectId object_id;
    std::string content;
    MemoryMetadata metadata;
};

// Provider-level enumeration record: identity and metadata only. Content is
// deliberately omitted so enumeration cannot be mistaken for a MemoryService
// Retrieve. Malformed rows are skipped and counted by ListObjects().
struct SQLiteMemoryObjectInfo {
    MemoryObjectId object_id;
    MemoryMetadata metadata;
};

class SQLiteMemoryProvider final : public IMemoryProvider {
public:
    // Opens (or creates) the database and applies the provider
    // schema. Returns nullptr on failure and, when `error` is not
    // null, stores a human-readable reason. A failed open never
    // yields a provider that silently succeeds.
    static std::unique_ptr<SQLiteMemoryProvider> Open(
        const std::string& database_path, std::string* error = nullptr);

    ~SQLiteMemoryProvider() noexcept override;

    SQLiteMemoryProvider(const SQLiteMemoryProvider&) = delete;
    SQLiteMemoryProvider& operator=(const SQLiteMemoryProvider&) = delete;

    ProviderResult StoreObject(MemoryObjectId id, std::string_view content,
                               const MemoryMetadata& metadata) override;

    ProviderResult LoadObject(MemoryObjectId id, std::string& out_content,
                              MemoryMetadata& out_metadata) override;

    ProviderResult RemoveObject(MemoryObjectId id) override;

    [[nodiscard]] std::string_view TechnologyName() const noexcept override {
        return "sqlite";
    }

    // Provider-specific diagnostics. The ProviderResult messages
    // are static literals; this method returns the most recent
    // SQLite/validation detail for logs and tests.
    [[nodiscard]] const std::string& LastError() const noexcept {
        return last_error_;
    }

    // Architecture-neutral identifier of the configured database
    // (a path), used by the integration host. It is not a Memory
    // identity and never appears in a MemoryReference.
    [[nodiscard]] const std::string& DatabasePath() const noexcept {
        return database_path_;
    }

    // Records persisted in the database, ordered by object id.
    // This is a provider-inspection helper for diagnostics and
    // does not form part of the IMemoryProvider contract.
    [[nodiscard]] ProviderResult LoadAll(std::vector<SQLiteMemoryRecord>& out);

    // Identity/metadata enumeration for a domain adapter. This is
    // not a MemoryService retrieval: callers must recover and read
    // candidate objects through MemoryService before using them.
    // Rows with unreadable metadata are skipped and counted.
    [[nodiscard]] ProviderResult ListObjects(
        std::vector<SQLiteMemoryObjectInfo>& out, std::size_t& skipped);

private:
    struct Impl;

    SQLiteMemoryProvider(std::unique_ptr<Impl> impl, std::string database_path);

    std::unique_ptr<Impl> impl_;
    std::string database_path_;
    std::string last_error_;
};

}  // namespace ak::memory
