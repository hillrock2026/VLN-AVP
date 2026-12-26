// ============================================================
// memory_provider_sqlite_test.cpp - CAP-09A-01 persistence
// ============================================================
// Verifies the SQLite provider against the IMemoryProvider
// contract and the persistence requirements:
// - new database initialization;
// - Store / Load / Remove round trip;
// - object identity isolation and explicit repeat-write semantics;
// - metadata completeness (including creation time);
// - reopen and re-instantiation;
// - invalid identity, missing object, unavailable/corrupt database;
// - write failure after open;
// - row-integrity validation.
// Persistence across processes is additionally exercised by the
// VLN-AVP memory host integration test.
// ============================================================

#include <agent_kernel/memory/memory_provider_sqlite.hpp>

#include <gtest/gtest.h>
#include <sqlite3.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

namespace ak::memory {
namespace {

namespace fs = std::filesystem;

class SQLiteProviderTest : public ::testing::Test {
protected:
    void SetUp() override {
        directory_ = fs::temp_directory_path() /
                     ("ak-memory-sqlite-" +
                      std::to_string(
                          std::chrono::steady_clock::now()
                              .time_since_epoch()
                              .count()) +
                      "-" + std::to_string(counter_++));
        fs::remove_all(directory_);
        fs::create_directories(directory_);
        database_ = (directory_ / "memory.sqlite3").string();
    }

    void TearDown() override {
        std::error_code ignored;
        fs::remove_all(directory_, ignored);
    }

    static MemoryMetadata MakeMetadata(const char* name,
                                       std::uint64_t version = 1) {
        MemoryMetadata metadata;
        metadata.core.name = name;
        metadata.core.label = std::string(name) + "-label";
        metadata.core.description = std::string(name) + " description";
        metadata.core.tags = {"parking", "verified"};
        metadata.core.creationTime =
            std::chrono::system_clock::time_point(std::chrono::microseconds(
                1790000000123456LL));
        metadata.version = version;
        metadata.classification = "vln.parking.experience";
        metadata.retention_policy = "parking-experience-v1";
        metadata.annotations = {"session:s1", "bay:bay03"};
        return metadata;
    }

    fs::path directory_;
    std::string database_;
    static int counter_;
};

int SQLiteProviderTest::counter_ = 0;

TEST_F(SQLiteProviderTest, OpensNewDatabaseAndInitializesSchema) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    EXPECT_EQ(provider->TechnologyName(), "sqlite");
    EXPECT_EQ(provider->DatabasePath(), database_);
    EXPECT_TRUE(fs::exists(database_));

    sqlite3* db = nullptr;
    ASSERT_EQ(sqlite3_open_v2(database_.c_str(), &db,
                              SQLITE_OPEN_READONLY, nullptr),
              SQLITE_OK);
    sqlite3_stmt* stmt = nullptr;
    ASSERT_EQ(sqlite3_prepare_v2(db, "PRAGMA user_version;", -1, &stmt, nullptr),
              SQLITE_OK);
    ASSERT_EQ(sqlite3_step(stmt), SQLITE_ROW);
    EXPECT_EQ(sqlite3_column_int(stmt, 0), 1);
    sqlite3_finalize(stmt);
    sqlite3_close_v2(db);
}

TEST_F(SQLiteProviderTest, StoreLoadRoundTripPreservesContentAndMetadata) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;

    const MemoryMetadata metadata = MakeMetadata("experience", 7);
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(42), "payload-42",
                                      metadata)
                    .IsSuccess());

    std::string content;
    MemoryMetadata loaded;
    ASSERT_TRUE(provider->LoadObject(MakeMemoryObjectId(42), content, loaded)
                    .IsSuccess());
    EXPECT_EQ(content, "payload-42");
    EXPECT_EQ(loaded, metadata);
    EXPECT_EQ(loaded.core.creationTime, metadata.core.creationTime);
    EXPECT_EQ(loaded.core.tags, metadata.core.tags);
    EXPECT_EQ(loaded.annotations, metadata.annotations);
}

TEST_F(SQLiteProviderTest, ObjectIdentitiesAreIsolated) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(1), "one",
                                      MakeMetadata("one"))
                    .IsSuccess());
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(2), "two",
                                      MakeMetadata("two"))
                    .IsSuccess());

    std::string content;
    MemoryMetadata metadata;
    ASSERT_TRUE(provider->LoadObject(MakeMemoryObjectId(2), content, metadata)
                    .IsSuccess());
    EXPECT_EQ(content, "two");
    EXPECT_EQ(metadata.core.name, "two");
    EXPECT_EQ(provider->LoadObject(MakeMemoryObjectId(999), content, metadata)
                  .status,
              ProviderStatus::kNotFound);
}

TEST_F(SQLiteProviderTest, RepeatedWriteIsExplicitLastWriteWins) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(5), "first",
                                      MakeMetadata("first"))
                    .IsSuccess());
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(5), "second",
                                      MakeMetadata("second", 2))
                    .IsSuccess());

    std::vector<SQLiteMemoryRecord> records;
    ASSERT_TRUE(provider->LoadAll(records).IsSuccess());
    ASSERT_EQ(records.size(), 1);
    EXPECT_EQ(records[0].content, "second");
    EXPECT_EQ(records[0].metadata.version, 2);
}

TEST_F(SQLiteProviderTest, ListObjectsReturnsIdentityAndMetadataOnly) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(21), "one",
                                      MakeMetadata("one"))
                    .IsSuccess());
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(22), "two",
                                      MakeMetadata("two"))
                    .IsSuccess());

    std::vector<SQLiteMemoryObjectInfo> objects;
    std::size_t skipped = 0;
    ASSERT_TRUE(provider->ListObjects(objects, skipped).IsSuccess());
    EXPECT_EQ(skipped, 0u);
    ASSERT_EQ(objects.size(), 2u);
    EXPECT_EQ(objects[0].object_id, MakeMemoryObjectId(21));
    EXPECT_EQ(objects[0].metadata.core.name, "one");
    EXPECT_EQ(objects[1].object_id, MakeMemoryObjectId(22));
    EXPECT_EQ(objects[1].metadata.core.name, "two");
}

TEST_F(SQLiteProviderTest, ListObjectsSkipsMalformedMetadata) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(31), "one",
                                      MakeMetadata("one"))
                    .IsSuccess());
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(32), "two",
                                      MakeMetadata("two"))
                    .IsSuccess());

    sqlite3* db = nullptr;
    ASSERT_EQ(sqlite3_open_v2(database_.c_str(), &db,
                              SQLITE_OPEN_READWRITE, nullptr),
              SQLITE_OK);
    char* message = nullptr;
    ASSERT_EQ(sqlite3_exec(db,
                           "UPDATE memory_objects SET metadata = X'00' "
                           "WHERE object_id = 32;",
                           nullptr, nullptr, &message),
              SQLITE_OK);
    sqlite3_free(message);
    sqlite3_close_v2(db);

    std::vector<SQLiteMemoryObjectInfo> objects;
    std::size_t skipped = 0;
    ASSERT_TRUE(provider->ListObjects(objects, skipped).IsSuccess());
    EXPECT_EQ(skipped, 1u);
    ASSERT_EQ(objects.size(), 1u);
    EXPECT_EQ(objects[0].object_id, MakeMemoryObjectId(31));
}

TEST_F(SQLiteProviderTest, RemoveObjectAndMissingOutcome) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(9), "x",
                                      MakeMetadata("x"))
                    .IsSuccess());
    EXPECT_TRUE(provider->RemoveObject(MakeMemoryObjectId(9)).IsSuccess());
    EXPECT_EQ(provider->RemoveObject(MakeMemoryObjectId(9)).status,
              ProviderStatus::kNotFound);

    std::string content;
    MemoryMetadata metadata;
    EXPECT_EQ(provider->LoadObject(MakeMemoryObjectId(9), content, metadata).status,
              ProviderStatus::kNotFound);
}

TEST_F(SQLiteProviderTest, DataSurvivesProviderAndMemoryDestruction) {
    const MemoryMetadata metadata = MakeMetadata("persisted", 3);
    {
        std::string error;
        auto provider = SQLiteMemoryProvider::Open(database_, &error);
        ASSERT_NE(provider, nullptr) << error;
        ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(77), "durable",
                                          metadata)
                        .IsSuccess());
    }

    std::string error;
    auto reopened = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(reopened, nullptr) << error;
    std::string content;
    MemoryMetadata loaded;
    ASSERT_TRUE(reopened->LoadObject(MakeMemoryObjectId(77), content, loaded)
                    .IsSuccess());
    EXPECT_EQ(content, "durable");
    EXPECT_EQ(loaded, metadata);
    EXPECT_EQ(loaded.core.creationTime, metadata.core.creationTime);
}

TEST_F(SQLiteProviderTest, InvalidIdentityIsRejected) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    EXPECT_EQ(provider->StoreObject(MakeMemoryObjectId(0), "x",
                                    MakeMetadata("x"))
                  .status,
              ProviderStatus::kFailure);
    std::string content;
    MemoryMetadata metadata;
    EXPECT_EQ(provider->LoadObject(MakeMemoryObjectId(0), content, metadata).status,
              ProviderStatus::kFailure);
    EXPECT_EQ(provider->RemoveObject(MakeMemoryObjectId(0)).status,
              ProviderStatus::kFailure);
}

TEST_F(SQLiteProviderTest, UnavailableDatabaseDoesNotYieldAProvider) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(
        (directory_ / "missing" / "memory.sqlite3").string(), &error);
    EXPECT_EQ(provider, nullptr);
    EXPECT_FALSE(error.empty());

    std::string empty_error;
    EXPECT_EQ(SQLiteMemoryProvider::Open("", &empty_error), nullptr);
    EXPECT_FALSE(empty_error.empty());
}

TEST_F(SQLiteProviderTest, CorruptDatabaseIsRejected) {
    {
        std::ofstream file(database_, std::ios::binary);
        file << "this is not a sqlite database";
    }
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    EXPECT_EQ(provider, nullptr);
    EXPECT_FALSE(error.empty());
}

TEST_F(SQLiteProviderTest, WriteFailureIsReported) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;

    sqlite3* db = nullptr;
    ASSERT_EQ(sqlite3_open_v2(database_.c_str(), &db,
                              SQLITE_OPEN_READWRITE, nullptr),
              SQLITE_OK);
    char* message = nullptr;
    ASSERT_EQ(sqlite3_exec(db, "DROP TABLE memory_objects;", nullptr, nullptr,
                           &message),
              SQLITE_OK);
    sqlite3_free(message);
    sqlite3_close_v2(db);

    const ProviderResult stored = provider->StoreObject(
        MakeMemoryObjectId(3), "payload", MakeMetadata("payload"));
    EXPECT_EQ(stored.status, ProviderStatus::kFailure);
    EXPECT_FALSE(provider->LastError().empty());
}

TEST_F(SQLiteProviderTest, TamperedRowFailsIntegrityValidation) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(11), "original",
                                      MakeMetadata("original"))
                    .IsSuccess());

    sqlite3* db = nullptr;
    ASSERT_EQ(sqlite3_open_v2(database_.c_str(), &db,
                              SQLITE_OPEN_READWRITE, nullptr),
              SQLITE_OK);
    char* message = nullptr;
    ASSERT_EQ(sqlite3_exec(db,
                           "UPDATE memory_objects SET content = X'00' "
                           "WHERE object_id = 11;",
                           nullptr, nullptr, &message),
              SQLITE_OK);
    sqlite3_free(message);
    sqlite3_close_v2(db);

    std::string content;
    MemoryMetadata metadata;
    const ProviderResult loaded =
        provider->LoadObject(MakeMemoryObjectId(11), content, metadata);
    EXPECT_EQ(loaded.status, ProviderStatus::kFailure);
    EXPECT_NE(provider->LastError().find("checksum"), std::string::npos);
}

TEST_F(SQLiteProviderTest, EmptyContentRoundTrips) {
    std::string error;
    auto provider = SQLiteMemoryProvider::Open(database_, &error);
    ASSERT_NE(provider, nullptr) << error;
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(12), "",
                                      MakeMetadata("empty"))
                    .IsSuccess());
    std::string content = "not-empty";
    MemoryMetadata metadata;
    ASSERT_TRUE(provider->LoadObject(MakeMemoryObjectId(12), content, metadata)
                    .IsSuccess());
    EXPECT_TRUE(content.empty());
    EXPECT_EQ(metadata.core.name, "empty");
}

}  // namespace
}  // namespace ak::memory
