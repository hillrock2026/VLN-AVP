// ============================================================
// memory_recovery_test.cpp - CAP-09A-01 Memory recovery
// ============================================================
// MemoryService::RestoreEntry registers an Entry/Object pair that
// already exists in the provider under a fresh Memory lifetime.
// It must load content/metadata from the provider, never write it
// back, and preserve the normal conflict/invalid outcomes.
// ============================================================

#include <agent_kernel/memory/memory.hpp>
#include <agent_kernel/memory/memory_services.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "test_doubles.hpp"

namespace ak::memory {
namespace {

TEST(MemoryRecovery, RestoresProviderPersistedObjectIntoNewMemory) {
    auto provider = std::make_shared<InProcessMemoryProvider>();
    const MemoryMetadata metadata = test::MakeMetadata("experience", 4);

    {
        Memory memory(MakeMemoryIdentity(1), provider);
        ASSERT_TRUE(test::ActivateAndMakeAvailable(memory));
        ASSERT_TRUE(memory.Services()
                        .CreateDomain(MakeMemoryDomainId(10), "parking",
                                      test::MakeMetadata("parking"))
                        .IsSuccess());
        ASSERT_TRUE(memory.Services()
                        .Retain(MakeMemoryEntryId(20), MakeMemoryDomainId(10),
                                MemoryObject(MakeMemoryObjectId(30), "payload",
                                             metadata))
                        .IsSuccess());
    }

    // Fresh Memory lifetime, same persistent provider.
    Memory reopened(MakeMemoryIdentity(2), provider);
    ASSERT_TRUE(test::ActivateAndMakeAvailable(reopened));
    ASSERT_TRUE(reopened.Services()
                    .CreateDomain(MakeMemoryDomainId(10), "parking",
                                  test::MakeMetadata("parking"))
                    .IsSuccess());

    const auto restored = reopened.Services().RestoreEntry(
        MakeMemoryEntryId(20), MakeMemoryDomainId(10), MakeMemoryObjectId(30));
    ASSERT_TRUE(restored.IsSuccess());
    EXPECT_EQ(restored.value, MakeMemoryEntryId(20));

    const auto retrieved = reopened.Services().Retrieve(MakeMemoryEntryId(20));
    ASSERT_TRUE(retrieved.IsSuccess());
    EXPECT_EQ(retrieved.value.GetId(), MakeMemoryObjectId(30));
    EXPECT_EQ(retrieved.value.Content(), "payload");
    EXPECT_EQ(retrieved.value.GetMetadata(), metadata);
}

TEST(MemoryRecovery, RestoreDoesNotWriteBackToProvider) {
    auto provider = std::make_shared<test::RecordingMemoryProvider>();
    const MemoryMetadata metadata = test::MakeMetadata("experience");
    {
        Memory memory(MakeMemoryIdentity(1), provider);
        ASSERT_TRUE(test::ActivateAndMakeAvailable(memory));
        ASSERT_TRUE(memory.Services()
                        .CreateDomain(MakeMemoryDomainId(10), "parking",
                                      test::MakeMetadata("parking"))
                        .IsSuccess());
        ASSERT_TRUE(memory.Services()
                        .Retain(MakeMemoryEntryId(20), MakeMemoryDomainId(10),
                                MemoryObject(MakeMemoryObjectId(30), "payload",
                                             metadata))
                        .IsSuccess());
    }
    EXPECT_EQ(provider->store_calls, 1);

    Memory reopened(MakeMemoryIdentity(2), provider);
    ASSERT_TRUE(test::ActivateAndMakeAvailable(reopened));
    ASSERT_TRUE(reopened.Services()
                    .CreateDomain(MakeMemoryDomainId(10), "parking",
                                  test::MakeMetadata("parking"))
                    .IsSuccess());
    ASSERT_TRUE(reopened.Services()
                    .RestoreEntry(MakeMemoryEntryId(20), MakeMemoryDomainId(10),
                                  MakeMemoryObjectId(30))
                    .IsSuccess());
    EXPECT_EQ(provider->store_calls, 1);
    ASSERT_TRUE(reopened.Services().Retrieve(MakeMemoryEntryId(20)).IsSuccess());
    EXPECT_EQ(provider->store_calls, 1);
    EXPECT_EQ(provider->load_calls, 2);
}

TEST(MemoryRecovery, RestoreRejectsMissingProviderObject) {
    auto provider = std::make_shared<InProcessMemoryProvider>();
    Memory memory(MakeMemoryIdentity(3), provider);
    ASSERT_TRUE(test::ActivateAndMakeAvailable(memory));
    ASSERT_TRUE(memory.Services()
                    .CreateDomain(MakeMemoryDomainId(10), "parking",
                                  test::MakeMetadata("parking"))
                    .IsSuccess());

    const auto restored = memory.Services().RestoreEntry(
        MakeMemoryEntryId(20), MakeMemoryDomainId(10), MakeMemoryObjectId(99));
    EXPECT_EQ(restored.status, MemoryResultStatus::kInvalid);
    EXPECT_EQ(memory.Services().EntryCount(), 0u);
}

TEST(MemoryRecovery, RestoreRejectsUnknownDomain) {
    auto provider = std::make_shared<InProcessMemoryProvider>();
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(30), "payload",
                                      test::MakeMetadata("experience"))
                    .IsSuccess());
    Memory memory(MakeMemoryIdentity(4), provider);
    ASSERT_TRUE(test::ActivateAndMakeAvailable(memory));

    const auto restored = memory.Services().RestoreEntry(
        MakeMemoryEntryId(20), MakeMemoryDomainId(10), MakeMemoryObjectId(30));
    EXPECT_EQ(restored.status, MemoryResultStatus::kInvalid);
}

TEST(MemoryRecovery, RestoreRejectsDuplicateRegistration) {
    auto provider = std::make_shared<InProcessMemoryProvider>();
    Memory memory(MakeMemoryIdentity(5), provider);
    ASSERT_TRUE(test::ActivateAndMakeAvailable(memory));
    ASSERT_TRUE(memory.Services()
                    .CreateDomain(MakeMemoryDomainId(10), "parking",
                                  test::MakeMetadata("parking"))
                    .IsSuccess());
    ASSERT_TRUE(memory.Services()
                    .Retain(MakeMemoryEntryId(20), MakeMemoryDomainId(10),
                            MemoryObject(MakeMemoryObjectId(30), "payload",
                                         test::MakeMetadata("experience")))
                    .IsSuccess());

    const auto restored = memory.Services().RestoreEntry(
        MakeMemoryEntryId(20), MakeMemoryDomainId(10), MakeMemoryObjectId(30));
    EXPECT_EQ(restored.status, MemoryResultStatus::kConflict);
}

TEST(MemoryRecovery, RestoreRequiresActiveMemory) {
    auto provider = std::make_shared<InProcessMemoryProvider>();
    ASSERT_TRUE(provider->StoreObject(MakeMemoryObjectId(30), "payload",
                                      test::MakeMetadata("experience"))
                    .IsSuccess());
    Memory memory(MakeMemoryIdentity(6), provider);

    const auto restored = memory.Services().RestoreEntry(
        MakeMemoryEntryId(20), MakeMemoryDomainId(10), MakeMemoryObjectId(30));
    EXPECT_EQ(restored.status, MemoryResultStatus::kRejected);
}

}  // namespace
}  // namespace ak::memory
