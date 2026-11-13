// ============================================================
// memory_host.cpp - Agent-Kernel Memory integration host
// ============================================================
// One JSON request on stdin, one JSON response on stdout, then
// exit. The host constructs a real Agent-Kernel Memory with the
// SQLite provider, performs one MemoryService operation, tears
// the Memory down, and exits.
//
// Why a process boundary:
// - The VLN-AVP Intelligence side is Python; Agent-Kernel Memory
//   is C++. This host is the smallest adapter, mirroring the
//   existing runtime_host pattern.
// - Running retain and retrieve in separate processes makes the
//   persistence evidence real: no in-process cache can survive.
//
// NON-responsibilities:
// - No task/Session lifecycle, no Runtime, no planning, no model.
// - No Memory runtime of its own: the Agent-Kernel Memory object
//   owns its lifecycle; this host only drives it.
//
// Commands:
//   check          open the database and report the stored count
//   retain         create Domain + Retain(Object) in one Memory
//   retrieve       create Domain + RestoreEntry + Retrieve
//   remove_object  RemoveObject through the provider
//
// stdout carries protocol responses only. Diagnostics go to stderr.
// ============================================================

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

#include <nlohmann/json.hpp>

#include <agent_kernel/memory/memory.hpp>
#include <agent_kernel/memory/memory_identity.hpp>
#include <agent_kernel/memory/memory_objects.hpp>
#include <agent_kernel/memory/memory_provider_sqlite.hpp>
#include <agent_kernel/memory/memory_services.hpp>

namespace {

using nlohmann::ordered_json;
using ak::memory::IMemoryProvider;
using ak::memory::MakeMemoryDomainId;
using ak::memory::MakeMemoryEntryId;
using ak::memory::MakeMemoryIdentity;
using ak::memory::MakeMemoryObjectId;
using ak::memory::Memory;
using ak::memory::MemoryDomainId;
using ak::memory::MemoryEntryId;
using ak::memory::MemoryMetadata;
using ak::memory::MemoryObject;
using ak::memory::MemoryObjectId;
using ak::memory::ProviderStatus;
using ak::memory::SQLiteMemoryProvider;

constexpr std::size_t kMaxRequestBytes = 16u * 1024u * 1024u;

class HostError : public std::runtime_error {
public:
    HostError(std::string type, const std::string& message)
        : std::runtime_error(message), type_(std::move(type)) {}

    [[nodiscard]] const std::string& Type() const noexcept { return type_; }

private:
    std::string type_;
};

long HostPid() {
#if defined(_WIN32)
    return static_cast<long>(_getpid());
#else
    return static_cast<long>(getpid());
#endif
}

void RejectUnknownKeys(const ordered_json& object,
                       std::initializer_list<std::string_view> allowed) {
    for (auto it = object.begin(); it != object.end(); ++it) {
        const bool known =
            std::any_of(allowed.begin(), allowed.end(),
                        [&it](std::string_view key) {
                            return std::string_view(it.key()) == key;
                        });
        if (!known) {
            throw HostError("InvalidRequest",
                            "unsupported field '" + it.key() + "'");
        }
    }
}

std::string RequiredString(const ordered_json& object, const char* key) {
    const auto it = object.find(key);
    if (it == object.end() || !it->is_string() ||
        it->get_ref<const std::string&>().empty()) {
        throw HostError("InvalidRequest",
                        std::string("field '") + key +
                            "' must be a non-blank string");
    }
    return it->get<std::string>();
}

std::string OptionalString(const ordered_json& object, const char* key,
                           const std::string& fallback = "") {
    const auto it = object.find(key);
    if (it == object.end() || it->is_null()) {
        return fallback;
    }
    if (!it->is_string()) {
        throw HostError("InvalidRequest",
                        std::string("field '") + key + "' must be a string");
    }
    return it->get<std::string>();
}

std::vector<std::string> StringArray(const ordered_json& object,
                                     const char* key) {
    std::vector<std::string> values;
    const auto it = object.find(key);
    if (it == object.end() || it->is_null()) {
        return values;
    }
    if (!it->is_array()) {
        throw HostError("InvalidRequest",
                        std::string("field '") + key + "' must be an array");
    }
    values.reserve(it->size());
    for (const auto& value : *it) {
        if (!value.is_string()) {
            throw HostError("InvalidRequest",
                            std::string("field '") + key +
                                "' must contain only strings");
        }
        values.push_back(value.get<std::string>());
    }
    return values;
}

std::uint64_t RequiredIdentity(const ordered_json& object, const char* key) {
    const auto it = object.find(key);
    if (it == object.end()) {
        throw HostError("InvalidRequest",
                        std::string("missing field '") + key + "'");
    }
    std::uint64_t value = 0;
    if (it->is_number_unsigned()) {
        value = it->get<std::uint64_t>();
    } else if (it->is_number_integer()) {
        const std::int64_t signed_value = it->get<std::int64_t>();
        if (signed_value <= 0) {
            throw HostError("InvalidRequest",
                            std::string("field '") + key +
                                "' must be a positive integer");
        }
        value = static_cast<std::uint64_t>(signed_value);
    } else {
        throw HostError("InvalidRequest",
                        std::string("field '") + key +
                            "' must be a positive integer");
    }
    if (value == 0 ||
        value > static_cast<std::uint64_t>(
                    std::numeric_limits<std::int64_t>::max())) {
        throw HostError("InvalidRequest",
                        std::string("field '") + key +
                            "' is outside the supported identity range");
    }
    return value;
}

MemoryMetadata ParseMetadata(const ordered_json& object) {
    MemoryMetadata metadata;
    if (object.is_null()) {
        return metadata;
    }
    if (!object.is_object()) {
        throw HostError("InvalidRequest", "metadata must be an object");
    }
    RejectUnknownKeys(object,
                      {"core", "version", "classification", "retention_policy",
                       "annotations"});

    const auto core_it = object.find("core");
    if (core_it != object.end() && !core_it->is_null()) {
        if (!core_it->is_object()) {
            throw HostError("InvalidRequest", "metadata.core must be an object");
        }
        RejectUnknownKeys(*core_it,
                          {"name", "label", "description", "tags",
                           "creation_time_us"});
        metadata.core.name = OptionalString(*core_it, "name");
        metadata.core.label = OptionalString(*core_it, "label");
        metadata.core.description = OptionalString(*core_it, "description");
        metadata.core.tags = StringArray(*core_it, "tags");
        const auto creation_it = core_it->find("creation_time_us");
        if (creation_it != core_it->end() && !creation_it->is_null()) {
            if (!creation_it->is_number_integer() &&
                !creation_it->is_number_unsigned()) {
                throw HostError("InvalidRequest",
                                "metadata.core.creation_time_us must be an "
                                "integer");
            }
            metadata.core.creationTime =
                std::chrono::system_clock::time_point(std::chrono::microseconds(
                    creation_it->get<std::int64_t>()));
        }
    }

    const auto version_it = object.find("version");
    if (version_it != object.end() && !version_it->is_null()) {
        if (!version_it->is_number_unsigned() &&
            !(version_it->is_number_integer() &&
              version_it->get<std::int64_t>() >= 0)) {
            throw HostError("InvalidRequest",
                            "metadata.version must be a non-negative integer");
        }
        metadata.version = version_it->get<std::uint64_t>();
    }
    metadata.classification = OptionalString(object, "classification");
    metadata.retention_policy = OptionalString(object, "retention_policy");
    metadata.annotations = StringArray(object, "annotations");
    return metadata;
}

ordered_json MetadataToJson(const MemoryMetadata& metadata) {
    ordered_json core = ordered_json::object();
    core["name"] = metadata.core.name;
    core["label"] = metadata.core.label;
    core["description"] = metadata.core.description;
    core["tags"] = metadata.core.tags;
    core["creation_time_us"] = static_cast<std::int64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            metadata.core.creationTime.time_since_epoch())
            .count());

    ordered_json out = ordered_json::object();
    out["core"] = std::move(core);
    out["version"] = metadata.version;
    out["classification"] = metadata.classification;
    out["retention_policy"] = metadata.retention_policy;
    out["annotations"] = metadata.annotations;
    return out;
}

bool SameMetadata(const MemoryMetadata& left, const MemoryMetadata& right) {
    return left == right && left.core.creationTime == right.core.creationTime;
}

std::string JoinedMessage(const char* message, const std::string& detail) {
    std::string text = message != nullptr ? message : "memory failure";
    if (!detail.empty()) {
        text.append(": ");
        text.append(detail);
    }
    return text;
}

struct OpenMemory {
    std::shared_ptr<IMemoryProvider> provider;
    std::unique_ptr<Memory> memory;
    SQLiteMemoryProvider* sqlite = nullptr;
};

OpenMemory OpenConfiguredMemory(const ordered_json& request) {
    const std::string database_path = RequiredString(request, "db_path");
    std::string error;
    auto opened = SQLiteMemoryProvider::Open(database_path, &error);
    if (opened == nullptr) {
        throw HostError("MemoryOpenError",
                        error.empty() ? "cannot open memory database" : error);
    }

    OpenMemory state;
    state.sqlite = opened.get();
    state.provider = std::shared_ptr<IMemoryProvider>(std::move(opened));
    state.memory = std::make_unique<Memory>(MakeMemoryIdentity(1),
                                            state.provider);

    const auto check = [](const ak::memory::MemoryResult& result,
                          const char* operation) {
        if (!result.IsSuccess()) {
            throw HostError(
                "MemoryLifecycleError",
                std::string(operation) + " failed: " +
                    (result.message != nullptr ? result.message : "unknown"));
        }
    };
    check(state.memory->InitializeLifecycle(), "InitializeLifecycle");
    check(state.memory->CompleteInitialization(), "CompleteInitialization");
    check(state.memory->MarkReady(), "MarkReady");
    check(state.memory->MarkAvailable(), "MarkAvailable");
    return state;
}

void CreateConfiguredDomain(OpenMemory& state, MemoryDomainId domain_id,
                            const std::string& domain_name,
                            const MemoryMetadata& domain_metadata) {
    const auto created = state.memory->Services().CreateDomain(
        domain_id, domain_name, domain_metadata);
    if (!created.IsSuccess()) {
        throw HostError(
            "MemoryServiceError",
            std::string("CreateDomain failed: ") +
                (created.message != nullptr ? created.message : "unknown"));
    }
}

void Shutdown(OpenMemory& state) {
    if (state.memory != nullptr) {
        (void)state.memory->Terminate();
        (void)state.memory->Dispose();
    }
}

ordered_json HandleList(const ordered_json& request) {
    RejectUnknownKeys(request, {"command", "db_path"});
    OpenMemory state = OpenConfiguredMemory(request);
    std::vector<ak::memory::SQLiteMemoryObjectInfo> objects;
    std::size_t skipped = 0;
    const auto listed = state.sqlite->ListObjects(objects, skipped);
    if (!listed.IsSuccess()) {
        throw HostError("ProviderError",
                        JoinedMessage(listed.message, state.sqlite->LastError()));
    }

    ordered_json entries = ordered_json::array();
    for (const auto& object : objects) {
        ordered_json entry = ordered_json::object();
        entry["object_id"] = object.object_id.Value();
        entry["metadata"] = MetadataToJson(object.metadata);
        entries.push_back(std::move(entry));
    }

    ordered_json response = ordered_json::object();
    response["ok"] = true;
    response["status"] = "listed";
    response["technology"] = state.sqlite->TechnologyName();
    response["object_count"] = objects.size();
    response["skipped_count"] = skipped;
    response["objects"] = std::move(entries);
    Shutdown(state);
    return response;
}

ordered_json HandleCheck(const ordered_json& request) {    RejectUnknownKeys(request, {"command", "db_path"});
    OpenMemory state = OpenConfiguredMemory(request);
    std::vector<ak::memory::SQLiteMemoryRecord> records;
    const auto listed = state.sqlite->LoadAll(records);
    if (!listed.IsSuccess()) {
        throw HostError("ProviderError",
                        JoinedMessage(listed.message, state.sqlite->LastError()));
    }

    ordered_json response = ordered_json::object();
    response["ok"] = true;
    response["status"] = "ok";
    response["technology"] = state.sqlite->TechnologyName();
    response["object_count"] = records.size();
    Shutdown(state);
    return response;
}

ordered_json HandleRetain(const ordered_json& request) {
    RejectUnknownKeys(request,
                      {"command", "db_path", "entry_id", "domain_id",
                       "object_id", "domain_name", "domain_metadata",
                       "object_metadata", "content", "if_exists"});

    OpenMemory state = OpenConfiguredMemory(request);
    const MemoryEntryId entry_id = MakeMemoryEntryId(
        RequiredIdentity(request, "entry_id"));
    const MemoryDomainId domain_id = MakeMemoryDomainId(
        RequiredIdentity(request, "domain_id"));
    const MemoryObjectId object_id = MakeMemoryObjectId(
        RequiredIdentity(request, "object_id"));
    const std::string domain_name = RequiredString(request, "domain_name");
    const MemoryMetadata domain_metadata =
        ParseMetadata(request.value("domain_metadata", ordered_json::object()));
    const MemoryMetadata object_metadata =
        ParseMetadata(request.value("object_metadata", ordered_json::object()));
    const std::string content = RequiredString(request, "content");
    const std::string if_exists = OptionalString(request, "if_exists", "error");
    if (if_exists != "error" && if_exists != "idempotent") {
        throw HostError("InvalidRequest",
                        "if_exists must be 'error' or 'idempotent'");
    }

    // Domain-level identity policy: never overwrite a different
    // experience stored under the same identity.
    std::string existing_content;
    MemoryMetadata existing_metadata;
    const auto existing =
        state.sqlite->LoadObject(object_id, existing_content, existing_metadata);
    if (existing.IsSuccess()) {
        const bool same = existing_content == content &&
                          SameMetadata(existing_metadata, object_metadata);
        if (if_exists == "idempotent" && same) {
            ordered_json response = ordered_json::object();
            response["ok"] = true;
            response["status"] = "already_present";
            response["already_present"] = true;
            response["entry_id"] = entry_id.Value();
            response["domain_id"] = domain_id.Value();
            response["object_id"] = object_id.Value();
            response["technology"] = state.sqlite->TechnologyName();
            response["lifecycle"] = state.memory->GetLifecycleStateName();
            response["operational"] = state.memory->GetOperationalStateName();
            response["metadata"] = MetadataToJson(existing_metadata);
            Shutdown(state);
            return response;
        }
        throw HostError(
            "MemoryConflict",
            "object identity already exists with different content or metadata");
    }
    if (existing.status != ProviderStatus::kNotFound) {
        throw HostError("ProviderError",
                        JoinedMessage(existing.message, state.sqlite->LastError()));
    }

    CreateConfiguredDomain(state, domain_id, domain_name, domain_metadata);
    const auto retained = state.memory->Services().Retain(
        entry_id, domain_id,
        MemoryObject(object_id, content, object_metadata));
    if (!retained.IsSuccess()) {
        throw HostError(
            "MemoryServiceError",
            std::string("Retain failed: ") +
                (retained.message != nullptr ? retained.message : "unknown"));
    }

    ordered_json response = ordered_json::object();
    response["ok"] = true;
    response["status"] = "retained";
    response["already_present"] = false;
    response["entry_id"] = entry_id.Value();
    response["domain_id"] = domain_id.Value();
    response["object_id"] = object_id.Value();
    response["technology"] = state.sqlite->TechnologyName();
    response["lifecycle"] = state.memory->GetLifecycleStateName();
    response["operational"] = state.memory->GetOperationalStateName();
    response["content_bytes"] = content.size();
    response["metadata"] = MetadataToJson(object_metadata);
    response["entry_count"] = state.memory->Services().EntryCount();
    Shutdown(state);
    return response;
}

ordered_json HandleRetrieve(const ordered_json& request) {
    RejectUnknownKeys(request,
                      {"command", "db_path", "entry_id", "domain_id",
                       "object_id", "domain_name", "domain_metadata"});

    OpenMemory state = OpenConfiguredMemory(request);
    const MemoryEntryId entry_id = MakeMemoryEntryId(
        RequiredIdentity(request, "entry_id"));
    const MemoryDomainId domain_id = MakeMemoryDomainId(
        RequiredIdentity(request, "domain_id"));
    const MemoryObjectId object_id = MakeMemoryObjectId(
        RequiredIdentity(request, "object_id"));
    const std::string domain_name = RequiredString(request, "domain_name");
    const MemoryMetadata domain_metadata =
        ParseMetadata(request.value("domain_metadata", ordered_json::object()));

    CreateConfiguredDomain(state, domain_id, domain_name, domain_metadata);
    const auto restored = state.memory->Services().RestoreEntry(
        entry_id, domain_id, object_id);
    if (!restored.IsSuccess()) {
        if (restored.status == ak::memory::MemoryResultStatus::kInvalid) {
            throw HostError("MemoryNotFound",
                            restored.message != nullptr ? restored.message
                                                        : "not found");
        }
        throw HostError(
            "MemoryServiceError",
            std::string("RestoreEntry failed: ") +
                (restored.message != nullptr ? restored.message : "unknown"));
    }

    const auto retrieved = state.memory->Services().Retrieve(entry_id);
    if (!retrieved.IsSuccess()) {
        throw HostError(
            "MemoryServiceError",
            std::string("Retrieve failed: ") +
                (retrieved.message != nullptr ? retrieved.message : "unknown"));
    }
    const auto entry_metadata =
        state.memory->Services().GetEntryMetadata(entry_id);
    if (!entry_metadata.IsSuccess()) {
        throw HostError(
            "MemoryServiceError",
            std::string("GetEntryMetadata failed: ") +
                (entry_metadata.message != nullptr ? entry_metadata.message
                                                   : "unknown"));
    }

    std::vector<ak::memory::SQLiteMemoryRecord> records;
    const auto listed = state.sqlite->LoadAll(records);

    ordered_json response = ordered_json::object();
    response["ok"] = true;
    response["status"] = "retrieved";
    response["entry_id"] = entry_id.Value();
    response["domain_id"] = domain_id.Value();
    response["object_id"] = retrieved.value.GetId().Value();
    response["technology"] = state.sqlite->TechnologyName();
    response["lifecycle"] = state.memory->GetLifecycleStateName();
    response["operational"] = state.memory->GetOperationalStateName();
    response["content"] = retrieved.value.Content();
    response["metadata"] = MetadataToJson(retrieved.value.GetMetadata());
    response["entry_metadata"] = MetadataToJson(entry_metadata.value);
    response["metadata_matches_entry"] =
        SameMetadata(retrieved.value.GetMetadata(), entry_metadata.value);
    response["provider_object_count"] =
        listed.IsSuccess() ? records.size() : 0;
    Shutdown(state);
    return response;
}

ordered_json HandleRemoveObject(const ordered_json& request) {
    RejectUnknownKeys(request,
                      {"command", "db_path", "object_id"});
    OpenMemory state = OpenConfiguredMemory(request);
    const MemoryObjectId object_id = MakeMemoryObjectId(
        RequiredIdentity(request, "object_id"));
    const auto removed = state.sqlite->RemoveObject(object_id);
    if (removed.status == ProviderStatus::kNotFound) {
        throw HostError("MemoryNotFound", "object not present in provider");
    }
    if (!removed.IsSuccess()) {
        throw HostError("ProviderError",
                        JoinedMessage(removed.message, state.sqlite->LastError()));
    }

    ordered_json response = ordered_json::object();
    response["ok"] = true;
    response["status"] = "removed";
    response["object_id"] = object_id.Value();
    response["technology"] = state.sqlite->TechnologyName();
    Shutdown(state);
    return response;
}

ordered_json Handle(const ordered_json& request) {
    if (!request.is_object()) {
        throw HostError("InvalidRequest", "request must be a JSON object");
    }
    const std::string command = RequiredString(request, "command");
    if (command == "check") {
        return HandleCheck(request);
    }
    if (command == "list") {
        return HandleList(request);
    }
    if (command == "retain") {
        return HandleRetain(request);
    }
    if (command == "retrieve") {
        return HandleRetrieve(request);
    }
    if (command == "remove_object") {
        return HandleRemoveObject(request);
    }
    throw HostError("InvalidRequest", "unsupported command '" + command + "'");
}

}  // namespace

int main() {
    std::ios::sync_with_stdio(false);

    ordered_json response = ordered_json::object();
    std::string command;
    try {
        std::string input((std::istreambuf_iterator<char>(std::cin)),
                          std::istreambuf_iterator<char>());
        if (input.size() > kMaxRequestBytes) {
            throw HostError("InvalidRequest", "request exceeds the size limit");
        }
        const ordered_json request = ordered_json::parse(input);
        if (request.is_object() && request.contains("command") &&
            request.at("command").is_string()) {
            command = request.at("command").get<std::string>();
        }
        response = Handle(request);
    } catch (const HostError& error) {
        response["ok"] = false;
        response["status"] = "error";
        response["error"] = ordered_json{{"type", error.Type()},
                                          {"message", error.what()}};
    } catch (const std::exception& error) {
        response["ok"] = false;
        response["status"] = "error";
        response["error"] = ordered_json{{"type", "InternalError"},
                                          {"message", error.what()}};
    }

    if (!command.empty()) {
        response["command"] = command;
    }
    response["pid"] = HostPid();
    std::cout << response.dump() << '\n';
    std::cout.flush();
    return response.value("ok", false) ? 0 : 1;
}
