// ============================================================
// agent_intent_version.hpp - versioned AgentIntent recognition
// ============================================================
// CAP-16-02-03-02A-03C-02 (Task B).
//
// This header is the Host-side, fail-closed recognizer for the two
// AgentIntent versions accepted by the VLN-AVP kernel_host:
//
//   * v1 - the frozen four-key payload
//          {contract_version,intent_id,action,target}. Its original
//          behavior is preserved exactly; this header performs no
//          field validation for v1 because the capability invoker's
//          defensive subset remains authoritative.
//
//   * v2 - the same intent fields plus a complete
//          ``experimental_authorization`` envelope:
//          {schema_version,experiment_id,schedule_schema_version,
//           schedule_digest,binding_digest}.
//
// The recognizer never rewrites the payload. It returns the version
// and the parsed envelope only, so callers keep signing the exact
// UTF-8 payload string they received.
// ============================================================

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

namespace vln::host {

using ordered_json = nlohmann::ordered_json;

inline constexpr const char* kAgentIntentV1 = "1";
inline constexpr const char* kAgentIntentV2 = "2";
inline constexpr const char* kExperimentalAuthorizationField =
    "experimental_authorization";
inline constexpr const char* kExperimentalAuthorizationSchemaVersion = "1";
inline constexpr std::size_t kMaxIntentIdCodePoints = 128;
inline constexpr std::size_t kDigestHexChars = 64;

enum class AgentIntentVersion : std::uint8_t {
    kV1 = 1,
    kV2 = 2,
};

struct ExperimentalAuthorization {
    std::string schema_version;
    std::string experiment_id;
    std::string schedule_schema_version;
    std::string schedule_digest;
    std::string binding_digest;
};

struct AgentIntentEnvelope {
    AgentIntentVersion version = AgentIntentVersion::kV1;
    bool authorization_required = false;
    ExperimentalAuthorization authorization;
};

// ---- UTF-8 helpers (mirror kernel_host.cpp's non-blank rule) -------------

inline std::uint32_t NextCodePoint(const std::string& text,
                                   std::size_t& index) noexcept {
    const auto c0 = static_cast<unsigned char>(text[index]);
    if (c0 < 0x80u) {
        ++index;
        return c0;
    }
    std::size_t extra = 0;
    std::uint32_t cp = 0;
    if ((c0 & 0xE0u) == 0xC0u) {
        extra = 1;
        cp = static_cast<std::uint32_t>(c0 & 0x1Fu);
    } else if ((c0 & 0xF0u) == 0xE0u) {
        extra = 2;
        cp = static_cast<std::uint32_t>(c0 & 0x0Fu);
    } else {
        extra = 3;
        cp = static_cast<std::uint32_t>(c0 & 0x07u);
    }
    for (std::size_t i = 0; i < extra; ++i) {
        if (index + 1 >= text.size()) {
            break;
        }
        ++index;
        cp = (cp << 6) | (static_cast<unsigned char>(text[index]) & 0x3Fu);
    }
    ++index;
    return cp;
}

inline bool IsUnicodeSpace(std::uint32_t cp) noexcept {
    if (cp == 0x20u || (cp >= 0x09u && cp <= 0x0Du) ||
        (cp >= 0x1Cu && cp <= 0x1Fu)) {
        return true;
    }
    if (cp == 0x85u || cp == 0xA0u || cp == 0x1680u) {
        return true;
    }
    if (cp >= 0x2000u && cp <= 0x200Au) {
        return true;
    }
    if (cp == 0x2028u || cp == 0x2029u || cp == 0x202Fu || cp == 0x205Fu) {
        return true;
    }
    return cp == 0x3000u;
}

inline bool IsNonBlank(const std::string& text) noexcept {
    std::size_t i = 0;
    while (i < text.size()) {
        if (!IsUnicodeSpace(NextCodePoint(text, i))) {
            return true;
        }
    }
    return false;
}

inline std::size_t CountCodePoints(const std::string& text) noexcept {
    std::size_t count = 0;
    std::size_t i = 0;
    while (i < text.size()) {
        (void)NextCodePoint(text, i);
        ++count;
    }
    return count;
}

// ---- Structural helpers --------------------------------------------------

inline bool HasExactKeys(const ordered_json& obj,
                         std::initializer_list<const char*> keys) {
    if (!obj.is_object() || obj.size() != keys.size()) {
        return false;
    }
    for (const char* key : keys) {
        if (obj.find(key) == obj.end()) {
            return false;
        }
    }
    return true;
}

inline bool IsFiniteJsonNumber(const ordered_json& value) {
    if (value.is_number_float()) {
        return std::isfinite(value.get<double>());
    }
    return value.is_number_integer();
}

inline bool IsHexDigest(const std::string& value) {
    if (value.size() != kDigestHexChars) {
        return false;
    }
    for (const char c : value) {
        const bool digit = c >= '0' && c <= '9';
        const bool lower = c >= 'a' && c <= 'f';
        const bool upper = c >= 'A' && c <= 'F';
        if (!digit && !lower && !upper) {
            return false;
        }
    }
    return true;
}

// Detects duplicate object keys, which nlohmann's DOM parser otherwise
// silently collapses (last value wins). The payload is small and already
// bounded by the IPC envelope, so a second SAX pass is acceptable.
class DuplicateKeyDetector : public nlohmann::json_sax<ordered_json> {
public:
    bool null() override { return true; }
    bool boolean(bool) override { return true; }
    bool number_integer(number_integer_t) override { return true; }
    bool number_unsigned(number_unsigned_t) override { return true; }
    bool number_float(number_float_t, const string_t&) override { return true; }
    bool string(string_t&) override { return true; }
    bool binary(binary_t&) override { return true; }

    bool start_object(std::size_t) override {
        contexts_.push_back(true);
        object_keys_.emplace_back();
        return true;
    }

    bool key(string_t& value) override {
        if (!contexts_.empty() && contexts_.back()) {
            auto& keys = object_keys_.back();
            if (!keys.insert(value).second) {
                duplicate_ = true;
            }
        }
        return true;
    }

    bool end_object() override {
        if (!object_keys_.empty()) {
            object_keys_.pop_back();
        }
        if (!contexts_.empty()) {
            contexts_.pop_back();
        }
        return true;
    }

    bool start_array(std::size_t) override {
        contexts_.push_back(false);
        return true;
    }

    bool end_array() override {
        if (!contexts_.empty()) {
            contexts_.pop_back();
        }
        return true;
    }

    bool parse_error(std::size_t, const std::string&,
                     const nlohmann::detail::exception&) override {
        return false;
    }

    [[nodiscard]] bool HasDuplicate() const noexcept { return duplicate_; }

private:
    std::vector<bool> contexts_;
    std::vector<std::unordered_set<std::string>> object_keys_;
    bool duplicate_ = false;
};

inline bool HasDuplicateJsonKeys(const std::string& text) {
    DuplicateKeyDetector detector;
    if (!ordered_json::sax_parse(text, &detector)) {
        // Malformed JSON is reported by the ordinary parse path.
        return false;
    }
    return detector.HasDuplicate();
}

// ---- Intent field validation --------------------------------------------

inline bool ValidateIntentFields(const ordered_json& intent,
                                 AgentIntentVersion version,
                                 std::string& error) {
    if (version == AgentIntentVersion::kV1) {
        if (!HasExactKeys(intent, {"contract_version", "intent_id", "action",
                                   "target"})) {
            error = "parking.move: unexpected top-level field set";
            return false;
        }
    } else {
        if (!HasExactKeys(intent,
                          {"contract_version", "intent_id", "action", "target",
                           kExperimentalAuthorizationField})) {
            error = "parking.move: unexpected v2 top-level field set";
            return false;
        }
    }

    const ordered_json& contract = intent.at("contract_version");
    const char* expected =
        version == AgentIntentVersion::kV1 ? kAgentIntentV1 : kAgentIntentV2;
    if (!contract.is_string() || contract.get<std::string>() != expected) {
        error = "parking.move: unsupported contract_version";
        return false;
    }

    const ordered_json& action = intent.at("action");
    if (!action.is_string() ||
        action.get<std::string>() != "parking.move") {
        error = "parking.move: unsupported action";
        return false;
    }

    const ordered_json& intent_id = intent.at("intent_id");
    if (!intent_id.is_string()) {
        error = "parking.move: intent_id must be a string";
        return false;
    }
    const std::string intent_id_value = intent_id.get<std::string>();
    if (!IsNonBlank(intent_id_value)) {
        error = "parking.move: intent_id must be non-blank";
        return false;
    }
    if (CountCodePoints(intent_id_value) > kMaxIntentIdCodePoints) {
        error = "parking.move: intent_id exceeds 128 characters";
        return false;
    }

    const ordered_json& target = intent.at("target");
    if (!HasExactKeys(target, {"x", "y", "heading"})) {
        error = "parking.move: unexpected target field set";
        return false;
    }
    for (const char* key : {"x", "y", "heading"}) {
        if (!IsFiniteJsonNumber(target.at(key))) {
            error = std::string("parking.move: ") + key +
                    " must be a finite number";
            return false;
        }
    }
    return true;
}

inline bool ValidateExperimentalAuthorization(
    const ordered_json& envelope,
    ExperimentalAuthorization& out,
    std::string& error) {
    if (!envelope.is_object()) {
        error =
            "parking.move: experimental_authorization must be an object";
        return false;
    }
    if (!HasExactKeys(envelope,
                      {"schema_version", "experiment_id",
                       "schedule_schema_version", "schedule_digest",
                       "binding_digest"})) {
        error =
            "parking.move: experimental_authorization has an unexpected "
            "field set";
        return false;
    }

    const auto read_string = [&](const char* key, std::string& value) -> bool {
        const auto it = envelope.find(key);
        if (it == envelope.end() || !it->is_string()) {
            error = std::string("parking.move: experimental_authorization.") +
                    key + " must be a string";
            return false;
        }
        value = it->get<std::string>();
        if (!IsNonBlank(value)) {
            error = std::string("parking.move: experimental_authorization.") +
                    key + " must be non-blank";
            return false;
        }
        return true;
    };

    if (!read_string("schema_version", out.schema_version) ||
        !read_string("experiment_id", out.experiment_id) ||
        !read_string("schedule_schema_version", out.schedule_schema_version) ||
        !read_string("schedule_digest", out.schedule_digest) ||
        !read_string("binding_digest", out.binding_digest)) {
        return false;
    }

    if (out.schema_version != kExperimentalAuthorizationSchemaVersion) {
        error =
            "parking.move: unsupported experimental_authorization "
            "schema_version";
        return false;
    }
    if (CountCodePoints(out.experiment_id) > kMaxIntentIdCodePoints) {
        error =
            "parking.move: experimental_authorization.experiment_id exceeds "
            "128 characters";
        return false;
    }
    if (CountCodePoints(out.schedule_schema_version) > 128) {
        error =
            "parking.move: experimental_authorization.schedule_schema_version "
            "exceeds 128 characters";
        return false;
    }
    if (!IsHexDigest(out.schedule_digest)) {
        error =
            "parking.move: experimental_authorization.schedule_digest must be "
            "a 64-character hex digest";
        return false;
    }
    if (!IsHexDigest(out.binding_digest)) {
        error =
            "parking.move: experimental_authorization.binding_digest must be "
            "a 64-character hex digest";
        return false;
    }
    return true;
}

// ---- Public recognizer ---------------------------------------------------

// Recognizes the payload version. Only ``parking.move`` carries an
// AgentIntent; every other capability is left on the unchanged v1 path.
//
// Returns false only when a parking.move payload claims v2 (or otherwise
// looks like an experimental request) and is structurally invalid. A v1
// payload is never re-validated here: the existing invoker remains
// authoritative, so v1 failure semantics are unchanged.
inline bool ParseAgentIntentEnvelope(const std::string& capability_id,
                                     const std::string& payload,
                                     AgentIntentEnvelope& out,
                                     std::string& error) {
    out = AgentIntentEnvelope{};
    if (capability_id != "parking.move") {
        return true;
    }

    if (HasDuplicateJsonKeys(payload)) {
        error = "parking.move: duplicate JSON keys are not allowed";
        return false;
    }

    ordered_json intent;
    try {
        intent = ordered_json::parse(payload);
    } catch (const ordered_json::exception&) {
        // The invoker's existing S1 check reports malformed JSON with the
        // original capability-invocation-failed semantics.
        return true;
    }
    if (!intent.is_object()) {
        return true;
    }

    const auto version_it = intent.find("contract_version");
    const auto envelope_it = intent.find(kExperimentalAuthorizationField);

    if (version_it == intent.end()) {
        if (envelope_it != intent.end()) {
            error =
                "parking.move: experimental_authorization requires "
                "contract_version 2";
            return false;
        }
        return true;
    }

    if (!version_it->is_string()) {
        // A non-string contract_version is an invalid v1 field. The original
        // invoker check remains authoritative so the v1 failure semantics are
        // unchanged. An envelope hidden behind a non-string version is still
        // rejected as an experimental request.
        if (envelope_it != intent.end()) {
            error =
                "parking.move: experimental_authorization requires "
                "contract_version 2";
            return false;
        }
        return true;
    }
    const std::string version = version_it->get<std::string>();

    if (version == kAgentIntentV1) {
        if (envelope_it != intent.end()) {
            error =
                "parking.move: contract_version 1 must not carry an "
                "experimental_authorization envelope";
            return false;
        }
        return true;
    }

    if (version != kAgentIntentV2) {
        error = "parking.move: unsupported contract_version";
        return false;
    }

    if (envelope_it == intent.end()) {
        error =
            "parking.move: contract_version 2 requires an "
            "experimental_authorization envelope";
        return false;
    }
    if (!ValidateIntentFields(intent, AgentIntentVersion::kV2, error)) {
        return false;
    }
    ExperimentalAuthorization authorization;
    if (!ValidateExperimentalAuthorization(*envelope_it, authorization,
                                           error)) {
        return false;
    }

    out.version = AgentIntentVersion::kV2;
    out.authorization_required = true;
    out.authorization = std::move(authorization);
    return true;
}

}  // namespace vln::host
