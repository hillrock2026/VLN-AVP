// ============================================================
// agent_intent_version_test.cpp - offline AgentIntent v1/v2 recognition
// ============================================================
// CAP-16-02-03-02A-03C-02 (Task F). No Kernel, CARLA, session, permit
// or motion is involved. These tests exercise only the pure payload
// recognizer used by the kernel_host request path.
// ============================================================

#include <cstdlib>
#include <iostream>
#include <string>

#include "agent_intent_version.hpp"

namespace {

int g_failures = 0;

void Check(bool condition, const char* expression, const char* test,
           int line) {
    if (!condition) {
        std::cerr << "FAIL " << test << " line " << line << ": "
                  << expression << '\n';
        ++g_failures;
    }
}

#define CHECK(expr) Check((expr), #expr, __func__, __LINE__)

std::string ValidV2Payload() {
    return R"({"contract_version":"2","intent_id":"intent-v2","action":"parking.move",)"
           R"("target":{"x":1.5,"y":-2.25,"heading":0.5},)"
           R"("experimental_authorization":{)"
           R"("schema_version":"1","experiment_id":"exp-1",)"
           R"("schedule_schema_version":"1",)"
           R"("schedule_digest":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",)"
           R"("binding_digest":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"}})";
}

std::string V1Payload() {
    return R"({"contract_version":"1","intent_id":"intent-v1",)"
           R"("action":"parking.move","target":{"x":1.0,"y":2.0,"heading":0.5}})";
}

struct Recognized {
    vln::host::AgentIntentEnvelope envelope;
    std::string error;
    bool ok = false;
};

Recognized Recognize(const std::string& payload,
                     const std::string& capability = "parking.move") {
    Recognized result;
    result.ok = vln::host::ParseAgentIntentEnvelope(
        capability, payload, result.envelope, result.error);
    return result;
}

void TestV1StaysV1() {
    const Recognized result = Recognize(V1Payload());
    CHECK(result.ok);
    CHECK(result.envelope.version == vln::host::AgentIntentVersion::kV1);
    CHECK(!result.envelope.authorization_required);
    CHECK(result.error.empty());
}

void TestV2ValidEnvelope() {
    const Recognized result = Recognize(ValidV2Payload());
    CHECK(result.ok);
    CHECK(result.envelope.version == vln::host::AgentIntentVersion::kV2);
    CHECK(result.envelope.authorization_required);
    CHECK(result.envelope.authorization.schema_version == "1");
    CHECK(result.envelope.authorization.experiment_id == "exp-1");
    CHECK(result.envelope.authorization.schedule_schema_version == "1");
    CHECK(result.envelope.authorization.schedule_digest.size() == 64);
    CHECK(result.envelope.authorization.binding_digest.size() == 64);
}

void TestNonParkingCapabilityUnchanged() {
    const Recognized result = Recognize("hello", "test.echo");
    CHECK(result.ok);
    CHECK(result.envelope.version == vln::host::AgentIntentVersion::kV1);
    CHECK(!result.envelope.authorization_required);
}

void TestV2RequiresEnvelope() {
    const std::string payload =
        R"({"contract_version":"2","intent_id":"i","action":"parking.move",)"
        R"("target":{"x":1.0,"y":2.0,"heading":0.5}})";
    const Recognized result = Recognize(payload);
    CHECK(!result.ok);
    CHECK(result.error.find("requires an experimental_authorization") !=
          std::string::npos);
}

void TestEachEnvelopeFieldIsRequired() {
    for (const char* field : {"schema_version", "experiment_id",
                              "schedule_schema_version", "schedule_digest",
                              "binding_digest"}) {
        nlohmann::ordered_json payload =
            nlohmann::ordered_json::parse(ValidV2Payload());
        payload["experimental_authorization"].erase(field);
        const Recognized result = Recognize(payload.dump());
        CHECK(!result.ok);
        CHECK(result.error.find("experimental_authorization") !=
              std::string::npos);
    }
}

void TestUnsupportedSchemaVersion() {
    nlohmann::ordered_json payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    payload["experimental_authorization"]["schema_version"] = "2";
    const Recognized result = Recognize(payload.dump());
    CHECK(!result.ok);
    CHECK(result.error.find("unsupported experimental_authorization") !=
          std::string::npos);
}

void TestUnknownEnvelopeField() {
    nlohmann::ordered_json payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    payload["experimental_authorization"]["extra"] = "x";
    const Recognized result = Recognize(payload.dump());
    CHECK(!result.ok);
    CHECK(result.error.find("unexpected field set") != std::string::npos);
}

void TestDuplicateField() {
    const std::string payload =
        R"({"contract_version":"2","contract_version":"2","intent_id":"i",)"
        R"("action":"parking.move","target":{"x":1.0,"y":2.0,"heading":0.5},)"
        R"("experimental_authorization":{)"
        R"("schema_version":"1","experiment_id":"e","schedule_schema_version":"1",)"
        R"("schedule_digest":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",)"
        R"("binding_digest":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"}})";
    const Recognized result = Recognize(payload);
    CHECK(!result.ok);
    CHECK(result.error.find("duplicate") != std::string::npos);
}

void TestDuplicateEnvelopeField() {
    const std::string payload =
        R"({"contract_version":"2","intent_id":"i","action":"parking.move",)"
        R"("target":{"x":1.0,"y":2.0,"heading":0.5},)"
        R"("experimental_authorization":{)"
        R"("schema_version":"1","schema_version":"1","experiment_id":"e",)"
        R"("schedule_schema_version":"1",)"
        R"("schedule_digest":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",)"
        R"("binding_digest":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"}})";
    const Recognized result = Recognize(payload);
    CHECK(!result.ok);
    CHECK(result.error.find("duplicate") != std::string::npos);
}

void TestEmptyExperimentId() {
    nlohmann::ordered_json payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    payload["experimental_authorization"]["experiment_id"] = "   ";
    const Recognized result = Recognize(payload.dump());
    CHECK(!result.ok);
    CHECK(result.error.find("experiment_id") != std::string::npos);
}

void TestMissingDigestIsRejected() {
    for (const char* field : {"schedule_digest", "binding_digest"}) {
        nlohmann::ordered_json payload =
            nlohmann::ordered_json::parse(ValidV2Payload());
        payload["experimental_authorization"].erase(field);
        const Recognized result = Recognize(payload.dump());
        CHECK(!result.ok);
    }
}

void TestV2CannotDowngrade() {
    // contract_version 1 with an experimental envelope is rejected rather
    // than silently ignored as v1.
    nlohmann::ordered_json payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    payload["contract_version"] = "1";
    const Recognized result = Recognize(payload.dump());
    CHECK(!result.ok);
    CHECK(result.error.find("must not carry") != std::string::npos);
}

void TestEnvelopeWithoutVersionIsRejected() {
    nlohmann::ordered_json payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    payload.erase("contract_version");
    const Recognized result = Recognize(payload.dump());
    CHECK(!result.ok);
    CHECK(result.error.find("requires") != std::string::npos);
}

void TestExperimentFieldsCannotHideInTargetOrIntentId() {
    nlohmann::ordered_json target_payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    target_payload["target"]["experiment_id"] = "exp-2";
    CHECK(!Recognize(target_payload.dump()).ok);

    nlohmann::ordered_json intent_payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    intent_payload["intent_id"] = "intent-with-experimental_authorization";
    // A string intent_id is not an envelope, but the payload still has the
    // real envelope in its proper place and remains valid.
    CHECK(Recognize(intent_payload.dump()).ok);
}

void TestMalformedJsonKeepsV1Path() {
    // Malformed JSON cannot be recognized as v2; the invoker keeps its
    // existing capability-invocation-failed semantics.
    const Recognized result = Recognize("{not json");
    CHECK(result.ok);
    CHECK(result.envelope.version == vln::host::AgentIntentVersion::kV1);
}

void TestEnvelopeFieldTypeStrictness() {
    nlohmann::ordered_json payload =
        nlohmann::ordered_json::parse(ValidV2Payload());
    payload["experimental_authorization"]["experiment_id"] = 7;
    CHECK(!Recognize(payload.dump()).ok);

    payload = nlohmann::ordered_json::parse(ValidV2Payload());
    payload["experimental_authorization"]["schedule_digest"] = "abc";
    CHECK(!Recognize(payload.dump()).ok);
}

}  // namespace

int main() {
    TestV1StaysV1();
    TestV2ValidEnvelope();
    TestNonParkingCapabilityUnchanged();
    TestV2RequiresEnvelope();
    TestEachEnvelopeFieldIsRequired();
    TestUnsupportedSchemaVersion();
    TestUnknownEnvelopeField();
    TestDuplicateField();
    TestDuplicateEnvelopeField();
    TestEmptyExperimentId();
    TestMissingDigestIsRejected();
    TestV2CannotDowngrade();
    TestEnvelopeWithoutVersionIsRejected();
    TestExperimentFieldsCannotHideInTargetOrIntentId();
    TestMalformedJsonKeepsV1Path();
    TestEnvelopeFieldTypeStrictness();

    if (g_failures != 0) {
        std::cerr << g_failures << " check(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "agent_intent_version_test: OK\n";
    return EXIT_SUCCESS;
}
