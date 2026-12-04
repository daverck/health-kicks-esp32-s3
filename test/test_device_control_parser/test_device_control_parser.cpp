#include <unity.h>
#include <functional>
#include <string>
#include <vector>
#include <stdint.h>

#define HEALTHKICKS_BLE_SERVER_MOCK
#include <Arduino.h>

uint32_t mockMillisValue = 0;
MockSerial Serial;

/**
 * Lightweight mock of HealthKicksBleServer exposing only the members accessed by DeviceControlParser.
 */
class HealthKicksBleServer {
public:
    bool _hitlEnabled = false;

    std::function<void(bool enabled, uint16_t thresholdSec, uint16_t cooldownSec)> _onInactivityConfig;
    std::function<void(bool enabled)> _onHitlConfig;
    std::function<void(float threshold)> _onFallConfidenceConfig;
    std::function<void(uint32_t cooldownMs)> _onFallCooldownConfig;
    std::function<void()> _onCalibration;
    std::function<void(const std::string& command)> _onStudioCommand;

    std::vector<std::string> notifications;
    int activityBoutsRequests = 0;
    std::vector<uint8_t> activityBoutAcks;

    void notifyStudioControl(const char* msg) {
        notifications.emplace_back(msg);
    }

    void sendActivityBoutsResponse() {
        activityBoutsRequests++;
    }

    void handleActivityBoutAck(uint8_t ackCount) {
        activityBoutAcks.push_back(ackCount);
    }
};

#include "device_control_parser.h"
#include "../../src/ble/device_control_parser.cpp"

static void sendText(HealthKicksBleServer& server, const char* text) {
    DeviceControlParser::parseAndExecute(
        &server,
        reinterpret_cast<const uint8_t*>(text),
        strlen(text)
    );
}

void setUp(void) {}
void tearDown(void) {}

void test_binary_activity_bout_opcodes(void) {
    HealthKicksBleServer server;

    const uint8_t reqCmd[1] = { CMD_REQ_ACTIVITY_BOUTS };
    DeviceControlParser::parseAndExecute(&server, reqCmd, sizeof(reqCmd));
    TEST_ASSERT_EQUAL_INT(1, server.activityBoutsRequests);

    const uint8_t ackCmd[2] = { CMD_ACK_ACTIVITY_BOUTS, 12 };
    DeviceControlParser::parseAndExecute(&server, ackCmd, sizeof(ackCmd));
    TEST_ASSERT_EQUAL_UINT32(1, server.activityBoutAcks.size());
    TEST_ASSERT_EQUAL_UINT8(12, server.activityBoutAcks[0]);
}

void test_set_inactivity_valid_and_invalid(void) {
    HealthKicksBleServer server;
    bool gotEnabled = false;
    uint16_t gotThresh = 0;
    uint16_t gotCool = 0;

    server._onInactivityConfig = [&](bool enabled, uint16_t thresh, uint16_t cool) {
        gotEnabled = enabled;
        gotThresh = thresh;
        gotCool = cool;
    };

    sendText(server, "  SET_INACTIVITY 1 1800 600 \r\n");
    TEST_ASSERT_TRUE(gotEnabled);
    TEST_ASSERT_EQUAL_UINT16(1800, gotThresh);
    TEST_ASSERT_EQUAL_UINT16(600, gotCool);
    TEST_ASSERT_EQUAL_STRING("INACTIVITY_CONFIG_OK", server.notifications.back().c_str());

    sendText(server, "SET_INACTIVITY 1");
    TEST_ASSERT_EQUAL_STRING("INACTIVITY_CONFIG_ERROR invalid_params", server.notifications.back().c_str());
}

void test_set_hitl_validation(void) {
    HealthKicksBleServer server;
    int callbackCount = 0;
    bool lastVal = false;
    server._onHitlConfig = [&](bool enabled) {
        callbackCount++;
        lastVal = enabled;
    };

    sendText(server, "SET_HITL 1");
    TEST_ASSERT_EQUAL_INT(1, callbackCount);
    TEST_ASSERT_TRUE(lastVal);
    TEST_ASSERT_TRUE(server._hitlEnabled);
    TEST_ASSERT_EQUAL_STRING("HITL_OK 1", server.notifications.back().c_str());

    sendText(server, "SET_HITL 2");
    TEST_ASSERT_EQUAL_INT(1, callbackCount);
    TEST_ASSERT_EQUAL_STRING("HITL_ERROR invalid_params", server.notifications.back().c_str());
}

void test_set_fall_confidence_and_cooldown_bounds(void) {
    HealthKicksBleServer server;
    float lastConf = 0.0f;
    uint32_t lastCool = 0;

    server._onFallConfidenceConfig = [&](float conf) { lastConf = conf; };
    server._onFallCooldownConfig = [&](uint32_t cool) { lastCool = cool; };

    sendText(server, "SET_FALL_CONFIDENCE 0.85");
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.85f, lastConf);
    TEST_ASSERT_EQUAL_STRING("FALL_CONFIDENCE_OK 0.85", server.notifications.back().c_str());

    sendText(server, "SET_FALL_CONFIDENCE 1.50");
    TEST_ASSERT_EQUAL_STRING("FALL_CONFIDENCE_ERROR out_of_range", server.notifications.back().c_str());

    sendText(server, "SET_FALL_COOLDOWN 3000");
    TEST_ASSERT_EQUAL_UINT32(3000, lastCool);
    TEST_ASSERT_EQUAL_STRING("FALL_COOLDOWN_OK 3000", server.notifications.back().c_str());

    sendText(server, "SET_FALL_COOLDOWN 100");
    TEST_ASSERT_EQUAL_STRING("FALL_COOLDOWN_ERROR out_of_range", server.notifications.back().c_str());
}

void test_calibration_and_studio_command_forwarding(void) {
    HealthKicksBleServer server;
    int calibCount = 0;
    std::string lastStudioCmd;

    server._onCalibration = [&]() { calibCount++; };
    server._onStudioCommand = [&](const std::string& cmd) { lastStudioCmd = cmd; };

    sendText(server, "  calibrate \n");
    TEST_ASSERT_EQUAL_INT(1, calibCount);

    sendText(server, "  START walk 15 session-42 \r\n");
    TEST_ASSERT_EQUAL_STRING("START walk 15 session-42", lastStudioCmd.c_str());

    // Whitespace-only payloads must be ignored
    lastStudioCmd.clear();
    sendText(server, "   \r\n\t ");
    TEST_ASSERT_TRUE(lastStudioCmd.empty());
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_binary_activity_bout_opcodes);
    RUN_TEST(test_set_inactivity_valid_and_invalid);
    RUN_TEST(test_set_hitl_validation);
    RUN_TEST(test_set_fall_confidence_and_cooldown_bounds);
    RUN_TEST(test_calibration_and_studio_command_forwarding);
    return UNITY_END();
}
