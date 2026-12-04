#include "ble_server.h"
#include "device_control_parser.h"
#include "activity_bout_tracker.h"
#include <vector>

// Unified NimBLE write callback forwarding raw payload bytes to a HealthKicksBleServer handler
class MemberWriteCallback : public NimBLECharacteristicCallbacks {
public:
    using WriteHandler = void (HealthKicksBleServer::*)(const uint8_t*, size_t);

    MemberWriteCallback(HealthKicksBleServer* parent, WriteHandler handler)
        : _parent(parent), _handler(handler) {}

    void onWrite(NimBLECharacteristic* pCharacteristic) override {
        std::string val = pCharacteristic->getValue();
        (_parent->*_handler)(reinterpret_cast<const uint8_t*>(val.data()), val.length());
    }

private:
    HealthKicksBleServer* _parent;
    WriteHandler _handler;
};

void HealthKicksBleServer::setupFootwearService() {
    // Create main Footwear service
    _pService = _pServer->createService(HEALTHKICKS_SERVICE_UUID);

    // Characteristic 1: Activity Detection (READ, NOTIFY - 7 bytes Big-Endian)
    _pCharActivity = _pService->createCharacteristic(
        CHAR_ACTIVITY_DETECTION_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );
    uint8_t defaultActivity[7] = {STATE_CODE_IDLE, 0, 0, 0, 0, 0, 0};
    _pCharActivity->setValue(defaultActivity, sizeof(defaultActivity));

    // Characteristic 2: Haptic Command (WRITE, WRITE_NR - 4 or 6 bytes Big-Endian)
    _pCharHaptic = _pService->createCharacteristic(
        CHAR_HAPTIC_COMMAND_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    _pCharHaptic->setCallbacks(new MemberWriteCallback(this, &HealthKicksBleServer::handleHapticWrite));

    // Characteristic 3: Studio Control (WRITE, NOTIFY - ASCII UTF-8)
    _pCharStudioControl = _pService->createCharacteristic(
        CHAR_STUDIO_CONTROL_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY
    );
    _pCharStudioControl->setCallbacks(new MemberWriteCallback(this, &HealthKicksBleServer::handleStudioControlWrite));

    // Characteristic 4: Studio Data Burst (NOTIFY - MTU Packets)
    _pCharStudioBurst = _pService->createCharacteristic(
        CHAR_STUDIO_DATA_BURST_UUID,
        NIMBLE_PROPERTY::NOTIFY
    );

    // Characteristic 5: Step Counter / Pedometer (READ, NOTIFY - 13 bytes Big-Endian)
    _pCharStepCounter = _pService->createCharacteristic(
        CHAR_STEP_COUNTER_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );
    StepCounterPayload defaultSteps = {0, 0, 0, 0, 0, 0};
    _pCharStepCounter->setValue(reinterpret_cast<const uint8_t*>(&defaultSteps), sizeof(defaultSteps));

    // Start primary Footwear service
    _pService->start();
    log_i("NimBLE server configured with Footwear service: %s", HEALTHKICKS_SERVICE_UUID);
}

void HealthKicksBleServer::setupOtaService() {
    // Create OTA Firmware Update Service (0010)
    _pOtaService = _pServer->createService(HEALTHKICKS_OTA_SERVICE_UUID);

    // OTA Characteristic 1: OTA Control (WRITE, NOTIFY - 0011)
    _pCharOtaControl = _pOtaService->createCharacteristic(
        CHAR_OTA_CONTROL_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY
    );
    _pCharOtaControl->setCallbacks(new MemberWriteCallback(this, &HealthKicksBleServer::handleOtaControlWrite));

    // OTA Characteristic 2: OTA Data (WRITE, WRITE_NR - 0012)
    _pCharOtaData = _pOtaService->createCharacteristic(
        CHAR_OTA_DATA_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    _pCharOtaData->setCallbacks(new MemberWriteCallback(this, &HealthKicksBleServer::handleOtaDataWrite));

    // Start OTA service
    _pOtaService->start();
    log_i("NimBLE server configured with OTA service: %s", HEALTHKICKS_OTA_SERVICE_UUID);

    // Initialize OtaBleService logic
    _otaService.begin([this](const uint8_t* data, size_t len) {
        this->notifyOtaControl(data, len);
    });
    _otaService.setStateChangeCallback([this](bool active) {
        if (active) {
            requestFastBurstConnectionParams();
        } else {
            requestNominalConnectionParams();
        }
        if (_onOtaStateChange) {
            _onOtaStateChange(active);
        }
    });
}

void HealthKicksBleServer::setupDeviceInformationService() {
    // Create standard Bluetooth SIG Device Information Service (0x180A)
    NimBLEService* pDisService = _pServer->createService(NimBLEUUID((uint16_t)0x180A));
    if (pDisService != nullptr) {
        // Firmware Revision String (0x2A26)
        NimBLECharacteristic* pCharFwRev = pDisService->createCharacteristic(
            NimBLEUUID((uint16_t)0x2A26),
            NIMBLE_PROPERTY::READ
        );
        if (pCharFwRev != nullptr) {
            pCharFwRev->setValue(FIRMWARE_VERSION);
        }

        // Software Revision String (0x2A28) - Build Date / Timestamp
        NimBLECharacteristic* pCharSwRev = pDisService->createCharacteristic(
            NimBLEUUID((uint16_t)0x2A28),
            NIMBLE_PROPERTY::READ
        );
        if (pCharSwRev != nullptr) {
            pCharSwRev->setValue(FIRMWARE_BUILD_DATE);
        }

        pDisService->start();
        log_i("NimBLE server configured with Device Information service: 0x180A");
    }
}

void HealthKicksBleServer::handleHapticWrite(const uint8_t* data, size_t length) {
    if (!ensureWriteAuthorized()) return;
    _lastActivityTime = millis();

    Serial.printf("[BLE] Raw haptic command received (len %u): ", (unsigned int)length);
    for (size_t i = 0; i < length; i++) {
        Serial.printf("%02X ", data[i]);
    }
    Serial.println();

    // Characteristic 0003 is strictly reserved for direct haptic commands (4 bytes: pattern, intensity, duration_ms)
    if (length >= 4) {
        uint8_t pattern = data[0];
        uint8_t intensity = data[1];
        uint16_t duration_ms = ((uint16_t)data[2] << 8) | (uint16_t)data[3];
        if (duration_ms == 0) duration_ms = 400; // Safety fallback

        Serial.printf("[BLE] Haptic command received: Pattern=%u, Intensity=%u/255, Duration=%u ms\n",
                      pattern, intensity, duration_ms);

        if (_onHaptic) {
            _onHaptic(pattern, intensity, duration_ms);
        } else {
            Serial.println("[BLE] WARNING: No haptic callback assigned (_onHaptic is null)!");
        }
    } else {
        Serial.printf("[BLE] Invalid haptic command (len %u < 4)\n", (unsigned int)length);
    }
}

void HealthKicksBleServer::handleStudioControlWrite(const uint8_t* data, size_t length) {
    if (!ensureWriteAuthorized()) return;
    _lastActivityTime = millis();
    DeviceControlParser::parseAndExecute(this, data, length);
}

void HealthKicksBleServer::handleOtaControlWrite(const uint8_t* data, size_t length) {
    if (!ensureWriteAuthorized()) return;
    _lastActivityTime = millis();
    _otaService.handleControlWrite(data, length);
}

void HealthKicksBleServer::handleOtaDataWrite(const uint8_t* data, size_t length) {
    if (!ensureWriteAuthorized()) return;
    _lastActivityTime = millis();
    _otaService.handleDataWrite(data, length);
}

void HealthKicksBleServer::notifyActivity(uint8_t stateCode, uint8_t confidence, uint32_t timestampSec, uint8_t flags) {
    if (!_deviceConnected || !_pCharActivity) return;

    uint8_t payload[7];
    payload[0] = stateCode;
    payload[1] = confidence;
    payload[2] = (timestampSec >> 24) & 0xFF;
    payload[3] = (timestampSec >> 16) & 0xFF;
    payload[4] = (timestampSec >> 8) & 0xFF;
    payload[5] = timestampSec & 0xFF;
    payload[6] = flags;

    _pCharActivity->setValue(payload, sizeof(payload));
    _pCharActivity->notify();
}

void HealthKicksBleServer::notifyStepCounter(const StepCounterPayload& payload) {
    if (!_deviceConnected || !_pCharStepCounter) return;

    _pCharStepCounter->setValue(reinterpret_cast<const uint8_t*>(&payload), sizeof(payload));
    _pCharStepCounter->notify();
}

void HealthKicksBleServer::notifyStudioControl(const std::string& message) {
    if (!_deviceConnected || !_pCharStudioControl) return;

    _pCharStudioControl->setValue(reinterpret_cast<const uint8_t*>(message.data()), message.length());
    _pCharStudioControl->notify();
    Serial.printf("[BLE] Studio Control notification sent: \"%s\"\n", message.c_str());
}

void HealthKicksBleServer::notifyStudioControl(const String& message) {
    notifyStudioControl(std::string(message.c_str()));
}

void HealthKicksBleServer::notifyStudioControl(const char* message) {
    if (!message) return;
    notifyStudioControl(std::string(message));
}

void HealthKicksBleServer::notifyStudioControl(const uint8_t* data, size_t length) {
    if (!_deviceConnected || !_pCharStudioControl || !data || length == 0) return;
    _pCharStudioControl->setValue(data, length);
    _pCharStudioControl->notify();
}

void HealthKicksBleServer::sendActivityBoutsResponse() {
    if (!_deviceConnected || !_pCharStudioControl) return;

    if (_boutTracker) {
        _boutTracker->flushActiveBout(millis());
    }

    std::vector<ActivityBout> bouts;
    if (_boutTracker) {
        _boutTracker->getBouts(25, bouts);
    }

    uint8_t count = (uint8_t)bouts.size();
    uint32_t sessionUptimeSec = (uint32_t)(millis() / 1000);

    size_t packetLen = 6 + (count * sizeof(ActivityBout));
    std::vector<uint8_t> packet(packetLen);

    packet[0] = RESP_ACTIVITY_BOUTS;
    packet[1] = count;
    packet[2] = (uint8_t)((sessionUptimeSec >> 24) & 0xFF);
    packet[3] = (uint8_t)((sessionUptimeSec >> 16) & 0xFF);
    packet[4] = (uint8_t)((sessionUptimeSec >> 8) & 0xFF);
    packet[5] = (uint8_t)(sessionUptimeSec & 0xFF);

    if (count > 0) {
        memcpy(&packet[6], bouts.data(), count * sizeof(ActivityBout));
    }

    notifyStudioControl(packet.data(), packet.size());
    Serial.printf("[BLE] RESP_ACTIVITY_BOUTS sent: %u bouts, uptime=%u s\n", count, sessionUptimeSec);
}

void HealthKicksBleServer::handleActivityBoutAck(uint8_t ackCount) {
    if (!_boutTracker) return;
    _boutTracker->acknowledgeCount(ackCount);
    Serial.printf("[BLE] ACK_ACTIVITY_BOUTS received: acked=%u, remaining=%u\n",
                  ackCount, (unsigned int)_boutTracker->getBoutCount());

    if (_boutTracker->getBoutCount() > 0) {
        sendActivityBoutsResponse();
    }
}

bool HealthKicksBleServer::sendBurstPacket(const uint8_t* data, size_t length) {
    if (!_deviceConnected || !_pCharStudioBurst) return false;

    _pCharStudioBurst->setValue(data, length);
    _pCharStudioBurst->notify();
    return true;
}

void HealthKicksBleServer::notifyOtaControl(const uint8_t* data, size_t length) {
    if (!_deviceConnected || !_pCharOtaControl) return;

    _pCharOtaControl->setValue(data, length);
    _pCharOtaControl->notify();
}
