#include "ble_server.h"

volatile bool g_need_restart_advertising = false;

// NimBLE callbacks for server connection, MTU negotiation, and LESC authentication lifecycle
class ServerCallbacks : public NimBLEServerCallbacks {
public:
    explicit ServerCallbacks(HealthKicksBleServer* parent) : _parent(parent) {}

    void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        Serial.printf("[BLE] Client connected (conn_handle: %d). Negotiating MTU...\n", desc->conn_handle);
        _parent->onConnect(pServer, desc);
    }

    void onDisconnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        Serial.println("[BLE] Client disconnected. Signalling advertising restart...");
        _parent->onDisconnect(pServer);
        g_need_restart_advertising = true;
    }

    void onDisconnect(NimBLEServer* pServer) override {
        Serial.println("[BLE] Client disconnected. Signalling advertising restart...");
        _parent->onDisconnect(pServer);
        g_need_restart_advertising = true;
    }

    void onMTUChange(uint16_t MTU, ble_gap_conn_desc* desc) override {
        _parent->onMtuChange(MTU, desc);
    }

    void onAuthenticationComplete(ble_gap_conn_desc* desc) override {
        if (desc->sec_state.encrypted) {
            _parent->setLinkEncrypted(true);
            _parent->setPeerAuthorized(true);
            Serial.printf("[BLE-SEC] Link encrypted & authenticated (Bonded: %d, LESC: %d).\n",
                          desc->sec_state.bonded, desc->sec_state.authenticated);
        } else {
            _parent->setLinkEncrypted(false);
            _parent->setPeerAuthorized(false);
            if (!_parent->isPairingWindowActive()) {
                Serial.println("[BLE-SEC] Authentication failed without encryption while pairing window is CLOSED. Disconnecting unauthorized peer.");
                if (_parent->getServer()) {
                    _parent->getServer()->disconnect(desc->conn_handle);
                }
            } else {
                Serial.println("[BLE-SEC] Pairing window is OPEN: keeping link active for user pairing confirmation (single prompt).");
            }
        }
    }

private:
    HealthKicksBleServer* _parent;
};

HealthKicksBleServer::HealthKicksBleServer()
    : _pServer(nullptr),
      _pService(nullptr),
      _pCharActivity(nullptr),
      _pCharHaptic(nullptr),
      _pCharStudioControl(nullptr),
      _pCharStudioBurst(nullptr),
      _pCharStepCounter(nullptr),
      _pOtaService(nullptr),
      _pCharOtaControl(nullptr),
      _pCharOtaData(nullptr),
      _deviceConnected(false),
      _linkEncrypted(false),
      _peerAuthorized(false),
      _rescueWindowUntilMs(0),
      _negotiatedMtu(23),
      _lastActivityTime(0),
      _connHandle(BLE_HS_CONN_HANDLE_NONE),
      _onHaptic(nullptr),
      _onStudioCommand(nullptr),
      _onCalibration(nullptr),
      _onInactivityConfig(nullptr),
      _onHitlConfig(nullptr),
      _onFallConfidenceConfig(nullptr),
      _onFallCooldownConfig(nullptr),
      _onOtaStateChange(nullptr) {}

bool HealthKicksBleServer::ensureWriteAuthorized() const {
    if ((!_linkEncrypted || !_peerAuthorized) && !isPairingWindowActive()) {
        Serial.println("[BLE-SEC] Ignored write from unauthorized/unencrypted BLE peer.");
        return false;
    }
    return true;
}

void HealthKicksBleServer::configureSecurity() {
    // Configure BLE Security Manager: LE Secure Connections (LESC) + Bonding (Option 1A: Just Works)
    NimBLEDevice::setSecurityAuth(true, false, true); // bonding = true, mitm = false, sc = true
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
    NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
}

void HealthKicksBleServer::begin(const char* deviceName) {
    NimBLEDevice::init(deviceName);
    NimBLEDevice::setMTU(BLE_PREFERRED_MTU);

    configureSecurity();

    _pServer = NimBLEDevice::createServer();
    _pServer->setCallbacks(new ServerCallbacks(this));

    setupFootwearService();
    setupOtaService();
    setupDeviceInformationService();

    _lastActivityTime = millis();
    startAdvertising();
}

void HealthKicksBleServer::startAdvertising() {
    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->setName(BLE_DEVICE_NAME);
    pAdvertising->addServiceUUID(HEALTHKICKS_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06); // 7.5ms interval for responsiveness
    pAdvertising->setMaxPreferred(0x12); // 22.5ms interval

    pAdvertising->start();
    _lastActivityTime = millis();
    Serial.printf("[BLE] BLE advertising started (Name: %s, Service: %s)\n", BLE_DEVICE_NAME, HEALTHKICKS_SERVICE_UUID);
}

void HealthKicksBleServer::stopAdvertising() {
    NimBLEDevice::getAdvertising()->stop();
    Serial.println("[BLE] BLE advertising stopped.");
}

void HealthKicksBleServer::onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) {
    NimBLEAddress peerAddr(desc->peer_ota_addr);
    NimBLEAddress peerIdAddr(desc->peer_id_addr);
    bool alreadyBonded = desc->sec_state.bonded || NimBLEDevice::isBonded(peerAddr) || NimBLEDevice::isBonded(peerIdAddr);
    int numBonds = NimBLEDevice::getNumBonds();
    bool pairingAllowed = isPairingWindowActive() || (numBonds == 0);

    if (!alreadyBonded && !pairingAllowed) {
        _peerAuthorized = false;
        _linkEncrypted = false;
        Serial.printf("[BLE-SEC] REJECTED unbonded device %s (Bonds in NVS: %d, Pairing window: CLOSED). Press shoe button (GPIO 14) to pair a new phone.\n",
                      peerAddr.toString().c_str(), numBonds);
        pServer->disconnect(desc->conn_handle);
        return;
    }

    // If pairing window is explicitly open, purge any stale bond for this peer so pairing starts clean
    if (isPairingWindowActive()) {
        if (NimBLEDevice::isBonded(peerAddr)) {
            Serial.printf("[BLE-SEC] Pairing window active: deleting stale bond for %s to ensure clean pairing.\n",
                          peerAddr.toString().c_str());
            NimBLEDevice::deleteBond(peerAddr);
        }
        if (NimBLEDevice::isBonded(peerIdAddr)) {
            Serial.printf("[BLE-SEC] Pairing window active: deleting stale bond for ID %s to ensure clean pairing.\n",
                          peerIdAddr.toString().c_str());
            NimBLEDevice::deleteBond(peerIdAddr);
        }
    }

    _deviceConnected = true;
    _connHandle = desc->conn_handle;
    _peerAuthorized = false;
    _linkEncrypted = desc->sec_state.encrypted;
    _lastActivityTime = millis();
    requestNominalConnectionParams();
    Serial.printf("[BLE-SEC] Client %s connected (Handle: %d, AlreadyBonded: %d, PairingWindow: %d). Starting LESC security...\n",
                  peerAddr.toString().c_str(), desc->conn_handle, alreadyBonded, isPairingWindowActive());
    NimBLEDevice::startSecurity(desc->conn_handle);
}

void HealthKicksBleServer::onDisconnect(NimBLEServer* pServer) {
    _deviceConnected = false;
    _linkEncrypted = false;
    _peerAuthorized = false;
    _connHandle = BLE_HS_CONN_HANDLE_NONE;
    _lastActivityTime = millis();
    if (_otaService.isOtaInProgress()) {
        Serial.println("[BLE] Client disconnected during OTA! Aborting OTA session...");
        _otaService.abort();
    }
    Serial.println("[BLE] BLE client disconnected.");
}

void HealthKicksBleServer::onMtuChange(uint16_t MTU, ble_gap_conn_desc* desc) {
    _negotiatedMtu = MTU;
    Serial.printf("[BLE] Negotiated MTU updated: %d bytes\n", MTU);
}

void HealthKicksBleServer::requestFastBurstConnectionParams() {
    if (_pServer && _deviceConnected && _connHandle != BLE_HS_CONN_HANDLE_NONE) {
        Serial.printf("[BLE] Requesting Fast transfer connection interval: 15-20 ms (conn_handle: %d)\n", _connHandle);
        _pServer->updateConnParams(_connHandle, 12, 16, 0, 400);
    }
}

void HealthKicksBleServer::requestNominalConnectionParams() {
    if (_pServer && _deviceConnected && _connHandle != BLE_HS_CONN_HANDLE_NONE) {
        Serial.printf("[BLE] Restoring Nominal connection interval: 100-125 ms (conn_handle: %d)\n", _connHandle);
        _pServer->updateConnParams(_connHandle, 80, 100, 0, 400);
    }
}
