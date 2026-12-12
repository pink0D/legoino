/*
 * BleTransportNimble.h - NimBLE-Arduino transport for the LEGO BLE backend.
 *
 * Guarded by LEGOINO_BLE_NIMBLE so it can be included unconditionally by
 * Lpf2Hub.cpp; the whole backend compiles to nothing when BTstack is selected.
 */

#ifndef BleTransportNimble_h
#define BleTransportNimble_h

#include "BleTransport.h"

#if defined(ESP32) && defined(LEGOINO_BLE_NIMBLE)

#include <NimBLEDevice.h>

#include "Lpf2HubConst.h"

class Lpf2Hub;
class BleTransportNimble;

class BleTransportNimbleClientCallbacks : public BLEClientCallbacks
{
public:
    BleTransportNimbleClientCallbacks(BleTransportNimble *transport) : _transport(transport) {}

    void onConnect(BLEClient *pClient) override {}
    void onDisconnect(BLEClient *pClient) override;

private:
    BleTransportNimble *_transport;
};

class BleTransportNimbleAdvCallbacks : public NimBLEAdvertisedDeviceCallbacks
{
public:
    BleTransportNimbleAdvCallbacks(BleTransportNimble *transport) : _transport(transport) {}

    void onResult(NimBLEAdvertisedDevice *advertisedDevice) override;

private:
    BleTransportNimble *_transport;
};

// NimBLE-Arduino BLE transport (central role) for the LEGO Wireless Protocol.
// Mirrors BleTransportBtstack so that Lpf2Hub stays transport-agnostic.
class BleTransportNimble : public BleTransport
{
public:
    void begin(Lpf2Hub *hub, const std::string &requestedAddress, uint32_t scanDurationSec) override;
    bool connect() override;
    bool isConnected() override;
    bool isConnecting() override;
    bool isScanning() override;
    void writeCharacteristic(const uint8_t *data, uint16_t length) override;
    LegoHubAddress getHubAddress() override;

    ~BleTransportNimble() override;

    void handleScanResult(NimBLEAdvertisedDevice *advertisedDevice);
    void handleClientDisconnect();

private:
    void onNotify(NimBLERemoteCharacteristic *pChr, uint8_t *pData, size_t length, bool isNotify);

    Lpf2Hub *_hub = nullptr;
    NimBLEScan *_pScan = nullptr;
    NimBLEClient *_pClient = nullptr;
    BLERemoteCharacteristic *_pRemoteCharacteristic = nullptr;

    BLEUUID _bleUuid = BLEUUID(LPF2_UUID);
    BLEUUID _characteristicUuid = BLEUUID(LPF2_CHARACHTERISTIC);
    BLEAddress *_pServerAddress = nullptr;
    BLEAddress *_requestedBleAddress = nullptr;

    uint32_t _scanDuration = 10;
};

#endif // ESP32 && LEGOINO_BLE_NIMBLE

#endif // BleTransportNimble_h