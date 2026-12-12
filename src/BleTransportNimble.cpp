/*
 * BleTransportNimble.cpp - NimBLE-Arduino transport for the LEGO BLE backend.
 *
 * Mirrors BleTransportBtstack so that Lpf2Hub stays transport-agnostic.
 */

#include "BleTransportNimble.h"

#if defined(ESP32) && defined(LEGOINO_BLE_NIMBLE)

#include "Lpf2Hub.h"

#include <functional>

static void legoino_nimble_scan_ended(NimBLEScanResults results);

// ---- state helpers moved out of the header -------------------------------
bool BleTransportNimble::isConnected()  { return _hub != nullptr && _hub->_isConnected; }
bool BleTransportNimble::isConnecting() { return _hub != nullptr && _hub->_isConnecting; }
bool BleTransportNimble::isScanning()   { return _pScan != nullptr && _pScan->isScanning(); }

static void legoino_nimble_scan_ended(NimBLEScanResults results)
{
    log_d("Number of devices: %d", results.getCount());
    for (int i = 0; i < results.getCount(); i++)
    {
        log_d("device[%d]: %s", i, results.getDevice(i).toString().c_str());
    }
}

// The scan object and the BLE client are NimBLE singletons shared by all hubs;
// only the BLEAddress objects allocated by this transport belong to it (they
// were leaked before). The client is intentionally left untouched, it is
// released on disconnect and reused by the next connect().
BleTransportNimble::~BleTransportNimble()
{
    delete _pServerAddress;
    _pServerAddress = nullptr;
    delete _requestedBleAddress;
    _requestedBleAddress = nullptr;
}

void BleTransportNimble::begin(Lpf2Hub *hub, const std::string &requestedAddress, uint32_t scanDurationSec)
{
    _hub = hub;
    _scanDuration = scanDurationSec;

    _requestedBleAddress = requestedAddress.empty() ? nullptr : new BLEAddress(requestedAddress);

    if (_hub)
    {
        _hub->_isConnected = false;
        _hub->_isConnecting = false;
        _hub->_hubType = HubType::UNKNOWNHUB;
    }

    BLEDevice::init("");
    _pScan = BLEDevice::getScan();
    _pScan->setAdvertisedDeviceCallbacks(new BleTransportNimbleAdvCallbacks(this));
    _pScan->setActiveScan(true);
    _pScan->start(_scanDuration, legoino_nimble_scan_ended);
}

void BleTransportNimble::handleScanResult(NimBLEAdvertisedDevice *advertisedDevice)
{
    log_d("advertised device: %s", advertisedDevice->toString().c_str());

    if (advertisedDevice->haveServiceUUID() &&
        advertisedDevice->getServiceUUID().equals(_bleUuid) &&
        (_requestedBleAddress == nullptr || advertisedDevice->getAddress().equals(*_requestedBleAddress)))
    {
        advertisedDevice->getScan()->stop();
        _pServerAddress = new BLEAddress(advertisedDevice->getAddress());

        if (_hub)
        {
            _hub->_hubName = advertisedDevice->getName();

            if (advertisedDevice->haveManufacturerData())
            {
                uint8_t *manufacturerData = (uint8_t *)advertisedDevice->getManufacturerData().data();
                uint8_t manufacturerDataLength = advertisedDevice->getManufacturerData().length();
                if (manufacturerDataLength >= 4)
                {
                    log_d("manufacturer data hub type: %x", manufacturerData[3]);
                    switch (manufacturerData[3])
                    {
                    case DUPLO_TRAIN_HUB_ID:   _hub->_hubType = HubType::DUPLO_TRAIN_HUB;   break;
                    case BOOST_MOVE_HUB_ID:    _hub->_hubType = HubType::BOOST_MOVE_HUB;    break;
                    case POWERED_UP_HUB_ID:    _hub->_hubType = HubType::POWERED_UP_HUB;    break;
                    case POWERED_UP_REMOTE_ID: _hub->_hubType = HubType::POWERED_UP_REMOTE; break;
                    case CONTROL_PLUS_HUB_ID:  _hub->_hubType = HubType::CONTROL_PLUS_HUB;  break;
                    case MARIO_HUB_ID:         _hub->_hubType = HubType::MARIO_HUB;         break;
                    default:                   _hub->_hubType = HubType::UNKNOWNHUB;        break;
                    }
                }
            }
            _hub->_isConnecting = true;
        }
    }
}

bool BleTransportNimble::connect()
{
    if (_pServerAddress == nullptr)
    {
        return false;
    }

    NimBLEAddress address = *_pServerAddress;
    NimBLEClient *pClient = nullptr;

    log_d("number of ble clients: %d", NimBLEDevice::getClientListSize());

    if (NimBLEDevice::getClientListSize())
    {
        pClient = NimBLEDevice::getClientByPeerAddress(address);
        if (pClient)
        {
            if (!pClient->connect(address, false))
            {
                log_e("reconnect failed");
                return false;
            }
            log_d("reconnect client");
        }
        else
        {
            pClient = NimBLEDevice::getDisconnectedClient();
        }
    }

    if (!pClient)
    {
        if (NimBLEDevice::getClientListSize() >= NIMBLE_MAX_CONNECTIONS)
        {
            log_w("max clients reached - no more connections available: %d", NimBLEDevice::getClientListSize());
            return false;
        }
        pClient = NimBLEDevice::createClient();
    }

    if (!pClient->isConnected())
    {
        if (!pClient->connect(address))
        {
            log_e("failed to connect");
            return false;
        }
    }

    log_d("connected to: %s, RSSI: %d", pClient->getPeerAddress().toString().c_str(), pClient->getRssi());

    BLERemoteService *pRemoteService = pClient->getService(_bleUuid);
    if (pRemoteService == nullptr)
    {
        log_e("failed to get ble service");
        return false;
    }

    _pRemoteCharacteristic = pRemoteService->getCharacteristic(_characteristicUuid);
    if (_pRemoteCharacteristic == nullptr)
    {
        log_e("failed to get ble characteristic");
        return false;
    }

    if (_pRemoteCharacteristic->canNotify())
    {
        _pRemoteCharacteristic->subscribe(
            true,
            std::bind(&BleTransportNimble::onNotify, this,
                      std::placeholders::_1, std::placeholders::_2,
                      std::placeholders::_3, std::placeholders::_4),
            true);
    }

    pClient->setClientCallbacks(new BleTransportNimbleClientCallbacks(this));
    _pClient = pClient;

    if (_hub)
    {
        _hub->_isConnected = true;
        _hub->_isConnecting = false;
    }
    return true;
}

void BleTransportNimble::writeCharacteristic(const uint8_t *data, uint16_t length)
{
    if (_pRemoteCharacteristic == nullptr)
    {
        log_e("remote characteristic not available");
        return;
    }
    _pRemoteCharacteristic->writeValue((uint8_t *)data, length, false);
}

LegoHubAddress BleTransportNimble::getHubAddress()
{
    if (_pServerAddress == nullptr)
    {
        return NimBLEAddress();
    }
    return *_pServerAddress;
}

void BleTransportNimble::handleClientDisconnect()
{
    if (_hub)
    {
        _hub->_isConnected = false;
        _hub->_isConnecting = false;
    }
    log_d("disconnected client");
}

void BleTransportNimble::onNotify(NimBLERemoteCharacteristic *pChr, uint8_t *pData, size_t length, bool isNotify)
{
    (void)pChr;
    (void)isNotify;
    if (_hub && pData && length >= 3)
    {
        _hub->handleNotification(pData, (uint16_t)length);
    }
}

void BleTransportNimbleClientCallbacks::onDisconnect(BLEClient *pClient)
{
    (void)pClient;
    _transport->handleClientDisconnect();
}

void BleTransportNimbleAdvCallbacks::onResult(NimBLEAdvertisedDevice *advertisedDevice)
{
    _transport->handleScanResult(advertisedDevice);
}

#endif // ESP32 && LEGOINO_BLE_NIMBLE
