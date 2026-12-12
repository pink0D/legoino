/*
 * BleTransport.h - transport abstraction for the LEGO BLE backend.
 *
 * The decoder/encoder of the LEGO Wireless Protocol lives in Lpf2Hub and is
 * byte-array based. This interface isolates the host Bluetooth stack so that
 * Lpf2Hub never talks to BTstack/NimBLE directly. The concrete transports live
 * in BleTransportBtstack.{h,cpp} (BTstack / Bluepad32) and
 * BleTransportNimble.{h,cpp} (NimBLE-Arduino).
 */

#ifndef BleTransport_h
#define BleTransport_h

#include <stdint.h>
#include <string>

// ----------------------------------------------------------------------------
// Compile-time host stack detection.
//
// Pick the BLE backend depending on which Bluetooth library is present in the
// sketch workspace. The BTstack backend is keyed off <btstack.h>, which is
// shipped both by the "ESP32 + Bluepad32" board package and by a standalone
// BTstack host; <Bluepad32.h> only flags the Bluepad32 variant whose host is
// already running (so the stack must not be re-initialized):
//   <btstack.h>      -> LEGOINO_BLE_BTSTACK (BTstack / Bluepad32)
//   <NimBLEDevice.h> -> LEGOINO_BLE_NIMBLE  (NimBLE-Arduino)
// ----------------------------------------------------------------------------
#if defined(__has_include)
    #if __has_include(<btstack.h>)
        #define LEGOINO_BLE_BTSTACK 1
        #if __has_include(<Bluepad32.h>)
            #define LEGOINO_BLE_BLUEPAD32 1
        #endif
    #elif __has_include(<Bluepad32.h>)
        #define LEGOINO_BLE_BTSTACK 1
        #define LEGOINO_BLE_BLUEPAD32 1
    #elif __has_include(<NimBLEDevice.h>)
        #define LEGOINO_BLE_NIMBLE 1
    #else
        #error No supported Bluetooth libraries found
    #endif
#endif

#if !defined(LEGOINO_BLE_BTSTACK) && !defined(LEGOINO_BLE_NIMBLE)
    #error No supported Bluetooth libraries found
#endif

// Hub address type returned by getHubAddress(). It remains backend-specific so
// the public API stays backward compatible:
//   NimBLE  -> NimBLEAddress (as in previous Legoino releases)
//   BTstack -> std::string   ("aa:bb:cc:dd:ee:ff")
#if defined(LEGOINO_BLE_NIMBLE)
#include <NimBLEDevice.h>
typedef NimBLEAddress LegoHubAddress;
#else
typedef std::string LegoHubAddress;
#endif

class Lpf2Hub;

// Transport-agnostic BLE backend used by Lpf2Hub.
class BleTransport
{
public:
    virtual ~BleTransport() {}

    // Set up the BLE stack and start scanning for a hub. requestedAddress is
    // a "aa:bb:cc:dd:ee:ff" string or empty to accept the first matching hub.
    virtual void begin(Lpf2Hub *hub, const std::string &requestedAddress, uint32_t scanDurationSec) = 0;

    // Connect to a hub discovered during scanning (async initiation).
    virtual bool connect() = 0;

    virtual bool isConnected() = 0;
    virtual bool isConnecting() = 0;
    virtual bool isScanning() = 0;

    // Queue a write-without-response to the LPF2 characteristic. The data is
    // copied immediately; the caller may release its buffer on return.
    virtual void writeCharacteristic(const uint8_t *data, uint16_t length) = 0;

    // Currently connected hub address (see LegoHubAddress above).
    virtual LegoHubAddress getHubAddress() = 0;
};

#endif // BleTransport_h