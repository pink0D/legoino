/*

BTstack example

This sketch demonstrates using Bluepad32 on a ESP32 board to control LEGO hub and motors with a Bluetooth gamepad
The ESP32 works like the Powered UP app, reading the inputs from the controller and sending commands to the LEGO hub

ESP32 board needs to support Bluetooth Classic which is used by gamepads like PlayStation DS4/DS5 and Xbox
(ESP-WROOM-32 or M5Stack Atom Lite)

To upload this sketch, install Bluepad32 in Arduino IDE
https://retro.moe/bluepad32/plat_arduino/

legoino + BTstack + Bluepad32 implementation limits the way how the gamepad and the hub are connected with ESP32

1. First, power the ESP32 and connect a gamepad
2. Then power on the LEGO hub
3. Next, click PS / XBox button on the gamepad so the ESP32 starts searching for the hub
4. Once connected, steering calibration is started
5. Use sticks to control motors attached to the hub: 
   - left for steering (port A)
   - right stick for driving (port B + port C)

This example assumes the hub is a CONTROL+ Technic Hub (88012) and the attached motors are Technic Large Motors (88013)
All other types of hubs / motors / sensors from legoino library can be also used. 
See the other examples to understand how to use them in your sketch

*/

// TODO

// Virtual Port
// steering calibration
// disconnect on button click

#include <Bluepad32.h>

// include legoino header after Bluepad32 so library detection can find BTstack
#include <Lpf2Hub.h> 

#include <atomic>

ControllerPtr gamepad = nullptr;
bool canConnect = false;

Lpf2Hub myHub;
byte portD = (byte)ControlPlusHubPort::D;

int controllerStickDeadzoneLow = 50; 
int controllerStickDeadzoneHigh = 500;

std::atomic<float> input_steer = 0;
std::atomic<float> input_speed = 0;

float normalizeStickInput(int input) {

    if (abs(input) < controllerStickDeadzoneLow)
        return 0;

    float sign = input > 0 ? 1.0 : -1.0;
    if (abs(input) > controllerStickDeadzoneHigh)
        return sign;

    return ((float)input) / 512.0;
}

void onConnectedController(ControllerPtr ctl) {
    bool foundEmptySlot = false;
    if (gamepad == nullptr) {
        Serial.printf("CALLBACK: Controller is connected\n");
        ControllerProperties properties = ctl->getProperties();
        Serial.printf("Controller model: %s, VID=0x%04x, PID=0x%04x\n", ctl->getModelName().c_str(), properties.vendor_id,
                        properties.product_id);
        gamepad = ctl;
        foundEmptySlot = true;
    }
    if (!foundEmptySlot) {
        Serial.println("CALLBACK: Controller connected, but could not found empty slot");
    }
}

void onDisconnectedController(ControllerPtr ctl) {
    bool foundController = false;

    if (gamepad == ctl) {
        Serial.printf("CALLBACK: Controller disconnected\n");
        gamepad = nullptr;
        foundController = true;
    }

    if (!foundController) {
        Serial.println("CALLBACK: Controller disconnected, but not found in myControllers");
    }
}

void processGamepad(ControllerPtr gamepad) {

    input_speed.store(-normalizeStickInput(gamepad->axisY()));
    input_steer.store(normalizeStickInput(gamepad->axisRX()));

    static bool savedButtonState = false;
    bool buttonState = gamepad->miscSystem();

    // handle only one button click
    if (buttonState && !savedButtonState) {

        if (myHub.isConnected()) {
            
            Serial.println("Disconnecting HUB");
            myHub.disconnectHub();
            
            //gamepad->disconnect();
            //gamepad = nullptr;

            canConnect = false; // next hub search is started intentionally

        } else if (canConnect == false) {
            
            Serial.println("Starting HUB search");
            
            canConnect = true;
        }
    }

    savedButtonState = buttonState;
}

void hubControlTask(void *ctx) {

    while (1) {

        vTaskDelay(10);

        //wait until connection is allowed
        if (!canConnect)
            continue;

        if (!myHub.isConnected() && !myHub.isConnecting()) 
        {
            myHub.init(); 
        }

        // connect flow. Search for BLE services and try to connect if the uuid of the hub is found
        if (myHub.isConnecting()) {

            // request 7.5 .. 15 ms interval for minimum command latency (params are in BLE units = 1.25ms)
            myHub.connectHub(6, 12);
            if (myHub.isConnected()) {
                Serial.println("Connected to HUB");
                Serial.printf("Actual BLE connection parameters: MTU=%d bytes, interval=%d ms\n", 
                                        myHub.getBleMTU(), 
                                        myHub.getBleConnectionIntervalMillis());

            } else {
                Serial.println("Failed to connect to HUB");
            }
        }

        // if connected, you can set the name of the hub, the led color and shut it down
        if (myHub.isConnected()) {
       
            myHub.setLedColor(GREEN);
            delay(1000);
            myHub.setLedColor(RED);
            delay(1000);
            myHub.setTachoMotorSpeed(portD, 35);
            delay(1000);
            myHub.stopTachoMotor(portD);
            delay(1000);
            myHub.setTachoMotorSpeed(portD, -35);
            delay(1000);
            myHub.stopTachoMotor(portD);
            delay(1000);

        } else {
            Serial.println("ControlPlus hub is disconnected");
            canConnect = false;
        }        
    }
} 

void setup() {
  Serial.begin(115200);
  
  Serial.printf("Firmware: %s\n", BP32.firmwareVersion());
  const uint8_t* addr = BP32.localBdAddress();
  Serial.printf("BD Addr: %2X:%2X:%2X:%2X:%2X:%2X\n", addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]);

  BP32.setup(&onConnectedController, &onDisconnectedController);
  //BP32.forgetBluetoothKeys();
  BP32.enableVirtualDevice(false);

  Serial.println("Bluepad32 setup finished");

  xTaskCreate( hubControlTask, "hubControlTask", 8*1024, NULL, 0, NULL);
}

void loop() {

  // get updates from controller
  bool dataUpdated = BP32.update();
  if (dataUpdated)
  {
    if ((gamepad != nullptr) && gamepad->isConnected() && gamepad->hasData()) {
        if (gamepad->isGamepad()) {
            processGamepad(gamepad);
        } else {
            Serial.println("Unsupported controller, disconnecting");
            gamepad->disconnect();
            gamepad = nullptr;
        }
    }    
  }

  vTaskDelay(1);
}
