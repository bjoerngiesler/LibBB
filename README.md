# LibBB

This library (LibBB - Bavarian Builders Lib, *not* LibBB8) encapsulates some aspects of a middleware supporting very different droids. It forms the base of the droids in [BBDroids](https://github.com/bjoerngiesler/BBDroids) and of the Monaco Remotes in [BBRemotes](https://github.com/bjoerngiesler/BBRemotes), and can be used for your droid project as well. It provides the following concepts:

* *Subsystems* are what a droid is built out of. They can be initialized, started, stopped, and run within the main runloop. The Subsystem base class offers scheduling, parameter handling and console input/output.
* The *Runloop* (a subsystem) runs and schedules all other subsystems, with configurable update rate.
* The *Console* (a subsystem) provides command line input and output via the Arduino's Serial port or telnet via Wifi.
* The *Wifi Server* (a subsystem) lets the Arduino connect to an infrastructure Wifi network or create its own.
* The *Config Storage* lets you store subsystem parameters in flash or EEPROM.
* The *Controller Framework* provides controllers that can be used for motor position, speed, or servo control, together with input / output base classes that can be used to connect a controller to arbitrary system inputs and outputs. (Currently only PID control is supported, but other controller types may follow.)
* The *DC Motor* class communicates with different types of DC motor hardware.
* The *XBee* class provides communication and remote control via XBee / Zigbee modules.

## Use

PlatformIO, in `platformio.ini`:

```ini
lib_deps =
    https://github.com/bjoerngiesler/LibBB
```

To work on LibBB and a droid at the same time, check LibBB out next to the droid's repository and use `symlink://<path to LibBB>` instead.

Arduino IDE: put this repository into your `libraries` folder.

## Example

Here is a simple example on how to construct a droid sketch in Arduino using LibBB:

```
#include <LibBB.h>
using namespace bb;

static const String WIFI_SSID = "MySSID";
static const String WIFI_WPA_KEY = "MyWifiKey";
static const bool WIFI_AP_MODE = true;

class MyDroidClass: public Subsystem, public PacketReceiver {
public:
	static MyDroidClass droid;

	virtual Result initialize() { 
		// Add your initialization code here
		return RES_OK;
	}
	virtual Result step() {
		// Add your droid control code here
		return RES_OK;
	}
};

void initializeSubsystems() {
  Runloop::runloop.initialize();
  Console::console.initialize();
  WifiServer::server.initialize(WIFI_SSID, WIFI_WPA_KEY, WIFI_AP_MODE);
  MyDroid::droid.initialize();
}

void startSubsystems() {
  WifiServer::server.start();
  Console::console.start();
  MyDroid::droid.start();
  Runloop::runloop.start(); // never returns; start last!
}

void setup() {
  Serial.begin(2000000);
  Serial.println();
  Serial.println("My Droid starting up");

  initializeSubsystems();
  startSubsystems();
}

void loop() {}
```
