#if !defined(BBWIFISERVER_H)
#define BBWIFISERVER_H

// ESP32, or SAMD with WiFiNINA among the project's libraries (lib_deps): the server is left out otherwise.
#if !defined(BB_HAS_WIFISERVER)
#if defined(ARDUINO_ARCH_ESP32)
#define BB_HAS_WIFISERVER 1
#elif defined(ARDUINO_ARCH_SAMD) && defined(__has_include)
#if __has_include(<WiFiNINA.h>)
#define BB_HAS_WIFISERVER 1
#endif
#endif
#endif
#if !defined(BB_HAS_WIFISERVER)
#define BB_HAS_WIFISERVER 0
#endif

#if BB_HAS_WIFISERVER

#include <string>
#include <Arduino.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <WiFi.h>
#elif defined(ARDUINO_ARCH_SAMD)
#include <WiFiNINA.h>
#endif
#include <functional>

//! Firmware updates over Wi-Fi through SNU: costs 16 KB of flash for SNU's bootloader. Default on for the NINA boards
//! SNU supports; -DBB_WIFI_UPDATE=0 to leave it out.
#if !defined(BB_WIFI_UPDATE)
#if defined(ARDUINO_SAMD_MKRWIFI1010) || defined(ARDUINO_SAMD_NANO_33_IOT)
#define BB_WIFI_UPDATE 1
#else
#define BB_WIFI_UPDATE 0
#endif
#endif
#include "BBSubsystem.h"
#include "BBConsole.h"

#define DEFAULT_SSID      "BBDroid-$MAC"
#define DEFAULT_WPAKEY    "BBDroidKey"
#define DEFAULT_APMODE    true
#define DEFAULT_UDP_PORT  3000   // not used any more; kept for initialize()'s signature
#define DEFAULT_TCP_PORT  23

namespace bb {

class WifiConsoleStream: public ConsoleStream {
public:
	void setClient(const WiFiClient& client) { client_ = client; }
	WiFiClient& client() { return client_; }
	virtual bool available();
	virtual bool readStringUntil(unsigned char c, String& str);
	virtual int printfFinal(const char* str);
protected:
	WiFiClient client_;
};

/*!
	\brief Wi-Fi for a droid: its own access point or a network it joins, a console on TCP (telnet), and firmware
	updates over Wi-Fi.

	The console: connect with "telnet <ip>" (or "nc <ip> 23"); it works like the serial console. One client at a time.
	The server looks for clients and input ten times a second, so that the SPI traffic to the Wi-Fi module stays out
	of most runloop cycles.

	Firmware updates (MKR WiFi 1010 / Nano 33 IoT; BB_WIFI_UPDATE, links Arduino's SNU bootloader, 16 KB): "wifi update <url> <size> <crc32>" lets the Wi-Fi module download the new firmware.bin over HTTP
	into its own flash as UPDATE.TMP. The droid checks size and CRC32, renames it to UPDATE.BIN and restarts; SNU's
	bootloader then copies it into the SAMD21's flash and deletes it. A broken or partial download never becomes
	UPDATE.BIN, and SNU starts the copy over if power fails in the middle. The droid refuses unless
	setUpdateAllowedCallback()'s callback agrees (e.g. drive off): the download and the check block the runloop
	for several seconds. Tools: BBDroids/Utilities/wifi_update.py serves the file and sends the command.

	Wi-Fi shares 2.4 GHz with XBee and the remotes: an access point should keep away from the XBee channel
	(XBee channel 26 = 2480 MHz: Wi-Fi channel 1 or 6).
*/
class WifiServer: public Subsystem {
public:
	static WifiServer server;

	virtual Result initialize() { return initialize(DEFAULT_SSID, DEFAULT_WPAKEY, DEFAULT_APMODE, DEFAULT_UDP_PORT, DEFAULT_TCP_PORT); }
	//! ssid and wpakey may contain "$MAC" (replaced by the module's MAC address). apmode: open an access point
	//! (else join that network). udpPort is not used.
	virtual Result initialize(const char* ssid, const char* wpakey, bool apmode, uint16_t udpPort, uint16_t tcpPort);
	//! Access point channel, 1..13. Default 6.
	void setAPChannel(uint8_t channel) { apChannel_ = channel; }
	//! Called before an update starts; return false (and say why on the stream) to refuse it.
	void setUpdateAllowedCallback(std::function<bool(ConsoleStream*)> cb) { updateAllowedCB_ = cb; }
	virtual Result start(ConsoleStream* stream = NULL);
	virtual Result stop(ConsoleStream* stream = NULL);
	virtual Result step();
	virtual Result handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream);
	virtual void printExtendedStatus(ConsoleStream *stream);

	bool isAPStarted();
	bool isConnected();

protected:
	WifiServer();
	void dropClient();
	Result storeDump(ConsoleStream* stream);
	Result storeLoad(const String& url, uint32_t crc, ConsoleStream* stream);
	Result update(const String& url, uint32_t size, uint32_t crc, ConsoleStream* stream);

	WiFiServer* tcp_ = nullptr;
	WifiConsoleStream consoleStream_;
	bool hasClient_ = false;
	unsigned long lastPollMS_ = 0;

	std::string macStr_, ssid_, wpaKey_;
	bool apMode_ = DEFAULT_APMODE;
	uint16_t tcpPort_ = DEFAULT_TCP_PORT;
	uint8_t apChannel_ = 6;
	std::function<bool(ConsoleStream*)> updateAllowedCB_;
};

};

#endif // BB_HAS_WIFISERVER

#endif // BBWIFISERVER_H
