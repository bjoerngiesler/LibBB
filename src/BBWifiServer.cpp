#include <BBWifiServer.h>

#if BB_HAS_WIFISERVER
#include <BBRunloop.h>
#include <BBFlashStore.h>

#if defined(ARDUINO_ARCH_ESP32)
#define WL_NO_MODULE WL_NO_SHIELD
#endif

#if BB_WIFI_UPDATE
// SNU's second-stage bootloader (16 KB, placed right after Arduino's bootloader) installs /fs/UPDATE.BIN at boot.
// PlatformIO links libraries from archives, so nothing of SNU ends up in the firmware unless something refers to
// it: including <SNU.h> in the sketch is not enough. initialize() refers to sduBoot.
#include <SNU.h>
extern unsigned char sduBoot[];
#endif

#if BB_WIFI_UPDATE
static const char* UPD_TMP = "/fs/UPDATE.TMP";
static const char* UPD_BIN = "/fs/UPDATE.BIN";
static const char* UPD_LZSS = "/fs/UPDATE.BIN.LZSS";
static const char* STORE_TMP = "/fs/BBSTORE.TMP";
static const uint32_t NINA_FILE_CHUNK = 128;   // WiFiNINA's file read reports its length in one byte: < 256
#endif


bb::WifiServer bb::WifiServer::server;

// ------------------------------------------------------------------------------------------------
// Console stream on the TCP client
// ------------------------------------------------------------------------------------------------

bool bb::WifiConsoleStream::available() {
	return client_ && client_.available();
}

// Reads what has arrived; the console keeps an unfinished line in str until the rest comes.
bool bb::WifiConsoleStream::readStringUntil(unsigned char c, String& str) {
	while(client_.available()) {
		int data = client_.read();
		if(data < 0) break;
		if(data == 0xff) {                 // telnet command (IAC): skip it and its option byte
			client_.read(); client_.read();
			continue;
		}
		str += (char)data;
		if(data == c) return true;
	}
	return false;
}

int bb::WifiConsoleStream::printfFinal(const char* str) {
	if(!client_.connected()) return 0;
	size_t len = strlen(str);
	// "\n" -> "\r\n" for telnet, written in pieces
	const char* p = str;
	while(*p) {
		const char* nl = strchr(p, '\n');
		size_t n = nl ? size_t(nl - p) : strlen(p);
		if(n) client_.write((const uint8_t*)p, n);
		if(!nl) break;
		client_.write((const uint8_t*)"\r\n", 2);
		p = nl + 1;
	}
	return (int)len;
}

// ------------------------------------------------------------------------------------------------
// Server
// ------------------------------------------------------------------------------------------------

bb::WifiServer::WifiServer() {
	name_ = "wifi";
	help_ = "Wi-Fi: access point or joined network, console on TCP port 23 (telnet), firmware updates.\r\n"
	        "  wifi update <url> <size> <crc32>   download firmware.bin with the Wi-Fi module, check it, restart into it\r\n"
	        "  wifi storedump / storeload <url> <crc32>   settings store out / back in (wifi_update.py)\r\n"
	        "  wifi scan                          list the networks the module sees (channel, signal, security)\r\n"
	        "  (BBDroids/Utilities/wifi_update.py does all of it)";
	description_ = "Wi-Fi (not initialized)";
}

static void replaceAll(std::string& s, const std::string& from, const std::string& to) {
	for(size_t i = s.find(from); i != std::string::npos; i = s.find(from, i + to.size())) s.replace(i, from.size(), to);
}

#if !defined(ARDUINO_ARCH_ESP32)
static const char* wifiStatusName(int st) {
	switch(st) {
	case WL_NO_SSID_AVAIL: return "network not found (2.4 GHz only, channels 1-11?)";
	case WL_CONNECT_FAILED: return "refused (password, or security other than WPA2?)";
	case WL_CONNECTION_LOST: return "connection lost";
	case WL_DISCONNECTED: return "disconnected (timeout, or refused)";
	case WL_IDLE_STATUS: return "idle";
	default: return "unknown";
	}
}
static const char* encName(uint8_t e) {
	switch(e) {
	case ENC_TYPE_NONE: return "open";
	case ENC_TYPE_WEP: return "WEP";
	case ENC_TYPE_TKIP: return "WPA";
	case ENC_TYPE_CCMP: return "WPA2";
	case ENC_TYPE_AUTO: return "WPA/WPA2";
	default: return "other (WPA3?)";
	}
}
#endif

bb::Result bb::WifiServer::initialize(const char* ssid, const char* wpakey, bool apmode, uint16_t udpPort, uint16_t tcpPort) {
	(void)udpPort;
#if BB_WIFI_UPDATE
	(void)*(volatile unsigned char*)sduBoot; // links SNU's bootloader (see above)
#endif
	if(operationStatus_ != RES_SUBSYS_NOT_INITIALIZED) return RES_SUBSYS_ALREADY_INITIALIZED;

	byte mac[6];
	WiFi.macAddress(mac);
	char m[18];
	snprintf(m, sizeof(m), "%02x:%02x:%02x:%02x:%02x:%02x", mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
	macStr_ = m;

	ssid_ = ssid;
	wpaKey_ = wpakey;
	replaceAll(ssid_, "$MAC", macStr_);
	replaceAll(wpaKey_, "$MAC", macStr_);
	apMode_ = apmode;
	tcpPort_ = tcpPort;
	description_ = "Wi-Fi";

	operationStatus_ = RES_SUBSYS_NOT_STARTED;
	return Subsystem::initialize();
}

bb::Result bb::WifiServer::start(ConsoleStream* stream) {
	if(started_) return RES_OK;
#if !defined(ARDUINO_ARCH_ESP32)
	if(WiFi.status() == WL_NO_MODULE) {
		if(stream) stream->printf("No Wi-Fi module.\n");
		return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
	}
#endif

	if(apMode_) {
		if(stream) stream->printf("Wi-Fi: access point \"%s\" on channel %d... ", ssid_.c_str(), apChannel_);
#if defined(ARDUINO_ARCH_ESP32)
		WiFi.mode(WIFI_AP);
		bool ok = WiFi.softAP(ssid_.c_str(), wpaKey_.c_str(), apChannel_);
#else
		bool ok = (WiFi.beginAP(ssid_.c_str(), wpaKey_.c_str(), apChannel_) == WL_AP_LISTENING);
#endif
		if(!ok) {
			if(stream) stream->printf("failed.\n");
			return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
		}
	} else {
		if(stream) stream->printf("Wi-Fi: joining \"%s\" (takes up to ~10 s)... ", ssid_.c_str());
#if defined(ARDUINO_ARCH_ESP32)
		WiFi.mode(WIFI_STA);
		WiFi.begin(ssid_.c_str(), wpaKey_.c_str());
		unsigned long t0 = millis();
		while(WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(100);
		bool ok = (WiFi.status() == WL_CONNECTED);
#else
		int st = WiFi.begin(ssid_.c_str(), wpaKey_.c_str());
		bool ok = (st == WL_CONNECTED);
#endif
		if(!ok) {
#if !defined(ARDUINO_ARCH_ESP32)
			if(stream) stream->printf("failed: status %d, %s (\"wifi scan\" lists the networks, \"wifi start\" tries again).\n", st, wifiStatusName(st));
#else
			if(stream) stream->printf("failed (\"wifi start\" tries again).\n");
#endif
			return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
		}
	}
#if !defined(ARDUINO_ARCH_ESP32)
	WiFi.noLowPowerMode(); // after beginAP()/begin(): power saving delays packets
#endif

	if(tcp_ == nullptr) tcp_ = new WiFiServer(tcpPort_);
	tcp_->begin();

	IPAddress ip = WiFi.localIP();
	if(stream) stream->printf("OK. IP %d.%d.%d.%d, console on TCP port %d.\n", ip[0], ip[1], ip[2], ip[3], tcpPort_);

	operationStatus_ = RES_OK;
	started_ = true;
	return RES_OK;
}


void bb::WifiServer::dropClient() {
	if(!hasClient_) return;
	Console::console.removeConsoleStream(&consoleStream_);
	consoleStream_.client().stop();
	consoleStream_.inputLine = "";
	hasClient_ = false;
}

bb::Result bb::WifiServer::stop(ConsoleStream* stream) {
	(void)stream;
	dropClient();
#if defined(ARDUINO_ARCH_ESP32)
	WiFi.softAPdisconnect(true);
	WiFi.disconnect(true);
#else
	WiFi.end();
#endif
	started_ = false;
	operationStatus_ = RES_SUBSYS_NOT_STARTED;
	return RES_OK;
}

bb::Result bb::WifiServer::step() {
	if(!started_) return RES_OK;
	// Ten times a second is enough for a console, and keeps the SPI traffic out of most cycles
	unsigned long now = millis();
	if(now - lastPollMS_ < 100) return RES_OK;
	lastPollMS_ = now;

	if(hasClient_ && !consoleStream_.client().connected()) {
		dropClient();
		Console::console.printfBroadcast("Wi-Fi console client disconnected.\n");
	}

	// WiFiNINA's available() returns a client only once it has sent something: telnet does (its options) at once.
	WiFiClient c = tcp_->available();
	if(c) {
		if(!hasClient_) {
			consoleStream_.setClient(c);
			consoleStream_.inputLine = "";
			hasClient_ = true;
			Console::console.addConsoleStream(&consoleStream_);
			IPAddress ip = c.remoteIP();
			Console::console.printfBroadcast("Wi-Fi console client %d.%d.%d.%d connected.\n", ip[0], ip[1], ip[2], ip[3]);
			consoleStream_.printGreeting();
		} else if(c != consoleStream_.client()) {
			c.println("Another console client is connected.");
			c.stop();
		}
	}
	return RES_OK;
}

bool bb::WifiServer::isAPStarted() {
#if defined(ARDUINO_ARCH_ESP32)
	return WiFi.getMode() == WIFI_AP;
#else
	return WiFi.status() == WL_AP_LISTENING || WiFi.status() == WL_AP_CONNECTED;
#endif
}

bool bb::WifiServer::isConnected() {
	return WiFi.status() == WL_CONNECTED;
}

bb::Result bb::WifiServer::handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream) {
	if(words.size() >= 1 && words[0] == "update") {
		if(words.size() != 4) return RES_CMD_INVALID_ARGUMENT_COUNT;
		uint32_t size = strtoul(words[2].c_str(), nullptr, 10);
		uint32_t crc = strtoul(words[3].c_str(), nullptr, 16);
		return update(words[1], size, crc, stream);
	}
	if(words.size() == 1 && words[0] == "storedump") return storeDump(stream);
	if(words.size() == 3 && words[0] == "storeload") return storeLoad(words[1], strtoul(words[2].c_str(), nullptr, 16), stream);
#if !defined(ARDUINO_ARCH_ESP32)
	if(words.size() == 1 && words[0] == "scan") {
		int n = WiFi.scanNetworks();
		if(n < 0) { stream->printf("Scan failed.\n"); return RES_CMD_FAILURE; }
		stream->printf("%d network(s):\n", n);
		for(int i = 0; i < n; i++)
			stream->printf("  %-32s channel %2d, %4ld dBm, %s\n", WiFi.SSID(i), WiFi.channel(i), (long)WiFi.RSSI(i), encName(WiFi.encryptionType(i)));
		return RES_OK;
	}
#endif
	return Subsystem::handleConsoleCommand(words, stream);
}

#if BB_WIFI_UPDATE
static uint32_t crc32Update(uint32_t crc, const uint8_t* p, size_t n) {
	crc = ~crc;
	while(n--) {
		crc ^= *p++;
		for(int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1)));
	}
	return ~crc;
}
#endif

// Settings store around an update over Wi-Fi (a compressed install erases it): wifi_update.py reads it with
// "wifi storedump" (lines "store <offset> <hex>"), and after the update serves it back for "wifi storeload <url> <crc>".
// The copy can't stay on the Wi-Fi module: WiFiStorage.write() is broken (nina-fw returns the byte count as the
// reply's length, WiFiNINA copies that reply into a 1-byte variable: it overwrites the caller's stack).
bb::Result bb::WifiServer::storeDump(ConsoleStream* stream) {
#if BB_WIFI_UPDATE && defined(ARDUINO_ARCH_SAMD)
	const uint8_t* img = FlashStore::store.image();
	char line[2 * 64 + 1];
	for(uint32_t off = 0; off < BB_STORAGE_SIZE; off += 64) {
		for(int i = 0; i < 64; i++) { static const char hx[] = "0123456789abcdef"; line[2*i] = hx[img[off+i] >> 4]; line[2*i+1] = hx[img[off+i] & 15]; }
		line[128] = 0;
		stream->printf("store %04lx %s\n", (unsigned long)off, line);
	}
	stream->printf("store end\n");
	return RES_OK;
#else
	stream->printf("Not available on this board.\n");
	return RES_CMD_FAILURE;
#endif
}

bb::Result bb::WifiServer::storeLoad(const String& url, uint32_t crc, ConsoleStream* stream) {
#if BB_WIFI_UPDATE && defined(ARDUINO_ARCH_SAMD)
	if(!started_) { stream->printf("Wi-Fi is not running.\n"); return RES_CMD_FAILURE; }
	if(updateAllowedCB_ && !updateAllowedCB_(stream)) return RES_CMD_FAILURE;
	WiFiStorage.remove(STORE_TMP);
	unsigned long t0 = millis();
	WiFiStorage.download(url.c_str(), "BBSTORE.TMP");
	uint32_t len = 0;
	while(millis() - t0 < 20000) {
		len = 0;
		WiFiStorage.exists(STORE_TMP, &len);
		if(len >= BB_STORAGE_SIZE) break;
		delay(100);
	}
	uint8_t buf[NINA_FILE_CHUNK];
	uint32_t c = 0;
	bool ok = len == BB_STORAGE_SIZE;
	for(uint32_t off = 0; ok && off < BB_STORAGE_SIZE; off += sizeof(buf)) {
		ok = WiFiStorage.read(STORE_TMP, off, buf, sizeof(buf));
		c = crc32Update(c, buf, sizeof(buf));
	}
	if(!ok || c != crc) {
		stream->printf("store download failed (%lu bytes, CRC32 %08lx, expected %08lx): nothing changed.\n", (unsigned long)len, (unsigned long)c, (unsigned long)crc);
		WiFiStorage.remove(STORE_TMP);
		return RES_CMD_FAILURE;
	}
	// Row by row, the header row last: a restore cut short leaves a store whose list ends early.
	for(int32_t off = BB_STORAGE_SIZE - NINA_FILE_CHUNK; ok && off >= 0; off -= NINA_FILE_CHUNK) {
		ok = WiFiStorage.read(STORE_TMP, off, buf, sizeof(buf));
		if(ok) FlashStore::store.restoreImage(off, buf, sizeof(buf));
	}
	WiFiStorage.remove(STORE_TMP);
	stream->printf("Settings restored. Restarting.\n");
	delay(200);
	NVIC_SystemReset();
	return RES_OK;
#else
	(void)url; (void)crc;
	stream->printf("Not available on this board.\n");
	return RES_CMD_FAILURE;
#endif
}

bb::Result bb::WifiServer::update(const String& url, uint32_t size, uint32_t crc, ConsoleStream* stream) {
#if BB_WIFI_UPDATE
	if(stream == nullptr) return RES_CMD_FAILURE;
	if(!started_) { stream->printf("Wi-Fi is not running.\n"); return RES_CMD_FAILURE; }
	if(size == 0) { stream->printf("Size 0?\n"); return RES_CMD_INVALID_ARGUMENT; }
	if(updateAllowedCB_ && !updateAllowedCB_(stream)) return RES_CMD_FAILURE;

	WiFiStorage.remove(UPD_TMP);
	WiFiStorage.remove(UPD_BIN);
	WiFiStorage.remove(UPD_LZSS);

	stream->printf("Downloading %s (%lu bytes)... ", url.c_str(), (unsigned long)size);
	Runloop::runloop.excuseOverrun();
	unsigned long t0 = millis();
	WiFiStorage.download(url.c_str(), "UPDATE.TMP"); // the module stores it as /fs/UPDATE.TMP
	// The call can return before the module has the whole file (seen 2026-12-31 on a weak link: 186,880 of
	// 239,524 bytes right after the call). Wait while the file keeps growing: done at the full size, failed when it
	// hasn't grown for 5 s or after 120 s.
	uint32_t len = 0, lastLen = 0;
	unsigned long lastGrowth = millis();
	while(millis() - t0 < 120000) {
		len = 0;
		WiFiStorage.exists(UPD_TMP, &len);
		if(len >= size) break;
		if(len != lastLen) { lastLen = len; lastGrowth = millis(); }
		else if(millis() - lastGrowth > 5000) break;
		delay(250);
	}
	if(len != size) {
		stream->printf("failed: got %lu bytes. Is the URL reachable from the droid's network?\n", (unsigned long)len);
		WiFiStorage.remove(UPD_TMP);
		return RES_CMD_FAILURE;
	}
	stream->printf("done in %lu ms. Checking... ", millis() - t0);

	// WiFiNINA returns a file read's length in one byte (fileOperation()): 256 at once comes back as 0 bytes.
	uint8_t buf[NINA_FILE_CHUNK];
	uint32_t c = 0;
	for(uint32_t off = 0; off < len; off += sizeof(buf)) {
		uint32_t n = (len - off < sizeof(buf)) ? len - off : sizeof(buf);
		if(!WiFiStorage.read(UPD_TMP, off, buf, n)) {
			stream->printf("read failed at %lu.\n", (unsigned long)off);
			WiFiStorage.remove(UPD_TMP);
			return RES_CMD_FAILURE;
		}
		c = crc32Update(c, buf, n);
	}
	if(c != crc) {
		stream->printf("CRC32 %08lx, expected %08lx: not applied.\n", (unsigned long)c, (unsigned long)crc);
		WiFiStorage.remove(UPD_TMP);
		return RES_CMD_FAILURE;
	}
	// A compressed image (BBDroids/Utilities/ota_lzss.py: SNU's OTA header + LZSS) goes in as UPDATE.BIN.LZSS:
	// the module's file system has room for only ~185 KB, less than a droid's firmware.bin. Header: len = size - 8,
	// crc32, magic 0x23418054 (MKR WiFi 1010) / 0x23418057 (Nano 33 IoT). The bootloader checks it again.
	// The bootloader checks nothing in a plain image: anything else under UPDATE.BIN gets written as firmware
	// (2026-12-31 a compressed image with a wrong header did that). So the file must be clearly one or the other:
	// compressed = magic number at 8 and a matching length; plain = a vector table after SNU's 16 KB (stack pointer
	// in RAM, reset handler in the application's flash).
	uint32_t hdr[3] = {0, 0, 0}, vec[2] = {0, 0};
	bool readOK = WiFiStorage.read(UPD_TMP, 0, (uint8_t*)hdr, sizeof(hdr));
	bool magic = hdr[2] == 0x23418054 || hdr[2] == 0x23418057;
	bool lzss = readOK && magic && hdr[0] == size - 8;
	bool plain = !magic && size > 0x4000 + sizeof(vec) && WiFiStorage.read(UPD_TMP, 0x4000, (uint8_t*)vec, sizeof(vec)) &&
	             vec[0] >= 0x20000000 && vec[0] <= 0x20008000 && (vec[1] & 1) && (vec[1] & ~1u) >= 0x6000 && (vec[1] & ~1u) < 0x40000;
	if(!lzss && !plain) {
		stream->printf("not a firmware image (header %08lx %08lx %08lx): not applied.\n", (unsigned long)hdr[0], (unsigned long)hdr[1], (unsigned long)hdr[2]);
		WiFiStorage.remove(UPD_TMP);
		return RES_CMD_FAILURE;
	}
	const char* target = lzss ? UPD_LZSS : UPD_BIN;
	// The bootloader erases the flash up to its end when it installs a compressed image, the settings store
	// (pairing, parameters) included. wifi_update.py saves it beforehand ("wifi storedump") and brings it back
	// afterwards ("wifi storeload"). (Not on the module: WiFiStorage.write() is broken, see storeLoad().)
	if(!WiFiStorage.rename(UPD_TMP, target)) {
		stream->printf("rename failed: not applied.\n");
		WiFiStorage.remove(UPD_TMP);
		return RES_CMD_FAILURE;
	}
	stream->printf("OK%s. Restarting: the bootloader installs it (~%s).\n", lzss ? " (compressed)" : "", lzss ? "30 s" : "a few seconds");
	Console::console.printfBroadcast("Firmware update: restarting to install it.\n");
	delay(200);
	NVIC_SystemReset();
	return RES_OK;
#else
	(void)url; (void)size; (void)crc;
	if(stream) stream->printf("Firmware updates over Wi-Fi are only implemented for the MKR WiFi 1010 and Nano 33 IoT (BB_WIFI_UPDATE).\n");
	return RES_CMD_FAILURE;
#endif
}

void bb::WifiServer::printExtendedStatus(ConsoleStream *stream) {
	if(stream == NULL) return;
	if(WiFi.status() == WL_NO_MODULE) {
		stream->printf("No Wi-Fi module.\n");
		return;
	}
#if !defined(ARDUINO_ARCH_ESP32)
	stream->printf("Wi-Fi module %s, firmware %s\n", macStr_.c_str(), WiFi.firmwareVersion());
#else
	stream->printf("Wi-Fi module %s\n", macStr_.c_str());
#endif
	IPAddress ip = WiFi.localIP();
	if(!started_) stream->printf("Not started.\n");
	else if(apMode_) stream->printf("Access point \"%s\", channel %d, IP %d.%d.%d.%d, %s\n", ssid_.c_str(), apChannel_,
	                                ip[0], ip[1], ip[2], ip[3], isAPStarted() ? "running" : "NOT running");
	else stream->printf("Network \"%s\", IP %d.%d.%d.%d, %s, RSSI %ld dBm\n", ssid_.c_str(), ip[0], ip[1], ip[2], ip[3],
	                    isConnected() ? "connected" : "NOT connected", (long)WiFi.RSSI());
	if(hasClient_) {
		IPAddress cip = consoleStream_.client().remoteIP();
		stream->printf("Console client %d.%d.%d.%d\n", cip[0], cip[1], cip[2], cip[3]);
	}
}

#endif // BB_HAS_WIFISERVER
