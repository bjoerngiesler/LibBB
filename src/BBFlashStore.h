#if !defined(BBFLASHSTORE_H)
#define BBFLASHSTORE_H

#if defined(ARDUINO_ARCH_SAMD)

#include <stddef.h>
#include <stdint.h>

// Size of the store: its RAM image and its flash area. 2 KB holds BBRemotes' pairing state (about 720 bytes with
// D-O's BBR_MAX_* settings) and a droid's parameters (about 930 bytes for D-O).
#if !defined(BB_STORAGE_SIZE)
#define BB_STORAGE_SIZE 2048
#endif

namespace bb {

/*!
	\brief Persistent storage on SAMD boards (MKR WiFi 1010): named entries in one RAM image, written to flash.

	Replaces FlashStorage's EEPROM emulation, which copies its whole image onto the stack on every commit and on the
	first read (FlashStorageClass<T>::write(T) and T read() take and return it by value): 2 KB of stack, enough to
	crash a droid that runs close to its RAM limit. Here the flash is read into the image and written from it
	directly.

	Entries are found by key (at most KEY_LEN-1 characters), so users don't need to agree on addresses: BBRemotes'
	pairing state, the parameter groups of bb::rmt::ParameterRegistry, ConfigStorage's blocks. Changes are kept in
	RAM and written to flash by step() COMMIT_DELAY_MS after the last one (a write erases the area: about 2 KB of
	flash rows, a few milliseconds without the CPU), or right away by commit().

	The flash area is part of the program image, so uploading a new firmware erases it (PlatformIO's bossac
	upload erases the whole flash): stored values only survive power cycles, not uploads.
*/
class FlashStore {
public:
	static FlashStore store;

	static const size_t KEY_LEN = 16;               // key including its terminating 0
	static const unsigned long COMMIT_DELAY_MS = 200;

	//! Reads the flash into the RAM image. An empty area, or one of another layout or size, starts empty. Called
	//! by the first read() or write() if not before.
	void begin();
	//! Writes pending changes to flash once COMMIT_DELAY_MS have passed since the last one. Call every cycle.
	void step();
	//! Writes pending changes to flash now. Returns false if there were none.
	bool commit();
	bool dirty() const { return dirty_; }

	//! Copies the entry into data (at most maxSize bytes). Returns its full size, or -1 if there is no such entry.
	int read(const char* key, void* data, size_t maxSize);
	//! Size of the entry, -1 if there is none.
	int size(const char* key);
	//! Creates or replaces the entry. Returns false if the key is empty or too long, or the store is full.
	bool write(const char* key, const void* data, size_t size);
	bool remove(const char* key);
	//! Removes every entry.
	void clear();

	size_t used();
	size_t capacity() const { return BB_STORAGE_SIZE; }

protected:
	FlashStore() {}
	bool findEntry(const char* key, size_t& addr);
	size_t endOfEntries();
	void format();
	void markDirty();

	bool begun_ = false, dirty_ = false;
	unsigned long dirtyMS_ = 0;
};

};

#endif // ARDUINO_ARCH_SAMD

#endif // BBFLASHSTORE_H
