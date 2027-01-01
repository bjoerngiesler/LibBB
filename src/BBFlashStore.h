#if !defined(BBFLASHSTORE_H)
#define BBFLASHSTORE_H

#if defined(ARDUINO_ARCH_SAMD) || defined(BB_FLASHSTORE_HOST)

#include <stddef.h>
#include <stdint.h>

// Size of the store's flash area (a whole number of 256 byte rows). 2 KB holds BBRemotes' pairing state (about 720 bytes with
// D-O's BBR_MAX_* settings) and a droid's parameters (about 930 bytes for D-O).
#if !defined(BB_STORAGE_SIZE)
#define BB_STORAGE_SIZE 2048
#endif

namespace bb {

/*!
	\brief Persistent storage on SAMD boards (MKR WiFi 1010): named entries in a flash area.

	Replaces FlashStorage's EEPROM emulation, which copies its whole image onto the stack on every commit and on the
	first read (FlashStorageClass<T>::write(T) and T read() take and return it by value): 2 KB of stack, enough to
	crash a droid that runs close to its RAM limit.

	Entries are found by key (at most KEY_LEN-1 characters), so users don't need to agree on addresses: BBRemotes'
	pairing state, the parameter groups of bb::rmt::ParameterRegistry, ConfigStorage's blocks.

	No RAM copy of the area (until 2026-12-31 there was one, 2 KB for good): reads come straight from the flash, and
	write() / remove() change the flash at once, through one 256 byte row buffer. Only rows whose content changes are
	erased and written (a few milliseconds each, without the CPU), and a write of unchanged data writes nothing.
	step() and commit() are kept for old callers and do nothing.

	The flash area sits at a fixed address at the top of the flash (BB_STORAGE_ADDR), outside the program image.
	Stored values survive a new firmware if it is uploaded without erasing the whole flash and if the firmware ends
	below the area (board_upload.maximum_size lowered by BB_STORAGE_SIZE).
*/
class FlashStore {
public:
	static FlashStore store;

	static const size_t KEY_LEN = 16;               // key including its terminating 0

	//! Checks the area. An empty area, or one of another layout or size, is formatted. Called by the first read() or
	//! write() if not before.
	void begin();
	//! Nothing to do: changes go to the flash at once. Kept for old callers.
	void step() {}
	bool commit() { return false; }
	bool dirty() const { return false; }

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
	//! The raw area (BB_STORAGE_SIZE bytes), for a backup. restoreImage() writes len bytes of a saved area back at
	//! offset off (only rows that differ). Both used by WifiServer around an update over Wi-Fi, whose bootloader
	//! erases the store.
	const uint8_t* image() const;
	void restoreImage(size_t off, const uint8_t* data, size_t len);
	bool empty();   // no entries (formatted or never written)
	size_t capacity() const { return BB_STORAGE_SIZE; }
	static uintptr_t address();

protected:
	FlashStore() {}
	bool findEntry(const char* key, size_t& addr);
	size_t endOfEntries();
	void format();

	bool begun_ = false;
};

};

#endif // ARDUINO_ARCH_SAMD || BB_FLASHSTORE_HOST

#endif // BBFLASHSTORE_H
