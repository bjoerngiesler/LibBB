#include "BBFlashStore.h"

#if defined(ARDUINO_ARCH_SAMD)

#include <Arduino.h>
#include <FlashStorage.h>
#include <string.h>

// Layout: magic (2), BB_STORAGE_SIZE (2), then entries: key[KEY_LEN] (0-padded), uint16 size, data. The list
// ends with an entry whose key starts with 0. Erased flash reads 0xff, so a fresh area fails the magic check.
static const uint16_t MAGIC = 0xBB5F;
static const size_t HEADER = 4;
static const size_t ENTRY_HEADER = bb::FlashStore::KEY_LEN + 2;

// The RAM image and the flash area (aligned to a flash row, rounded up to whole rows; FlashStorage's Flash macro)
static uint8_t image_[BB_STORAGE_SIZE];
Flash(bbFlashStore, BB_STORAGE_SIZE);

bb::FlashStore bb::FlashStore::store;

static uint16_t read16(size_t addr) { return image_[addr] | (uint16_t(image_[addr+1]) << 8); }
static void write16(size_t addr, uint16_t v) { image_[addr] = v & 0xff; image_[addr+1] = v >> 8; }

void bb::FlashStore::markDirty() {
	dirty_ = true;
	dirtyMS_ = millis();
}

void bb::FlashStore::format() {
	memset(image_, 0, sizeof(image_));
	write16(0, MAGIC);
	write16(2, BB_STORAGE_SIZE);
	markDirty();
}

void bb::FlashStore::begin() {
	if(begun_) return;
	begun_ = true;
	bbFlashStore.read(image_);
	if(read16(0) != MAGIC || read16(2) != BB_STORAGE_SIZE) format();
	else endOfEntries();   // repairs a broken list
}

void bb::FlashStore::step() {
	if(dirty_ && millis() - dirtyMS_ >= COMMIT_DELAY_MS) commit();
}

bool bb::FlashStore::commit() {
	if(!dirty_) return false;
	bbFlashStore.erase();
	bbFlashStore.write(image_);
	dirty_ = false;
	return true;
}

// Address of the list's end. A list that runs past the image is cut at the last whole entry.
size_t bb::FlashStore::endOfEntries() {
	size_t addr = HEADER;
	while(addr + ENTRY_HEADER <= BB_STORAGE_SIZE && image_[addr] != 0) {
		size_t next = addr + ENTRY_HEADER + read16(addr + KEY_LEN);
		if(next + 1 > BB_STORAGE_SIZE) break;
		addr = next;
	}
	if(image_[addr] != 0) {   // (addr < BB_STORAGE_SIZE: the loop never steps past the image)
		image_[addr] = 0;
		markDirty();
	}
	return addr;
}

bool bb::FlashStore::findEntry(const char* key, size_t& addr) {
	begin();
	size_t end = endOfEntries();
	for(addr = HEADER; addr < end; addr += ENTRY_HEADER + read16(addr + KEY_LEN)) {
		if(strncmp((const char*)image_ + addr, key, KEY_LEN) == 0) return true;
	}
	return false;
}

int bb::FlashStore::read(const char* key, void* data, size_t maxSize) {
	size_t addr;
	if(!findEntry(key, addr)) return -1;
	size_t size = read16(addr + KEY_LEN);
	memcpy(data, image_ + addr + ENTRY_HEADER, size < maxSize ? size : maxSize);
	return int(size);
}

int bb::FlashStore::size(const char* key) {
	size_t addr;
	return findEntry(key, addr) ? int(read16(addr + KEY_LEN)) : -1;
}

bool bb::FlashStore::remove(const char* key) {
	size_t addr;
	if(!findEntry(key, addr)) return false;
	size_t next = addr + ENTRY_HEADER + read16(addr + KEY_LEN), end = endOfEntries();
	memmove(image_ + addr, image_ + next, end - next);
	image_[addr + end - next] = 0;
	markDirty();
	return true;
}

bool bb::FlashStore::write(const char* key, const void* data, size_t size) {
	size_t keyLen = strlen(key);
	if(keyLen == 0 || keyLen >= KEY_LEN) return false;
	size_t addr;
	if(findEntry(key, addr) && read16(addr + KEY_LEN) == size) {   // same size: in place
		if(memcmp(image_ + addr + ENTRY_HEADER, data, size) == 0) return true;   // unchanged: no flash write
		memcpy(image_ + addr + ENTRY_HEADER, data, size);
		markDirty();
		return true;
	}
	// otherwise at the end, after removing the old one (needs room for the entry and the list's end marker)
	size_t oldSize = findEntry(key, addr) ? ENTRY_HEADER + read16(addr + KEY_LEN) : 0;
	if(endOfEntries() - oldSize + ENTRY_HEADER + size + 1 > BB_STORAGE_SIZE) return false;
	remove(key);
	addr = endOfEntries();
	memset(image_ + addr, 0, KEY_LEN);
	memcpy(image_ + addr, key, keyLen);
	write16(addr + KEY_LEN, uint16_t(size));
	memcpy(image_ + addr + ENTRY_HEADER, data, size);
	image_[addr + ENTRY_HEADER + size] = 0;
	markDirty();
	return true;
}

void bb::FlashStore::clear() {
	begin();
	format();
}

size_t bb::FlashStore::used() {
	begin();
	return endOfEntries() + 1;
}

#endif // ARDUINO_ARCH_SAMD
