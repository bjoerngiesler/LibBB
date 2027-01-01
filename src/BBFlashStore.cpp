#include "BBFlashStore.h"

#if defined(ARDUINO_ARCH_SAMD) || defined(BB_FLASHSTORE_HOST)

#include <string.h>

#if defined(BB_FLASHSTORE_HOST)
// Host test: the area is a byte array, rows are "erased" to 0xff and counted.
extern uint8_t bbFlashStoreHostArea[BB_STORAGE_SIZE];
extern unsigned bbFlashStoreHostRowWrites;
#define BB_STORAGE_ADDR (uintptr_t(bbFlashStoreHostArea))
static const size_t ROW = 256;
static void eraseRow(size_t off) { memset(bbFlashStoreHostArea + off, 0xff, ROW); }
static void writeRow(size_t off, const uint8_t* data) { memcpy(bbFlashStoreHostArea + off, data, ROW); bbFlashStoreHostRowWrites++; }
static bool overlapsImageCheck(unsigned long&, unsigned long&) { return false; }
static void report(const char*, unsigned long, unsigned long) {}
#else
#include <Arduino.h>
#include <FlashStorage.h>
#include "BBConsole.h"
// The area sits at a fixed address at the top of the flash, outside the program image: an upload that leaves it alone
// keeps the stored values. (Until 2026-12-29 it was a zero array inside the image: every upload wiped it, and it
// moved with the code size.) The firmware must end below it: the projects lower board_upload.maximum_size by
// BB_STORAGE_SIZE, and begin() refuses an area the image runs into.
#if !defined(BB_STORAGE_ADDR)
#define BB_STORAGE_ADDR (FLASH_SIZE - BB_STORAGE_SIZE)
#endif
static const size_t ROW = 256;   // SAMD21: a row = 4 pages of 64 bytes, the unit of an erase
static FlashClass bbFlash((const void*)(BB_STORAGE_ADDR), BB_STORAGE_SIZE);
static void eraseRow(size_t off) { bbFlash.erase((const void*)(BB_STORAGE_ADDR + off), ROW); }
static void writeRow(size_t off, const uint8_t* data) { bbFlash.write((const void*)(BB_STORAGE_ADDR + off), data, ROW); }
extern "C" uint32_t __etext, __data_start__, __data_end__;   // linker script: end of code, initialized data
static bool overlapsImageCheck(unsigned long& end, unsigned long& at) {
	end = uintptr_t(&__etext) + (uintptr_t(&__data_end__) - uintptr_t(&__data_start__));   // data stored after code
	at = BB_STORAGE_ADDR;
	return end > at;
}
static void report(const char* fmt, unsigned long a, unsigned long b) { bb::Console::console.printfBroadcast(fmt, a, b); }
#endif

static_assert(BB_STORAGE_SIZE % 256 == 0, "BB_STORAGE_SIZE must be a whole number of 256 byte flash rows");

// Layout: magic (2), BB_STORAGE_SIZE (2), then entries: key[KEY_LEN] (0-padded), uint16 size, data. The list
// ends with an entry whose key starts with 0. Erased flash reads 0xff, so a fresh area fails the magic check.
//
// There is no RAM copy (it cost 2 KB of RAM for good): reads come straight from the flash, which the SAMD maps into
// memory, and every change goes to the flash at once, row by row through one 256 byte buffer. Rows whose content
// doesn't change are not touched, so a change of an entry of the same size rewrites only its own rows.
static const uint16_t MAGIC = 0xBB5F;
static const size_t HEADER = 4;
static const size_t ENTRY_HEADER = bb::FlashStore::KEY_LEN + 2;

static uint8_t rowBuf_[ROW] __attribute__((aligned(4)));
static bool overlapsImage_ = false;

static inline const uint8_t* area() { return (const uint8_t*)(BB_STORAGE_ADDR); }
static uint16_t read16(size_t addr) { return area()[addr] | (uint16_t(area()[addr+1]) << 8); }

// One piece of a change: len bytes at dst, taken from src (in RAM, or in the area above dst: a move down), or fill.
struct Seg { size_t dst; const uint8_t* src; uint8_t fill; size_t len; };

// Applies the pieces in order, row by row: each row is read once, changed, and erased and written only if it differs.
// A move down reads its source from the flash before the row holding it is rewritten (a source lies at or after its
// destination, and the rows are done in ascending order).
static void patch(const Seg* segs, size_t n) {
	size_t lo = BB_STORAGE_SIZE, hi = 0;
	for(size_t i = 0; i < n; i++) {
		if(segs[i].len == 0) continue;
		if(segs[i].dst < lo) lo = segs[i].dst;
		if(segs[i].dst + segs[i].len > hi) hi = segs[i].dst + segs[i].len;
	}
	if(hi > BB_STORAGE_SIZE) hi = BB_STORAGE_SIZE;
	for(size_t row = lo & ~(ROW-1); row < hi; row += ROW) {
		memcpy(rowBuf_, area() + row, ROW);
		for(size_t i = 0; i < n; i++) {
			const Seg& s = segs[i];
			size_t a = s.dst > row ? s.dst : row, b = s.dst + s.len < row + ROW ? s.dst + s.len : row + ROW;
			if(a >= b) continue;
			if(s.src) memcpy(rowBuf_ + (a - row), s.src + (a - s.dst), b - a);
			else memset(rowBuf_ + (a - row), s.fill, b - a);
		}
		if(memcmp(rowBuf_, area() + row, ROW) != 0) {
			eraseRow(row);
			writeRow(row, rowBuf_);
		}
	}
}

static void patch1(size_t dst, const void* src, size_t len) { Seg s = {dst, (const uint8_t*)src, 0, len}; patch(&s, 1); }

bb::FlashStore bb::FlashStore::store;

const uint8_t* bb::FlashStore::image() const { return area(); }

void bb::FlashStore::restoreImage(size_t off, const uint8_t* data, size_t len) {
	if(overlapsImage_ || off + len > BB_STORAGE_SIZE) return;
	patch1(off, data, len);
	begun_ = false;   // re-check the list on the next access
}

bool bb::FlashStore::empty() {
	begin();
	return overlapsImage_ || endOfEntries() <= HEADER;
}

void bb::FlashStore::format() {
	uint8_t hdr[HEADER] = { uint8_t(MAGIC & 0xff), uint8_t(MAGIC >> 8), uint8_t(BB_STORAGE_SIZE & 0xff), uint8_t(BB_STORAGE_SIZE >> 8) };
	Seg segs[2] = { {0, nullptr, 0, BB_STORAGE_SIZE}, {0, hdr, 0, HEADER} };
	patch(segs, 2);
}

void bb::FlashStore::begin() {
	if(begun_) return;
	begun_ = true;
	unsigned long end, at;
	if(overlapsImageCheck(end, at)) {   // the firmware has grown into the area: never read or write it
		overlapsImage_ = true;
		report("FlashStore: the firmware ends at 0x%lx, above the store at 0x%lx: nothing is stored\n", end, at);
		return;
	}
	if(read16(0) != MAGIC || read16(2) != BB_STORAGE_SIZE) format();
	else endOfEntries();   // repairs a broken list
}

// Address of the list's end. A list that runs past the area is cut at the last whole entry.
size_t bb::FlashStore::endOfEntries() {
	size_t addr = HEADER;
	while(addr + ENTRY_HEADER <= BB_STORAGE_SIZE && area()[addr] != 0) {
		size_t next = addr + ENTRY_HEADER + read16(addr + KEY_LEN);
		if(next + 1 > BB_STORAGE_SIZE) break;
		addr = next;
	}
	if(area()[addr] != 0) {   // (addr < BB_STORAGE_SIZE: the loop never steps past the area)
		uint8_t zero = 0;
		patch1(addr, &zero, 1);
	}
	return addr;
}

bool bb::FlashStore::findEntry(const char* key, size_t& addr) {
	begin();
	if(overlapsImage_) return false;
	size_t end = endOfEntries();
	for(addr = HEADER; addr < end; addr += ENTRY_HEADER + read16(addr + KEY_LEN)) {
		if(strncmp((const char*)area() + addr, key, KEY_LEN) == 0) return true;
	}
	return false;
}

int bb::FlashStore::read(const char* key, void* data, size_t maxSize) {
	size_t addr;
	if(!findEntry(key, addr)) return -1;
	size_t size = read16(addr + KEY_LEN);
	memcpy(data, area() + addr + ENTRY_HEADER, size < maxSize ? size : maxSize);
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
	// the rest moves down, the end marker follows it
	Seg segs[2] = { {addr, area() + next, 0, end - next}, {addr + end - next, nullptr, 0, 1} };
	patch(segs, 2);
	return true;
}

bool bb::FlashStore::write(const char* key, const void* data, size_t size) {
	size_t keyLen = strlen(key);
	if(keyLen == 0 || keyLen >= KEY_LEN) return false;
	size_t addr;
	bool found = findEntry(key, addr);
	if(overlapsImage_) return false;
	if(found && read16(addr + KEY_LEN) == size) {   // same size: in place (unchanged rows aren't written)
		patch1(addr + ENTRY_HEADER, data, size);
		return true;
	}
	// otherwise at the end, after removing the old one (needs room for the entry and the list's end marker)
	size_t oldSize = found ? ENTRY_HEADER + read16(addr + KEY_LEN) : 0;
	if(endOfEntries() - oldSize + ENTRY_HEADER + size + 1 > BB_STORAGE_SIZE) return false;
	if(found) remove(key);
	addr = endOfEntries();
	uint8_t hdr[ENTRY_HEADER];
	memset(hdr, 0, KEY_LEN);
	memcpy(hdr, key, keyLen);
	hdr[KEY_LEN] = size & 0xff; hdr[KEY_LEN+1] = size >> 8;
	Seg segs[3] = { {addr, hdr, 0, ENTRY_HEADER}, {addr + ENTRY_HEADER, (const uint8_t*)data, 0, size},
	                {addr + ENTRY_HEADER + size, nullptr, 0, 1} };
	patch(segs, 3);
	return true;
}

void bb::FlashStore::clear() {
	begin();
	if(!overlapsImage_) format();
}

uintptr_t bb::FlashStore::address() { return uintptr_t(BB_STORAGE_ADDR); }

size_t bb::FlashStore::used() {
	begin();
	if(overlapsImage_) return 0;
	return endOfEntries() + 1;
}

#endif // ARDUINO_ARCH_SAMD || BB_FLASHSTORE_HOST
