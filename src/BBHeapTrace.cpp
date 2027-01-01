// Heap tracing for SAMD (build with -DBB_HEAP_TRACE=1 and
//   -Wl,--wrap=malloc -Wl,--wrap=realloc -Wl,--wrap=free -Wl,--wrap=_Znwj -Wl,--wrap=_Znaj
//   -Wl,--wrap=_ZnwjRKSt9nothrow_t).
// Records every allocation that moves the end of the heap up (the heap never gives that memory back to the stack),
// with its size and the calling code address. "crash" prints the list;
// arm-none-eabi-addr2line -f -C -e firmware.elf <address> names the caller.
// Also checks the heap (heapCheck(), called by the runloop after each subsystem): every block of newlib-nano's
// allocator starts with its size, and the blocks lie end to end from the heap start to the heap end, so a write past
// the end of a buffer breaks the chain. The first broken spot is reported once, with the block before it and, if it
// was allocated recently, who allocated that one. free() of a pointer that isn't a block, or of a block that is
// already free, is reported with its caller and not passed on.

#include "BBHeapTrace.h"

#if defined(ARDUINO_ARCH_SAMD) && BB_HEAP_TRACE

#include <cstdlib>
#include <cstdint>
#include <unistd.h>
#include "BBConsole.h"

namespace {
struct Event { uint32_t size, caller, end; };
const int NUM_RISES = 24;
Event rises[NUM_RISES];   // the last NUM_RISES: startup fills a short list, the growth later is what matters
int numRises = 0;
struct Alloc { uint32_t ptr, size, caller; };
const int NUM_RECENT = 32;
Alloc recent[NUM_RECENT];
int numRecent = 0;
char* highEnd = nullptr;
bool inNew = false;
uint32_t newCaller = 0;

void note(void* ptr, size_t size, uint32_t caller) {
  if(inNew) caller = newCaller;   // malloc called from operator new: the caller of new is the interesting one
  if(ptr) recent[numRecent++ % NUM_RECENT] = Alloc{(uint32_t)ptr, (uint32_t)size, caller};
  char* end = (char*)sbrk(0);
  if(end > highEnd) {
    if(highEnd != nullptr) rises[numRises++ % NUM_RISES] = Event{(uint32_t)size, caller, (uint32_t)end};
    highEnd = end;
  }
}
}

// newlib-nano's allocator state (nano-mallocr.c): block = { long size; next (free blocks only) }, user data from
// offset 4, aligned to 8 (a negative size word before the data then gives the distance back to the block).
extern "C" {
struct NanoChunk { long size; NanoChunk* next; };
extern NanoChunk* __malloc_free_list;
extern char* __malloc_sbrk_start;
}

namespace {
const long MIN_CHUNK = 12;
bool reported = false;

char* heapStart() { return (char*)(((uint32_t)__malloc_sbrk_start + 3) & ~3UL); }

char* chunkOf(void* ptr) {
  char* c = (char*)ptr - 4;
  long off = *(long*)c;
  if(off < 0) c += off;
  return c;
}

void printBytes(const char* label, const char* p) {
  char hex[16*3+1], asc[17];
  for(int i=0; i<16; i++) {
    uint8_t b = (uint8_t)p[i];
    snprintf(hex + 3*i, 4, "%02x ", b);
    asc[i] = (b >= 32 && b < 127) ? (char)b : '.';
  }
  asc[16] = 0;
  bb::printf("  %s 0x%08lx: %s |%s|\n", label, (unsigned long)p, hex, asc);
}

void printOwner(const char* label, const char* chunk) {
  for(int i=0; i<NUM_RECENT && i<numRecent; i++) {
    const Alloc& a = recent[(numRecent - 1 - i) % NUM_RECENT];
    if(a.ptr && chunkOf((void*)a.ptr) == chunk) {
      bb::printf("  %s: %lu bytes allocated from 0x%08lx (%d allocations ago)\n", label, (unsigned long)a.size,
                 (unsigned long)(a.caller & ~1UL), i);
      return;
    }
  }
  bb::printf("  %s: not among the last %d allocations\n", label, NUM_RECENT);
}

void report(const char* where, const char* what, const char* at, const char* prev) {
  if(reported) return;
  reported = true;
  bb::printf("HEAP CORRUPT after %s: %s at 0x%08lx (heap 0x%08lx..0x%08lx)\n", where, what, (unsigned long)at,
             (unsigned long)heapStart(), (unsigned long)sbrk(0));
  if(prev != nullptr) {
    bb::printf("  block before it: 0x%08lx, size %ld\n", (unsigned long)prev, *(long*)prev);
    printOwner("its owner", prev);
    printBytes("end of it", at - 16);
  }
  printBytes("broken spot", at);
  printBytes("after it", at + 16);
  bb::printf("  last allocations:\n");
  for(int i=0; i<8 && i<numRecent; i++) {
    const Alloc& a = recent[(numRecent - 1 - i) % NUM_RECENT];
    bb::printf("    0x%08lx, %lu bytes, from 0x%08lx\n", (unsigned long)a.ptr, (unsigned long)a.size,
               (unsigned long)(a.caller & ~1UL));
  }
}

bool isFree(const char* c) {
  for(NanoChunk* f = __malloc_free_list; f != nullptr; f = f->next) if((char*)f == c) return true;
  return false;
}
}

extern "C" {
void __real_free(void* p);
void __wrap_free(void* p) {
  if(p == nullptr) return;
  uint32_t caller = (uint32_t)__builtin_return_address(0);
  char* c = chunkOf(p);
  char* brk = (char*)sbrk(0);
  long sz = *(long*)c;
  const char* what = nullptr;
  if(c < heapStart() || c >= brk) what = "free() of a pointer outside the heap";
  else if(sz < MIN_CHUNK || (sz & 3) || c + sz > brk) what = "free() of a block with a broken size";
  else if(isFree(c)) what = "free() of a block that is already free";
  if(what != nullptr) {
    if(!reported) {
      bb::printf("HEAP: %s: 0x%08lx, called from 0x%08lx (not freed)\n", what, (unsigned long)p, (unsigned long)(caller & ~1UL));
      printOwner("block owner", c);
    }
    return;
  }
  __real_free(p);
}

void* __real_malloc(size_t size);
void* __real_realloc(void* p, size_t size);
void* __real__Znwj(size_t size);
void* __real__Znaj(size_t size);
void* __real__ZnwjRKSt9nothrow_t(size_t size, const void* nt);

void* __wrap_malloc(size_t size) {
  uint32_t caller = (uint32_t)__builtin_return_address(0);
  void* p = __real_malloc(size);
  note(p, size, caller);
  return p;
}

void* __wrap_realloc(void* old, size_t size) {
  uint32_t caller = (uint32_t)__builtin_return_address(0);
  void* p = __real_realloc(old, size);
  note(p, size, caller);
  return p;
}

void* __wrap__Znwj(size_t size) {
  bool outer = !inNew;
  if(outer) { newCaller = (uint32_t)__builtin_return_address(0); inNew = true; }
  void* p = __real__Znwj(size);
  if(outer) inNew = false;
  return p;
}

void* __wrap__ZnwjRKSt9nothrow_t(size_t size, const void* nt) {
  bool outer = !inNew;
  if(outer) { newCaller = (uint32_t)__builtin_return_address(0); inNew = true; }
  void* p = __real__ZnwjRKSt9nothrow_t(size, nt);
  if(outer) inNew = false;
  return p;
}

void* __wrap__Znaj(size_t size) {
  bool outer = !inNew;
  if(outer) { newCaller = (uint32_t)__builtin_return_address(0); inNew = true; }
  void* p = __real__Znaj(size);
  if(outer) inNew = false;
  return p;
}
}

bool bb::heapCheck(const char* where) {
  if(reported || __malloc_sbrk_start == nullptr) return !reported;
  char* brk = (char*)sbrk(0);
  char* p = heapStart();
  char* prev = nullptr;
  NanoChunk* f = __malloc_free_list;
  while(p < brk) {
    long sz = *(long*)p;
    if(sz < MIN_CHUNK || (sz & 3) || p + sz > brk) { report(where, "broken block size", p, prev); return false; }
    if((char*)f == p) {
      NanoChunk* n = f->next;
      if(n != nullptr && ((char*)n <= p || (char*)n >= brk)) { report(where, "free list points out of order", p, prev); return false; }
      f = n;
    }
    prev = p;
    p += sz;
  }
  if(p != brk) { report(where, "blocks overrun the heap end", prev, nullptr); return false; }
  if(f != nullptr) { report(where, "free list entry not on a block start", (char*)f, nullptr); return false; }
  return true;
}

void bb::heapTraceReport() {
  int first = numRises > NUM_RISES ? numRises - NUM_RISES : 0;
  bb::printf("Heap trace: %d allocations moved the heap end up; the last %d:\n", numRises, numRises - first);
  for(int i=first; i<numRises; i++) {
    const Event& e = rises[i % NUM_RISES];
    bb::printf("  %4lu bytes from 0x%08lx, heap end now 0x%08lx\n", (unsigned long)e.size,
               (unsigned long)(e.caller & ~1UL), (unsigned long)e.end);
  }
}

#else

void bb::heapTraceReport() {}
bool bb::heapCheck(const char*) { return true; }

#endif
