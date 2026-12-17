#if !defined(BBCRASH_H)
#define BBCRASH_H

#if defined(ARDUINO_ARCH_SAMD)

// Crash and memory report on SAMD boards (MKR WiFi 1010; see BBCrash.cpp). Call bb::crash::begin() first thing
// in setup() and bb::crash::report() once the console is up; the console's "crash" command prints it again.
namespace bb {
namespace crash {
  void begin();      // first thing in setup(): takes over what the fault handler left
  void report();     // memory, last reset cause, the last crash (or that there was none)
  bool happened();
  void memReport();  // heap end, stack pointer, free gap
};
};

#endif // ARDUINO_ARCH_SAMD

#endif // BBCRASH_H
