#if !defined(BBHEAPTRACE_H)
#define BBHEAPTRACE_H

// Heap tracing (SAMD only, off unless built with -DBB_HEAP_TRACE=1 plus the linker wraps listed in BBHeapTrace.cpp).
#if !defined(BB_HEAP_TRACE)
#define BB_HEAP_TRACE 0
#endif

namespace bb {
// Prints the allocations that moved the heap end up (nothing without BB_HEAP_TRACE).
void heapTraceReport();
// Walks the heap; on the first damage found prints a report once ("where": what ran last). True if intact.
bool heapCheck(const char* where);
}

#endif // BBHEAPTRACE_H
