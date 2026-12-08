#pragma once

#define MG_ARCH MG_ARCH_ESP32
#define MG_ENABLE_CUSTOM_CALLOC 1

// Mongoose runs on a tiny 4 KB StaticHeap (see WebSrv.cpp). The default per-connection
// recv buffer (MG_IO_SIZE) is 2 KB, so two simultaneous clients (e.g. the browser dashboard
// plus a host tool) exhaust the pool and the second connection gets an empty reply. Our
// requests are all small (short GET / and JSON WS control frames; the 22 KB page is streamed
// from a static pointer in 512 B chunks, not buffered), so a 512 B IO granularity lets
// ~2-3 connections coexist. Larger frames still grow the buffer via realloc, so this only
// changes the growth increment, not the maximum message size.
#define MG_IO_SIZE 512