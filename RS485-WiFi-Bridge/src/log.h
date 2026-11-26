#pragma once
#include "config.h"

// Debug log goes to Serial1 = GPIO2 (TX only). UART0 is used by RS485.
#if DEBUG_LOG
#define LOG_BEGIN() Serial1.begin(115200)
#define LOG(...) Serial1.printf(__VA_ARGS__)
#else
#define LOG_BEGIN() \
  do {              \
  } while (0)
#define LOG(...) \
  do {           \
  } while (0)
#endif
