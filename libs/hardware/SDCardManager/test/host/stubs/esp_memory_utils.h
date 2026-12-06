#pragma once
#include <cstdint>
// Lets a test choose whether a caller buffer may take a transfer directly.
inline bool callerBufferIsDma = false;
inline bool esp_ptr_dma_capable(const void*) { return callerBufferIsDma; }
