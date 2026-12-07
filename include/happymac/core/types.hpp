// types.hpp - addresses, ticks and bus data
// references: none

#pragma once

#include <cstdint>

namespace happymac {

// a guest physical address; 24-bit machines ignore the top
using Address = uint32_t;

// master ticks; 128 bits, as exact rates can be large
__extension__ using Tick = unsigned __int128;

// a data bus value, wide enough for powerpc
using BusData = uint64_t;

}  // namespace happymac
