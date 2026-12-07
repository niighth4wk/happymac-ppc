// machine_hosts.hpp - the families createMachine asks in turn
// references: none

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "happymac/machines/machine_host.hpp"

namespace happymac {

std::unique_ptr<MachineHost> createPowermacHost(MachineKind kind, RomImage& rom, size_t ramBytes,
    std::vector<uint8_t>& card, unsigned cardSlot, size_t videoRamBytes);

}  // namespace happymac
