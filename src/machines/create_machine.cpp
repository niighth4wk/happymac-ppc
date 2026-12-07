// create_machine.cpp - the machine a profile names, behind MachineHost
// references: none

#include "machine_hosts.hpp"

namespace happymac {

namespace {

using Family = std::unique_ptr<MachineHost> (*)(MachineKind, RomImage&, size_t,
                                                std::vector<uint8_t>&, unsigned, size_t);
// each family compiles its machines in its own file
constexpr Family kFamilies[] = {
    &createPowermacHost,
};

}  // namespace

std::unique_ptr<MachineHost> createMachine(MachineKind kind, RomImage rom, size_t ramBytes,
                                           std::vector<uint8_t> card, unsigned cardSlot,
                                           size_t videoRamBytes) {
    for (Family family : kFamilies)
        if (auto host = family(kind, rom, ramBytes, card, cardSlot, videoRamBytes))
            return host;
    return nullptr;
}

}  // namespace happymac
