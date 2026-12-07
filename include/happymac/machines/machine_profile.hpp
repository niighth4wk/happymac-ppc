// machine_profile.hpp - what each machine has, and what it offers
// references: Guide to the Macintosh Family Hardware 2e; Inside Macintosh Vol IV; each machine's developer note and service manual

#pragma once

#include "happymac/devices/video/monitor.hpp"
#include <cstddef>
#include <cstdint>
#include <string>

namespace happymac {

// which macintosh, in order of introduction
enum class MachineKind {
    Macintosh128K,
    Macintosh512K,
    Macintosh512Ke,
    MacintoshPlus,
    MacintoshSE,
    MacintoshSeFdhd,
    MacintoshII,
    MacintoshIIFdhd,
    MacintoshIIx,
    MacintoshIIcx,
    MacintoshSE30,
    MacintoshPortable,
    MacintoshIIci,
    MacintoshIIfx,
    MacintoshPowerBook100,
    MacintoshClassic,
    MacintoshLC,
    MacintoshIIsi,
    MacintoshClassicII,
    MacintoshLCII,
    MacintoshQuadra700,
    MacintoshQuadra900,
    MacintoshPowerBook140,
    MacintoshPowerBook170,
    MacintoshPowerBook145,
    MacintoshPowerBook145B,
    MacintoshQuadra950,
    MacintoshIIvx,
    MacintoshIIvi,
    MacintoshPowerBook160,
    MacintoshPowerBook180,
    MacintoshColorClassic,
    // the prototype with the lisa's twiggy drive, listed under "other"
    MacintoshTwiggy,
    MacintoshPowerBook165,
    MacintoshPowerBook165c,
    MacintoshPowerBook180c,
    // the duo 210 and 230, experimental: the pmgr mask rom is a fiction
    MacintoshPowerBookDuo210,
    MacintoshPowerBookDuo230,
    MacintoshPowerBookDuo250,
    // experimental for the same reason
    MacintoshPowerBookDuo270c,
    // the duo 280 and 280c, experimental for the same reason
    MacintoshPowerBookDuo280,
    MacintoshPowerBookDuo280c,
    // the powerbook 150, on the duo 230's board; experimental likewise
    MacintoshPowerBook150,
    // the lc iii
    MacintoshLCIII,
    // the centris 610 and 650
    MacintoshCentris610,
    MacintoshCentris650,
    // the quadra 610, 650 and 800: the same boards
    MacintoshQuadra610,
    MacintoshQuadra650,
    MacintoshQuadra800,
    // the lc 475 and quadra 605: one board
    MacintoshLC475,
    MacintoshQuadra605,
    // the lc 575: the 475's electronics in the 520's case
    MacintoshLC575,
    // the lc 550: the color classic ii's board
    MacintoshLC550,
    // the lc 520 and color classic ii: the same rom's other records
    MacintoshLC520,
    MacintoshColorClassicII,
    // the macintosh tv: its own rom, EAF1678D
    MacintoshTV,
    // the lc 630 and quadra 630: one board
    MacintoshLC630,
    MacintoshQuadra630,
    // the lc 580: the 630s' family with a built-in display
    MacintoshLC580,
    // the quadra 840av and centris 660av: one rom, ymca and psc
    MacintoshQuadra840AV,
    MacintoshCentris660AV,
    // the powerbook 520/540, experimental: the 190's pmgr program
    MacintoshPowerBook520,
    MacintoshPowerBook520c,
    MacintoshPowerBook540,
    MacintoshPowerBook540c,
    // the powerbook 190 and 190cs: its rom downloads the pmgr program
    MacintoshPowerBook190,
    MacintoshPowerBook190cs,
    // the performa 600: the iivx's board without its cache
    MacintoshPerforma600,
    // the power macintosh 6100: a powerpc 601 (DN ch. 1)
    PowerMacintosh6100,
};

// what a machine has, so a feature can be refused, not ignored
// each field is hardware from a source, never a switch or workaround
struct MachineProfile {
    MachineKind kind;
    // what --machine takes, and what the frontend stores
    const char* id;
    const char* name;
    // the processor, for reporting
    const char* processor;

    // --- memory ---
    size_t romSize;
    // the ram configurations built; nothing outside them
    const size_t* ramSizes;
    unsigned ramSizeCount;
    size_t defaultRam;

    // --- input ---
    // the pre-adb keyboard on the via's shift register
    bool hasClassicKeyboard;
    // the pre-adb quadrature mouse
    bool hasQuadratureMouse;
    // apple desktop bus: the se and later
    bool hasAdb;

    // --- storage ---
    unsigned internalFloppyDrives;
    bool hasExternalFloppyPort;
    // an 800K double-sided mechanism, not a 400K
    bool doubleSidedFloppy;
    bool hasScsi;
    // the BBU's pseudo-dma hold-off (GMFH ch. 3); not the plus's pals
    bool hasScsiPseudoDmaHoldoff;
    // a cd-rom bay of its own (iivx, iivi, centris 610/650: id 3)
    bool hasCdRom;

    // --- the rest of the board ---
    bool hasSound;
    // the se's processor-direct slot
    bool hasExpansionSlot;
    // a bus error watchdog: the se's 265 ms (GMFH ch. 3)
    bool hasBusErrorWatchdog;
    unsigned busErrorWatchdogMilliseconds;

    // --- display ---
    // video on the logic board; a ii needs a card (GMFH)
    bool videoOnLogicBoard = true;
    // the se/30's 8 KB video declaration rom (GMFH ch. 12)
    bool videoRomOnLogicBoard = false;
    // a power manager whose microcode is its own image
    bool powerManagerRom = false;
    // egret or cuda, whose firmware is its own image
    bool egretRom = false;
    // an MC68882 on a card the board decodes (lc, iisi, classic ii DNs)
    bool fpuCardOption = false;
    // a sound input jack
    bool hasSoundInput = false;
    // the machine switches its own supply off at shut down
    bool softPowerOff = false;
    // vram the owner can fit, smallest first
    const size_t* videoRamSizes = nullptr;
    unsigned videoRamSizeCount = 0;
    // monitors the built-in video drives, the first connected
    const Monitor* const* monitors = nullptr;
    unsigned monitorCount = 0;
    // a brightness slider for a backlit panel
    bool brightnessSlider = false;
    // a power adapter that can be plugged in or not
    bool powerAdapter = false;
    // a second scsi bus: the quadra 900's two 53C96s, one id space
    bool hasExternalScsiBus = false;
    // the floppy drive is a twiggy; it takes twiggy images
    bool twiggyDrive = false;
    // nubus slots that take a card, by slot number
    const unsigned* nuBusCardSlots = nullptr;
    unsigned nuBusCardSlotCount = 0;
    // a processor-direct slot for the lc ethernet card
    bool pdsCardOption = false;
    // ethernet on the board: sonic or mace; its address is a setting
    bool builtInEthernet = false;
    // scsi disk mode through the hdi-30 adapter (pb 160/180 DN)
    bool scsiDiskMode = false;
    // a colour panel's own declaration rom in slot $C (pb 165c/180c DN)
    bool panelDeclarationRom = false;
    // a duo dock with its own declaration rom (duo DN ch. 14)
    bool dockOption = false;
    // built-in ethernet optional (centris 610/650 DN table 1-1)
    bool optionalEthernet = false;
    // an MC68LC040 may replace the MC68040 (table 1-1)
    bool lc040Option = false;
    // the bay's cd audio enters the codec (lc 520 DN)
    // the machine's cdThroughCodec() says where; unknown: not mixed in
    bool cdAudioThroughCodec = false;
    // the internal drive is ide, not scsi (pb 150 DN)
    bool internalIdeDrive = false;
    // the comm slot takes an ethernet card (lc 630 DN ch. 1)
    bool commSlotEthernet = false;
    // an expansion bay swapped while running (pb 190 DN ch. 4)
    bool expansionBay = false;
    // an optional external video card (pb 190 DN)
    bool videoCardOption = false;
    // the optional parity generator/checker and 9-bit simms (iici DN ch. 3)
    bool parityOption = false;
    // an MC68851 pmmu may replace the amu (the ii board, GMFH ch. 3)
    bool pagedMmuOption = false;

    bool supportsRamSize(size_t bytes) const {
        for (unsigned i = 0; i < ramSizeCount; ++i)
            if (ramSizes[i] == bytes) return true;
        return false;
    }
};

// one size, soldered
inline constexpr size_t kMac128RamSizes[] = { 128u * 1024 };

// soldered, one bank, one size
inline constexpr size_t kMac512RamSizes[] = { 512u * 1024 };

// the plus's five configurations (IM IV)
inline constexpr size_t kPlusRamSizes[] = {
    512u * 1024, 1024u * 1024, 2048u * 1024,
    2560u * 1024, 4096u * 1024,
};

// the se's five (GMFH figure 3-3)
inline constexpr size_t kSeRamSizes[] = {
    512u * 1024, 1024u * 1024, 2048u * 1024,
    2560u * 1024, 4096u * 1024,
};

// bank a, or bank a and b; larger ics in a (GMFH ch. 5; Service
// Technical Procedures vol. two, take-apart 12.17)
inline constexpr size_t kMacIIRamSizes[] = {
    1024u * 1024,          // four 256 Kbit rows
    2048u * 1024,          // eight
    4096u * 1024,          // four 1 Mbit
    5120u * 1024,          // four 1 Mbit, four 256 Kbit
    8192u * 1024,          // eight 1 Mbit
    16384u * 1024,         // four 4 Mbit
    32768u * 1024,         // eight
};
// the ii's own 1987 rom sizes no 4 Mbit simms: apple's five (take-apart 12.17)
inline constexpr size_t kMacIIOriginalRomRamSizes[] = {
    1024u * 1024, 2048u * 1024, 4096u * 1024, 5120u * 1024, 8192u * 1024,
};

// 1 MB soldered; apple's 1 and 4 MB cards; the map's 8 MB of expansion
// (GMFH ch. 5, "a total of 9 MB of system RAM")
inline constexpr size_t kPortableRamSizes[] = {
    1024u * 1024, 2048u * 1024, 5120u * 1024, 9216u * 1024,
};

// two banks of four simms, bank A never empty (IIci DN figure 3-1)
inline constexpr size_t kIIciRamSizes[] = {
    1u * 1024 * 1024, 2u * 1024 * 1024, 4u * 1024 * 1024, 5u * 1024 * 1024,
    8u * 1024 * 1024, 16u * 1024 * 1024, 17u * 1024 * 1024,
    20u * 1024 * 1024, 32u * 1024 * 1024,
};

// two banks of four 1/4/16 MB simms; the rom's fmc sizes (GMFH ch. 5)
inline constexpr size_t kIIfxRamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 16u * 1024 * 1024,
    20u * 1024 * 1024, 32u * 1024 * 1024, 64u * 1024 * 1024,
    68u * 1024 * 1024, 80u * 1024 * 1024, 128u * 1024 * 1024,
};

// 2 MB plus a 2, 4 or 6 MB card (pb 100 and 140 DNs)
inline constexpr size_t kPowerBook140RamSizes[] = {
    2u * 1024 * 1024, 4u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024,
};
// 4 MB plus a 2 or 4 MB card (pb 145B DN)
inline constexpr size_t kPowerBook145BRamSizes[] = {
    4u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024,
};
// 4 MB plus 2-10 MB cards in 2 MB banks (pb 160/180 DN)
inline constexpr size_t kPowerBook160RamSizes[] = {
    4u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024, 10u * 1024 * 1024,
    12u * 1024 * 1024, 14u * 1024 * 1024,
};
// 4 MB plus 4, 8 or 16-Mbit cards to 24 MB (duo DN ch. 6)
inline constexpr size_t kPowerBookDuoRamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 12u * 1024 * 1024, 24u * 1024 * 1024,
};
// 4 MB plus cards to 32 MB (duo 270c DN)
inline constexpr size_t kPowerBookDuo270cRamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 12u * 1024 * 1024, 24u * 1024 * 1024,
    32u * 1024 * 1024,
};
// 4 MB plus cards to 40 MB; the rom walks eight banks (duo 280 DN)
inline constexpr size_t kPowerBookDuo280RamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 12u * 1024 * 1024, 24u * 1024 * 1024,
    32u * 1024 * 1024, 40u * 1024 * 1024,
};
// 4 MB plus duo cards to 40 MB (pb 150 DN)
inline constexpr size_t kPowerBook150RamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 12u * 1024 * 1024, 24u * 1024 * 1024,
    32u * 1024 * 1024, 40u * 1024 * 1024,
};
// 4 MB plus cards of 2-4 banks, to 36 MB (pb 520/540 DN)
inline constexpr size_t kPowerBook500RamSizes[] = {
    4u * 1024 * 1024, 12u * 1024 * 1024, 16u * 1024 * 1024, 20u * 1024 * 1024,
    28u * 1024 * 1024, 36u * 1024 * 1024,
};
// 4 or 8 MB plus a card to 40 MB (pb 190 DN)
inline constexpr size_t kPowerBook190RamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 12u * 1024 * 1024, 16u * 1024 * 1024,
    24u * 1024 * 1024, 40u * 1024 * 1024,
};
inline constexpr size_t kPowerBook100RamSizes[] = {
    2u * 1024 * 1024, 4u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024,
};

// 1 MB, 2, 2.5 or 4 MB with the card (Classic DN)
inline constexpr size_t kClassicRamSizes[] = {
    1024u * 1024, 2048u * 1024, 2560u * 1024, 4096u * 1024,
};

// 2 MB soldered, 4 or 10 MB with simms (LC DN)
inline constexpr size_t kLcRamSizes[] = {
    2048u * 1024, 4096u * 1024, 10240u * 1024,
};

// 1 MB, plus four simms: 1-17 MB (STP table 1)
inline constexpr size_t kIIsiRamSizes[] = {
    1u * 1024 * 1024, 2u * 1024 * 1024, 3u * 1024 * 1024, 5u * 1024 * 1024,
    9u * 1024 * 1024, 17u * 1024 * 1024,
};

// 2 MB soldered, 4, 6 or 10 MB (Classic II DN)
inline constexpr size_t kClassicIIRamSizes[] = {
    2u * 1024 * 1024, 4u * 1024 * 1024, 6u * 1024 * 1024, 10u * 1024 * 1024,
};

// 4 MB soldered, 6, 8 or 10 MB (LC II DN)
inline constexpr size_t kLcIIRamSizes[] = {
    4u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024, 10u * 1024 * 1024,
};

// 4 MB soldered, four simms of one size: to 68 MB (IIvx DN)
inline constexpr size_t kIIvxRamSizes[] = {
    4u * 1024 * 1024, 5u * 1024 * 1024, 8u * 1024 * 1024, 12u * 1024 * 1024,
    20u * 1024 * 1024, 68u * 1024 * 1024,
};
// 512 KB or 1 MB of vram (IIvx DN)
inline constexpr size_t kIIvxVideoRamSizes[] = {512u * 1024, 1024u * 1024};
// vga is not offered: its parameter ram setting is unknown
// slots $C-$E: the iici's, iivx's and iivi's (GMFH ch. 4)
inline constexpr unsigned kNuBusSlotsCDE[] = {0xC, 0xD, 0xE};
// slots $A-$E beside the video card in $9 (GMFH ch. 3)
inline constexpr unsigned kNuBusSlotsAToE[] = {0xA, 0xB, 0xC, 0xD, 0xE};
// the iicx's $A-$B beside $9 (GMFH ch. 3)
inline constexpr unsigned kNuBusSlotsAB[] = {0xA, 0xB};
// the quadra 700's $D-$E (DN ch. 2); the 900/950's $A-$E
inline constexpr unsigned kNuBusSlotsDE[] = {0xD, 0xE};
// the centris 610's one slot, $E (DN ch. 2)
inline constexpr unsigned kNuBusSlotsE[] = {0xE};
// the iisi's one, through its nubus adapter card
inline constexpr unsigned kNuBusSlots9[] = {0x9};

// 256 KB vram, a simm to 512 KB (Color Classic DN)
inline constexpr size_t kColorClassicVideoRamSizes[] = {256u * 1024, 512u * 1024};

// 4 MB plus one simm: to 36 MB (LC III DN table 1-2)
inline constexpr size_t kLcIIIRamSizes[] = {
    4u * 1024 * 1024, 5u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024,
    12u * 1024 * 1024, 20u * 1024 * 1024, 36u * 1024 * 1024,
};
// 4 MB plus two simm slots: every sum (LC 580 Service Source)
inline constexpr size_t kLc580RamSizes[] = {
    4u * 1024 * 1024, 5u * 1024 * 1024, 6u * 1024 * 1024, 7u * 1024 * 1024,
    8u * 1024 * 1024, 9u * 1024 * 1024, 10u * 1024 * 1024, 12u * 1024 * 1024,
    13u * 1024 * 1024, 16u * 1024 * 1024, 20u * 1024 * 1024, 21u * 1024 * 1024,
    22u * 1024 * 1024, 24u * 1024 * 1024, 28u * 1024 * 1024, 36u * 1024 * 1024,
    37u * 1024 * 1024, 40u * 1024 * 1024, 52u * 1024 * 1024,
};
// 4 MB plus a 1, 2 or 4 MB simm (Macintosh TV Service Source)
inline constexpr size_t kMacTvRamSizes[] = {
    4u * 1024 * 1024, 5u * 1024 * 1024, 6u * 1024 * 1024, 8u * 1024 * 1024,
};
// 512 KB vram, no simm
inline constexpr size_t kMacTvVideoRamSizes[] = {512u * 1024};
// 512 KB vram, a simm to 768 KB (LC III DN)
inline constexpr size_t kLcIIIVideoRamSizes[] = {512u * 1024, 768u * 1024};

// 4 MB plus up to two 4-32 MB simms (Centris DN ch. 2; LC 475 DN)
inline constexpr size_t kCentris610RamSizes[] = {
    4u * 1024 * 1024,  8u * 1024 * 1024,  12u * 1024 * 1024, 16u * 1024 * 1024,
    20u * 1024 * 1024, 24u * 1024 * 1024, 28u * 1024 * 1024, 36u * 1024 * 1024,
    40u * 1024 * 1024, 44u * 1024 * 1024, 52u * 1024 * 1024, 68u * 1024 * 1024,
};
// 4 or 8 MB plus up to four simms (Centris DN)
inline constexpr size_t kCentris650RamSizes[] = {
    4u * 1024 * 1024,   8u * 1024 * 1024,   12u * 1024 * 1024,  16u * 1024 * 1024,
    20u * 1024 * 1024,  24u * 1024 * 1024,  28u * 1024 * 1024,  32u * 1024 * 1024,
    36u * 1024 * 1024,  40u * 1024 * 1024,  44u * 1024 * 1024,  48u * 1024 * 1024,
    52u * 1024 * 1024,  56u * 1024 * 1024,  60u * 1024 * 1024,  64u * 1024 * 1024,
    68u * 1024 * 1024,  72u * 1024 * 1024,  76u * 1024 * 1024,  80u * 1024 * 1024,
    84u * 1024 * 1024,  88u * 1024 * 1024,  92u * 1024 * 1024,  96u * 1024 * 1024,
    100u * 1024 * 1024, 104u * 1024 * 1024, 108u * 1024 * 1024, 112u * 1024 * 1024,
    116u * 1024 * 1024, 120u * 1024 * 1024, 132u * 1024 * 1024, 136u * 1024 * 1024,
};
// 8 MB plus up to four simms (Centris DN)
inline constexpr size_t kQuadra800RamSizes[] = {
    8u * 1024 * 1024,   12u * 1024 * 1024,  16u * 1024 * 1024,  20u * 1024 * 1024,
    24u * 1024 * 1024,  28u * 1024 * 1024,  32u * 1024 * 1024,  36u * 1024 * 1024,
    40u * 1024 * 1024,  44u * 1024 * 1024,  48u * 1024 * 1024,  52u * 1024 * 1024,
    56u * 1024 * 1024,  60u * 1024 * 1024,  64u * 1024 * 1024,  68u * 1024 * 1024,
    72u * 1024 * 1024,  76u * 1024 * 1024,  80u * 1024 * 1024,  84u * 1024 * 1024,
    88u * 1024 * 1024,  92u * 1024 * 1024,  96u * 1024 * 1024,  104u * 1024 * 1024,
    108u * 1024 * 1024, 112u * 1024 * 1024, 120u * 1024 * 1024, 136u * 1024 * 1024,
};
// 512 KB vram, expandable to 1 MB (Centris DN)
inline constexpr size_t kCentrisVideoRamSizes[] = {512u * 1024, 1024u * 1024};
// the centris's monitors (DN table 1-4); ntsc and pal not offered
inline constexpr const Monitor* kCentrisMonitors[] = {
    &kMonitor13InchRgb, &kMonitor12InchRgb, &kMonitorPortrait, &kMonitor16InchRgb,
    &kMonitor19InchRgb, &kMonitor21InchRgb, &kMonitorTwoPage, &kMonitorVga,
};

// valkyrie's monitors (LC 630 DN table 3-11)
inline constexpr const Monitor* kValkyrieMonitors[] = {
    &kMonitor13InchRgb, &kMonitor12InchRgb, &kMonitorVga, &kMonitor16InchRgb,
};
// 1 MB display memory, not expandable (LC 630 DN ch. 2)
inline constexpr size_t kValkyrieVideoRamSizes[] = {1024u * 1024};

// the 6100's built-in video (DN table 3-8; the audiovision 14 is a 13-inch rgb)
inline constexpr const Monitor* kPowerMac6100Monitors[] = {
    &kMonitor13InchRgb, &kMonitor12InchRgb, &kMonitorPortrait, &kMonitor16InchRgb,
    &kMonitorVga,
};

// the pb 160/180's monitors (DN table 1-8); none attached first
inline constexpr const Monitor* kPowerBook160Monitors[] = {
    &kMonitorNone, &kMonitor12InchRgb, &kMonitor13InchRgb, &kMonitorPortrait,
    &kMonitorVga, &kMonitor16InchRgb,
};

// the pb 190 video card's monitors (DN tables 4-11, 4-13); none first
inline constexpr const Monitor* kPowerBook190Monitors[] = {
    &kMonitorNone, &kMonitor12InchRgb, &kMonitor13InchRgb, &kMonitorPortrait,
    &kMonitorVga, &kMonitor16InchRgb,
};

// the lc iii's monitors (DN tables 1-4, 1-6)
inline constexpr const Monitor* kLcIIIMonitors[] = {
    &kMonitor13InchRgb, &kMonitor12InchRgb, &kMonitorVga, &kMonitorPortrait,
    &kMonitor16InchRgb,
};

// the rbv's monitors (IIci DN table 5-2, GMFH table 12-8); the 12" b&w shares the 13"'s code
inline constexpr const Monitor* kRbvMonitors[] = {
    &kMonitor13InchRgb, &kMonitorPortrait,
};
// the iisi's add the 12-inch rgb (IIsi DN table 4-2)
inline constexpr const Monitor* kIIsiMonitors[] = {
    &kMonitor13InchRgb, &kMonitorPortrait, &kMonitor12InchRgb,
};

// the v8's monitors (LC II DN ch. 1): the 12-inch and 13-inch rgb
inline constexpr const Monitor* kV8Monitors[] = {
    &kMonitor12InchRgb, &kMonitor13InchRgb,
};

inline constexpr const Monitor* kIIvxMonitors[] = {
    &kMonitor13InchRgb, &kMonitor12InchRgb,
};

// 4 MB soldered, four simms of 1 or 4 MB (Quadra 700 DN)
// vram: one, two or four banks (table 1-1)
inline constexpr size_t kQuadra700VideoRamSizes[] = {512u * 1024, 1024u * 1024, 2048u * 1024};
// dafb's monitors, by sResource pair; the 12-inch not offered
inline constexpr const Monitor* kQuadra700Monitors[] = {
    &kMonitor13InchRgb, &kMonitorPortrait, &kMonitorTwoPage,
    &kMonitor16InchRgb, &kMonitor21InchRgb, &kMonitorVga,
    &kMonitorNtsc, &kMonitorPal,
};
// four banks of four 1 or 4 MB simms: 4 to 64 MB (072-0228 5.2)
inline constexpr size_t kQuadra900RamSizes[] = {
    4u * 1024 * 1024,  8u * 1024 * 1024,  12u * 1024 * 1024, 16u * 1024 * 1024,
    20u * 1024 * 1024, 24u * 1024 * 1024, 28u * 1024 * 1024, 32u * 1024 * 1024,
    36u * 1024 * 1024, 40u * 1024 * 1024, 48u * 1024 * 1024, 52u * 1024 * 1024,
    64u * 1024 * 1024,
};
// 1 MB vram, 2 MB expanded (072-0228 5.4)
inline constexpr size_t kQuadra900VideoRamSizes[] = {1024u * 1024, 2048u * 1024};
inline constexpr size_t kQuadra700RamSizes[] = {
    4u * 1024 * 1024, 8u * 1024 * 1024, 20u * 1024 * 1024,
};
// all ram on simms, four sockets, to 128 MB (840AV DN ch. 2)
// simm sizes taken as the centris's; the 660AV uses the 610's sums
inline constexpr size_t kQuadra840avRamSizes[] = {
    4u * 1024 * 1024,   8u * 1024 * 1024,   12u * 1024 * 1024,  16u * 1024 * 1024,
    20u * 1024 * 1024,  24u * 1024 * 1024,  28u * 1024 * 1024,  32u * 1024 * 1024,
    36u * 1024 * 1024,  40u * 1024 * 1024,  44u * 1024 * 1024,  48u * 1024 * 1024,
    52u * 1024 * 1024,  56u * 1024 * 1024,  60u * 1024 * 1024,  64u * 1024 * 1024,
    68u * 1024 * 1024,  72u * 1024 * 1024,  76u * 1024 * 1024,  80u * 1024 * 1024,
    84u * 1024 * 1024,  88u * 1024 * 1024,  96u * 1024 * 1024,  100u * 1024 * 1024,
    104u * 1024 * 1024, 112u * 1024 * 1024, 128u * 1024 * 1024,
};
// 1 or 2 MB vram on the 840av; 1 MB on the 660av (DN ch. 2)
inline constexpr size_t kQuadra840avVideoRamSizes[] = {1024u * 1024, 2048u * 1024};

// 8 MB soldered plus a pair of 2, 4, 8, 16 or 32 MB simms: to 72 MB (DN ch. 4, table 1-2)
inline constexpr size_t kPowerMac6100RamSizes[] = {
    8u * 1024 * 1024,  12u * 1024 * 1024, 16u * 1024 * 1024,
    24u * 1024 * 1024, 40u * 1024 * 1024, 72u * 1024 * 1024,
};

inline constexpr MachineProfile kMachineProfiles[] = {
    {
        // the power macintosh 6100: a powerpc 601 at 60 MHz, cuda, the amic (DN ch. 1-2)
        // the amic's sound input and its ethernet dma are not built
        MachineKind::PowerMacintosh6100, "pm6100", "Power Macintosh 6100", "PowerPC 601",
        /*romSize*/ 4096u * 1024,
        kPowerMac6100RamSizes, 6, 8192u * 1024,
        /*hasClassicKeyboard*/ false,
        /*hasQuadratureMouse*/ false,
        /*hasAdb*/ true,
        /*internalFloppyDrives*/ 1,
        /*hasExternalFloppyPort*/ false,
        /*doubleSidedFloppy*/ true,
        /*hasScsi*/ true,
        /*hasScsiPseudoDmaHoldoff*/ false,
        /*hasCdRom*/ true,  // a space for one cd-rom drive (DN table 3-4)
        /*hasSound*/ true,
        /*hasExpansionSlot*/ true,
        /*hasBusErrorWatchdog*/ false,
        /*busErrorWatchdogMilliseconds*/ 0,
        /*videoOnLogicBoard*/ true,
        /*videoRomOnLogicBoard*/ false,
        /*powerManagerRom*/ false,
        /*egretRom*/ true,
        /*fpuCardOption*/ false,
        /*hasSoundInput*/ false,
        /*softPowerOff*/ true,
        nullptr, 0,
        kPowerMac6100Monitors, 5,
        /*brightnessSlider*/ false,
        /*powerAdapter*/ false,
        /*hasExternalScsiBus*/ false,
        /*twiggyDrive*/ false,
        kNuBusSlotsE, 1,  // through the nubus adapter card in the pds slot (DN ch. 4)
        /*pdsCardOption*/ false,
        /*builtInEthernet*/ true,  // MACE in curio
    },
};

inline const MachineProfile& profileFor(MachineKind kind) {
    for (const MachineProfile& p : kMachineProfiles)
        if (p.kind == kind) return p;
    return kMachineProfiles[0];
}

// a machine by --machine name; null if unknown
inline const MachineProfile* profileForId(const std::string& id) {
    for (const MachineProfile& p : kMachineProfiles)
        if (id == p.id) return &p;
    return nullptr;
}

}  // namespace happymac
