// nubus_slots.hpp - the cards in a machine's nubus slots
// references: GMFH ch. 3, table 4-9; Macintosh IIvx Developer Note; Designing Cards and Drivers

#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "happymac/devices/expansion/ethertalk_nb_card.hpp"
#include "happymac/devices/video/toby_frame_buffer.hpp"
#include "happymac/machines/machine.hpp"

namespace happymac {

class HappyMacDisplayCard;  // not in this build

// a card for one slot: slot and declaration rom
// board id 8 is the ethertalk nb; else the video card
// no rom and a width: the display card (experimental)
struct NuBusFit {
    unsigned slot = 0;
    std::vector<uint8_t> declarationRom;
    unsigned displayWidth = 0;
    unsigned displayHeight = 0;
};

// the cards in a machine's nubus slots
// an empty slot has no rule: a bus error
// a card's timing starts at power-on
class NuBusCardSet {
public:
    // fit cards; refusals reported, not hidden
    void fit(Machine& machine, const std::vector<NuBusFit>& fits, unsigned first,
             unsigned count, const std::function<Signal&(unsigned)>& lineFor) {
        for (const NuBusFit& f : fits) {
            const bool onBoard = f.slot >= first && f.slot < first + count;
            if (!onBoard || f.declarationRom.empty() || occupied(f.slot)) {
                refused_.push_back(f.slot);
                continue;
            }
            if (NuBusCard("probe", f.slot, f.declarationRom).boardId() == EtherTalkNbCard::kBoardId) {
                auto card = std::make_unique<EtherTalkNbCard>(
                    std::string("EtherTalk NB card, slot $") + hexDigit(f.slot), f.slot,
                    f.declarationRom);
                card->attachClock(machine);
                addRule(machine, *card);
                card->attachInterrupt(lineFor(f.slot - first));
                ethernetCards_.push_back(std::move(card));
                continue;
            }
            auto card = std::make_unique<TobyFrameBuffer>(
                std::string("NuBus card, slot $") + hexDigit(f.slot), f.slot,
                f.declarationRom);
            card->attachClock(machine);
            addRule(machine, *card);
            card->attachInterrupt(lineFor(f.slot - first));
            cards_.push_back(std::move(card));
        }
    }

    // reset reaches the cards (nubus /RESET)
    void reset() {
        for (auto& card : cards_) card->reset();
        for (auto& card : ethernetCards_) card->reset();
    }

    // a slot the machine fills itself
    void reserve(unsigned slot) { reserved_.push_back(slot); }
    // a card the machine cannot take
    void refuse(unsigned slot) { refused_.push_back(slot); }

    // start every card's oscillator
    void start() {
        for (auto& card : cards_) card->start();
    }

    // every card with a picture: the video cards
    size_t screens() const { return cards_.size(); }
    unsigned screenSlot(size_t i) const { return cards_[i]->slot(); }
    unsigned long long screenFrameCount(size_t i) const { return cards_[i]->frameCount(); }
    HappyMacDisplayCard* displayCard(size_t) { return nullptr; }

    // the macintosh ii video cards
    size_t size() const { return cards_.size(); }
    TobyFrameBuffer& card(size_t i) { return *cards_[i]; }
    const TobyFrameBuffer& card(size_t i) const { return *cards_[i]; }
    TobyFrameBuffer* at(unsigned slot) {
        for (auto& card : cards_)
            if (card->slot() == slot) return card.get();
        return nullptr;
    }
    // the first ethernet card, or null
    EtherTalkNbCard* ethernetCard() {
        return ethernetCards_.empty() ? nullptr : ethernetCards_.front().get();
    }
    bool occupied(unsigned slot) const {
        for (unsigned r : reserved_)
            if (r == slot) return true;
        for (auto& card : cards_)
            if (card->slot() == slot) return true;
        for (auto& card : ethernetCards_)
            if (card->slot() == slot) return true;
        return false;
    }
    // slots refused
    const std::vector<unsigned>& refused() const { return refused_; }

private:
    static char hexDigit(unsigned v) { return "0123456789ABCDEF"[v & 15u]; }
    static void addRule(Machine& machine, NuBusCard& card) {
        DecodeRule rule;
        rule.name = "NuBus slot";
        rule.significant = 0xFF000000;
        rule.match = card.slotBase();
        rule.select = 0x00FFFFFF;
        rule.modes = MapMode::Any;
        rule.device = &card;
        machine.decoder().addRule(rule);
    }

    std::vector<std::unique_ptr<TobyFrameBuffer>> cards_;
    std::vector<std::unique_ptr<EtherTalkNbCard>> ethernetCards_;
    std::vector<unsigned> refused_;
    std::vector<unsigned> reserved_;
};

// what a card shows, as a frame description
struct NuBusCardFrame {
    const uint8_t* pixels = nullptr;
    unsigned width = 0;
    unsigned height = 0;
    unsigned bytesPerLine = 0;
    unsigned bitsPerPixel = 0;
    const uint8_t* palette = nullptr;
};

inline NuBusCardFrame frameOfCard(const TobyFrameBuffer* card) {
    if (card == nullptr) return {};
    const unsigned depth = card->bitsPerPixel();
    const unsigned stride = card->rowBytes();
    const unsigned base = card->baseByteOffset();
    if (depth == 0 || stride == 0) return {};
    // the frame must fit the card's memory
    const size_t needed =
        size_t(base) + size_t(stride) * TobyFrameBuffer::kVisibleLines;
    if (needed > TobyFrameBuffer::kFrameBufferBytes) return {};
    return {card->frameBuffer() + base, TobyFrameBuffer::kVisiblePixels,
            TobyFrameBuffer::kVisibleLines, stride, depth,
            card->paletteForDepth()};
}

}  // namespace happymac
