// prodrive_mechanism.cpp - the quantum prodrive 80s's heads, platters and cache
// references: Quantum ProDrive 40S/80S Product Manual 730-00-9302 (sec. 1.2, appendices A-C)

#include "happymac/devices/scsi/prodrive_mechanism.hpp"

#include <algorithm>
#include <cmath>

namespace happymac {

namespace {

constexpr size_t kOuterPerCylinder =
    ProDriveMechanism::kHeads * ProDriveMechanism::kOuterSectors -
    ProDriveMechanism::kSparesPerCylinder;
constexpr size_t kInnerPerCylinder =
    ProDriveMechanism::kHeads * ProDriveMechanism::kInnerSectors -
    ProDriveMechanism::kSparesPerCylinder;
constexpr size_t kOuterBlocks = ProDriveMechanism::kOuterCylinders * kOuterPerCylinder;
// skew slots from one cylinder's first track to the next's
constexpr unsigned kCylinderSlots =
    (ProDriveMechanism::kHeads - 1) * ProDriveMechanism::kTrackSkew +
    ProDriveMechanism::kCylinderSkew;
// a sector that ends where the next begins is not missed
constexpr double kSlack = 1e-6;

double fraction(double x) { return x - std::floor(x); }

}  // namespace

// --- geometry ---

// blocks run cylinder by cylinder, head 0 first (appendix B);
// past the 80s's last cylinder the inner zone continues
ProDriveMechanism::Place ProDriveMechanism::place(size_t block) {
    Place p;
    size_t rest = 0;
    if (block < kOuterBlocks) {
        p.cylinder = unsigned(block / kOuterPerCylinder);
        rest = block % kOuterPerCylinder;
        p.sectors = kOuterSectors;
    } else {
        p.cylinder = unsigned(kOuterCylinders + (block - kOuterBlocks) / kInnerPerCylinder);
        rest = (block - kOuterBlocks) % kInnerPerCylinder;
        p.sectors = kInnerSectors;
    }
    p.head = unsigned(rest / p.sectors);
    p.sector = unsigned(rest % p.sectors);
    return p;
}

// a track starts its skew after the last sector of the one before
double ProDriveMechanism::angle(size_t block) {
    const Place p = place(block);
    const unsigned outer = std::min(p.cylinder, kOuterCylinders);
    double revs = double(outer) * kCylinderSlots / kOuterSectors;
    if (p.cylinder >= kOuterCylinders)
        revs += double(p.cylinder - kOuterCylinders) * kCylinderSlots / kInnerSectors;
    revs += double(p.head * kTrackSkew + p.sector) / p.sectors;
    return fraction(revs);
}

// piecewise through the measured single, third and full strokes
double ProDriveMechanism::seekTime(unsigned distance) {
    constexpr unsigned kFull = kCylinders - 1;
    constexpr unsigned kThird = (kFull + 1) / 3;
    if (distance == 0) return 0.0;
    if (distance >= kFull) return kFullStrokeSeek;
    if (distance <= kThird)
        return kSingleTrackSeek + (kThirdStrokeSeek - kSingleTrackSeek) *
                                      double(distance - 1) / double(kThird - 1);
    return kThirdStrokeSeek + (kFullStrokeSeek - kThirdStrokeSeek) *
                                  double(distance - kThird) / double(kFull - kThird);
}

// --- the medium ---

std::vector<double> ProDriveMechanism::stream(double t, size_t first, size_t count) {
    std::vector<double> ready;
    ready.reserve(count);
    const double rev = revolution();
    for (size_t b = first; b < first + count; ++b) {
        const Place p = place(b);
        if (p.cylinder != cylinder_) {
            const unsigned d = p.cylinder > cylinder_ ? p.cylinder - cylinder_
                                                      : cylinder_ - p.cylinder;
            t += seekTime(d);
            ++seeks_;
        } else if (p.head != head_) {
            t += kHeadSwitch;
        }
        cylinder_ = p.cylinder;
        head_ = p.head;
        // wait for the sector to come round, then read it
        double wait = fraction(angle(b) - fraction(t / rev));
        if (wait > 1.0 - kSlack) wait = 0.0;
        t += (wait + 1.0 / p.sectors) * rev;
        ready.push_back(t);
    }
    return ready;
}

double ProDriveMechanism::stopPrefetch(double now) {
    if (active_ < 0) return std::max(now, free_);
    Segment& s = segment_[active_];
    // kept: what is read by now, and at least the minimum
    size_t keep = activeRequested_ + kMinPrefetch;
    while (keep < s.ready.size() && s.ready[keep] <= now) ++keep;
    if (keep < s.ready.size()) {
        s.ready.resize(keep);
        const Place p = place(s.first + keep - 1);
        cylinder_ = p.cylinder;
        head_ = p.head;
        free_ = s.ready.back();
    }
    active_ = -1;
    return std::max(now, free_);
}

int ProDriveMechanism::leastRecent() const {
    int best = 0;
    for (int i = 0; i < int(kSegments); ++i) {
        if (!segment_[i].valid) return i;
        if (segment_[i].used < segment_[best].used) best = i;
    }
    return best;
}

std::vector<double> ProDriveMechanism::read(double now, size_t first, size_t count) {
    const double start = stopPrefetch(now);
    ringing_ = false;
    if (count == 0) return {};
    for (Segment& s : segment_) {
        // a ring keeps only its last segment's worth of a longer read
        const size_t kept = s.ready.size() > kSegmentBlocks ? s.ready.size() - kSegmentBlocks : 0;
        if (!s.valid || first < s.first + kept || first + count > s.first + s.ready.size())
            continue;
        // a hit: no seek, no latency
        ++hits_;
        s.used = ++stamp_;
        std::vector<double> ready(count);
        for (size_t i = 0; i < count; ++i)
            ready[i] = std::max(s.ready[first - s.first + i], start);
        return ready;
    }
    // a miss: read, then prefetch into the rest of a segment
    size_t total = count;
    if (count < kSegmentBlocks) total += std::min<size_t>(kMaxPrefetch, kSegmentBlocks - count);
    if (blocks_ != 0 && first + total > blocks_) total = std::max(count, blocks_ - first);
    const int i = leastRecent();
    Segment& s = segment_[i];
    s.first = first;
    s.ready = stream(start, first, total);
    s.used = ++stamp_;
    s.valid = true;
    active_ = i;
    activeRequested_ = count;
    free_ = s.ready.back();
    ringing_ = total > kSegmentBlocks;
    return std::vector<double>(s.ready.begin(), s.ready.begin() + long(count));
}

bool ProDriveMechanism::taken(size_t index, double now, std::vector<double>& ready) {
    if (!ringing_ || active_ < 0) return false;
    Segment& s = segment_[active_];
    const size_t j = index + kSegmentBlocks;
    if (j >= ready.size() || j >= s.ready.size()) return false;
    const double rev = revolution();
    // when the heads would have begun block j: its sector's start
    const double begins = ready[j] - rev / place(s.first + j).sectors;
    if (begins >= now) return false;
    // the ring was full: the heads stopped there, and go on from block j
    // once there is room, when its sector next comes round
    ++stalls_;
    const Place before = place(s.first + j - 1);
    cylinder_ = before.cylinder;
    head_ = before.head;
    const std::vector<double> rest =
        stream(std::max(now, ready[j - 1]), s.first + j, s.ready.size() - j);
    std::copy(rest.begin(), rest.end(), s.ready.begin() + long(j));
    std::copy(rest.begin(), rest.begin() + long(ready.size() - j), ready.begin() + long(j));
    free_ = s.ready.back();
    return true;
}

// write-through; the segment is marked least recently used
double ProDriveMechanism::write(double now, size_t first, size_t count) {
    const double start = stopPrefetch(now);
    if (count == 0) return start;
    for (Segment& s : segment_)
        if (s.valid && first < s.first + s.ready.size() && s.first < first + count)
            s.valid = false;
    const int i = leastRecent();
    Segment& s = segment_[i];
    s.first = first;
    s.ready = stream(start, first, count);
    s.used = 0;
    s.valid = true;
    free_ = s.ready.back();
    return free_;
}

double ProDriveMechanism::verify(double now, size_t first, size_t count) {
    const double start = stopPrefetch(now);
    if (count == 0) return start;
    free_ = stream(start, first, count).back();
    return free_;
}

void ProDriveMechanism::emptyCache() {
    for (Segment& s : segment_) s.valid = false;
    active_ = -1;
}

}  // namespace happymac
