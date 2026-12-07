// prodrive_mechanism.hpp - the quantum prodrive 80s's heads, platters and cache
// references: Quantum ProDrive 40S/80S Product Manual 730-00-9302 (sec. 1.2, appendices A-C)

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace happymac {

// where the heads are and when each block passes under them
// times are seconds of machine time
class ProDriveMechanism {
public:
    // --- the drive (sec. 1.2.2, 1.2.3, appendix B) ---
    static constexpr unsigned kCylinders = 834;
    static constexpr unsigned kHeads = 6;
    static constexpr unsigned kOuterCylinders = 590;   // "tracks 0 to 589 contain 35 sectors"
    static constexpr unsigned kOuterSectors = 35;
    static constexpr unsigned kInnerSectors = 28;
    static constexpr unsigned kSparesPerCylinder = 1;  // one per 6-track zone, at its end
    static constexpr unsigned kTrackSkew = 7;          // mode page 3 default
    static constexpr unsigned kCylinderSkew = 15;
    static constexpr double kRpm = 3662.0;
    static constexpr double kHeadSwitch = 3.0e-3;      // sequential head switch
    // typical seeks, settling included
    static constexpr double kSingleTrackSeek = 6.0e-3;
    static constexpr double kThirdStrokeSeek = 20.0e-3;
    static constexpr double kFullStrokeSeek = 35.0e-3;

    // --- discache defaults (table A-1) ---
    static constexpr unsigned kSegments = 4;
    static constexpr unsigned kSegmentBlocks = 32;     // 64 KB in four
    static constexpr unsigned kMaxPrefetch = 16;
    static constexpr unsigned kMinPrefetch = 1;

    struct Place {
        unsigned cylinder = 0, head = 0, sector = 0, sectors = 0;
    };
    // a logical block's track and sector
    static Place place(size_t block);
    // where a block's sector starts, in revolutions
    static double angle(size_t block);
    static double seekTime(unsigned distance);
    static double revolution() { return 60.0 / kRpm; }

    // blocks the medium holds; prefetch stops at the end
    void setBlocks(size_t blocks) { blocks_ = blocks; }

    // a read at `now`: when each block is in the buffer
    std::vector<double> read(double now, size_t first, size_t count);
    // the host has taken the read's block `index` off the bus at `now`; a
    // segment is a ring, so block index + 32 cannot be read before this
    // (5.11.6.2, appendix A). ready, from read(), is moved later if the
    // heads had to stop for it; true if anything moved
    bool taken(size_t index, double now, std::vector<double>& ready);
    // a write at `now`, data in hand: when the last block is written
    double write(double now, size_t first, size_t count);
    // a verify at `now`: the blocks read off the medium, nothing
    // transferred; when the last has passed the head
    double verify(double now, size_t first, size_t count);
    // commands that empty the cache (appendix A)
    void emptyCache();

    unsigned cylinder() const { return cylinder_; }
    unsigned long long seeks() const { return seeks_; }
    unsigned long long hits() const { return hits_; }
    // times the heads waited for the host to make room in a segment
    unsigned long long stalls() const { return stalls_; }

private:
    struct Segment {
        size_t first = 0;
        std::vector<double> ready;
        uint64_t used = 0;
        bool valid = false;
    };

    // the medium in order from `first`, heads free at `t`
    std::vector<double> stream(double t, size_t first, size_t count);
    // a new command stops the prefetch past its minimum
    double stopPrefetch(double now);
    int leastRecent() const;

    size_t blocks_ = 0;
    unsigned cylinder_ = 0, head_ = 0;
    double free_ = 0.0;            // when the heads finish what they do
    Segment segment_[kSegments];
    int active_ = -1;              // the segment being prefetched into
    size_t activeRequested_ = 0;   // its requested blocks
    bool ringing_ = false;         // a read longer than a segment is streaming
    unsigned long long stalls_ = 0;
    uint64_t stamp_ = 0;
    unsigned long long seeks_ = 0, hits_ = 0;
};

}  // namespace happymac
