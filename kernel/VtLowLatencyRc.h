// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Freestanding low-latency software rate-control policy, LTR/RPS reference
// tracker, and DecodedPictureBuffer report builder for SM8550 QcomIris
// (vpu30_4v) VideoToolbox paravirtualized H.264 / HEVC hardware encoding.
//
// Zero heap allocations, zero floating-point instructions (-mgeneral-regs-only
// safe), and aligned with QcomIris/src/IrisSession.c capability bounds:
//   - QcomIrisCapFrameRcEnable = 0 -> HFI_RC_OFF (3)
//   - QcomIrisCap{I,P,B}FrameQp{H264,Hevc}: [1..51], HFI_PROP_QP_PACKED
//   - QcomIrisCapLtrCount: [0..2], HFI_PROP_LTR_COUNT
//   - QcomIrisCapMarkLtr: [-1..1], HFI_PROP_LTR_MARK
//   - QcomIrisCapUseLtr: [0..3] bitmask, HFI_PROP_LTR_USE
//   - QcomIrisCapLayerType{H264,Hevc} = 1 (HFI_HIER_P_SLIDING_WINDOW)
//   - QcomIrisCapLayerCount{H264,Hevc}: [0..2] for 2-layer low-latency RC

#ifndef QCOM_IRIS_VT_LOW_LATENCY_RC_H
#define QCOM_IRIS_VT_LOW_LATENCY_RC_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

namespace qcomiris_vt_ll {

// Apple AVE paravirtualized encoder identifiers used when macOS
// VCPRateControlSession requests EnableLowLatencyRateControl.
static constexpr const char *kAppleAveAvcEncoderId = "com.apple.videotoolbox.videoencoder.ave.avc";
static constexpr const char *kAppleAveHevcEncoderId = "com.apple.videotoolbox.videoencoder.ave.hevc";

// Legacy UniXNU identifiers (selected via boot-arg vt-enc-ave-id=0).
static constexpr const char *kLegacyIrisAvcEncoderId = "com.unixnu.videoencoder.iris.avc";
static constexpr const char *kLegacyIrisHevcEncoderId = "com.unixnu.videoencoder.iris.hevc";

// SM8550 Iris VPU 3.0 (vpu30_4v) bounds from QcomIris/src/IrisSession.c.
static constexpr uint32_t kMaxLtrSlots = 2u;         // QcomIrisCapLtrCount max = 2
static constexpr uint32_t kMaxTemporalLayers = 2u;   // 2-layer low-latency hierarchy
static constexpr uint32_t kMinQpSm8550 = 1u;         // QcomIrisCap*FrameQp* min = 1
static constexpr uint32_t kMaxQpSm8550 = 51u;        // QcomIrisCap*FrameQp* max = 51
static constexpr uint32_t kDefaultQpSm8550 = 20u;    // QcomIrisCap*FrameQp* default = 20
static constexpr int32_t  kVtParameterErr = -12902;

static inline const char *encoderIdForCodec(bool isHevc, bool aveCompat) {
    if (aveCompat) {
        return isHevc ? kAppleAveHevcEncoderId : kAppleAveAvcEncoderId;
    }
    return isHevc ? kLegacyIrisHevcEncoderId : kLegacyIrisAvcEncoderId;
}

struct SessionRcConfig {
    bool userRefForFacetime = false;   // EnableUserRefForFacetime (triggers HFI_RC_OFF)
    bool useLongTermRef = false;       // UseLongTermReference
    uint32_t temporalLayers = 0;       // NumberOfTemporalLayers (clamped to [0..2])

    bool applyProperty(const char *name, bool boolVal, int64_t intVal) {
        if (!name) return false;
        if (strcmp(name, "EnableUserRefForFacetime") == 0) {
            userRefForFacetime = boolVal;
            return true;
        }
        if (strcmp(name, "UseLongTermReference") == 0) {
            useLongTermRef = boolVal;
            return true;
        }
        if (strcmp(name, "NumberOfTemporalLayers") == 0) {
            if (intVal <= 0) temporalLayers = 0;
            else if (intVal > (int64_t)kMaxTemporalLayers) temporalLayers = kMaxTemporalLayers;
            else temporalLayers = (uint32_t)intVal;
            return true;
        }
        return false;
    }

    bool clientRateControl() const { return userRefForFacetime; }
    uint32_t ltrSlotCount() const { return (userRefForFacetime || useLongTermRef) ? kMaxLtrSlots : 0u; }
    uint32_t hfiLayerCount() const { return temporalLayers >= 2u ? 2u : 0u; }
};

// Parsed per-frame options from efrm ,fpr plist.
struct FrameRcInput {
    // Note: V4L2 CidForceKeyFrame triggers an IDR sync frame in HFI Gen2 firmware,
    // so both UserFrameType == 0 (I) and 3 (IDR) reset the firmware DPB.
    bool forceKey = false;        // EncoderForceKeyframe or UserFrameType in {0 (I), 3 (IDR)}
    bool attachDpb = false;       // AttachDPB
    bool nonReference = false;    // RequestNonReferenceFrame
    bool markLtr = false;         // MarkCurrentFrameAsLTR
    bool hasSliceQp = false;      // SliceQP key present (0 clamps to kMinQpSm8550)
    uint32_t sliceQp = 0;         // Raw SliceQP [0..63] before SM8550 [1..51] clamping
    int64_t ltrReplaceFrame = -1; // FrameNumForLTRToReplace (-1 = auto empty/LRU slot)
    int64_t refL0[4] = {};        // ReferenceL0[*].ReferenceFrameNumDriver
    uint32_t refL0Count = 0;

    // HEVC RPSInfo tracking (ShortTermRefPicSetIdx or RPSData.DeltaPOCS0Minus1).
    static constexpr uint32_t kMaxRps = 16u;
    bool hasRps = false;
    bool hasPocLsb = false;
    uint32_t pocLsb = 0;
    uint32_t pocMask = 0xffffffffu; // MaxPicOrderCntLsb - 1 if known, else 0xffffffffu
    uint32_t rpsCount = 0;
    uint32_t rpsDeltaBack[kMaxRps] = {};

    bool rpsKeepsOrder(uint32_t picOrder, uint32_t mask) const {
        for (uint32_t i = 0; i < rpsCount && i < kMaxRps; ++i) {
            if (((pocLsb - picOrder) & mask) == rpsDeltaBack[i]) return true;
        }
        return false;
    }
};

// Resulting per-frame HFI Gen2 commands for QcomIris/src/IrisSession.c.
struct FrameHfiPlan {
    bool requestSyncFrame = false;
    bool setQp = false;
    uint32_t qp = kDefaultQpSm8550;
    int32_t markLtrSlot = -1;     // QcomIrisCapMarkLtr [-1..1]
    uint32_t useLtrMask = 0;      // QcomIrisCapUseLtr [0..3] bitmask
    int32_t plannedFrameNum = -1; // assigned tracker frameNumber for frame-aware drop invalidation
};

struct DpbEntry {
    int32_t frameNumber = -1;
    uint32_t refType = 0;         // 0 = short-term, 1 = long-term
    uint32_t pocOrder = 0;
};

struct DpbReport {
    static constexpr uint32_t kMaxEntries = 16u;
    DpbEntry entries[kMaxEntries] = {};
    uint32_t count = 0;

    // macOS VCPRateControlSession reads NumberOfReferenceFrames = count - 1
    // (excludes the newly coded picture or adds +1 on parse).
    int32_t wireNumberOfReferenceFrames() const {
        return count > 0 ? (int32_t)(count - 1u) : 0;
    }

    bool pushFront(const DpbEntry &e) {
        if (e.frameNumber < 0) return false;
        const uint32_t newCount = count < kMaxEntries ? (count + 1u) : kMaxEntries;
        for (uint32_t i = newCount - 1u; i > 0; --i) entries[i] = entries[i - 1u];
        entries[0] = e;
        count = newCount;
        return true;
    }
};

// Tracks pictures held by SM8550 Iris firmware (last short-term ref + up to 2 LTR slots)
// plus the DPB history reported back to macOS VCPRateControlSession.
class LowLatencyRefTracker {
public:
    void reset() {
        nextFrameNum_ = 0;
        lastShortTerm_ = -1;
        for (uint32_t i = 0; i < kMaxLtrSlots; ++i) {
            ltrFrame_[i] = -1;
            ltrAge_[i] = 0;
        }
        ageTick_ = 0;
        historyCount_ = 0;
        hasLastPoc_ = false;
        lastPocLsb_ = 0;
        maxSeenPocLsb_ = 0;
        inferredPocMask_ = 0xffffffffu;
    }

    // Called when the encoder worker drops a specific queued frame asynchronously (surface wait
    // timeout, copy/range failure, queue error, timeout drain, or firmware BufFlagError).
    // Clears the exact dropped frame's LTR slot (if marked), matching lastShortTerm_, and history_
    // entry without disturbing unrelated live short-term or LTR pictures.
    void invalidateDroppedFrame(int32_t droppedFrame, int32_t markedLtrSlot) {
        if (droppedFrame < 0) return;
        if (markedLtrSlot >= 0 && uint32_t(markedLtrSlot) < kMaxLtrSlots &&
            ltrFrame_[markedLtrSlot] == droppedFrame) {
            ltrFrame_[markedLtrSlot] = -1;
            ltrAge_[markedLtrSlot] = 0;
        }
        if (lastShortTerm_ == droppedFrame) {
            lastShortTerm_ = -1;
        }
        uint32_t kept = 0;
        for (uint32_t i = 0; i < historyCount_; ++i) {
            if (history_[i].frameNumber == droppedFrame) continue;
            history_[kept++] = history_[i];
        }
        historyCount_ = kept;
    }

    // Strong transaction safety: validates ReferenceL0 and FrameNumForLTRToReplace BEFORE
    // mutating any tracker state. Returns 0 on success, or kVtParameterErr (-12902) on invalid
    // reference or missing LTR replacement target.
    int planFrame(const FrameRcInput &in, uint32_t activeLtrSlots,
                  FrameHfiPlan &outPlan, DpbReport &outDpb) {
        outPlan = FrameHfiPlan{};
        outDpb = DpbReport{};
        if (activeLtrSlots > kMaxLtrSlots) activeLtrSlots = kMaxLtrSlots;

        // 1. Validate ReferenceL0 before any mutation.
        uint32_t useMask = 0;
        if (!in.forceKey && in.refL0Count > 0) {
            if (in.refL0Count > 4u) return kVtParameterErr;
            for (uint32_t i = 0; i < in.refL0Count; ++i) {
                const int64_t want = in.refL0[i];
                bool found = (want == lastShortTerm_ && lastShortTerm_ >= 0);
                for (uint32_t s = 0; s < activeLtrSlots; ++s) {
                    if (ltrFrame_[s] >= 0 && want == ltrFrame_[s]) {
                        useMask |= (1u << s);
                        found = true;
                    }
                }
                if (!found) {
                    return kVtParameterErr;
                }
            }
        }

        // 2. Validate explicit FrameNumForLTRToReplace before any mutation (no silent fallback).
        int32_t explicitReplaceSlot = -1;
        if (in.ltrReplaceFrame < -1) {
            return kVtParameterErr;
        }
        if (in.markLtr && in.ltrReplaceFrame >= 0) {
            if (in.forceKey || activeLtrSlots == 0) {
                // IDR clears existing LTR slots before coding the new frame, and activeLtrSlots==0
                // has no surviving LTR slots to replace.
                return kVtParameterErr;
            }
            for (uint32_t s = 0; s < activeLtrSlots; ++s) {
                if (ltrFrame_[s] >= 0 && ltrFrame_[s] == in.ltrReplaceFrame) {
                    explicitReplaceSlot = (int32_t)s;
                    break;
                }
            }
            if (explicitReplaceSlot < 0) {
                return kVtParameterErr;
            }
        }

        // 3. Commit state changes now that all inputs are validated.
        if (in.forceKey) {
            lastShortTerm_ = -1;
            for (uint32_t i = 0; i < kMaxLtrSlots; ++i) {
                ltrFrame_[i] = -1;
                ltrAge_[i] = 0;
            }
            historyCount_ = 0;
            hasLastPoc_ = false;
            lastPocLsb_ = 0;
            maxSeenPocLsb_ = 0;
            inferredPocMask_ = 0xffffffffu;
        }

        const int32_t curFrame = (int32_t)(nextFrameNum_ & 0x7fffffffu);
        nextFrameNum_ = (nextFrameNum_ + 1u) & 0x7fffffffu;

        outPlan.plannedFrameNum = curFrame;
        outPlan.requestSyncFrame = in.forceKey;
        if (in.hasSliceQp) {
            uint32_t clamped = in.sliceQp;
            if (clamped < kMinQpSm8550) clamped = kMinQpSm8550;
            if (clamped > kMaxQpSm8550) clamped = kMaxQpSm8550;
            outPlan.setQp = true;
            outPlan.qp = clamped;
        }
        outPlan.useLtrMask = useMask;

        // Track HEVC POCLsb wraparound modulus so modular RPS subtraction never prunes live refs.
        uint32_t activePocMask = in.pocMask;
        if (in.hasPocLsb) {
            if (hasLastPoc_ && in.pocLsb < lastPocLsb_ && activePocMask == 0xffffffffu) {
                uint32_t mod = 16u;
                while (mod <= maxSeenPocLsb_ && mod < (1u << 16)) mod <<= 1;
                inferredPocMask_ = mod - 1u;
            }
            if (in.pocLsb > maxSeenPocLsb_) maxSeenPocLsb_ = in.pocLsb;
            lastPocLsb_ = in.pocLsb;
            hasLastPoc_ = true;
            if (activePocMask == 0xffffffffu) activePocMask = inferredPocMask_;
        }

        // Assign LTR slot if requested and LTR is enabled.
        int32_t markedSlot = -1;
        if (in.markLtr && activeLtrSlots > 0) {
            if (explicitReplaceSlot >= 0) {
                markedSlot = explicitReplaceSlot;
            } else {
                for (uint32_t s = 0; s < activeLtrSlots; ++s) {
                    if (ltrFrame_[s] < 0) {
                        markedSlot = (int32_t)s;
                        break;
                    }
                }
                if (markedSlot < 0) {
                    uint32_t oldest = 0;
                    for (uint32_t s = 1; s < activeLtrSlots; ++s) {
                        if (ltrAge_[s] < ltrAge_[oldest]) oldest = s;
                    }
                    markedSlot = (int32_t)oldest;
                }
            }
            ltrFrame_[markedSlot] = curFrame;
            ltrAge_[markedSlot] = ++ageTick_;
            outPlan.markLtrSlot = markedSlot;
        }

        const bool keepInHistory = (!in.nonReference) || (markedSlot >= 0);
        if (!in.nonReference) {
            lastShortTerm_ = curFrame;
        }
        if (keepInHistory) {
            if (historyCount_ < DpbReport::kMaxEntries) {
                for (uint32_t i = historyCount_; i > 0; --i) history_[i] = history_[i - 1u];
                history_[0] = DpbEntry{curFrame, (markedSlot >= 0) ? 1u : 0u, in.pocLsb};
                ++historyCount_;
            } else {
                // Evict the oldest non-LTR entry so live LTR frames are never silently dropped from DPB.
                uint32_t victim = DpbReport::kMaxEntries - 1u;
                for (uint32_t i = DpbReport::kMaxEntries; i > 0; --i) {
                    if (!isHeldLtr(history_[i - 1u].frameNumber, activeLtrSlots)) {
                        victim = i - 1u;
                        break;
                    }
                }
                if (history_[victim].frameNumber == lastShortTerm_) {
                    lastShortTerm_ = -1;
                }
                for (uint32_t i = victim; i > 0; --i) history_[i] = history_[i - 1u];
                history_[0] = DpbEntry{curFrame, (markedSlot >= 0) ? 1u : 0u, in.pocLsb};
            }
        }

        // Prune history entries evicted from LTR and not kept by HEVC RPS (only when POCLsb is present).
        const uint32_t startIdx = keepInHistory ? 1u : 0u;
        if (in.hasRps && in.hasPocLsb && historyCount_ > startIdx) {
            uint32_t kept = startIdx;
            for (uint32_t i = startIdx; i < historyCount_; ++i) {
                const bool isLiveLtr = isHeldLtr(history_[i].frameNumber, activeLtrSlots);
                if (isLiveLtr || in.rpsKeepsOrder(history_[i].pocOrder, activePocMask)) {
                    history_[kept++] = history_[i];
                }
            }
            historyCount_ = kept;
            if (lastShortTerm_ >= 0) {
                bool stAlive = false;
                for (uint32_t i = 0; i < historyCount_; ++i) {
                    if (history_[i].frameNumber == lastShortTerm_) { stAlive = true; break; }
                }
                if (!stAlive) lastShortTerm_ = -1;
            }
        }

        if (in.attachDpb) {
            if (!keepInHistory) {
                outDpb.pushFront(DpbEntry{curFrame, 0u, in.pocLsb});
            }
            // If !keepInHistory and history_ is full (kMaxEntries), skip the oldest entry that is
            // neither a live LTR nor lastShortTerm_ (falling back to oldest non-LTR) so neither
            // live LTR frames nor the active short-term ref are silently dropped from outDpb.
            uint32_t skipIdx = DpbReport::kMaxEntries;
            if (!keepInHistory && historyCount_ >= DpbReport::kMaxEntries) {
                for (uint32_t i = historyCount_; i > 0; --i) {
                    const int32_t fn = history_[i - 1u].frameNumber;
                    if (!isHeldLtr(fn, activeLtrSlots) && fn != lastShortTerm_) {
                        skipIdx = i - 1u;
                        break;
                    }
                }
                if (skipIdx == DpbReport::kMaxEntries) {
                    for (uint32_t i = historyCount_; i > 0; --i) {
                        if (!isHeldLtr(history_[i - 1u].frameNumber, activeLtrSlots)) {
                            skipIdx = i - 1u;
                            break;
                        }
                    }
                }
            }
            for (uint32_t i = 0; i < historyCount_; ++i) {
                if (i == skipIdx) continue;
                if (outDpb.count >= DpbReport::kMaxEntries) break;
                DpbEntry e = history_[i];
                e.refType = isHeldLtr(e.frameNumber, activeLtrSlots) ? 1u : 0u;
                bool dup = false;
                for (uint32_t j = 0; j < outDpb.count; ++j) {
                    if (outDpb.entries[j].frameNumber == e.frameNumber) { dup = true; break; }
                }
                if (!dup) outDpb.entries[outDpb.count++] = e;
            }
        }
        return 0;
    }

    int32_t lastShortTerm() const { return lastShortTerm_; }
    int32_t ltrSlot(uint32_t s) const { return s < kMaxLtrSlots ? ltrFrame_[s] : -1; }

private:
    bool isHeldLtr(int32_t frameNum, uint32_t activeLtrSlots) const {
        for (uint32_t s = 0; s < activeLtrSlots && s < kMaxLtrSlots; ++s) {
            if (ltrFrame_[s] == frameNum) return true;
        }
        return false;
    }

    uint32_t nextFrameNum_ = 0;
    int32_t lastShortTerm_ = -1;
    int32_t ltrFrame_[kMaxLtrSlots] = {-1, -1};
    uint64_t ltrAge_[kMaxLtrSlots] = {0, 0};
    uint64_t ageTick_ = 0;
    DpbEntry history_[DpbReport::kMaxEntries] = {};
    uint32_t historyCount_ = 0;
    bool hasLastPoc_ = false;
    uint32_t lastPocLsb_ = 0;
    uint32_t maxSeenPocLsb_ = 0;
    uint32_t inferredPocMask_ = 0xffffffffu;
};

} // namespace qcomiris_vt_ll

#endif // QCOM_IRIS_VT_LOW_LATENCY_RC_H
