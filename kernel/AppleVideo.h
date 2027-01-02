// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS AppleAVD (AppleAVDUserClient) and AppleAVE2Driver (AppleAVE2UserClient)
// IOKit kernel bridge backed by Qualcomm Iris VPU via IrisMedia.h.
#ifndef QCOM_IRIS_APPLE_VIDEO_H
#define QCOM_IRIS_APPLE_VIDEO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
class IOMemoryDescriptor;
extern "C" {
#else
struct IOMemoryDescriptor;
#endif

// Optional board Video UBWC companion/materializer layout & callback contract.
// Platforms without Video UBWC companion support (e.g. SM8475 / SM8550 linear-only)
// leave hooks unregistered (default nullptr) and operate cleanly in linear NV12/P010 mode.
enum QcomIrisVideoUbwcFormat {
    kQcomIrisVideoUbwcNone = 0u,
    kQcomIrisVideoUbwcNv12 = 1u, // QC08C (HFI_COLOR_FMT_NV12_UBWC)
    kQcomIrisVideoUbwcTp10 = 2u, // QC10C (HFI_COLOR_FMT_TP10_UBWC)
};

struct QcomIrisVideoUbwcInfo {
    uint64_t compId;
    uint64_t gen;
    uint32_t format;        // QcomIrisVideoUbwcFormat (1=NV12_UBWC, 2=TP10_UBWC)
    uint32_t width;
    uint32_t height;
    uint32_t totalBytes;
    uint32_t yMetaOffset;
    uint32_t yMetaStride;
    uint32_t yMetaSize;
    uint32_t yPixelOffset;
    uint32_t yStride;
    uint32_t yPlaneSize;
    uint32_t uvMetaOffset;
    uint32_t uvMetaStride;
    uint32_t uvMetaSize;
    uint32_t uvPixelOffset;
    uint32_t uvStride;
    uint32_t uvPlaneSize;
    uint16_t colorMatrix;   // 0=unspecified, 601, 709, 2020
    uint8_t  fullRange;     // 0=limited, 1=full
    uint8_t  transfer;      // 0=SDR, 1=PQ, 2=HLG, 3=Linear
};

struct QcomIrisVideoLinearTarget {
    uint32_t iosid;
    uint32_t dstFormat;     // FourCC: '420v','420f','x420','xf20','p420','pf20'
    uint32_t dstWidth;
    uint32_t dstHeight;
    uint32_t dstYOff;
    uint32_t dstYBpr;
    uint32_t dstUVOff;
    uint32_t dstUVBpr;
    uint32_t dstSize;
    uint32_t reserved;
};

typedef void (*qcom_iris_video_cpu_reader_cb_t)(uint64_t sessionId, uint32_t iosid);

struct QcomIrisVideoUbwcHooks {
    bool (*note_ubwc)(uint64_t anchorPa, uint64_t sessionId,
                      IOMemoryDescriptor *compDesc, const struct QcomIrisVideoUbwcInfo *info);
    bool (*note_ubwc_ex)(uint64_t anchorPa, uint64_t sessionId,
                         IOMemoryDescriptor *compDesc, const struct QcomIrisVideoUbwcInfo *info,
                         IOMemoryDescriptor *dstMem, const struct QcomIrisVideoLinearTarget *target);
    void (*clear_by_anchor)(uint64_t anchorPa);
    void (*detach_session)(uint64_t sessionId, uint32_t maxOrphans);
    void (*release_slot)(uint64_t anchorPa, uint64_t compId);
    bool (*retain_ubwc)(uint64_t anchorPa, IOMemoryDescriptor **outCompDesc,
                        struct QcomIrisVideoUbwcInfo *outInfo);
    bool (*query_ubwc)(uint64_t anchorPa, struct QcomIrisVideoUbwcInfo *outInfo);
    void (*note_hw_consumer)(uint64_t anchorPa);
    bool (*has_hw_consumer)(uint64_t anchorPa);
    bool (*slot_hw_consumed)(uint64_t anchorPa, uint64_t compId);
    bool (*materializer_ready)(void);
    bool (*materialize_by_anchor)(uint64_t anchorPa);
    void (*register_cpu_reader_cb)(qcom_iris_video_cpu_reader_cb_t cb);
    const volatile uint32_t *mat_stats; // optional 8-element stats array
};

// Telemetry exported via sysctl kern.iris_apple_video_stats:
// [0]=stage (0=uninit, 1=registered, 2=published), [1]=decOpens, [2]=decSessions,
// [3]=decFramesIn, [4]=decFramesOut, [5]=decDirectFrames, [6]=decCopyFrames,
// [7]=decErrors, [8]=encOpens, [9]=encSessions, [10]=encFramesIn, [11]=encFramesOut,
// [12]=encZeroCopyFrames, [13]=encErrors, [14]=lastErrStage, [15]=lastErrCode.
extern volatile int32_t qcom_iris_apple_video_stats[16];
// [0]=decUbwcFrames, [1]=decAsyncCopyFrames, [2]=encCopyFrames, [3]=encUbwcFrames
extern volatile uint32_t qcom_iris_apple_video_ext_stats[4];
// Video UBWC mode when board hooks are registered: 0=linear, 1=auto, 2=force-ubwc
extern volatile int32_t qcom_iris_apple_video_ubwc;

// Optional: register board Video UBWC companion/materializer callbacks before attach().
void qcom_iris_apple_video_set_ubwc_hooks(const struct QcomIrisVideoUbwcHooks *hooks);

// Register AppleAVD / AppleAVE2Driver OSMetaClasses, sysctls, and (unless boot-arg
// iris-apple-video=0 is set) publish services backed by active IrisMedia devices.
int qcom_iris_apple_video_attach(void);

#ifdef __cplusplus
}
#endif

#endif // QCOM_IRIS_APPLE_VIDEO_H
