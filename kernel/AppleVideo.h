// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS AppleAVD (AppleAVDUserClient) and AppleAVE2Driver (AppleAVE2UserClient)
// IOKit kernel bridge backed by Qualcomm Iris VPU via IrisMedia.h.
#ifndef QCOM_IRIS_APPLE_VIDEO_H
#define QCOM_IRIS_APPLE_VIDEO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Telemetry exported via sysctl kern.iris_apple_video_stats:
// [0]=stage (0=uninit, 1=registered, 2=published), [1]=decOpens, [2]=decSessions,
// [3]=decFramesIn, [4]=decFramesOut, [5]=decDirectFrames, [6]=decCopyFrames,
// [7]=decErrors, [8]=encOpens, [9]=encSessions, [10]=encFramesIn, [11]=encFramesOut,
// [12]=encZeroCopyFrames, [13]=encErrors, [14]=lastErrStage, [15]=lastErrCode.
extern volatile int32_t qcom_iris_apple_video_stats[16];

// Register AppleAVD / AppleAVE2Driver OSMetaClasses, sysctls, and (unless boot-arg
// iris-apple-video=0 is set) publish services backed by active IrisMedia devices.
int qcom_iris_apple_video_attach(void);

#ifdef __cplusplus
}
#endif

#endif // QCOM_IRIS_APPLE_VIDEO_H
