// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS AppleAVD (AppleAVDUserClient) & AppleAVE2Driver (AppleAVE2UserClient) IOKit bridge
// backed by Qualcomm Iris VPU via IrisMedia.h.
//
// Publishes stock macOS IOKit service/user-client classes permitted natively by Apple's
// VTDecoderSandboxProfile.sb ("AppleAVDUserClient") and VTEncoderSandboxProfile.sb
// ("AppleAVE2UserClient") with zero paravirtualization layer and zero process-name sandbox hacks.
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSBoolean.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <stdarg.h>

#include "IrisMedia.h"
#include "AppleVideo.h"

extern kmod_info_t g_kernel_kmod_info;

// Optional C++ linkage from QcomIrisDevice.h (weak so non-coherent platforms default to false)
bool QcomIrisDeviceCoherent(void) __attribute__((weak_import));

extern "C" {
int proc_selfpid(void);
ipc_space_t get_task_ipcspace(task_t task);
kern_return_t mach_port_deallocate(ipc_space_t space, mach_port_name_t name);
kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter, integer_t priority, thread_t *new_thread);

// Telemetry exported via kern.iris_apple_video_stats
// [0]=stage (2=published), [1]=decOpens, [2]=decSessions, [3]=decFramesIn,
// [4]=decFramesOut, [5]=decDirectFrames, [6]=decCopyFrames, [7]=decErrors,
// [8]=encOpens, [9]=encSessions, [10]=encFramesIn, [11]=encFramesOut,
// [12]=encZeroCopyFrames, [13]=encErrors, [14]=lastErrStage, [15]=lastErrCode
volatile int32_t qcom_iris_apple_video_stats[16];
// Optional Video UBWC mode control (kern.iris_apple_video_ubwc: 0=linear, 1=auto, 2=force-ubwc; active only when board hooks are registered)
volatile int32_t qcom_iris_apple_video_ubwc = 1;
volatile uint32_t qcom_iris_apple_video_ext_stats[4]; // [0]=decUbwcFrames, [1]=decAsyncCopyFrames, [2]=encCopyFrames, [3]=encUbwcFrames

static const QcomIrisVideoUbwcHooks *gUbwcHooks = nullptr;

void qcom_iris_apple_video_set_ubwc_hooks(const struct QcomIrisVideoUbwcHooks *hooks) {
    __atomic_store_n(&gUbwcHooks, hooks, __ATOMIC_RELEASE);
}
}

namespace {

inline const QcomIrisVideoUbwcHooks *ubwcHooks() {
    return __atomic_load_n(&gUbwcHooks, __ATOMIC_ACQUIRE);
}
inline bool irisVideoNoteUbwc(uint64_t anchorPa, uint64_t sessionId,
                              IOMemoryDescriptor *compDesc, const QcomIrisVideoUbwcInfo *info) {
    auto *h = ubwcHooks();
    return h && h->note_ubwc && h->note_ubwc(anchorPa, sessionId, compDesc, info);
}
inline bool irisVideoNoteUbwcEx(uint64_t anchorPa, uint64_t sessionId,
                                IOMemoryDescriptor *compDesc, const QcomIrisVideoUbwcInfo *info,
                                IOMemoryDescriptor *dstMem, const QcomIrisVideoLinearTarget *target) {
    auto *h = ubwcHooks();
    return h && h->note_ubwc_ex && h->note_ubwc_ex(anchorPa, sessionId, compDesc, info, dstMem, target);
}
inline void irisVideoClearUbwcByAnchor(uint64_t anchorPa) {
    auto *h = ubwcHooks();
    if (h && h->clear_by_anchor) h->clear_by_anchor(anchorPa);
}
inline void irisVideoDetachUbwcSession(uint64_t sessionId, uint32_t maxOrphans) {
    auto *h = ubwcHooks();
    if (h && h->detach_session) h->detach_session(sessionId, maxOrphans);
}
inline void irisVideoReleaseUbwcSlot(uint64_t anchorPa, uint64_t compId) {
    auto *h = ubwcHooks();
    if (h && h->release_slot) h->release_slot(anchorPa, compId);
}
inline bool irisVideoRetainUbwc(uint64_t anchorPa, IOMemoryDescriptor **outCompDesc,
                                QcomIrisVideoUbwcInfo *outInfo) {
    auto *h = ubwcHooks();
    return h && h->retain_ubwc && h->retain_ubwc(anchorPa, outCompDesc, outInfo);
}
inline bool irisVideoQueryUbwc(uint64_t anchorPa, QcomIrisVideoUbwcInfo *outInfo) {
    auto *h = ubwcHooks();
    return h && h->query_ubwc && h->query_ubwc(anchorPa, outInfo);
}
inline void irisVideoNoteHwConsumer(uint64_t anchorPa) {
    auto *h = ubwcHooks();
    if (h && h->note_hw_consumer) h->note_hw_consumer(anchorPa);
}
inline bool irisVideoHasHwConsumer(uint64_t anchorPa) {
    auto *h = ubwcHooks();
    return h && h->has_hw_consumer && h->has_hw_consumer(anchorPa);
}
inline bool irisVideoSlotHwConsumed(uint64_t anchorPa, uint64_t compId) {
    auto *h = ubwcHooks();
    return h && h->slot_hw_consumed && h->slot_hw_consumed(anchorPa, compId);
}
inline bool irisVideoMaterializerReady() {
    auto *h = ubwcHooks();
    return h && h->materializer_ready && h->materializer_ready();
}
inline bool irisVideoMaterializeByAnchor(uint64_t anchorPa) {
    auto *h = ubwcHooks();
    return h && h->materialize_by_anchor && h->materialize_by_anchor(anchorPa);
}
inline void irisVideoRegisterCpuReaderCb(qcom_iris_video_cpu_reader_cb_t cb) {
    auto *h = ubwcHooks();
    if (h && h->register_cpu_reader_cb) h->register_cpu_reader_cb(cb);
}
inline uint32_t irisVideoMatStat(unsigned idx) {
    auto *h = ubwcHooks();
    return (h && h->mat_stats) ? __atomic_load_n(&h->mat_stats[idx], __ATOMIC_RELAXED) : 0u;
}
inline bool computeVideoUbwcLayout(uint32_t format, uint32_t width, uint32_t height,
                                   QcomIrisVideoUbwcInfo &out) {
    if (!width || !height || width > 16384u || height > 16384u) return false;
    auto alignUp = [](uint32_t v, uint32_t a) -> uint32_t { return (v + a - 1u) / a * a; };
    auto ceilDiv = [](uint32_t v, uint32_t d) -> uint32_t { return (v + d - 1u) / d; };
    uint32_t yMetaStride = 0, yMetaH = 0, yStride = 0, yScan = 0;
    uint32_t uvMetaStride = 0, uvMetaH = 0, uvStride = 0, uvScan = 0;
    const uint32_t uvW = ceilDiv(width, 2u), uvH = ceilDiv(height, 2u);
    if (format == kQcomIrisVideoUbwcNv12) {
        yMetaStride  = alignUp(ceilDiv(width, 32u), 64u);
        yMetaH       = alignUp(ceilDiv(height, 8u), 16u);
        yStride      = alignUp(width, 128u);
        yScan        = alignUp(height, 32u);
        uvMetaStride = alignUp(ceilDiv(uvW, 16u), 64u);
        uvMetaH      = alignUp(ceilDiv(uvH, 8u), 16u);
        uvStride     = alignUp(width, 128u);
        uvScan       = alignUp(uvH, 32u);
    } else if (format == kQcomIrisVideoUbwcTp10) {
        yMetaStride  = alignUp(ceilDiv(width, 48u), 64u);
        yMetaH       = alignUp(ceilDiv(height, 4u), 16u);
        const uint32_t w192 = alignUp(width, 192u);
        yStride      = alignUp((w192 / 3u) * 4u, 256u);
        yScan        = alignUp(height, 16u);
        uvMetaStride = alignUp(ceilDiv(uvW, 24u), 64u);
        uvMetaH      = alignUp(ceilDiv(uvH, 4u), 16u);
        uvStride     = yStride;
        uvScan       = alignUp(uvH, 16u);
    } else {
        return false;
    }
    if (!yStride || yStride > 0xffffu || !uvStride || uvStride > 0xffffu ||
        !yMetaStride || yMetaStride > 0xffffu || !uvMetaStride || uvMetaStride > 0xffffu)
        return false;
    const uint64_t yMetaSz64  = (uint64_t(yMetaStride) * uint64_t(yMetaH) + 4095ull) & ~4095ull;
    const uint64_t yPlaneSz64 = (uint64_t(yStride) * uint64_t(yScan) + 4095ull) & ~4095ull;
    const uint64_t uvMetaSz64 = (uint64_t(uvMetaStride) * uint64_t(uvMetaH) + 4095ull) & ~4095ull;
    const uint64_t uvPlaneSz64 = (uint64_t(uvStride) * uint64_t(uvScan) + 4095ull) & ~4095ull;
    const uint64_t total64 = yMetaSz64 + yPlaneSz64 + uvMetaSz64 + uvPlaneSz64;
    if (!yMetaSz64 || !yPlaneSz64 || !uvMetaSz64 || !uvPlaneSz64 || total64 > (64ull << 20))
        return false;
    out.format = format; out.width = width; out.height = height; out.totalBytes = uint32_t(total64);
    out.yMetaOffset = 0u; out.yMetaStride = yMetaStride; out.yMetaSize = uint32_t(yMetaSz64);
    out.yPixelOffset = uint32_t(yMetaSz64); out.yStride = yStride; out.yPlaneSize = uint32_t(yPlaneSz64);
    out.uvMetaOffset = uint32_t(yMetaSz64 + yPlaneSz64); out.uvMetaStride = uvMetaStride; out.uvMetaSize = uint32_t(uvMetaSz64);
    out.uvPixelOffset = uint32_t(yMetaSz64 + yPlaneSz64 + uvMetaSz64); out.uvStride = uvStride; out.uvPlaneSize = uint32_t(uvPlaneSz64);
    return true;
}

inline bool irisCoherent() {
    return (&QcomIrisDeviceCoherent != nullptr) && QcomIrisDeviceCoherent();
}

inline uint32_t alignUpU32Local(uint32_t v, uint32_t a) {
    return (v + a - 1u) / a * a;
}

constexpr uint32_t cc(const char s[5]) {
    return (uint32_t(uint8_t(s[0])) << 24) | (uint32_t(uint8_t(s[1])) << 16) |
           (uint32_t(uint8_t(s[2])) << 8) | uint32_t(uint8_t(s[3]));
}

// --- V4L2 constants & 64-bit Linux layouts matching IrisMedia.cpp ---------------------------
enum : uint32_t {
    IocGFmt = 4, IocSFmt = 5, IocReqbufs = 8, IocQuerybuf = 9, IocQbuf = 15,
    IocStreamon = 18, IocStreamoff = 19, IocGCtrl = 27, IocSCtrl = 28,
    IocEnumFramesizes = 74, IocEncoderCmd = 77, IocSubscribeEvent = 90,
    IocGSelection = 94, IocDecoderCmd = 96,
    TypeCaptureMplane = 9, TypeOutputMplane = 10,
    MemoryUserPtr = 2,
    EventEos = 2, EventSourceChange = 5,
    SelTgtCompose = 0x0100,
    QuantizationFullRange = 1, QuantizationLimRange = 2,
    BufFlagKeyframe = 0x00000008,
    BufFlagError = 0x00000040,
    BufFlagLast = 0x00100000,
    CidMinBuffersForCapture = 0x00980927,
    CidDecDisplayDelay = 0x00990b8d,
    CidDecDisplayDelayEnable = 0x00990b8e,
    CidEncBFrames = 0x009909ca,
    CidEncGopSize = 0x009909cb,
    CidEncBitrateMode = 0x009909ce,
    CidEncBitrate = 0x009909cf,
    CidEncBitratePeak = 0x009909d0,
    CidEncForceKeyFrame = 0x009909e5,
    CidEncEntropyMode = 0x00990a65,
    CidEncH264Profile = 0x00990a6b,
    CidEncHevcProfile = 0x00990b6d,
    CidEncHevcTier = 0x00990b6f,
    CidEncFrameRate = 0x00990f01,
    CidEncRealTime = 0x00990f02,
    CidEncFrameRateQ16 = 0x00990f03,
    CidEncQuality = 0x00990f04,
    CidEncColorInfo = 0x00990f05,
    CidSessionPriority = 0x00990f06,
    FourccNv12 = 0x3231564eu,
    FourccP010 = 0x30313050u,
    FourccQc08c = 0x43383051u,
    FourccQc10c = 0x43303151u,
    DecCmdStart = 0, DecCmdStop = 1,
    EncCmdStart = 0, EncCmdStop = 1,
    MediaEvtError = 0, MediaEvtDqbuf = 1, MediaEvtEvent = 2,
};

struct V4l2Buffer {
    uint32_t index, type, bytesused, flags, field, pad0;
    int64_t sec, usec;
    uint8_t timecode[16];
    uint32_t sequence, memory;
    uint64_t m;
    uint32_t length, reserved2, request_fd, pad1;
    struct { uint32_t bytesused, length; uint64_t m; uint32_t data_offset, reserved[11]; } plane;
};
static_assert(sizeof(V4l2Buffer) == 88 + 64, "v4l2_buffer + v4l2_plane");

struct V4l2Format {
    uint32_t type, pad;
    uint32_t width, height, pixelformat, field, colorspace;
    struct { uint32_t sizeimage, bytesperline; uint16_t reserved[6]; } planes[8];
    uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7];
    uint8_t rest[200 - 192];
};
static_assert(sizeof(V4l2Format) == 208, "v4l2_format");

struct V4l2Event {
    uint32_t kind, type, index, bytesused, flags;
    int64_t sec;
};

constexpr unsigned kDecOutputBuffers = 8;
constexpr unsigned kEncOutputBuffers = 12;
constexpr unsigned kEncCaptureBuffers = 12;
constexpr unsigned kMaxCaptureBuffers = 32;
constexpr unsigned kDecBounceCaptures = 8;
constexpr unsigned kDecDirectCaptures = 24;
constexpr unsigned kDecUbwcCaptures = 28;
constexpr unsigned kMaxSurfaceCache = 96;
constexpr unsigned kMaxMappedSurfaces = 48;
constexpr uint32_t kDecOutputBytes = 4u << 20;
volatile uint64_t gNextUbwcSessionId = 0;

void recordErr(uint32_t stage, int32_t code, bool enc = false) {
    if (enc) __atomic_fetch_add(&qcom_iris_apple_video_stats[13], 1, __ATOMIC_RELAXED);
    else __atomic_fetch_add(&qcom_iris_apple_video_stats[7], 1, __ATOMIC_RELAXED);
    qcom_iris_apple_video_stats[14] = int32_t(stage);
    qcom_iris_apple_video_stats[15] = code;
    IOLog("[qcom-iris-avd] %s stage %u err %d\n", enc ? "ave" : "avd", stage, code);
}

// --- IOSurface lookup helpers (matching verified macOS 27.3 IOSurfaceRootUserClient ABI) -----
struct SurfaceView {
    uint64_t base = 0, size = 0;
    uint32_t id = 0, format = 0, planes = 0;
    struct { uint64_t width, height, offset, bytesPerRow; } plane[2] = {};
};

constexpr uint32_t kLockResultBytes = 0xc68;
enum : uint32_t {
    kSurfRelease = 1, kSurfLookup = 4, kSurfLookupFromPort = 0x22, kSurfCreatePort = 0x23,
    kSurfTrapRelease = 4, kSurfTrapDestroyMap = 5,
};

IOService *getSurfaceRoot() {
    static IOService *root = nullptr;
    if (!root) {
        OSDictionary *matching = IOService::serviceMatching("IOSurfaceRoot");
        IOService *found = matching ? IOService::waitForMatchingService(matching, 1000000000ULL) : nullptr;
        OSSafeReleaseNULL(matching);
        if (found && !OSCompareAndSwapPtr(nullptr, found, &root)) found->release();
    }
    return root;
}

IOUserClient *openSurfaceClient(task_t task) {
    IOService *root = getSurfaceRoot();
    if (!root) return nullptr;
    IOUserClient *client = nullptr;
    const IOReturn r = root->newUserClient(task, task, 0, nullptr, &client);
    if (r != kIOReturnSuccess) { OSSafeReleaseNULL(client); return nullptr; }
    return client;
}

IOUserClient *findProcessSurfaceClient(int pid) {
    IOService *root = getSurfaceRoot();
    OSIterator *clients = root ? root->getClientIterator() : nullptr;
    if (!clients) return nullptr;
    char prefix[24];
    snprintf(prefix, sizeof prefix, "pid %d,", pid);
    IOUserClient *found = nullptr;
    while (OSObject *obj = clients->getNextObject()) {
        IOUserClient *uc = OSDynamicCast(IOUserClient, obj);
        OSString *creator = uc ? OSDynamicCast(OSString, uc->getProperty(kIOUserClientCreatorKey)) : nullptr;
        if (creator && !strncmp(creator->getCStringNoCopy(), prefix, strlen(prefix))) {
            found = uc;
            found->retain();
            break;
        }
    }
    clients->release();
    return found;
}

IOReturn callSurfaceMethod(IOUserClient *client, uint32_t sel, const uint64_t *in, uint32_t inN,
                           uint64_t *out, uint32_t outN, void *st, uint32_t stSz) {
    IOExternalMethodArguments args = {};
    args.version = kIOExternalMethodArgumentsCurrentVersion;
    args.selector = sel;
    args.scalarInput = in;
    args.scalarInputCount = inN;
    args.scalarOutput = out;
    args.scalarOutputCount = outN;
    args.structureOutput = st;
    args.structureOutputSize = stSz;
    IOUserClient2022 *uc22 = OSDynamicCast(IOUserClient2022, client);
    return uc22 ? uc22->externalMethod(sel, reinterpret_cast<IOExternalMethodArgumentsOpaque *>(&args))
                : client->callExternalMethod(sel, &args);
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
IOReturn callSurfaceTrap(IOUserClient *client, uint32_t idx, uint32_t id) {
    IOService *target = nullptr;
    IOExternalTrap *trap = client ? client->getTargetAndTrapForIndex(&target, idx) : nullptr;
    if (!trap || !target || !trap->func) return kIOReturnUnsupported;
    IOTrap fn = trap->func;
    return (target->*fn)(reinterpret_cast<void *>(uintptr_t(id)), nullptr, nullptr, nullptr, nullptr, nullptr);
}
#endif

void releaseSurfaceRef(IOUserClient *client, uint32_t id) {
    if (!client || !id) return;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    IOReturn r = callSurfaceTrap(client, kSurfTrapRelease, id);
    if (r == kIOReturnSuccess) (void)callSurfaceTrap(client, kSurfTrapDestroyMap, id);
#else
    const uint64_t in = id;
    (void)callSurfaceMethod(client, kSurfRelease, &in, 1, nullptr, 0, nullptr, 0);
#endif
}

bool lookupSurfaceRaw(IOUserClient *client, uint32_t id, SurfaceView &view, IOUserClient *holder = nullptr) {
    uint8_t *res = static_cast<uint8_t *>(IOMallocZero(kLockResultBytes));
    if (!res) return false;
    IOReturn st;
    if (holder) {
        const uint64_t create[2] = {id, 0};
        uint64_t port = 0;
        st = callSurfaceMethod(holder, kSurfCreatePort, create, 2, &port, 1, nullptr, 0);
        if (st == kIOReturnSuccess) {
            st = callSurfaceMethod(client, kSurfLookupFromPort, &port, 1, nullptr, 0, res, kLockResultBytes);
            mach_port_deallocate(get_task_ipcspace(current_task()), mach_port_name_t(port));
        }
    } else {
        const uint64_t in = id;
        st = callSurfaceMethod(client, kSurfLookup, &in, 1, nullptr, 0, res, kLockResultBytes);
    }
    bool ok = (st == kIOReturnSuccess);
    if (ok) {
        auto u64 = [&](uint32_t a) { uint64_t v; memcpy(&v, res + a, 8); return v; };
        auto u32 = [&](uint32_t a) { uint32_t v; memcpy(&v, res + a, 4); return v; };
        view.base = u64(0x00);
        view.id = u32(0x18);
        view.size = u64(0x20);
        view.format = u32(0x48);
        view.planes = u32(0x58);
        const uint32_t n = view.planes >= 2 ? 2u : 1u;
        for (uint32_t p = 0; p < n; ++p) {
            const uint32_t a = 0x88 + p * 0x98;
            view.plane[p] = {u64(a), u64(a + 0x08), u64(a + 0x18), u64(a + 0x20)};
        }
        const bool rgbSingle = (view.planes <= 1) && (view.format == cc("BGRA")) &&
            view.plane[0].width > 0 && view.plane[0].height > 0 &&
            view.plane[0].bytesPerRow >= view.plane[0].width * 4;
        ok = (view.id == id && view.base && view.size && (view.planes == 2 || rgbSingle));
    }
    IOFree(res, kLockResultBytes);
    return ok;
}

[[maybe_unused]] bool lookupSurfaceAny(IOUserClient *client, uint32_t id, SurfaceView &view, IOUserClient *holder = nullptr) {
    uint8_t *res = static_cast<uint8_t *>(IOMallocZero(kLockResultBytes));
    if (!res) return false;
    IOReturn st;
    if (holder) {
        const uint64_t create[2] = {id, 0};
        uint64_t port = 0;
        st = callSurfaceMethod(holder, kSurfCreatePort, create, 2, &port, 1, nullptr, 0);
        if (st == kIOReturnSuccess) {
            st = callSurfaceMethod(client, kSurfLookupFromPort, &port, 1, nullptr, 0, res, kLockResultBytes);
            mach_port_deallocate(get_task_ipcspace(current_task()), mach_port_name_t(port));
        }
    } else {
        const uint64_t in = id;
        st = callSurfaceMethod(client, kSurfLookup, &in, 1, nullptr, 0, res, kLockResultBytes);
    }
    bool ok = (st == kIOReturnSuccess);
    if (ok) {
        auto u64 = [&](uint32_t a) { uint64_t v; memcpy(&v, res + a, 8); return v; };
        auto u32 = [&](uint32_t a) { uint32_t v; memcpy(&v, res + a, 4); return v; };
        view.base = u64(0x00);
        view.id = u32(0x18);
        view.size = u64(0x20);
        view.format = u32(0x48);
        view.planes = u32(0x58);
        const uint32_t n = view.planes >= 2 ? 2u : 1u;
        for (uint32_t p = 0; p < n; ++p) {
            const uint32_t a = 0x88 + p * 0x98;
            view.plane[p] = {u64(a), u64(a + 0x08), u64(a + 0x18), u64(a + 0x20)};
        }
        ok = (view.id == id && view.base && view.size);
    }
    IOFree(res, kLockResultBytes);
    return ok;
}

bool createGlobalSurface(IOUserClient *client, uint32_t allocBytes, SurfaceView &view) {
    if (!client || !allocBytes) return false;
    char xml[256];
    const int n = snprintf(xml, sizeof xml,
                           "<dict><key>IOSurfaceAllocSize</key><integer size=\"64\">%u</integer>"
                           "<key>IOSurfaceIsGlobal</key><true/></dict>",
                           allocBytes);
    if (n <= 0 || uint32_t(n) + 1u > sizeof xml) return false;
    uint8_t *res = static_cast<uint8_t *>(IOMallocZero(kLockResultBytes));
    if (!res) return false;
    const uint64_t sc[1] = {0};
    IOExternalMethodArguments args = {};
    args.version = kIOExternalMethodArgumentsCurrentVersion;
    args.selector = 0; // IOSurfaceRootUserClient::create_surface (macOS 27.3 takes scalarInputCount=1)
    args.scalarInput = sc;
    args.scalarInputCount = 1;
    args.structureInput = xml;
    args.structureInputSize = uint32_t(n) + 1u;
    args.structureOutput = res;
    args.structureOutputSize = kLockResultBytes;
    IOUserClient2022 *uc22 = OSDynamicCast(IOUserClient2022, client);
    const IOReturn st = uc22
        ? uc22->externalMethod(0, reinterpret_cast<IOExternalMethodArgumentsOpaque *>(&args))
        : client->callExternalMethod(0, &args);
    bool ok = (st == kIOReturnSuccess);
    if (ok) {
        auto u64 = [&](uint32_t a) { uint64_t v; memcpy(&v, res + a, 8); return v; };
        auto u32 = [&](uint32_t a) { uint32_t v; memcpy(&v, res + a, 4); return v; };
        view.base = u64(0x00);
        view.id = u32(0x18);
        view.size = u64(0x20);
        view.format = u32(0x48);
        view.planes = u32(0x58);
        ok = (view.id != 0 && view.base != 0 && view.size >= allocBytes);
    }
    IOFree(res, kLockResultBytes);
    return ok;
}

struct SurfaceMapRef {
    IOMemoryDescriptor *mem = nullptr;
    IOMemoryMap *map = nullptr;
    uint8_t *kva = nullptr;
    uint64_t base = 0;
    uint64_t size = 0;
    uint64_t pa0 = 0;
    volatile uint32_t refs = 1u;

    void retain() { __atomic_fetch_add(&refs, 1u, __ATOMIC_RELAXED); }
    void release() {
        if (__atomic_sub_fetch(&refs, 1u, __ATOMIC_ACQ_REL) == 0u) {
            OSSafeReleaseNULL(map);
            if (mem) {
                mem->complete();
                mem->release();
                mem = nullptr;
            }
            SurfaceMapRef *self = this;
            IOFreeType(self, SurfaceMapRef);
        }
    }
};

struct SurfaceCache {
    IOLock *lock = nullptr;
    IOUserClient *surfaces = nullptr;
    IOUserClient *holder = nullptr;
    task_t task = TASK_NULL;
    int pid = 0;
    struct Entry {
        uint32_t id = 0;
        SurfaceView view = {};
        uint64_t seq = 0;
        SurfaceMapRef *mapping = nullptr;
        uint64_t mapSeq = 0;
    } entries[kMaxSurfaceCache] = {};
    unsigned count = 0;
    uint64_t seq = 0;

    bool init(task_t t, int p) {
        task = t; pid = p;
        lock = IOLockAlloc();
        return lock != nullptr;
    }

    void teardown() {
        SurfaceMapRef *toDrop[kMaxSurfaceCache] = {};
        unsigned dropN = 0;
        IOUserClient *oldSurfaces = nullptr;
        IOUserClient *oldHolder = nullptr;
        if (lock) IOLockLock(lock);
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].mapping) {
                toDrop[dropN++] = entries[i].mapping;
                entries[i].mapping = nullptr;
            }
        }
        oldSurfaces = surfaces; surfaces = nullptr;
        oldHolder = holder; holder = nullptr;
        count = 0;
        seq = 0;
        if (lock) IOLockUnlock(lock);
        for (unsigned i = 0; i < dropN; ++i) toDrop[i]->release();
        if (oldSurfaces) {
            oldSurfaces->clientClose();
            oldSurfaces->release();
        }
        OSSafeReleaseNULL(oldHolder);
    }

    void destroy() {
        teardown();
        if (lock) { IOLockFree(lock); lock = nullptr; }
    }

    bool lookup(uint32_t id, SurfaceView &view, bool preferHolder) {
        if (!lock || !id) return false;
        SurfaceMapRef *evicted = nullptr;
        IOLockLock(lock);
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].id == id) {
                entries[i].seq = ++seq;
                view = entries[i].view;
                IOLockUnlock(lock);
                return true;
            }
        }
        if (!surfaces) surfaces = openSurfaceClient(task);
        bool ok = false;
        if (surfaces) {
            if (preferHolder) {
                if (!holder) holder = findProcessSurfaceClient(pid);
                if (holder) ok = lookupSurfaceRaw(surfaces, id, view, holder);
                if (!ok) ok = lookupSurfaceRaw(surfaces, id, view, nullptr);
            } else {
                if (!holder) ok = lookupSurfaceRaw(surfaces, id, view, nullptr);
                if (!ok) {
                    if (!holder) holder = findProcessSurfaceClient(pid);
                    if (holder) ok = lookupSurfaceRaw(surfaces, id, view, holder);
                }
            }
        }
        if (ok) {
            if (count < kMaxSurfaceCache) {
                entries[count++] = {id, view, ++seq, nullptr, 0};
            } else {
                unsigned victim = 0;
                for (unsigned i = 1; i < kMaxSurfaceCache; ++i)
                    if (entries[i].seq < entries[victim].seq) victim = i;
                evicted = entries[victim].mapping;
                entries[victim].mapping = nullptr;
                releaseSurfaceRef(surfaces, entries[victim].id);
                entries[victim] = {id, view, ++seq, nullptr, 0};
            }
        }
        IOLockUnlock(lock);
        if (evicted) evicted->release();
        return ok;
    }

    bool lookupMapped(uint32_t id, SurfaceView &view, SurfaceMapRef *&outMap, bool preferHolder) {
        outMap = nullptr;
        if (!lock || !id || !task) return false;
        if (!lookup(id, view, preferHolder)) return false;

        IOLockLock(lock);
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].id == id) {
                SurfaceMapRef *m = entries[i].mapping;
                if (m && m->base == entries[i].view.base && m->size == entries[i].view.size) {
                    entries[i].seq = ++seq;
                    entries[i].mapSeq = seq;
                    m->retain();
                    view = entries[i].view;
                    outMap = m;
                    IOLockUnlock(lock);
                    return true;
                }
                break;
            }
        }
        IOLockUnlock(lock);

        IOMemoryDescriptor *mem = IOMemoryDescriptor::withAddressRange(view.base, view.size, kIODirectionInOut, task);
        if (!mem || mem->prepare() != kIOReturnSuccess) {
            OSSafeReleaseNULL(mem);
            return false;
        }
        IOMemoryMap *map = mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
        uint8_t *kva = map ? reinterpret_cast<uint8_t *>(map->getVirtualAddress()) : nullptr;
        if (!kva) {
            OSSafeReleaseNULL(map);
            mem->complete();
            mem->release();
            return false;
        }
        SurfaceMapRef *fresh = IOMallocType(SurfaceMapRef);
        if (!fresh) {
            OSSafeReleaseNULL(map);
            mem->complete();
            mem->release();
            return false;
        }
        IOByteCount segLen = 0;
        const addr64_t phys = mem->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        fresh->mem = mem;
        fresh->map = map;
        fresh->kva = kva;
        fresh->base = view.base;
        fresh->size = view.size;
        fresh->pa0 = (phys && !(phys & 4095ULL)) ? uint64_t(phys) : 0ULL;
        fresh->refs = 2u; // 1 for cache + 1 for caller

        SurfaceMapRef *toDrop[2] = {};
        unsigned dropN = 0;
        bool installed = false;
        IOLockLock(lock);
        unsigned mappedN = 0;
        unsigned oldestIdx = kMaxSurfaceCache;
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].mapping) {
                ++mappedN;
                if (entries[i].id != id &&
                    (oldestIdx == kMaxSurfaceCache || entries[i].mapSeq < entries[oldestIdx].mapSeq)) {
                    oldestIdx = i;
                }
            }
        }
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].id == id && entries[i].view.base == view.base && entries[i].view.size == view.size) {
                if (entries[i].mapping) {
                    // Concurrent install won; drop our cache ref and use fresh for caller (or theirs).
                    toDrop[dropN++] = fresh; // drops 1 ref -> caller still owns 1
                    installed = false;
                } else {
                    if (mappedN >= kMaxMappedSurfaces && oldestIdx < count) {
                        toDrop[dropN++] = entries[oldestIdx].mapping;
                        entries[oldestIdx].mapping = nullptr;
                    }
                    entries[i].mapping = fresh;
                    entries[i].seq = ++seq;
                    entries[i].mapSeq = seq;
                    installed = true;
                }
                break;
            }
        }
        if (!installed && dropN == 0u) toDrop[dropN++] = fresh;
        IOLockUnlock(lock);

        for (unsigned i = 0; i < dropN; ++i) toDrop[i]->release();
        outMap = fresh;
        return true;
    }

    bool lookupAny(uint32_t id, SurfaceView &view) {
        if (!lock || !id) return false;
        IOLockLock(lock);
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].id == id) {
                entries[i].seq = ++seq;
                view = entries[i].view;
                IOLockUnlock(lock);
                return true;
            }
        }
        if (!surfaces) surfaces = openSurfaceClient(task);
        bool ok = false;
        if (surfaces) {
            ok = lookupSurfaceAny(surfaces, id, view, nullptr);
            if (!ok) {
                if (!holder) holder = findProcessSurfaceClient(pid);
                if (holder) ok = lookupSurfaceAny(surfaces, id, view, holder);
            }
        }
        if (ok) {
            if (count < kMaxSurfaceCache) {
                entries[count++] = {id, view, ++seq, nullptr, 0};
            } else {
                unsigned victim = 0;
                for (unsigned i = 1; i < kMaxSurfaceCache; ++i)
                    if (entries[i].seq < entries[victim].seq) victim = i;
                SurfaceMapRef *evicted = entries[victim].mapping;
                entries[victim].mapping = nullptr;
                releaseSurfaceRef(surfaces, entries[victim].id);
                entries[victim] = {id, view, ++seq, nullptr, 0};
                IOLockUnlock(lock);
                if (evicted) evicted->release();
                return true;
            }
        }
        IOLockUnlock(lock);
        return ok;
    }

    bool lookupAnyMapped(uint32_t id, SurfaceView &view, SurfaceMapRef *&outMap) {
        outMap = nullptr;
        if (!lock || !id || !task) return false;
        if (!lookupAny(id, view)) return false;

        IOLockLock(lock);
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].id == id) {
                SurfaceMapRef *m = entries[i].mapping;
                if (m && m->base == entries[i].view.base && m->size == entries[i].view.size) {
                    entries[i].seq = ++seq;
                    entries[i].mapSeq = seq;
                    m->retain();
                    view = entries[i].view;
                    outMap = m;
                    IOLockUnlock(lock);
                    return true;
                }
                break;
            }
        }
        IOLockUnlock(lock);

        IOMemoryDescriptor *mem = IOMemoryDescriptor::withAddressRange(view.base, view.size, kIODirectionInOut, task);
        if (!mem || mem->prepare() != kIOReturnSuccess) {
            OSSafeReleaseNULL(mem);
            return false;
        }
        IOMemoryMap *map = mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
        uint8_t *kva = map ? reinterpret_cast<uint8_t *>(map->getVirtualAddress()) : nullptr;
        if (!kva) {
            OSSafeReleaseNULL(map);
            mem->complete();
            mem->release();
            return false;
        }
        SurfaceMapRef *fresh = IOMallocType(SurfaceMapRef);
        if (!fresh) {
            OSSafeReleaseNULL(map);
            mem->complete();
            mem->release();
            return false;
        }
        IOByteCount segLen = 0;
        const addr64_t phys = mem->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        fresh->mem = mem;
        fresh->map = map;
        fresh->kva = kva;
        fresh->base = view.base;
        fresh->size = view.size;
        fresh->pa0 = (phys && !(phys & 4095ULL)) ? uint64_t(phys) : 0ULL;
        fresh->refs = 2u;

        SurfaceMapRef *toDrop[2] = {};
        unsigned dropN = 0;
        bool installed = false;
        IOLockLock(lock);
        unsigned mappedN = 0;
        unsigned oldestIdx = kMaxSurfaceCache;
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].mapping) {
                ++mappedN;
                if (entries[i].id != id &&
                    (oldestIdx == kMaxSurfaceCache || entries[i].mapSeq < entries[oldestIdx].mapSeq)) {
                    oldestIdx = i;
                }
            }
        }
        for (unsigned i = 0; i < count; ++i) {
            if (entries[i].id == id && entries[i].view.base == view.base && entries[i].view.size == view.size) {
                if (entries[i].mapping) {
                    toDrop[dropN++] = fresh;
                    installed = false;
                } else {
                    if (mappedN >= kMaxMappedSurfaces && oldestIdx < count) {
                        toDrop[dropN++] = entries[oldestIdx].mapping;
                        entries[oldestIdx].mapping = nullptr;
                    }
                    entries[i].mapping = fresh;
                    entries[i].seq = ++seq;
                    entries[i].mapSeq = seq;
                    installed = true;
                }
                break;
            }
        }
        if (!installed && dropN == 0u) toDrop[dropN++] = fresh;
        IOLockUnlock(lock);

        for (unsigned i = 0; i < dropN; ++i) toDrop[i]->release();
        outMap = fresh;
        return true;
    }

    bool createGlobal(uint32_t allocBytes, SurfaceView &view) {
        if (!lock || !allocBytes) return false;
        IOLockLock(lock);
        if (!surfaces) surfaces = openSurfaceClient(task);
        const bool ok = surfaces && createGlobalSurface(surfaces, allocBytes, view);
        IOLockUnlock(lock);
        return ok;
    }

    void releaseId(uint32_t id) {
        if (!lock || !id) return;
        IOLockLock(lock);
        if (surfaces) releaseSurfaceRef(surfaces, id);
        IOLockUnlock(lock);
    }
};

// --- Parallel ARM64 cache-coherent stripe copy & pixel-format pack pool ---------------------
inline uintptr_t dcacheLineSize() {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = uintptr_t(4u) << ((ctr >> 16) & 15u);
    return line >= 32u ? line : 64u;
}

inline void dcacheCivacRange(const void *ptr, size_t len) {
    if (!ptr || !len) return;
    const uintptr_t line = dcacheLineSize();
    const uintptr_t start = reinterpret_cast<uintptr_t>(ptr) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + len;
    for (uintptr_t a = start; a < end; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb ish" ::: "memory");
}

inline void dcacheCvacLines(const void *ptr, size_t len) {
    if (!ptr || !len) return;
    const uintptr_t line = dcacheLineSize();
    const uintptr_t start = reinterpret_cast<uintptr_t>(ptr) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + len;
    for (uintptr_t a = start; a < end; a += line)
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
}

inline void dcacheCvacRange(const void *ptr, size_t len) {
    if (!ptr || !len) return;
    dcacheCvacLines(ptr, len);
    __asm__ volatile("dsb sy" ::: "memory");
}

struct CopyJob {
    enum Mode : uint8_t {
        DecCopy = 0,
        EncUnpackP420ToP010 = 1,
        EncUnpackP420ToNv12 = 2,
        EncBgraToNv12 = 3,
    };
    const uint8_t *luma = nullptr;
    const uint8_t *chroma = nullptr;
    uint8_t *dstY = nullptr;
    uint8_t *dstUV = nullptr;
    uint32_t w = 0, h = 0, cRows = 0;
    uint32_t captureStride = 0; // src plane 0 stride (and plane 1 stride for DecCopy)
    uint32_t srcBpr1 = 0;       // src plane 1 stride (if non-zero, overrides captureStride for chroma)
    uint64_t dstBpr0 = 0, dstBpr1 = 0;
    uint32_t dstRowBytes0 = 0, dstRowBytes1 = 0; // sub-tile written bytes per row (0 => full dstBpr)
    bool p010 = false, wide = false, packed10 = false;
    bool fastMemcpy = false;
    bool srcCoherent = false;
    bool skipDstCvac = false;
    Mode mode = DecCopy;
};

struct CopyProf {
    uint64_t frames = 0;
    uint64_t totalNs = 0;
    uint64_t civacNs = 0;
    uint64_t copyNs = 0;
    uint64_t cvacNs = 0;
    uint32_t lastFmt = 0;
    uint32_t lastTotalUs = 0;
    uint32_t lastCivacUs = 0;
    uint32_t lastCopyUs = 0;
    uint32_t lastCvacUs = 0;
    uint32_t lastMainChunks = 0;
    uint32_t lastAligned = 0;
};
CopyProf gCopyProf;

inline uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

void copyRowPixels(uint8_t *out, const uint8_t *in, uint32_t samples, uint64_t room,
                   bool p010, bool wide, bool packed10) {
    if (packed10) {
        // Apple 'p420' (0x70343230): 3 x 10-bit samples packed into 32-bit LE word:
        // word = s0 | (s1 << 10) | (s2 << 20) (verified via CoreVideo BlackBlock 0x04010040 / 0x20080200).
        uint32_t *wdst = reinterpret_cast<uint32_t *>(out);
        const uint32_t maxWords = uint32_t(room / 4u);
        const uint32_t words = ((samples + 2u) / 3u) < maxWords ? ((samples + 2u) / 3u) : maxWords;
        if (p010) {
            const uint16_t *wsrc = reinterpret_cast<const uint16_t *>(in);
            uint32_t g = 0;
            if (((uintptr_t(out) | uintptr_t(in)) & 15u) == 0u) {
                const uint32_t fullWords = samples / 3u;
                const uint32_t usableWords = fullWords < words ? fullWords : words;
                uint32_t blk24 = usableWords / 8u;
                if (blk24) {
                    const uint8_t *sPtr = in;
                    uint8_t *dPtr = out;
                    uint32_t cnt = blk24;
                    __asm__ volatile(
                        "1:\n\t"
                        "ld3   {v0.8h, v1.8h, v2.8h}, [%[s]], #48\n\t"
                        "ushr  v0.8h, v0.8h, #6\n\t"
                        "ushr  v1.8h, v1.8h, #6\n\t"
                        "ushr  v2.8h, v2.8h, #6\n\t"
                        "uxtl  v3.4s, v0.4h\n\t"
                        "uxtl  v4.4s, v1.4h\n\t"
                        "uxtl  v5.4s, v2.4h\n\t"
                        "shl   v4.4s, v4.4s, #10\n\t"
                        "shl   v5.4s, v5.4s, #20\n\t"
                        "orr   v3.16b, v3.16b, v4.16b\n\t"
                        "orr   v3.16b, v3.16b, v5.16b\n\t"
                        "uxtl2 v6.4s, v0.8h\n\t"
                        "uxtl2 v7.4s, v1.8h\n\t"
                        "uxtl2 v4.4s, v2.8h\n\t"
                        "shl   v7.4s, v7.4s, #10\n\t"
                        "shl   v4.4s, v4.4s, #20\n\t"
                        "orr   v6.16b, v6.16b, v7.16b\n\t"
                        "orr   v6.16b, v6.16b, v4.16b\n\t"
                        "stnp  q3, q6, [%[d]]\n\t"
                        "add   %[d], %[d], #32\n\t"
                        "subs  %w[n], %w[n], #1\n\t"
                        "b.ne  1b"
                        : [s] "+r"(sPtr), [d] "+r"(dPtr), [n] "+r"(cnt)
                        :
                        : "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "cc", "memory");
                    g = blk24 * 8u;
                }
            }
            for (; g < words; ++g) {
                const uint32_t i = g * 3u;
                const uint32_t s0 = (i < samples) ? (uint32_t(wsrc[i]) >> 6) : 0u;
                const uint32_t s1 = (i + 1u < samples) ? (uint32_t(wsrc[i + 1u]) >> 6) : 0u;
                const uint32_t s2 = (i + 2u < samples) ? (uint32_t(wsrc[i + 2u]) >> 6) : 0u;
                wdst[g] = (s0 & 0x3ffu) | ((s1 & 0x3ffu) << 10) | ((s2 & 0x3ffu) << 20);
            }
        } else {
            for (uint32_t g = 0; g < words; ++g) {
                const uint32_t i = g * 3u;
                const uint32_t s0 = (i < samples) ? (uint32_t(in[i]) << 2) : 0u;
                const uint32_t s1 = (i + 1u < samples) ? (uint32_t(in[i + 1u]) << 2) : 0u;
                const uint32_t s2 = (i + 2u < samples) ? (uint32_t(in[i + 2u]) << 2) : 0u;
                wdst[g] = (s0 & 0x3ffu) | ((s1 & 0x3ffu) << 10) | ((s2 & 0x3ffu) << 20);
            }
        }
    } else if (p010 && wide) {
        const uint32_t bytes = uint64_t(samples) * 2 < room ? samples * 2 : uint32_t(room);
        memcpy(out, in, bytes);
    } else if (p010) {
        const uint16_t *wsrc = reinterpret_cast<const uint16_t *>(in);
        const uint32_t n = samples < room ? samples : uint32_t(room);
        uint32_t x = 0;
        if (((uintptr_t(out) | uintptr_t(in)) & 15u) == 0u) {
            const uint32_t blk32 = n / 32u;
            if (blk32) {
                const uint8_t *sPtr = in;
                uint8_t *dPtr = out;
                uint32_t cnt = blk32;
                __asm__ volatile(
                    "1:\n\t"
                    "ldnp  q0, q1, [%[s]]\n\t"
                    "ldnp  q2, q3, [%[s], #32]\n\t"
                    "add   %[s], %[s], #64\n\t"
                    "shrn  v0.8b, v0.8h, #8\n\t"
                    "shrn2 v0.16b, v1.8h, #8\n\t"
                    "shrn  v2.8b, v2.8h, #8\n\t"
                    "shrn2 v2.16b, v3.8h, #8\n\t"
                    "stnp  q0, q2, [%[d]]\n\t"
                    "add   %[d], %[d], #32\n\t"
                    "subs  %w[n], %w[n], #1\n\t"
                    "b.ne  1b"
                    : [s] "+r"(sPtr), [d] "+r"(dPtr), [n] "+r"(cnt)
                    :
                    : "v0", "v1", "v2", "v3", "cc", "memory");
                x = blk32 * 32u;
            }
        }
        for (; x < n; ++x) out[x] = uint8_t(wsrc[x] >> 8);
    } else if (!wide) {
        const uint32_t n = samples < room ? samples : uint32_t(room);
        memcpy(out, in, n);
    } else {
        uint16_t *wdst = reinterpret_cast<uint16_t *>(out);
        const uint32_t n = samples < room / 2 ? samples : uint32_t(room / 2);
        for (uint32_t x = 0; x < n; ++x) wdst[x] = uint16_t(in[x]) << 8;
    }
}

inline void unpackP420RowToP010(uint8_t *dstRow, const uint8_t *srcRow, uint32_t samples, uint64_t srcBpr) {
    const uint32_t *wsrc = reinterpret_cast<const uint32_t *>(srcRow);
    uint16_t *wdst = reinterpret_cast<uint16_t *>(dstRow);
    const uint32_t maxW = uint32_t(srcBpr / 4u);
    const uint32_t fullTriples = (samples / 3u) < maxW ? (samples / 3u) : maxW;
    uint32_t g = 0;
    for (; g < fullTriples; ++g) {
        const uint32_t wv = wsrc[g];
        const uint32_t x = g * 3u;
        wdst[x + 0u] = uint16_t((wv & 0x3ffu) << 6);
        wdst[x + 1u] = uint16_t(((wv >> 10) & 0x3ffu) << 6);
        wdst[x + 2u] = uint16_t(((wv >> 20) & 0x3ffu) << 6);
    }
    for (uint32_t x = fullTriples * 3u; x < samples; ++x) {
        const uint32_t idx = x / 3u;
        const uint32_t wv = (idx < maxW) ? wsrc[idx] : 0u;
        wdst[x] = uint16_t(((wv >> ((x % 3u) * 10u)) & 0x3ffu) << 6);
    }
}

inline void unpackP420RowToNv12(uint8_t *dstRow, const uint8_t *srcRow, uint32_t samples, uint64_t srcBpr) {
    const uint32_t *wsrc = reinterpret_cast<const uint32_t *>(srcRow);
    const uint32_t maxW = uint32_t(srcBpr / 4u);
    const uint32_t fullTriples = (samples / 3u) < maxW ? (samples / 3u) : maxW;
    for (uint32_t g = 0; g < fullTriples; ++g) {
        const uint32_t wv = wsrc[g];
        const uint32_t x = g * 3u;
        dstRow[x + 0u] = uint8_t((wv >> 2) & 0xffu);
        dstRow[x + 1u] = uint8_t((wv >> 12) & 0xffu);
        dstRow[x + 2u] = uint8_t((wv >> 22) & 0xffu);
    }
    for (uint32_t x = fullTriples * 3u; x < samples; ++x) {
        const uint32_t idx = x / 3u;
        const uint32_t wv = (idx < maxW) ? wsrc[idx] : 0u;
        dstRow[x] = uint8_t(((wv >> ((x % 3u) * 10u)) & 0x3ffu) >> 2);
    }
}

inline uint8_t clampU8(int32_t v) {
    return uint8_t(v < 0 ? 0 : (v > 255 ? 255 : v));
}

void runBgraToNv12Stripe(const CopyJob &j, unsigned tid, unsigned total) {
    const uint32_t pairs = j.h / 2u;
    const uint32_t p0 = (pairs * tid) / total;
    const uint32_t p1 = (pairs * (tid + 1u)) / total;
    const uint32_t wEven = j.w & ~1u;
    for (uint32_t py = p0; py < p1; ++py) {
        const uint32_t y = py * 2u;
        const uint8_t *s0 = j.luma + uint64_t(y) * j.captureStride;
        const uint8_t *s1 = j.luma + uint64_t(y + 1u) * j.captureStride;
        uint8_t *dy0 = j.dstY + uint64_t(y) * j.dstBpr0;
        uint8_t *dy1 = j.dstY + uint64_t(y + 1u) * j.dstBpr0;
        uint8_t *duv = j.dstUV + uint64_t(py) * j.dstBpr1;
        for (uint32_t x = 0; x < wEven; x += 2u) {
            const uint8_t *a0 = s0 + x * 4u, *a1 = a0 + 4u;
            const uint8_t *b0 = s1 + x * 4u, *b1 = b0 + 4u;
            // BT.709 limited range: Y = (47*R + 157*G + 16*B + 128)>>8 + 16
            dy0[x + 0u] = clampU8(((47 * int32_t(a0[2]) + 157 * int32_t(a0[1]) + 16 * int32_t(a0[0]) + 128) >> 8) + 16);
            dy0[x + 1u] = clampU8(((47 * int32_t(a1[2]) + 157 * int32_t(a1[1]) + 16 * int32_t(a1[0]) + 128) >> 8) + 16);
            dy1[x + 0u] = clampU8(((47 * int32_t(b0[2]) + 157 * int32_t(b0[1]) + 16 * int32_t(b0[0]) + 128) >> 8) + 16);
            dy1[x + 1u] = clampU8(((47 * int32_t(b1[2]) + 157 * int32_t(b1[1]) + 16 * int32_t(b1[0]) + 128) >> 8) + 16);
            const int32_t r = (int32_t(a0[2]) + int32_t(a1[2]) + int32_t(b0[2]) + int32_t(b1[2]) + 2) >> 2;
            const int32_t g = (int32_t(a0[1]) + int32_t(a1[1]) + int32_t(b0[1]) + int32_t(b1[1]) + 2) >> 2;
            const int32_t b = (int32_t(a0[0]) + int32_t(a1[0]) + int32_t(b0[0]) + int32_t(b1[0]) + 2) >> 2;
            duv[x + 0u] = clampU8(((-26 * r - 87 * g + 112 * b + 128) >> 8) + 128);
            duv[x + 1u] = clampU8(((112 * r - 102 * g - 10 * b + 128) >> 8) + 128);
        }
    }
    if (!j.skipDstCvac && p1 > p0) {
        dcacheCvacRange(j.dstY + uint64_t(p0 * 2u) * j.dstBpr0, size_t((p1 - p0) * 2u) * j.dstBpr0);
        dcacheCvacRange(j.dstUV + uint64_t(p0) * j.dstBpr1, size_t(p1 - p0) * j.dstBpr1);
    }
}

void runCopyStripe(const CopyJob &j, unsigned tid, unsigned total,
                   uint64_t *outCivacNs = nullptr, uint64_t *outCopyNs = nullptr, uint64_t *outCvacNs = nullptr) {
    if (j.mode == CopyJob::EncBgraToNv12) {
        const uint64_t t0 = outCopyNs ? nowNs() : 0;
        runBgraToNv12Stripe(j, tid, total);
        if (outCivacNs) { *outCivacNs = 0; *outCopyNs = nowNs() - t0; *outCvacNs = 0; }
        return;
    }
    const uint32_t y0 = (j.h * tid) / total;
    const uint32_t y1 = (j.h * (tid + 1u)) / total;
    const uint32_t cy0 = (j.cRows * tid) / total;
    const uint32_t cy1 = (j.cRows * (tid + 1u)) / total;
    const uint32_t cSrcStride = j.srcBpr1 ? j.srcBpr1 : j.captureStride;
    uint64_t tCivac = 0, tCopy = 0, tCvac = 0;
    const bool prof = (outCivacNs != nullptr);

    if (y1 > y0) {
        const uint8_t *srcY = j.luma + uint64_t(y0) * j.captureStride;
        uint8_t *dstY = j.dstY + uint64_t(y0) * j.dstBpr0;
        const size_t srcBytes = size_t(y1 - y0) * j.captureStride;
        const size_t dstBytes = size_t(y1 - y0) * j.dstBpr0;
        const uint64_t t0 = prof ? nowNs() : 0;
        if (!j.srcCoherent) dcacheCivacRange(srcY, srcBytes);
        const uint64_t t1 = prof ? nowNs() : 0;
        if (j.mode == CopyJob::EncUnpackP420ToP010) {
            for (uint32_t y = y0; y < y1; ++y)
                unpackP420RowToP010(j.dstY + uint64_t(y) * j.dstBpr0,
                                    j.luma + uint64_t(y) * j.captureStride, j.w, j.captureStride);
        } else if (j.mode == CopyJob::EncUnpackP420ToNv12) {
            for (uint32_t y = y0; y < y1; ++y)
                unpackP420RowToNv12(j.dstY + uint64_t(y) * j.dstBpr0,
                                    j.luma + uint64_t(y) * j.captureStride, j.w, j.captureStride);
        } else if (j.fastMemcpy) {
            memcpy(dstY, srcY, srcBytes);
        } else {
            const uint64_t roomY = j.dstRowBytes0 ? uint64_t(j.dstRowBytes0) : j.dstBpr0;
            for (uint32_t y = y0; y < y1; ++y)
                copyRowPixels(j.dstY + uint64_t(y) * j.dstBpr0,
                              j.luma + uint64_t(y) * j.captureStride,
                              j.w, roomY, j.p010, j.wide, j.packed10);
        }
        const uint64_t t2 = prof ? nowNs() : 0;
        if (!j.skipDstCvac) {
            if (j.dstRowBytes0 && j.dstRowBytes0 < j.dstBpr0) {
                for (uint32_t y = y0; y < y1; ++y)
                    dcacheCvacLines(j.dstY + uint64_t(y) * j.dstBpr0, j.dstRowBytes0);
                __asm__ volatile("dsb sy" ::: "memory");
            } else {
                dcacheCvacRange(dstY, dstBytes);
            }
        }
        const uint64_t t3 = prof ? nowNs() : 0;
        if (prof) { tCivac += t1 - t0; tCopy += t2 - t1; tCvac += t3 - t2; }
    }

    if (cy1 > cy0) {
        const uint8_t *srcUV = j.chroma + uint64_t(cy0) * cSrcStride;
        uint8_t *dstUV = j.dstUV + uint64_t(cy0) * j.dstBpr1;
        const size_t srcBytes = size_t(cy1 - cy0) * cSrcStride;
        const size_t dstBytes = size_t(cy1 - cy0) * j.dstBpr1;
        const uint64_t t0 = prof ? nowNs() : 0;
        if (!j.srcCoherent) dcacheCivacRange(srcUV, srcBytes);
        const uint64_t t1 = prof ? nowNs() : 0;
        if (j.mode == CopyJob::EncUnpackP420ToP010) {
            for (uint32_t y = cy0; y < cy1; ++y)
                unpackP420RowToP010(j.dstUV + uint64_t(y) * j.dstBpr1,
                                    j.chroma + uint64_t(y) * cSrcStride, j.w, cSrcStride);
        } else if (j.mode == CopyJob::EncUnpackP420ToNv12) {
            for (uint32_t y = cy0; y < cy1; ++y)
                unpackP420RowToNv12(j.dstUV + uint64_t(y) * j.dstBpr1,
                                    j.chroma + uint64_t(y) * cSrcStride, j.w, cSrcStride);
        } else if (j.fastMemcpy) {
            memcpy(dstUV, srcUV, srcBytes);
        } else {
            const uint64_t roomUV = j.dstRowBytes1 ? uint64_t(j.dstRowBytes1) : j.dstBpr1;
            for (uint32_t y = cy0; y < cy1; ++y)
                copyRowPixels(j.dstUV + uint64_t(y) * j.dstBpr1,
                              j.chroma + uint64_t(y) * cSrcStride,
                              j.w, roomUV, j.p010, j.wide, j.packed10);
        }
        const uint64_t t2 = prof ? nowNs() : 0;
        if (!j.skipDstCvac) {
            if (j.dstRowBytes1 && j.dstRowBytes1 < j.dstBpr1) {
                for (uint32_t y = cy0; y < cy1; ++y)
                    dcacheCvacLines(j.dstUV + uint64_t(y) * j.dstBpr1, j.dstRowBytes1);
                __asm__ volatile("dsb sy" ::: "memory");
            } else {
                dcacheCvacRange(dstUV, dstBytes);
            }
        }
        const uint64_t t3 = prof ? nowNs() : 0;
        if (prof) { tCivac += t1 - t0; tCopy += t2 - t1; tCvac += t3 - t2; }
    }
    if (prof) {
        *outCivacNs = tCivac;
        *outCopyNs = tCopy;
        *outCvacNs = tCvac;
    }
}

struct CopyPool {
    static constexpr unsigned kHelpers = 5u;
    static constexpr unsigned kChunks = 24u;
    static constexpr integer_t kWorkerPri = 86; // BASEPRI_KERNEL + 5 (< BASEPRI_VM=91): keeps continuous video copy on P-cores
    IOLock *lock = nullptr;
    IOLock *doneLock = nullptr;
    bool ready = false;
    uint32_t busy = 0;
    uint32_t remaining = 0;
    uint32_t nextChunk = 0;
    uint64_t gen = 0;
    CopyJob activeJob = {};

    struct HelperArg { CopyPool *pool; unsigned tid; };
    HelperArg helperArgs[kHelpers] = {};

    unsigned runStealLoop(const CopyJob &job, uint64_t *outCivac = nullptr,
                          uint64_t *outCopy = nullptr, uint64_t *outCvac = nullptr) {
        uint64_t sCivac = 0, sCopy = 0, sCvac = 0;
        unsigned done = 0;
        for (;;) {
            const unsigned c = __atomic_fetch_add(&nextChunk, 1u, __ATOMIC_ACQ_REL);
            if (c >= kChunks) break;
            ++done;
            if (outCivac) {
                uint64_t a = 0, b = 0, d = 0;
                runCopyStripe(job, c, kChunks, &a, &b, &d);
                sCivac += a; sCopy += b; sCvac += d;
            } else {
                runCopyStripe(job, c, kChunks);
            }
        }
        if (outCivac) { *outCivac = sCivac; *outCopy = sCopy; *outCvac = sCvac; }
        return done;
    }

    static void helperEntry(void *arg, wait_result_t) {
        const HelperArg *ha = static_cast<const HelperArg *>(arg);
        CopyPool *p = ha->pool;
        const unsigned tid = ha->tid;
        char name[20];
        snprintf(name, sizeof name, "iris-avd-cp%u", tid);
        thread_set_thread_name(current_thread(), name);

        uint64_t seen = 0;
        for (;;) {
            IOLockLock(p->lock);
            while (p->gen == seen)
                IOLockSleep(p->lock, &p->gen, THREAD_UNINT);
            seen = p->gen;
            const CopyJob job = p->activeJob;
            IOLockUnlock(p->lock);

            (void)p->runStealLoop(job);

            if (__atomic_sub_fetch(&p->remaining, 1u, __ATOMIC_ACQ_REL) == 0u) {
                IOLockLock(p->doneLock);
                IOLockWakeup(p->doneLock, &p->remaining, false);
                IOLockUnlock(p->doneLock);
            }
        }
    }

    void init() {
        if (ready) return;
        lock = IOLockAlloc();
        doneLock = IOLockAlloc();
        if (!lock || !doneLock) return;
        unsigned started = 0;
        for (unsigned i = 0; i < kHelpers; ++i) {
            helperArgs[i] = {this, i + 1u};
            thread_t th = nullptr;
            if (kernel_thread_start_priority(helperEntry, &helperArgs[i], kWorkerPri, &th) == KERN_SUCCESS) {
                thread_deallocate(th);
                ++started;
            }
        }
        ready = (started == kHelpers);
    }

    void execute(const CopyJob &j, uint32_t fmt) {
        if (!j.luma || !j.dstY || !j.w || !j.h) return;
        if (j.mode == CopyJob::DecCopy && (!j.chroma || !j.dstUV)) return;
        const uint64_t tStart = nowNs();
        uint64_t tCivac = 0, tCopy = 0, tCvac = 0;
        unsigned mainChunks = kChunks;
        const uintptr_t lineMask = dcacheLineSize() - 1u;
        const bool aligned = ((reinterpret_cast<uintptr_t>(j.luma) |
                               reinterpret_cast<uintptr_t>(j.chroma) |
                               reinterpret_cast<uintptr_t>(j.dstY) |
                               reinterpret_cast<uintptr_t>(j.dstUV) |
                               uintptr_t(j.captureStride) |
                               uintptr_t(j.dstBpr0) |
                               uintptr_t(j.dstBpr1)) & lineMask) == 0u;
        if (!ready || uint64_t(j.w) * j.h < 921600ULL || !aligned ||
            __atomic_exchange_n(&busy, 1u, __ATOMIC_ACQ_REL) != 0u) {
            runCopyStripe(j, 0u, 1u, &tCivac, &tCopy, &tCvac);
        } else {
            __atomic_store_n(&nextChunk, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&remaining, kHelpers, __ATOMIC_RELEASE);
            IOLockLock(lock);
            activeJob = j;
            ++gen;
            IOLockUnlock(lock);
            // Wake helpers after unlocking mutex to avoid thundering-herd lock contention
            IOLockWakeup(lock, &gen, false);

            mainChunks = runStealLoop(j, &tCivac, &tCopy, &tCvac);

            if (__atomic_load_n(&remaining, __ATOMIC_ACQUIRE) != 0u) {
                IOLockLock(doneLock);
                while (__atomic_load_n(&remaining, __ATOMIC_ACQUIRE) != 0u)
                    IOLockSleep(doneLock, &remaining, THREAD_UNINT);
                IOLockUnlock(doneLock);
            }
            __atomic_store_n(&busy, 0u, __ATOMIC_RELEASE);
        }
        const uint64_t tTotal = nowNs() - tStart;
        __atomic_store_n(&gCopyProf.lastFmt, fmt, __ATOMIC_RELAXED);
        __atomic_store_n(&gCopyProf.lastTotalUs, uint32_t(tTotal / 1000ULL), __ATOMIC_RELAXED);
        __atomic_store_n(&gCopyProf.lastCivacUs, uint32_t(tCivac / 1000ULL), __ATOMIC_RELAXED);
        __atomic_store_n(&gCopyProf.lastCopyUs, uint32_t(tCopy / 1000ULL), __ATOMIC_RELAXED);
        __atomic_store_n(&gCopyProf.lastCvacUs, uint32_t(tCvac / 1000ULL), __ATOMIC_RELAXED);
        __atomic_store_n(&gCopyProf.lastMainChunks, mainChunks, __ATOMIC_RELAXED);
        __atomic_store_n(&gCopyProf.lastAligned, aligned ? 1u : 0u, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gCopyProf.frames, 1ULL, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gCopyProf.totalNs, tTotal, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gCopyProf.civacNs, tCivac, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gCopyProf.copyNs, tCopy, __ATOMIC_RELAXED);
        __atomic_fetch_add(&gCopyProf.cvacNs, tCvac, __ATOMIC_RELAXED);
    }
};

CopyPool gCopyPool;

// Decoupled async copy/pack (and Plan A proactive UBWC materialize) worker so Iris33 HW decode overlaps 100%.
struct AsyncCopyItem {
    CopyJob job = {};
    uint32_t dstFmt = 0;
    SurfaceMapRef *mapRef = nullptr;
    void (*doneFn)(void *ctx, unsigned capIdx, uint32_t fn, bool ok) = nullptr;
    void *doneCtx = nullptr;
    unsigned capIdx = 0;
    uint32_t frameNum = 0;
    bool materializeUbwc = false;
    uint64_t anchorPa = 0;
};

struct AsyncCopyQueue {
    static constexpr unsigned kCap = 32u;
    IOLock *lock = nullptr;
    bool ready = false;
    AsyncCopyItem ring[kCap] = {};
    unsigned head = 0, tail = 0;

    static void workerEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "iris-avd-acp");
        AsyncCopyQueue *q = static_cast<AsyncCopyQueue *>(arg);
        for (;;) {
            IOLockLock(q->lock);
            while (q->head == q->tail)
                IOLockSleep(q->lock, &q->ring, THREAD_UNINT);
            const AsyncCopyItem item = q->ring[q->tail++ % kCap];
            IOLockUnlock(q->lock);

            bool ok = true;
            if (item.materializeUbwc) {
                ok = irisVideoMaterializeByAnchor(item.anchorPa);
            } else {
                gCopyPool.execute(item.job, item.dstFmt);
            }
            if (item.mapRef) item.mapRef->release();
            if (item.doneFn) item.doneFn(item.doneCtx, item.capIdx, item.frameNum, ok);
        }
    }

    void init() {
        if (ready) return;
        lock = IOLockAlloc();
        if (!lock) return;
        thread_t th = nullptr;
        if (kernel_thread_start_priority(workerEntry, this, CopyPool::kWorkerPri, &th) == KERN_SUCCESS) {
            thread_deallocate(th);
            ready = true;
        }
    }

    bool push(const AsyncCopyItem &item) {
        if (!ready || !lock) return false;
        IOLockLock(lock);
        if (head - tail >= kCap) {
            IOLockUnlock(lock);
            return false;
        }
        ring[head++ % kCap] = item;
        IOLockWakeup(lock, &ring, false);
        IOLockUnlock(lock);
        return true;
    }
};

AsyncCopyQueue gAsyncCopyQueue;

// --- Shared IrisMedia event routing table ---------------------------------------------------
constexpr unsigned kSinkRingSize = 128u;
struct MediaSessionSink {
    unsigned device = ~0u;
    uint32_t v4l2 = 0;
    bool active = false;
    IOLock *lock = nullptr;
    V4l2Event ring[kSinkRingSize] = {};
    unsigned head = 0, tail = 0;
};

IOLock *gSinkTableLock = nullptr;
MediaSessionSink *gSinkTable[32] = {};

[[maybe_unused]] void registerSink(MediaSessionSink *s) {
    IOLockLock(gSinkTableLock);
    for (MediaSessionSink *&slot : gSinkTable) if (!slot) { slot = s; break; }
    IOLockUnlock(gSinkTableLock);
}

void unregisterSink(MediaSessionSink *s) {
    IOLockLock(gSinkTableLock);
    for (MediaSessionSink *&slot : gSinkTable) if (slot == s) slot = nullptr;
    IOLockUnlock(gSinkTableLock);
}

void irisMediaSink(void *context, const uint8_t *event, uint32_t size) {
    const unsigned device = unsigned(uintptr_t(context));
    if (size < 8) return;
    uint32_t kind = 0, session = 0;
    memcpy(&kind, event, 4);
    memcpy(&session, event + 4, 4);
    V4l2Event e = {kind, 0, 0, 0, 0, 0};
    if (kind == MediaEvtDqbuf && size >= 8 + sizeof(V4l2Buffer)) {
        V4l2Buffer b;
        memcpy(&b, event + 8, 88);
        memcpy(&b.plane, event + 8 + 88, sizeof b.plane);
        e.type = b.type; e.index = b.index; e.bytesused = b.plane.bytesused; e.flags = b.flags; e.sec = b.sec;
    } else if (kind == MediaEvtEvent && size >= 12) {
        memcpy(&e.type, event + 8, 4);
    }
    IOLockLock(gSinkTableLock);
    for (MediaSessionSink *s : gSinkTable) {
        if (!s || !s->active || s->device != device || s->v4l2 != session) continue;
        IOLockLock(s->lock);
        if (s->head - s->tail < kSinkRingSize) s->ring[s->head++ % kSinkRingSize] = e;
        IOLockUnlock(s->lock);
        IOLockWakeup(s->lock, &s->ring, false);
    }
    IOLockUnlock(gSinkTableLock);
}

unsigned findDecoderDevice() {
    static unsigned dev = ~0u;
    if (dev != ~0u) return dev;
    for (unsigned d = 0; d < iris_media_devices(); ++d) {
        if (!iris_media_is_up(d) || !strnstr(iris_media_card(d), "decoder", 33)) continue;
        iris_media_set_sink(d, irisMediaSink, reinterpret_cast<void *>(uintptr_t(d)));
        dev = d;
        break;
    }
    return dev;
}

unsigned findEncoderDevice() {
    static unsigned dev = ~0u;
    if (dev != ~0u) return dev;
    for (unsigned d = 0; d < iris_media_devices(); ++d) {
        if (!iris_media_is_up(d) || !strnstr(iris_media_card(d), "encoder", 33)) continue;
        iris_media_set_sink(d, irisMediaSink, reinterpret_cast<void *>(uintptr_t(d)));
        dev = d;
        break;
    }
    return dev;
}

struct MappedBuf {
    uint64_t length = 0;
    IOBufferMemoryDescriptor *buffer = nullptr;
    IOMemoryDescriptor *memory = nullptr;   // Direct/external memory descriptor (owned when set)
    SurfaceMapRef *pinnedMap = nullptr;     // Retained SurfaceMapRef (DirectLinear dec / ZeroCopy enc)
    IOMemoryDescriptor *extComp = nullptr;  // Retained Video UBWC companion (ZeroCopy UBWC enc)
    uint8_t *bytes = nullptr;
    bool queued = false;
    bool copyInFlight = false;
    uint32_t pinnedIosid = 0;
    uint32_t boundFrameNum = 0;
    uint64_t boundAnchorPa = 0;
    uint64_t boundCompId = 0;
    uint64_t boundSeq = 0;
    uint64_t userToken = 0;
};

void unmapMappedBuf(MappedBuf &m) {
    if (m.buffer) { m.buffer->complete(); m.buffer->release(); }
    if (m.memory) { m.memory->complete(); m.memory->release(); }
    if (m.pinnedMap) { m.pinnedMap->release(); }
    if (m.extComp) { m.extComp->complete(); m.extComp->release(); }
    m = MappedBuf();
}

bool mapUserptrBuf(unsigned dev, uint32_t v4l2, uint32_t type, uint32_t index, MappedBuf &m,
                   bool cleanOnce = false, bool noKernelMap = false) {
    V4l2Buffer b = {};
    b.index = index; b.type = type; b.memory = MemoryUserPtr; b.length = 1;
    int r = iris_media_ioctl(dev, v4l2, IocQuerybuf, &b, sizeof b, sizeof b);
    if (r || !b.plane.length) { recordErr(10, r ? r : -1); return false; }
    m.length = b.plane.length;
    m.buffer = IOBufferMemoryDescriptor::inTaskWithOptions(
        noKernelMap ? nullptr : kernel_task,
        IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable),
        m.length, 16384);
    if (!m.buffer || m.buffer->prepare() != kIOReturnSuccess) {
        OSSafeReleaseNULL(m.buffer);
        recordErr(11, int32_t(m.length));
        return false;
    }
    m.bytes = noKernelMap ? nullptr : static_cast<uint8_t *>(m.buffer->getBytesNoCopy());
    if (cleanOnce) {
        if (m.bytes) {
            memset(m.bytes, 0, m.length);
            dcacheCivacRange(m.bytes, m.length);
        } else {
            // TASK_NULL pageable descriptors are zero-filled on wire by XNU VM; clean/invalidate once
            // without consuming any kernel_map VA so DPU & A750 never see stale zero cache lines.
            m.buffer->performOperation(kIOMemoryIncoherentIOFlush, 0, m.length);
        }
    }
    return true;
}

int queueMappedBuf(unsigned dev, uint32_t v4l2, V4l2Buffer &b, const MappedBuf &m) {
    b.memory = MemoryUserPtr;
    b.length = 1;
    b.plane.m = m.bytes ? uint64_t(uintptr_t(m.bytes))
                        : uint64_t(uintptr_t(m.buffer ? static_cast<void *>(m.buffer)
                                                      : (m.extComp ? static_cast<void *>(m.extComp)
                                                                   : static_cast<void *>(m.memory))));
    b.plane.length = uint32_t(m.length);
    IOMemoryDescriptor *desc = m.extComp
        ? m.extComp
        : (m.pinnedMap ? m.pinnedMap->mem
                       : (m.buffer ? static_cast<IOMemoryDescriptor *>(m.buffer) : m.memory));
    return iris_media_qbuf(dev, v4l2, &b, desc);
}

// AV1 OBU scanner (matching VtHost.cpp)
void av1ScanObus(const uint8_t *p, const uint8_t *end, bool &hasSeqHdr, bool &hasTd,
                 const uint8_t **seqPtr = nullptr, uint32_t *seqLen = nullptr) {
    hasSeqHdr = false;
    hasTd = false;
    if (seqPtr) *seqPtr = nullptr;
    if (seqLen) *seqLen = 0;
    while (p < end) {
        const uint8_t *obuStart = p;
        const uint8_t hdr = *p++;
        if (hdr & 0x80u) break;
        const uint8_t obuType = (hdr >> 3) & 0x0fu;
        const bool hasExt = (hdr & 0x04u) != 0;
        const bool hasSize = (hdr & 0x02u) != 0;
        if (hasExt) { if (p >= end) break; ++p; }
        uint64_t obuSize = uint64_t(end - p);
        if (hasSize) {
            obuSize = 0;
            bool ok = false;
            for (unsigned shift = 0; shift < 56 && p < end; shift += 7) {
                const uint8_t b = *p++;
                obuSize |= uint64_t(b & 0x7fu) << shift;
                if (!(b & 0x80u)) { ok = true; break; }
            }
            if (!ok || obuSize > uint64_t(end - p)) break;
        }
        if (obuType == 1u) {
            hasSeqHdr = true;
            if (seqPtr && seqLen && !*seqPtr) {
                *seqPtr = obuStart;
                *seqLen = uint32_t((p + obuSize) - obuStart);
            }
        } else if (obuType == 2u) {
            hasTd = true;
        } else if (obuType == 3u || obuType == 6u) {
            break;
        }
        p += obuSize;
    }
}

// ============================================================================
// Compact Bitstream Helpers (Annex-B / Exp-Golomb / H.264 & HEVC Param Sets)
// ============================================================================
struct BitReader {
    const uint8_t *data = nullptr;
    uint32_t bitLen = 0;
    uint32_t pos = 0;
    bool err = false;

    uint32_t getBits(unsigned n) {
        if (n == 0) return 0;
        if (pos + n > bitLen) { err = true; pos = bitLen; return 0; }
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) {
            const uint32_t b = (data[pos >> 3] >> (7u - (pos & 7u))) & 1u;
            v = (v << 1) | b;
            ++pos;
        }
        return v;
    }

    uint32_t getUE() {
        unsigned zeros = 0;
        while (pos < bitLen && getBits(1) == 0u) {
            if (++zeros > 24u) { err = true; return 0; }
        }
        if (err) return 0;
        if (zeros == 0u) return 0u;
        return ((1u << zeros) - 1u) + getBits(zeros);
    }

    int32_t getSE() {
        const uint32_t u = getUE();
        return (u & 1u) ? int32_t((u + 1u) >> 1) : -int32_t(u >> 1);
    }
};

struct BitWriter {
    uint8_t *buf = nullptr;
    uint32_t cap = 0;
    uint32_t bitPos = 0;
    bool overflow = false;

    void putBits(uint32_t val, unsigned n) {
        for (unsigned i = 0; i < n; ++i) {
            const uint32_t byteIdx = bitPos >> 3;
            if (byteIdx >= cap) { overflow = true; return; }
            if ((bitPos & 7u) == 0u) buf[byteIdx] = 0;
            if ((val >> (n - 1u - i)) & 1u) buf[byteIdx] |= uint8_t(1u << (7u - (bitPos & 7u)));
            ++bitPos;
        }
    }

    void putUE(uint32_t v) {
        const uint32_t codeNum = v + 1u;
        unsigned bits = 0;
        for (uint32_t t = codeNum; t > 1u; t >>= 1) ++bits;
        putBits(0u, bits);
        putBits(codeNum, bits + 1u);
    }

    void putSE(int32_t v) {
        const uint32_t code = (v > 0) ? (uint32_t(v) * 2u - 1u) : (uint32_t(-v) * 2u);
        putUE(code);
    }

    void finishRbsp() {
        putBits(1u, 1u);
        while (bitPos & 7u) putBits(0u, 1u);
    }

    uint32_t byteLen() const { return (bitPos + 7u) >> 3; }
};

int32_t sextBits(uint32_t v, unsigned bits) {
    const uint32_t mask = (1u << bits) - 1u;
    v &= mask;
    if (v & (1u << (bits - 1u))) return int32_t(v | ~mask);
    return int32_t(v);
}

uint32_t rdBE32(const uint8_t *p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

// Strip 00 00 03 emulation prevention bytes from NAL payload into RBSP buffer
uint32_t stripEpb(const uint8_t *src, uint32_t srcLen, uint8_t *dst, uint32_t dstCap, uint32_t *epbCount = nullptr) {
    uint32_t out = 0, epb = 0;
    unsigned zeros = 0;
    for (uint32_t i = 0; i < srcLen && out < dstCap; ++i) {
        const uint8_t b = src[i];
        if (zeros >= 2u && b == 0x03u) {
            zeros = 0;
            ++epb;
            continue;
        }
        dst[out++] = b;
        zeros = (b == 0u) ? (zeros + 1u) : 0u;
    }
    if (epbCount) *epbCount = epb;
    return out;
}

// Emit Annex-B start code (00 00 00 01) + NAL header + EPB-protected RBSP
uint32_t emitAnnexBNal(uint8_t *dst, uint32_t dstCap, const uint8_t *hdr, uint32_t hdrLen,
                       const uint8_t *rbsp, uint32_t rbspLen) {
    uint32_t pos = 0;
    if (pos + 4u + hdrLen >= dstCap) return 0;
    dst[pos++] = 0; dst[pos++] = 0; dst[pos++] = 0; dst[pos++] = 1;
    memcpy(dst + pos, hdr, hdrLen);
    pos += hdrLen;
    unsigned zeros = 0;
    for (uint32_t i = 0; i < rbspLen; ++i) {
        const uint8_t b = rbsp[i];
        if (zeros >= 2u && b <= 0x03u) {
            if (pos + 2u > dstCap) return 0;
            dst[pos++] = 0x03u;
            zeros = 0;
        }
        if (pos + 1u > dstCap) return 0;
        dst[pos++] = b;
        zeros = (b == 0u) ? (zeros + 1u) : 0u;
    }
    return pos;
}

struct AvcIdrCand {
    uint32_t log2MaxFnM4 = 0;
    uint32_t pocType = 0;
    uint32_t log2MaxPocM4 = 2;
    uint32_t bottomFieldPocPresent = 0;
    uint32_t deblockCtrlPresent = 1;
    int32_t picInitQpM26 = 0;
    uint32_t score = 0;
};

struct AvcSynthParams {
    bool valid = false;
    bool interVerified = false;
    uint32_t mbW = 0, mbH = 0, cropW = 0, cropH = 0;
    uint32_t chromaFmt = 1, bdLuma = 0, bdChroma = 0;
    uint32_t frameMbsOnly = 1, transform8x8 = 0, cabac = 1;
    uint32_t qpprimeBypass = 0, constrainedIntra = 0;
    int32_t chromaQpOff = 0, secondChromaQpOff = 0;
    uint32_t weightedPred = 0, weightedBipred = 0;
    uint32_t ppsId = 0;
    uint32_t log2MaxFnM4 = 0;
    uint32_t pocType = 0;
    uint32_t log2MaxPocM4 = 2;
    uint32_t bottomFieldPocPresent = 0;
    uint32_t deblockCtrlPresent = 1;
    int32_t picInitQpM26 = 0;
    uint32_t l0DefaultM1 = 0, l1DefaultM1 = 0;
};

// Solve H.264 IDR slice header parameters against exact bit offset from AppleVideoDecoder.
// Collects up to maxCands valid candidates ranked by canonical IDR heuristics (idr_pic_id==0,
// default marking flags, minimal |pic_init_qp_minus26|), and applies the top candidate to p.
bool solveAvcIdrHeader(const uint8_t *rbsp, uint32_t rbspLen, uint32_t targetBits,
                       bool cabac, int32_t sliceQpY, uint32_t wantDeblockIdc,
                       int32_t wantAlpha, int32_t wantBeta, AvcSynthParams &p,
                       AvcIdrCand *candsOut, unsigned maxCands, unsigned &candCountOut) {
    candCountOut = 0;
    BitReader base = {rbsp, rbspLen * 8u, 0, false};
    (void)base.getUE(); // first_mb_in_slice
    const uint32_t st = base.getUE(); // slice_type (2 or 7 for I)
    const uint32_t ppsId = base.getUE();
    if (base.err || (st != 2u && st != 7u) || ppsId > 255u) return false;
    p.ppsId = ppsId;
    const uint32_t afterPps = base.pos;

    static constexpr uint32_t kFnOrder[] = {0, 1, 2, 3, 4, 5, 6, 8, 7, 9, 10, 11, 12};
    static constexpr uint32_t kPocOrder[] = {2, 0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    static constexpr uint32_t kPocTypes[] = {0u, 2u};
    for (uint32_t deb = 1u; ; --deb) {
        for (uint32_t pocT : kPocTypes) {
            const unsigned bfCnt = (pocT == 0u) ? 2u : 1u;
            const unsigned pocCnt = (pocT == 0u) ? 13u : 1u;
            for (unsigned bf = 0; bf < bfCnt; ++bf) {
                for (unsigned pi = 0; pi < pocCnt; ++pi) {
                    const uint32_t lPocM4 = (pocT == 0u) ? kPocOrder[pi] : 0u;
                    for (uint32_t lFnM4 : kFnOrder) {
                        BitReader br = {rbsp, rbspLen * 8u, afterPps, false};
                        const uint32_t fn = br.getBits(lFnM4 + 4u);
                        if (br.err || fn != 0u) continue; // IDR always has frame_num == 0
                        const uint32_t idrId = br.getUE();
                        if (br.err || idrId > 65535u) continue;
                        int32_t dPocBot = 0;
                        if (pocT == 0u) {
                            const uint32_t poc = br.getBits(lPocM4 + 4u);
                            if (br.err || poc != 0u) continue;
                            if (bf) {
                                dPocBot = br.getSE();
                                if (br.err || dPocBot < -256 || dPocBot > 256) continue;
                            }
                        }
                        const uint32_t noOut = br.getBits(1u); // no_output_of_prior_pics_flag
                        const uint32_t ltr = br.getBits(1u);   // long_term_reference_flag
                        const int32_t qpDelta = br.getSE();
                        if (br.err || qpDelta < -51 || qpDelta > 51) continue;
                        const int32_t initQpM26 = sliceQpY - 26 - qpDelta;
                        if (initQpM26 < -26 || initQpM26 > 25) continue;
                        if (deb) {
                            const uint32_t didc = br.getUE();
                            if (br.err || didc != wantDeblockIdc) continue;
                            if (didc != 1u) {
                                const int32_t a = br.getSE();
                                const int32_t b = br.getSE();
                                if (br.err || a != wantAlpha || b != wantBeta) continue;
                            }
                        } else if (wantDeblockIdc != 0u || wantAlpha != 0 || wantBeta != 0) {
                            continue;
                        }
                        uint32_t endBit = br.pos;
                        if (cabac && (endBit & 7u)) {
                            // CABAC alignment: 1-bits to byte boundary!
                            bool padOk = true;
                            while (endBit & 7u) {
                                if (br.getBits(1u) != 1u) { padOk = false; break; }
                                ++endBit;
                            }
                            if (!padOk || br.err) continue;
                        }
                        if (endBit != targetBits) continue;

                        uint32_t absInit = initQpM26 < 0 ? uint32_t(-initQpM26) : uint32_t(initQpM26);
                        uint32_t score = absInit * 4u;
                        if (idrId != 0u) score += 1000u;
                        if (noOut != 0u || ltr != 0u) score += 200u;
                        if (bf != 0u && dPocBot != 0) score += 100u;
                        if (bf != 0u) score += 2u;
                        if (deb == 0u) score += 1u;

                        AvcIdrCand cand = {lFnM4, pocT, lPocM4, bf, deb, initQpM26, score};
                        if (candsOut && maxCands > 0u) {
                            unsigned pos = candCountOut;
                            if (pos < maxCands) {
                                candsOut[pos] = cand;
                                ++candCountOut;
                            } else if (score < candsOut[maxCands - 1u].score) {
                                pos = maxCands - 1u;
                                candsOut[pos] = cand;
                            } else {
                                continue;
                            }
                            while (pos > 0u && candsOut[pos].score < candsOut[pos - 1u].score) {
                                AvcIdrCand tmp = candsOut[pos - 1u];
                                candsOut[pos - 1u] = candsOut[pos];
                                candsOut[pos] = tmp;
                                --pos;
                            }
                        }
                    }
                }
            }
        }
        if (deb == 0u) break;
    }
    if (candCountOut > 0u && candsOut) {
        p.log2MaxFnM4 = candsOut[0].log2MaxFnM4;
        p.pocType = candsOut[0].pocType;
        p.log2MaxPocM4 = candsOut[0].log2MaxPocM4;
        p.bottomFieldPocPresent = candsOut[0].bottomFieldPocPresent;
        p.deblockCtrlPresent = candsOut[0].deblockCtrlPresent;
        p.picInitQpM26 = candsOut[0].picInitQpM26;
        return true;
    }
    return false;
}

// Verify an AvcSynthParams/AvcIdrCand configuration against a non-IDR P/B/I slice header's exact bit length,
// slice QP, ref_idx counts, cabac_init_idc, and deblocking filter fields from AppleVideoDecoder.
bool matchAvcInterHeader(const uint8_t *rbsp, uint32_t rbspLen, uint32_t targetBits,
                         uint32_t nalRefIdc, bool cabac, uint32_t chromaFmt,
                         uint32_t lFnM4, uint32_t pocType, uint32_t lPocM4, uint32_t bfPoc,
                         uint32_t deb, int32_t initQpM26, uint32_t wp, uint32_t wbp,
                         int32_t sliceQpY, uint32_t wantL0, uint32_t wantL1, uint32_t wantCi,
                         uint32_t wantDebIdc, int32_t wantAlpha, int32_t wantBeta,
                         bool &outOverrideFlag) {
    outOverrideFlag = true;
    BitReader br = {rbsp, rbspLen * 8u, 0, false};
    (void)br.getUE(); // first_mb_in_slice
    const uint32_t st = br.getUE();
    (void)br.getUE(); // pps_id
    if (br.err || st > 9u) return false;
    const uint32_t stMod = st % 5u; // 0=P, 1=B, 2=I
    (void)br.getBits(lFnM4 + 4u); // frame_num
    if (pocType == 0u) {
        (void)br.getBits(lPocM4 + 4u); // pic_order_cnt_lsb
        if (bfPoc) (void)br.getSE();   // delta_pic_order_cnt_bottom
    }
    if (stMod == 1u) (void)br.getBits(1u); // direct_spatial_mv_pred_flag
    if (stMod == 0u || stMod == 1u) {
        const uint32_t ov = br.getBits(1u);
        outOverrideFlag = (ov != 0u);
        if (ov) {
            const uint32_t l0 = br.getUE();
            if (br.err || l0 != wantL0) return false;
            if (stMod == 1u) {
                const uint32_t l1 = br.getUE();
                if (br.err || l1 != wantL1) return false;
            }
        }
        // ref_pic_list_modification
        if (br.getBits(1u)) {
            for (unsigned k = 0; k < 32u && !br.err; ++k) {
                const uint32_t op = br.getUE();
                if (op > 3u) return false;
                if (op == 3u) break;
                (void)br.getUE();
            }
        }
        if (stMod == 1u && br.getBits(1u)) {
            for (unsigned k = 0; k < 32u && !br.err; ++k) {
                const uint32_t op = br.getUE();
                if (op > 3u) return false;
                if (op == 3u) break;
                (void)br.getUE();
            }
        }
        // pred_weight_table
        if ((stMod == 0u && wp == 1u) || (stMod == 1u && wbp == 1u)) {
            (void)br.getUE(); // luma_log2_weight_denom
            if (chromaFmt != 0u) (void)br.getUE(); // chroma_log2_weight_denom
            const uint32_t n0 = wantL0 + 1u;
            for (uint32_t i = 0; i < n0 && !br.err; ++i) {
                if (br.getBits(1u)) { (void)br.getSE(); (void)br.getSE(); }
                if (chromaFmt != 0u && br.getBits(1u)) {
                    (void)br.getSE(); (void)br.getSE(); (void)br.getSE(); (void)br.getSE();
                }
            }
            if (stMod == 1u) {
                const uint32_t n1 = wantL1 + 1u;
                for (uint32_t i = 0; i < n1 && !br.err; ++i) {
                    if (br.getBits(1u)) { (void)br.getSE(); (void)br.getSE(); }
                    if (chromaFmt != 0u && br.getBits(1u)) {
                        (void)br.getSE(); (void)br.getSE(); (void)br.getSE(); (void)br.getSE();
                    }
                }
            }
        }
    }
    if (nalRefIdc != 0u) {
        if (br.getBits(1u)) { // adaptive_ref_pic_marking_mode_flag
            for (unsigned k = 0; k < 16u && !br.err; ++k) {
                const uint32_t op = br.getUE();
                if (op > 6u) return false;
                if (op == 0u) break;
                if (op == 1u || op == 3u) (void)br.getUE();
                if (op == 2u) (void)br.getUE();
                if (op == 3u || op == 6u) (void)br.getUE();
                if (op == 4u) (void)br.getUE();
            }
        }
    }
    if (cabac && stMod != 2u) {
        const uint32_t ci = br.getUE();
        if (br.err || ci != wantCi) return false;
    }
    const int32_t qpDelta = br.getSE();
    if (br.err || (initQpM26 + 26 + qpDelta) != sliceQpY) return false;
    if (deb) {
        const uint32_t didc = br.getUE();
        if (br.err || didc != wantDebIdc) return false;
        if (didc != 1u) {
            const int32_t a = br.getSE();
            const int32_t b = br.getSE();
            if (br.err || a != wantAlpha || b != wantBeta) return false;
        }
    } else if (wantDebIdc != 0u || wantAlpha != 0 || wantBeta != 0) {
        return false;
    }
    uint32_t endBit = br.pos;
    if (cabac && (endBit & 7u)) {
        while (endBit & 7u) {
            if (br.getBits(1u) != 1u) return false;
            ++endBit;
        }
    }
    return !br.err && endBit == targetBits;
}

uint32_t packH264PpsOnly(const AvcSynthParams &p, uint8_t *out, uint32_t cap) {
    uint8_t rbsp[128] = {};
    BitWriter bw = {rbsp, sizeof rbsp, 0, false};
    bw.putUE(p.ppsId);
    bw.putUE(0u);                   // seq_parameter_set_id
    bw.putBits(p.cabac & 1u, 1);
    bw.putBits(p.bottomFieldPocPresent & 1u, 1);
    bw.putUE(0u);                   // num_slice_groups_minus1
    bw.putUE(p.l0DefaultM1);
    bw.putUE(p.l1DefaultM1);
    bw.putBits(p.weightedPred & 1u, 1);
    bw.putBits(p.weightedBipred & 3u, 2);
    bw.putSE(p.picInitQpM26);
    bw.putSE(0);                    // pic_init_qs_minus26
    bw.putSE(p.chromaQpOff);
    bw.putBits(p.deblockCtrlPresent & 1u, 1);
    bw.putBits(p.constrainedIntra & 1u, 1);
    bw.putBits(0u, 1);              // redundant_pic_cnt_present_flag
    if (p.transform8x8 || p.secondChromaQpOff != p.chromaQpOff) {
        bw.putBits(p.transform8x8 & 1u, 1);
        bw.putBits(0u, 1);          // pic_scaling_matrix_present_flag
        bw.putSE(p.secondChromaQpOff);
    }
    bw.finishRbsp();
    const uint8_t hdr[1] = {0x68u};
    return emitAnnexBNal(out, cap, hdr, 1u, rbsp, bw.byteLen());
}

uint32_t packH264ParamSets(const AvcSynthParams &p, uint8_t *out, uint32_t cap) {
    uint8_t rbsp[128] = {};
    uint32_t total = 0;

    // 1. SPS (NALU header 0x67)
    {
        BitWriter bw = {rbsp, sizeof rbsp, 0, false};
        const bool isHigh = (p.transform8x8 != 0u || p.bdLuma != 0u || p.bdChroma != 0u ||
                             p.secondChromaQpOff != p.chromaQpOff || p.chromaFmt != 1u);
        const uint32_t profileIdc = (p.bdLuma > 0u) ? 110u : (isHigh ? 100u : (p.cabac ? 77u : 66u));
        const uint32_t levelIdc = (p.mbW * p.mbH > 8192u) ? 52u : 51u;
        bw.putBits(profileIdc, 8);
        bw.putBits(0u, 8);              // constraint flags
        bw.putBits(levelIdc, 8);
        bw.putUE(0u);                   // seq_parameter_set_id
        if (profileIdc == 100u || profileIdc == 110u || profileIdc == 122u || profileIdc == 244u) {
            bw.putUE(p.chromaFmt);
            if (p.chromaFmt == 3u) bw.putBits(0u, 1);
            bw.putUE(p.bdLuma);
            bw.putUE(p.bdChroma);
            bw.putBits(p.qpprimeBypass & 1u, 1);
            bw.putBits(0u, 1);          // seq_scaling_matrix_present_flag
        }
        bw.putUE(p.log2MaxFnM4);
        bw.putUE(p.pocType);
        if (p.pocType == 0u) bw.putUE(p.log2MaxPocM4);
        const uint32_t maxRef = (p.mbW * p.mbH > 8192u) ? 5u : 6u;
        bw.putUE(maxRef);               // max_num_ref_frames (H.264 Level 5.1/5.2 compliant)
        bw.putBits(0u, 1);              // gaps_in_frame_num_value_allowed_flag
        bw.putUE(p.mbW > 0u ? p.mbW - 1u : 0u);
        bw.putUE(p.mbH > 0u ? p.mbH - 1u : 0u);
        bw.putBits(p.frameMbsOnly & 1u, 1);
        if (!p.frameMbsOnly) bw.putBits(0u, 1);
        bw.putBits(1u, 1);              // direct_8x8_inference_flag
        const uint32_t codedW = p.mbW * 16u;
        const uint32_t codedH = p.mbH * 16u;
        const uint32_t cropR = (p.cropW > 0u && p.cropW < codedW) ? ((codedW - p.cropW) / 2u) : 0u;
        const uint32_t cropB = (p.cropH > 0u && p.cropH < codedH) ? ((codedH - p.cropH) / 2u) : 0u;
        if (cropR || cropB) {
            bw.putBits(1u, 1);
            bw.putUE(0u); bw.putUE(cropR); bw.putUE(0u); bw.putUE(cropB);
        } else {
            bw.putBits(0u, 1);
        }
        bw.putBits(0u, 1);              // vui_parameters_present_flag
        bw.finishRbsp();
        const uint8_t hdr[1] = {0x67u};
        const uint32_t n = emitAnnexBNal(out + total, cap - total, hdr, 1u, rbsp, bw.byteLen());
        if (!n) return 0;
        total += n;
    }

    // 2. PPS (NALU header 0x68)
    const uint32_t ppsN = packH264PpsOnly(p, out + total, cap - total);
    if (!ppsN) return 0;
    total += ppsN;
    return total;
}

struct HevcSynthParams {
    bool valid = false;
    bool rewriteSlices = false;
    uint32_t codedW = 0, codedH = 0, cropW = 0, cropH = 0;
    uint32_t chromaFmt = 1, sepPlane = 0, bdLuma = 0, bdChroma = 0;
    uint32_t log2MinCbM3 = 0, log2DiffMaxMinCb = 3;
    uint32_t log2MinTbM2 = 0, log2DiffMaxMinTb = 3;
    uint32_t maxTfInter = 1, maxTfIntra = 1;
    uint32_t amp = 0, sao = 1, pcm = 0, strongIntra = 1, tempMvp = 1;
    uint32_t pcmBdLuma = 0, pcmBdChroma = 0, pcmLog2MinM3 = 0, pcmLog2Diff = 0, pcmLoopFilterDis = 0;
    uint32_t log2MaxPocM4 = 12; // 16-bit POC for universal rewritten slice headers
    uint32_t longTermPresent = 0;
    uint32_t ppsId = 0;
    uint32_t signDataHiding = 1, cabacInitPresent = 0;
    uint32_t l0DefaultM1 = 0, l1DefaultM1 = 0;
    int32_t initQpM26 = 0;
    uint32_t constrainedIntra = 0, transformSkip = 0, transquantBypass = 0;
    uint32_t cuQpDeltaEn = 1, diffCuQpDeltaDepth = 1;
    int32_t cbQpOff = 0, crQpOff = 0;
    uint32_t weightedPred = 0, weightedBipred = 0;
    uint32_t tilesEn = 0, numTileCols = 1, numTileRows = 1;
    bool tileUniform = true;
    uint16_t tileColWidths[24] = {};
    uint16_t tileRowHeights[24] = {};
    uint32_t wpp = 0, deblockCtrlPresent = 0, deblockOverride = 0;
    uint32_t sliceChromaQp = 0;
    uint32_t loopAcrossSlices = 1, loopAcrossTiles = 1;
    uint32_t listsModPresent = 0;
    uint32_t log2ParallelMergeM2 = 0;
    bool learnedEpValid = false;
    uint32_t learnedEpLenM1 = 0;
    int32_t learnedExtLen = -1; // -1 = no sh_ext, >=0 = H.265 §7.3.6.1 sh_ext byte length
};

uint16_t rdU16(const uint8_t *p, uint32_t off) {
    uint16_t v = 0;
    memcpy(&v, p + off, 2);
    return v;
}

uint32_t rdU32(const uint8_t *p, uint32_t off) {
    uint32_t v = 0;
    memcpy(&v, p + off, 4);
    return v;
}

uint64_t rdU64(const uint8_t *p, uint32_t off) {
    uint64_t v = 0;
    memcpy(&v, p + off, 8);
    return v;
}

void wrU32(uint8_t *p, uint32_t off, uint32_t v) { memcpy(p + off, &v, 4); }
void wrU64(uint8_t *p, uint32_t off, uint64_t v) { memcpy(p + off, &v, 8); }

void writeHevcPtl(BitWriter &bw, uint32_t profileIdc, uint32_t levelIdc) {
    bw.putBits(0u, 2);              // general_profile_space
    bw.putBits(0u, 1);              // general_tier_flag
    bw.putBits(profileIdc, 5);
    bw.putBits(1u << (31u - profileIdc), 32); // profile_compatibility_flag
    bw.putBits(1u, 1);              // progressive_source
    bw.putBits(0u, 1);              // interlaced_source
    bw.putBits(0u, 1);              // non_packed_constraint
    bw.putBits(1u, 1);              // frame_only_constraint
    bw.putBits(0u, 22);
    bw.putBits(0u, 22);             // 44 reserved zero bits
    bw.putBits(levelIdc, 8);
}

uint32_t packHevcPpsOnly(const HevcSynthParams &p, uint8_t *out, uint32_t cap) {
    uint8_t rbsp[256] = {};
    BitWriter bw = {rbsp, sizeof rbsp, 0, false};
    bw.putUE(p.ppsId);
    bw.putUE(0u);               // sps_id
    bw.putBits(0u, 1);          // dependent_slice_segments_enabled
    bw.putBits(0u, 1);          // output_flag_present
    bw.putBits(0u, 3);          // num_extra_slice_header_bits
    bw.putBits(p.signDataHiding & 1u, 1);
    bw.putBits(p.cabacInitPresent & 1u, 1);
    bw.putUE(p.l0DefaultM1);
    bw.putUE(p.l1DefaultM1);
    bw.putSE(p.initQpM26);
    bw.putBits(p.constrainedIntra & 1u, 1); // constrained_intra_pred
    bw.putBits(p.transformSkip & 1u, 1);    // transform_skip_enabled
    bw.putBits(p.cuQpDeltaEn & 1u, 1);
    if (p.cuQpDeltaEn) bw.putUE(p.diffCuQpDeltaDepth);
    bw.putSE(p.cbQpOff);
    bw.putSE(p.crQpOff);
    bw.putBits(p.sliceChromaQp & 1u, 1); // pps_slice_chroma_qp_offsets_present
    bw.putBits(p.weightedPred & 1u, 1);
    bw.putBits(p.weightedBipred & 1u, 1);
    bw.putBits(p.transquantBypass & 1u, 1); // transquant_bypass_enabled
    bw.putBits(p.tilesEn & 1u, 1);
    bw.putBits(p.wpp & 1u, 1);
    if (p.tilesEn) {
        const uint32_t tc = p.numTileCols > 0u ? (p.numTileCols <= 24u ? p.numTileCols : 24u) : 1u;
        const uint32_t tr = p.numTileRows > 0u ? (p.numTileRows <= 24u ? p.numTileRows : 24u) : 1u;
        bw.putUE(tc - 1u);
        bw.putUE(tr - 1u);
        bw.putBits(p.tileUniform ? 1u : 0u, 1);
        if (!p.tileUniform) {
            for (uint32_t i = 0; i + 1u < tc; ++i)
                bw.putUE(p.tileColWidths[i] > 0u ? uint32_t(p.tileColWidths[i] - 1u) : 0u);
            for (uint32_t i = 0; i + 1u < tr; ++i)
                bw.putUE(p.tileRowHeights[i] > 0u ? uint32_t(p.tileRowHeights[i] - 1u) : 0u);
        }
        bw.putBits(p.loopAcrossTiles & 1u, 1);
    }
    bw.putBits(p.loopAcrossSlices & 1u, 1);
    bw.putBits(p.deblockCtrlPresent & 1u, 1);
    if (p.deblockCtrlPresent) {
        bw.putBits(p.deblockOverride & 1u, 1); // deblocking_filter_override_enabled
        bw.putBits(0u, 1);      // pps_deblocking_filter_disabled
        bw.putSE(0);            // pps_beta_offset_div2
        bw.putSE(0);            // pps_tc_offset_div2
    }
    bw.putBits(0u, 1);          // pps_scaling_list_data_present
    bw.putBits(p.listsModPresent & 1u, 1);
    bw.putUE(p.log2ParallelMergeM2);
    bw.putBits(0u, 1);          // slice_segment_header_extension_present
    bw.putBits(0u, 1);          // pps_extension_present
    bw.finishRbsp();
    const uint8_t hdr[2] = {0x44u, 0x01u};
    return emitAnnexBNal(out, cap, hdr, 2u, rbsp, bw.byteLen());
}

uint32_t packHevcParamSets(const HevcSynthParams &p, uint8_t *out, uint32_t cap) {
    uint8_t rbsp[256] = {};
    uint32_t total = 0;
    const uint32_t profileIdc = (p.bdLuma > 0u) ? 2u : 1u; // Main10 or Main
    const uint32_t levelIdc = (p.codedW * p.codedH > 2097152u) ? 156u : 153u; // 5.2 or 5.1
    // ITU-T H.265 Table A.1: 4K Level 5.1/5.2 allows at most 6 DPB pictures (minus1 <= 5).
    const uint32_t maxDpbM1 = (p.codedW * p.codedH > 2097152u) ? 5u : 6u;

    // 1. VPS (NAL type 32 -> 0x40 0x01)
    {
        BitWriter bw = {rbsp, sizeof rbsp, 0, false};
        bw.putBits(0u, 4);          // vps_id
        bw.putBits(3u, 2);          // base_layer_internal=1, available=1
        bw.putBits(0u, 6);          // max_layers_minus1
        bw.putBits(0u, 3);          // max_sub_layers_minus1
        bw.putBits(1u, 1);          // temporal_id_nesting
        bw.putBits(0xffffu, 16);
        writeHevcPtl(bw, profileIdc, levelIdc);
        bw.putBits(1u, 1);          // sub_layer_ordering_info_present
        bw.putUE(maxDpbM1);         // max_dec_pic_buffering_minus1
        bw.putUE(maxDpbM1);         // max_num_reorder_pics
        bw.putUE(0u);               // max_latency_increase_plus1
        bw.putBits(0u, 6);          // max_layer_id
        bw.putUE(0u);               // num_layer_sets_minus1
        bw.putBits(0u, 1);          // timing_info_present
        bw.putBits(0u, 1);          // extension_flag
        bw.finishRbsp();
        const uint8_t hdr[2] = {0x40u, 0x01u};
        const uint32_t n = emitAnnexBNal(out + total, cap - total, hdr, 2u, rbsp, bw.byteLen());
        if (!n) return 0;
        total += n;
    }

    // 2. SPS (NAL type 33 -> 0x42 0x01)
    {
        memset(rbsp, 0, sizeof rbsp);
        BitWriter bw = {rbsp, sizeof rbsp, 0, false};
        bw.putBits(0u, 4);          // vps_id
        bw.putBits(0u, 3);          // max_sub_layers_minus1
        bw.putBits(1u, 1);          // temporal_id_nesting
        writeHevcPtl(bw, profileIdc, levelIdc);
        bw.putUE(0u);               // sps_id
        bw.putUE(p.chromaFmt);
        if (p.chromaFmt == 3u) bw.putBits(p.sepPlane & 1u, 1);
        bw.putUE(p.codedW);
        bw.putUE(p.codedH);
        const uint32_t cropR = (p.cropW > 0u && p.cropW < p.codedW) ? ((p.codedW - p.cropW) / 2u) : 0u;
        const uint32_t cropB = (p.cropH > 0u && p.cropH < p.codedH) ? ((p.codedH - p.cropH) / 2u) : 0u;
        if (cropR || cropB) {
            bw.putBits(1u, 1);
            bw.putUE(0u); bw.putUE(cropR); bw.putUE(0u); bw.putUE(cropB);
        } else {
            bw.putBits(0u, 1);
        }
        bw.putUE(p.bdLuma);
        bw.putUE(p.bdChroma);
        bw.putUE(p.log2MaxPocM4);
        bw.putBits(1u, 1);          // sub_layer_ordering_info_present
        bw.putUE(maxDpbM1);         // max_dec_pic_buffering_minus1
        bw.putUE(maxDpbM1);         // max_num_reorder_pics
        bw.putUE(0u);               // max_latency_increase_plus1
        bw.putUE(p.log2MinCbM3);
        bw.putUE(p.log2DiffMaxMinCb);
        bw.putUE(p.log2MinTbM2);
        bw.putUE(p.log2DiffMaxMinTb);
        bw.putUE(p.maxTfInter);
        bw.putUE(p.maxTfIntra);
        bw.putBits(0u, 1);          // scaling_list_enabled
        bw.putBits(p.amp & 1u, 1);
        bw.putBits(p.sao & 1u, 1);
        bw.putBits(p.pcm & 1u, 1);
        if (p.pcm) {
            bw.putBits(p.pcmBdLuma & 0xfu, 4);
            bw.putBits(p.pcmBdChroma & 0xfu, 4);
            bw.putUE(p.pcmLog2MinM3);
            bw.putUE(p.pcmLog2Diff);
            bw.putBits(p.pcmLoopFilterDis & 1u, 1);
        }
        bw.putUE(0u);               // num_short_term_ref_pic_sets (always inline in rewritten slices)
        bw.putBits(p.longTermPresent & 1u, 1);
        if (p.longTermPresent) bw.putUE(0u); // num_long_term_ref_pics_sps
        bw.putBits(p.tempMvp & 1u, 1);
        bw.putBits(p.strongIntra & 1u, 1);
        bw.putBits(0u, 1);          // vui_parameters_present
        bw.putBits(0u, 1);          // sps_extension_present
        bw.finishRbsp();
        const uint8_t hdr[2] = {0x42u, 0x01u};
        const uint32_t n = emitAnnexBNal(out + total, cap - total, hdr, 2u, rbsp, bw.byteLen());
        if (!n) return 0;
        total += n;
    }

    // 3. PPS (NAL type 34 -> 0x44 0x01)
    const uint32_t ppsN = packHevcPpsOnly(p, out + total, cap - total);
    if (!ppsN) return 0;
    total += ppsN;
    return total;
}

static inline uint32_t ueBitLen(uint32_t v) {
    const uint32_t codeNum = v + 1u;
    uint32_t bits = 0;
    for (uint32_t t = codeNum; t > 1u; t >>= 1) ++bits;
    return bits * 2u + 1u;
}

static inline uint32_t ceilLog2U32(uint32_t n) {
    if (n <= 1u) return 0u;
    uint32_t bits = 0;
    for (uint32_t v = n - 1u; v > 0u; v >>= 1) ++bits;
    return bits;
}

struct HevcRpsEntry {
    int32_t deltaPoc = 0;  // refPoc - currPoc (<0 negative, >0 positive)
    uint8_t used = 0;      // 1 = StCurr, 0 = StFoll
    uint8_t activeIdx = 0xffu; // index in db+0x15c[0..7] when used == 1
};

struct HevcLtEntry {
    uint32_t pocLsb = 0;
    uint8_t used = 0;
    uint8_t activeIdx = 0xffu;
};

struct HevcRewriteScratch {
    uint8_t origRbsp[512];
    uint8_t newRbsp[512];
    uint32_t epOffsets[256];
    uint32_t tmpEp[256];
};

// Extract WPP/tile entry_point_offset_minus1[] from the tail of the original HEVC slice header RBSP.
// Supports both standard headers and PPS slice_segment_header_extension_present_flag == 1 (e.g. Iris33
// multi-tile HEVC encoder padding with ue(extLen) + extLen bytes before byte_alignment()).
// Searches lenM1 descending (maxLenM1..minLenM1) and maximizes matched epBits across sh_ext=0/1 so
// short suffix patterns (e.g. 0x18b ending in 01011) can never shadow the true multi-byte offset_len.
static uint32_t extractHevcEntryPoints(const uint8_t *rbsp, uint32_t hdrRbspBytes,
                                       const uint8_t *cabacRaw, uint32_t cabacRawBytes,
                                       uint32_t maxEp, uint32_t expectedEp,
                                       uint32_t *epOut, uint32_t *tmpEp, uint32_t epCap,
                                       bool exactOnly = false,
                                       uint32_t minEpStartBit = 8u,
                                       uint32_t minLenM1 = 0u,
                                       uint32_t maxLenM1 = 31u,
                                       uint32_t minTileBytes = 1u,
                                       int32_t reqExtLen = -2,
                                       uint32_t *outLenM1 = nullptr,
                                       int32_t *outExtLen = nullptr) {
    if (!rbsp || hdrRbspBytes == 0u || !cabacRaw || cabacRawBytes == 0u || !epOut || !tmpEp) return 0u;
    const uint8_t lastB = rbsp[hdrRbspBytes - 1u];
    if (lastB == 0u) return 0u;
    unsigned lsb = 0;
    while (lsb < 8u && ((lastB >> lsb) & 1u) == 0u) ++lsb;
    const uint32_t tailBit = (hdrRbspBytes - 1u) * 8u + (7u - lsb);
    if (tailBit == 0u) return 0u;

    if (maxEp > epCap) maxEp = epCap;
    if (expectedEp > maxEp) expectedEp = 0u;
    if (maxLenM1 > 31u) maxLenM1 = 31u;
    if (minLenM1 > maxLenM1) return 0u;

    auto tryCountAt = [&](uint32_t n, uint32_t endBit, uint32_t *dstEp,
                          uint32_t &matchedLenM1, uint32_t &matchedBits) -> bool {
        if (n == 0u || n > maxEp || n > 256u) return false;
        const uint32_t nBits = ueBitLen(n);
        for (int32_t lm = int32_t(maxLenM1); lm >= int32_t(minLenM1); --lm) {
            const uint32_t lenM1 = uint32_t(lm);
            const uint32_t epBits = nBits + ueBitLen(lenM1) + n * (lenM1 + 1u);
            if (epBits + minEpStartBit > endBit) continue;
            BitReader br = {rbsp, endBit, endBit - epBits, false};
            if (br.getUE() != n || br.err) continue;
            if (br.getUE() != lenM1 || br.err) continue;
            uint64_t sum = 0;
            bool ok = true;
            for (uint32_t i = 0; i < n; ++i) {
                const uint32_t v = br.getBits(lenM1 + 1u);
                if (br.err || uint64_t(v) + 1ULL < minTileBytes) { ok = false; break; }
                dstEp[i] = v;
                sum += uint64_t(v) + 1ULL;
                if (sum >= cabacRawBytes || cabacRaw[sum - 1u] == 0u) {
                    ok = false;
                    break;
                }
            }
            if (ok && !br.err && br.pos == endBit &&
                (cabacRawBytes - sum) >= minTileBytes) {
                matchedLenM1 = lenM1;
                matchedBits = epBits;
                return true;
            }
        }
        return false;
    };

    auto tryCount = [&](uint32_t n) -> bool {
        bool found = false;
        uint32_t bestBits = 0u, bestLenM1 = 0u;
        int32_t bestExtLen = -1;
        if (reqExtLen == -2 || reqExtLen == -1) {
            uint32_t lm = 0u, bits = 0u;
            if (tryCountAt(n, tailBit, tmpEp, lm, bits)) {
                found = true;
                bestBits = bits;
                bestLenM1 = lm;
                bestExtLen = -1;
                memcpy(epOut, tmpEp, n * sizeof(uint32_t));
            }
        }
        if (reqExtLen != -1) {
            const uint32_t lo = (reqExtLen >= 0) ? uint32_t(reqExtLen) : 0u;
            const uint32_t hi = (reqExtLen >= 0) ? uint32_t(reqExtLen) : 64u;
            for (uint32_t extLen = lo; extLen <= hi; ++extLen) {
                const uint32_t extBits = ueBitLen(extLen) + extLen * 8u;
                if (extBits + minEpStartBit >= tailBit) break;
                BitReader brExt = {rbsp, tailBit, tailBit - extBits, false};
                if (brExt.getUE() == extLen && !brExt.err) {
                    uint32_t lm = 0u, bits = 0u;
                    if (tryCountAt(n, tailBit - extBits, tmpEp, lm, bits) &&
                        (!found || bits > bestBits)) {
                        found = true;
                        bestBits = bits;
                        bestLenM1 = lm;
                        bestExtLen = int32_t(extLen);
                        memcpy(epOut, tmpEp, n * sizeof(uint32_t));
                    }
                }
            }
        }
        if (found) {
            if (outLenM1) *outLenM1 = bestLenM1;
            if (outExtLen) *outExtLen = bestExtLen;
        }
        return found;
    };

    if (expectedEp > 0u && tryCount(expectedEp)) return expectedEp;
    if (exactOnly) return 0u;
    for (uint32_t n = maxEp; n >= 1u; --n) {
        if (n == expectedEp) continue;
        if (tryCount(n)) return n;
    }
    return 0u;
}

static void writeHevcPredWeightTable(BitWriter &bw, const HevcSynthParams &p, const uint8_t *sl,
                                     uint32_t sliceType, uint32_t numL0M1, uint32_t numL1M1) {
    const uint32_t numW = rdU32(sl, 0x80u);
    const uint32_t s84 = rdU32(sl, 0x84u);
    const uint32_t lumaDenom = (s84 >> 3) & 7u;
    const uint32_t chromaDenom = s84 & 7u;
    const int32_t deltaChromaDenom = int32_t(chromaDenom) - int32_t(lumaDenom);
    const int32_t lumaDef = 1 << lumaDenom;
    const int32_t chromaDef = 1 << chromaDenom;
    const int32_t halfRange = 1 << (7u + p.bdChroma); // 128 for 8-bit, 512 for 10-bit

    uint8_t lumaFlag[2][16] = {};
    uint8_t chromaFlag[2][16] = {};
    int32_t lumaW[2][16] = {};
    int32_t lumaO[2][16] = {};
    int32_t chromaW[2][16][2] = {};
    int32_t chromaO[2][16][2] = {};
    const uint32_t capW = numW < 24u ? numW : 24u;
    for (uint32_t j = 0; j < capW; ++j) {
        const uint32_t w0 = rdU32(sl, 0x88u + j * 4u);
        const uint32_t w1 = rdU32(sl, 0xe8u + j * 4u);
        const uint32_t listIdx = (w0 >> 13) & 1u;
        const uint32_t isChroma = (w0 >> 15) & 1u;
        const uint32_t isCr = (w0 >> 14) & 1u;
        const uint32_t refIdx = (w0 >> 9) & 0xfu;
        const int32_t wt = sextBits(w0 & 0x1ffu, 9u);
        const int32_t off = sextBits(w1 & 0xffffu, 16u);
        if (!isChroma) {
            lumaFlag[listIdx][refIdx] = 1u;
            lumaW[listIdx][refIdx] = wt - lumaDef;
            lumaO[listIdx][refIdx] = off;
        } else {
            chromaFlag[listIdx][refIdx] = 1u;
            chromaW[listIdx][refIdx][isCr] = wt - chromaDef;
            const int32_t pred = halfRange - ((halfRange * wt) >> chromaDenom);
            chromaO[listIdx][refIdx][isCr] = off - pred;
        }
    }

    bw.putUE(lumaDenom);
    if (p.chromaFmt != 0u) bw.putSE(deltaChromaDenom);
    const uint32_t n0 = numL0M1 + 1u;
    for (uint32_t i = 0; i < n0; ++i) bw.putBits(lumaFlag[0][i], 1);
    if (p.chromaFmt != 0u)
        for (uint32_t i = 0; i < n0; ++i) bw.putBits(chromaFlag[0][i], 1);
    for (uint32_t i = 0; i < n0; ++i) {
        if (lumaFlag[0][i]) { bw.putSE(lumaW[0][i]); bw.putSE(lumaO[0][i]); }
        if (p.chromaFmt != 0u && chromaFlag[0][i]) {
            bw.putSE(chromaW[0][i][0]); bw.putSE(chromaO[0][i][0]);
            bw.putSE(chromaW[0][i][1]); bw.putSE(chromaO[0][i][1]);
        }
    }
    if (sliceType == 0u) {
        const uint32_t n1 = numL1M1 + 1u;
        for (uint32_t i = 0; i < n1; ++i) bw.putBits(lumaFlag[1][i], 1);
        if (p.chromaFmt != 0u)
            for (uint32_t i = 0; i < n1; ++i) bw.putBits(chromaFlag[1][i], 1);
        for (uint32_t i = 0; i < n1; ++i) {
            if (lumaFlag[1][i]) { bw.putSE(lumaW[1][i]); bw.putSE(lumaO[1][i]); }
            if (p.chromaFmt != 0u && chromaFlag[1][i]) {
                bw.putSE(chromaW[1][i][0]); bw.putSE(chromaO[1][i][0]);
                bw.putSE(chromaW[1][i][1]); bw.putSE(chromaO[1][i][1]);
            }
        }
    }
}

// Rewrite an HEVC VCL slice NALU header [2 .. hdrRawBytes) into a canonical H.265 §7.3.6.1 slice header
// matching our synthesized SPS/PPS, preserving the raw CABAC payload [hdrRawBytes .. nalLen) verbatim.
static uint32_t rewriteHevcSliceNal(HevcSynthParams &p, const uint8_t *nal, uint32_t nalLen,
                                    uint32_t hdrRawBytes, const uint8_t *sl, bool isFirstSlice,
                                    int32_t currPoc,
                                    const HevcRpsEntry *negRps, uint32_t negCnt,
                                    const HevcRpsEntry *posRps, uint32_t posCnt,
                                    const HevcLtEntry *ltRps, uint32_t ltCnt,
                                    uint32_t colRefIdx,
                                    HevcRewriteScratch *sc,
                                    uint8_t *dst, uint32_t dstCap, uint32_t *outEpCount = nullptr,
                                    uint32_t *outHdrBytes = nullptr) {
    if (!nal || nalLen <= 4u || !sl || !sc || !dst) return 0u;
    const uint32_t nalType = (nal[0] >> 1) & 0x3fu;
    const uint32_t s04 = rdU32(sl, 0x04u);
    const uint32_t s148 = rdU32(sl, 0x148u);
    const uint32_t s14c = rdU32(sl, 0x14cu);
    const uint32_t s160 = rdU32(sl, 0x160u);

    const uint32_t sliceType = (s04 >> 16) & 3u; // 0=B, 1=P, 2=I
    if (sliceType > 2u) return 0u;

    const bool hdrValidIn = (hdrRawBytes > 0u && 2u + hdrRawBytes < nalLen);
    const uint32_t origRbspLen = hdrValidIn ? stripEpb(nal + 2u, hdrRawBytes, sc->origRbsp, sizeof sc->origRbsp) : 0u;
    const uint32_t noOutputOfPrior = (nalType >= 16u && nalType <= 23u) ? ((nal[2] >> 6) & 1u) : 0u;

    const uint32_t ctbSize = 1u << (p.log2MinCbM3 + 3u + p.log2DiffMaxMinCb);
    const uint32_t picWInCtbs = (p.codedW + ctbSize - 1u) / ctbSize;
    const uint32_t picHInCtbs = (p.codedH + ctbSize - 1u) / ctbSize;
    const uint32_t picSizeInCtbs = picWInCtbs * picHInCtbs;

    uint32_t epCount = 0u;
    if (p.wpp || p.tilesEn) {
        uint32_t maxEp = 256u;
        uint32_t expEp = 0u;
        if (p.wpp && !p.tilesEn) {
            expEp = picHInCtbs > 0u ? (picHInCtbs - 1u) : 0u;
            maxEp = expEp;
        } else if (!p.wpp && p.tilesEn) {
            expEp = (p.numTileCols * p.numTileRows > 0u) ? (p.numTileCols * p.numTileRows - 1u) : 0u;
            maxEp = expEp;
        } else {
            expEp = (p.numTileCols * picHInCtbs > 0u) ? (p.numTileCols * picHInCtbs - 1u) : 0u;
            maxEp = expEp;
        }
        const uint32_t minEpStart = (sliceType == 2u) ? 8u : 16u;
        uint32_t foundLenM1 = 0u;
        int32_t foundExtLen = -1;

        auto scanCandHdr = [&](uint32_t minLm, uint32_t maxLm, uint32_t minTile, int32_t reqExt) -> bool {
            if (expEp == 0u) return false;
            const uint32_t maxScan = (nalLen - 3u < 256u) ? (nalLen - 3u) : 256u;
            uint32_t candRbspLen = 0u;
            unsigned zeros = 0u;
            for (uint32_t candHdr = 1u; candHdr <= maxScan; ++candHdr) {
                const uint8_t b = nal[2u + candHdr - 1u];
                if (zeros >= 2u && b == 0x03u) {
                    zeros = 0u;
                    continue;
                }
                if (candRbspLen < sizeof(sc->origRbsp)) sc->origRbsp[candRbspLen++] = b;
                zeros = (b == 0u) ? (zeros + 1u) : 0u;
                if (candHdr < 6u) continue;
                const uint32_t candCabacLen = nalLen - (2u + candHdr);
                const uint32_t n = extractHevcEntryPoints(
                    sc->origRbsp, candRbspLen, nal + 2u + candHdr, candCabacLen,
                    expEp, expEp, sc->epOffsets, sc->tmpEp, 256u,
                    /*exactOnly=*/true, minEpStart, minLm, maxLm, minTile, reqExt,
                    &foundLenM1, &foundExtLen);
                if (n == expEp) {
                    hdrRawBytes = candHdr;
                    epCount = n;
                    return true;
                }
            }
            return false;
        };

        bool matched = false;
        // Tier 0: For streams with learned sh_ext>=0 (e.g. Iris33 multi-tile HEVC), match exact
        // (lenM1, extLen) signature first so stale sliceDataOff can never false-match random CABAC bytes.
        if (p.learnedEpValid && p.learnedExtLen >= 0 && expEp > 0u) {
            if (hdrValidIn && origRbspLen > 0u) {
                const uint32_t cabacOff = 2u + hdrRawBytes;
                const uint32_t n = extractHevcEntryPoints(
                    sc->origRbsp, origRbspLen, nal + cabacOff, nalLen - cabacOff,
                    expEp, expEp, sc->epOffsets, sc->tmpEp, 256u,
                    /*exactOnly=*/true, minEpStart, p.learnedEpLenM1, p.learnedEpLenM1,
                    16u, p.learnedExtLen, &foundLenM1, &foundExtLen);
                if (n == expEp) { epCount = n; matched = true; }
            }
            if (!matched) matched = scanCandHdr(p.learnedEpLenM1, p.learnedEpLenM1, 16u, p.learnedExtLen);
            if (!matched) matched = scanCandHdr(p.learnedEpLenM1, p.learnedEpLenM1, 16u, -2);
            if (!matched) matched = scanCandHdr(p.learnedEpLenM1, p.learnedEpLenM1, 1u, p.learnedExtLen);
        }

        // Tier 1: Exact hdrRawBytes, strict (lenM1>=7, minTile>=16)
        if (!matched && hdrValidIn && origRbspLen > 0u) {
            const uint32_t cabacOff = 2u + hdrRawBytes;
            const uint32_t n = extractHevcEntryPoints(
                sc->origRbsp, origRbspLen, nal + cabacOff, nalLen - cabacOff,
                maxEp, expEp, sc->epOffsets, sc->tmpEp, 256u,
                /*exactOnly=*/false, minEpStart, 7u, 31u, 16u, -2,
                &foundLenM1, &foundExtLen);
            if (n > 0u && (expEp == 0u || n == expEp)) { epCount = n; matched = true; }
        }

        // Tier 2: For non-sh_ext streams (or first frame), try exact hdrRawBytes with minTile=1
        // before rescanning candHdr (handles black/tiny WPP rows cleanly in O(1)).
        if (!matched && !(p.learnedEpValid && p.learnedExtLen >= 0) && hdrValidIn && origRbspLen > 0u) {
            const uint32_t cabacOff = 2u + hdrRawBytes;
            const int32_t extFilter = p.learnedEpValid ? -1 : -2;
            const uint32_t n = extractHevcEntryPoints(
                sc->origRbsp, origRbspLen, nal + cabacOff, nalLen - cabacOff,
                maxEp, expEp, sc->epOffsets, sc->tmpEp, 256u,
                /*exactOnly=*/false, minEpStart, 0u, 31u, 1u, extFilter,
                &foundLenM1, &foundExtLen);
            if (n > 0u && (expEp == 0u || n == expEp)) { epCount = n; matched = true; }
        }

        // Tier 3: Generic candHdr rescan fallback ONLY when hdrRawBytes was missing/invalid,
        // OR when we already learned this stream emits entry points (learnedEpValid),
        // OR for multi-tile streams (tilesEn && !wpp).
        // Never rescan a valid hdrRawBytes on a WPP-only (tiles=1x1) stream where
        // num_entry_point_offsets==0 is legal H.265, as scanning can falsely match CABAC bytes.
        if (!matched && expEp > 0u && (!hdrValidIn || p.learnedEpValid || (p.tilesEn && !p.wpp))) {
            matched = scanCandHdr(7u, 31u, 16u, -2);
            if (!matched && (!hdrValidIn || p.learnedEpValid)) matched = scanCandHdr(0u, 31u, 1u, -2);
        }

        // Learn stream's (lenM1, extLen) signature on first exact match (e.g. IDR frame)
        if (matched && !p.learnedEpValid && expEp > 0u && epCount == expEp) {
            p.learnedEpValid = true;
            p.learnedEpLenM1 = foundLenM1;
            p.learnedExtLen = foundExtLen;
        }
    }
    if (hdrRawBytes == 0u || 2u + hdrRawBytes >= nalLen) return 0u;
    if (outEpCount) *outEpCount = epCount;
    if (outHdrBytes) *outHdrBytes = hdrRawBytes;

    memset(sc->newRbsp, 0, sizeof sc->newRbsp);
    BitWriter bw = {sc->newRbsp, sizeof sc->newRbsp, 0, false};

    bw.putBits(isFirstSlice ? 1u : 0u, 1);
    if (nalType >= 16u && nalType <= 23u) bw.putBits(noOutputOfPrior, 1);
    bw.putUE(p.ppsId);
    if (!isFirstSlice) {
        const uint32_t ctbX = s160 & 0xfffu;
        const uint32_t ctbY = (s160 >> 12) & 0xfffu;
        const uint32_t sliceAddr = ctbY * picWInCtbs + ctbX;
        const uint32_t addrBits = ceilLog2U32(picSizeInCtbs);
        if (addrBits > 0u) bw.putBits(sliceAddr, addrBits);
    }
    bw.putUE(sliceType);
    if (p.sepPlane) bw.putBits(0u, 2);

    uint32_t sliceTempMvp = 0u;
    uint32_t numPicTotalCurr = 0u;
    uint8_t listTemp0[16] = {};
    uint8_t listTemp1[16] = {};

    if (nalType != 19u && nalType != 20u) {
        bw.putBits(uint32_t(currPoc) & ((1u << (p.log2MaxPocM4 + 4u)) - 1u), p.log2MaxPocM4 + 4u);
        bw.putBits(0u, 1); // short_term_ref_pic_set_sps_flag = 0 (always inline)
        bw.putUE(negCnt);
        bw.putUE(posCnt);
        int32_t prev = 0;
        for (uint32_t i = 0; i < negCnt; ++i) {
            const int32_t absD = -negRps[i].deltaPoc;
            const uint32_t dm1 = (absD > prev) ? uint32_t(absD - prev - 1) : 0u;
            bw.putUE(dm1);
            bw.putBits(negRps[i].used & 1u, 1);
            prev = absD;
        }
        prev = 0;
        for (uint32_t i = 0; i < posCnt; ++i) {
            const int32_t d = posRps[i].deltaPoc;
            const uint32_t dm1 = (d > prev) ? uint32_t(d - prev - 1) : 0u;
            bw.putUE(dm1);
            bw.putBits(posRps[i].used & 1u, 1);
            prev = d;
        }
        if (p.longTermPresent) {
            bw.putUE(ltCnt);
            for (uint32_t i = 0; i < ltCnt; ++i) {
                bw.putBits(ltRps[i].pocLsb, p.log2MaxPocM4 + 4u);
                bw.putBits(ltRps[i].used & 1u, 1);
                bw.putBits(0u, 1); // delta_poc_msb_present_flag = 0
            }
        }
        if (p.tempMvp) {
            sliceTempMvp = (s04 >> 15) & 1u;
            bw.putBits(sliceTempMvp, 1);
        }

        // Build H.265 §8.3.4 default RefPicListTemp0/1 active DPB index ordering
        uint32_t n0 = 0, n1 = 0;
        for (uint32_t i = 0; i < negCnt && n0 < 16u; ++i)
            if (negRps[i].used) listTemp0[n0++] = negRps[i].activeIdx;
        for (uint32_t i = 0; i < posCnt && n0 < 16u; ++i)
            if (posRps[i].used) listTemp0[n0++] = posRps[i].activeIdx;
        for (uint32_t i = 0; i < ltCnt && n0 < 16u; ++i)
            if (ltRps[i].used) listTemp0[n0++] = ltRps[i].activeIdx;

        for (uint32_t i = 0; i < posCnt && n1 < 16u; ++i)
            if (posRps[i].used) listTemp1[n1++] = posRps[i].activeIdx;
        for (uint32_t i = 0; i < negCnt && n1 < 16u; ++i)
            if (negRps[i].used) listTemp1[n1++] = negRps[i].activeIdx;
        for (uint32_t i = 0; i < ltCnt && n1 < 16u; ++i)
            if (ltRps[i].used) listTemp1[n1++] = ltRps[i].activeIdx;
        numPicTotalCurr = n0;
    }

    const uint32_t saoLuma = (s14c >> 7) & 1u;
    const uint32_t saoChroma = (s14c >> 6) & 1u;
    if (p.sao) {
        bw.putBits(saoLuma, 1);
        if (p.chromaFmt != 0u) bw.putBits(saoChroma, 1);
    }

    if (sliceType == 0u || sliceType == 1u) {
        const uint32_t numL0M1 = (s04 >> 11) & 0xfu;
        const uint32_t numL1M1 = (sliceType == 0u) ? ((s04 >> 7) & 0xfu) : 0u;
        const uint32_t numL0 = numL0M1 + 1u;
        const uint32_t numL1 = (sliceType == 0u) ? (numL1M1 + 1u) : 0u;

        bw.putBits(1u, 1); // num_ref_idx_active_override_flag = 1
        bw.putUE(numL0M1);
        if (sliceType == 0u) bw.putUE(numL1M1);

        if (p.listsModPresent && numPicTotalCurr > 1u) {
            const uint32_t modBits = ceilLog2U32(numPicTotalCurr);
            uint8_t wantL0[16] = {};
            uint8_t wantL1[16] = {};
            bool modL0 = false, modL1 = false;
            for (uint32_t k = 0; k < numL0; ++k) {
                wantL0[k] = uint8_t(rdU32(sl, 0x08u + k * 4u) & 0xfu);
                if (wantL0[k] != listTemp0[k % numPicTotalCurr]) modL0 = true;
            }
            bw.putBits(modL0 ? 1u : 0u, 1);
            if (modL0) {
                for (uint32_t k = 0; k < numL0; ++k) {
                    uint32_t idx = 0;
                    for (uint32_t t = 0; t < numPicTotalCurr; ++t)
                        if (listTemp0[t] == wantL0[k]) { idx = t; break; }
                    bw.putBits(idx, modBits);
                }
            }
            if (sliceType == 0u) {
                for (uint32_t k = 0; k < numL1; ++k) {
                    wantL1[k] = uint8_t(rdU32(sl, 0x08u + (numL0 + k) * 4u) & 0xfu);
                    if (wantL1[k] != listTemp1[k % numPicTotalCurr]) modL1 = true;
                }
                bw.putBits(modL1 ? 1u : 0u, 1);
                if (modL1) {
                    for (uint32_t k = 0; k < numL1; ++k) {
                        uint32_t idx = 0;
                        for (uint32_t t = 0; t < numPicTotalCurr; ++t)
                            if (listTemp1[t] == wantL1[k]) { idx = t; break; }
                        bw.putBits(idx, modBits);
                    }
                }
            }
        }

        if (sliceType == 0u) {
            // AppleVideoDecoder 0x283c4 sets s04 bit 6 = (mvd_l1_zero_flag == 0).
            const uint32_t mvdL1Zero = ((s04 >> 6) & 1u) ? 0u : 1u;
            bw.putBits(mvdL1Zero, 1);
        }
        if (p.cabacInitPresent) {
            bw.putBits((s04 >> 5) & 1u, 1);
        }
        if (sliceTempMvp) {
            // AppleVideoDecoder 0x28368 sets s04 bit 4 = (collocated_from_l0_flag == 0).
            const uint32_t colFromL0 = (sliceType == 0u) ? (((s04 >> 4) & 1u) ? 0u : 1u) : 1u;
            if (sliceType == 0u) bw.putBits(colFromL0, 1);
            const uint32_t maxColIdx = colFromL0 ? numL0M1 : numL1M1;
            if (maxColIdx > 0u) {
                bw.putUE(colRefIdx <= maxColIdx ? colRefIdx : 0u);
            }
        }
        if ((p.weightedPred && sliceType == 1u) || (p.weightedBipred && sliceType == 0u)) {
            writeHevcPredWeightTable(bw, p, sl, sliceType, numL0M1, numL1M1);
        }
        const uint32_t maxMerge = (s04 >> 1) & 7u;
        const uint32_t fiveMinus = (maxMerge >= 1u && maxMerge <= 5u) ? (5u - maxMerge) : 0u;
        bw.putUE(fiveMinus);
    }

    const int32_t sliceQpY = sextBits((s148 >> 10) & 0x7fu, 7u);
    bw.putSE(sliceQpY - (26 + p.initQpM26));
    if (p.sliceChromaQp) {
        int32_t cbD = sextBits((s148 >> 5) & 0x1fu, 5u) - p.cbQpOff;
        int32_t crD = sextBits(s148 & 0x1fu, 5u) - p.crQpOff;
        if (cbD < -12) cbD = -12; else if (cbD > 12) cbD = 12;
        if (crD < -12) crD = -12; else if (crD > 12) crD = 12;
        bw.putSE(cbD);
        bw.putSE(crD);
    }
    const uint32_t debDisabled = ((s14c >> 16) & 1u) ? 0u : 1u;
    if (p.deblockOverride) {
        bw.putBits(1u, 1); // deblocking_filter_override_flag = 1
        bw.putBits(debDisabled, 1);
        if (!debDisabled) {
            int32_t betaD2 = sextBits((s14c >> 12) & 0xfu, 4u);
            int32_t tcD2 = sextBits((s14c >> 8) & 0xfu, 4u);
            if (betaD2 < -6) betaD2 = -6; else if (betaD2 > 6) betaD2 = 6;
            if (tcD2 < -6) tcD2 = -6; else if (tcD2 > 6) tcD2 = 6;
            bw.putSE(betaD2);
            bw.putSE(tcD2);
        }
    }
    if (p.loopAcrossSlices && (saoLuma || saoChroma || !debDisabled)) {
        bw.putBits((s14c >> 17) & 1u, 1);
    }
    if (p.tilesEn || p.wpp) {
        bw.putUE(epCount);
        if (epCount > 0u) {
            uint32_t maxV = 0u;
            for (uint32_t i = 0; i < epCount; ++i)
                if (sc->epOffsets[i] > maxV) maxV = sc->epOffsets[i];
            uint32_t lenM1 = 0u;
            while (lenM1 < 31u && uint64_t(maxV) >= (1ULL << (lenM1 + 1u))) ++lenM1;
            bw.putUE(lenM1);
            for (uint32_t i = 0; i < epCount; ++i)
                bw.putBits(sc->epOffsets[i], lenM1 + 1u);
        }
    }
    bw.finishRbsp(); // byte_alignment(): 1-bit + 0-pad -> final byte is always non-zero!
    if (bw.overflow) return 0u;

    const uint32_t hdrOutLen = emitAnnexBNal(dst, dstCap, nal, 2u, sc->newRbsp, bw.byteLen());
    if (!hdrOutLen) return 0u;
    const uint32_t cabacLen = nalLen - (2u + hdrRawBytes);
    if (hdrOutLen + cabacLen > dstCap) return 0u;
    // Because byte_alignment() guarantees the last header byte is non-zero, zero-run EPB state is 0 at boundary.
    memcpy(dst + hdrOutLen, nal + 2u + hdrRawBytes, cabacLen);
    return hdrOutLen + cabacLen;
}

void avdTrace(const char *fmt, ...);

struct AvdIrisDec;
static constexpr unsigned kMaxActiveDecSessions = 32u;
IOLock *gDecSessLock = nullptr;
AvdIrisDec *gActiveDecSessions[kMaxActiveDecSessions] = {};
static void registerDecSession(AvdIrisDec *s);
static void unregisterDecSession(AvdIrisDec *s);
static void onVideoCpuReaderCb(uint64_t sessionId, uint32_t iosid);

// ============================================================================
// Native Qualcomm Iris33 Hardware Decoder Engine (for AppleAVDUserClient)
// ============================================================================
struct AvdIrisDec {
    using CompleteFn = void (*)(void *ctx, uint32_t frameNum, int32_t status);

    task_t task = TASK_NULL;
    SurfaceCache *surfCache = nullptr;
    CompleteFn onComplete = nullptr;
    void *completeCtx = nullptr;

    uint32_t avdCodec = 0; // 1=AVC, 2=HEVC, 3=VP9, 4=AV1
    uint32_t width = 0, height = 0;
    uint32_t captureWidth = 0, captureHeight = 0, captureStride = 0;
    bool captureP010 = false;
    bool decodeOrder = false;

    MediaSessionSink sink;
    enum class CapMode : uint8_t { None = 0, BounceAsync, DirectLinear, UbwcCompanion };

    bool outputStreaming = false, captureStreaming = false;
    bool captureFailed = false;
    bool drcPending = false;
    bool stopping = false, workerRunning = false;
    bool captureFullRange = false;
    bool hwConsumerDetected = false;
    bool cpuReaderDetected = false;
    bool upgradeInProgress = false;
    bool forceUbwcNextCapture = false;
    bool forceLinearNextCapture = false;
    bool prependPsOnce = false;
    uint8_t cachedPs[512] = {};
    uint32_t cachedPsLen = 0;
    CapMode capMode = CapMode::None;
    uint64_t ubwcSessionId = 0;
    uint64_t ubwcGen = 0;
    uint64_t ubwcBindSeq = 0;
    uint64_t captureStartedAt = 0;
    uint64_t upgradeWaitStartNs = 0;
    uint32_t dispWidth = 0, dispHeight = 0;
    uint32_t captureBufBytes = 0;
    unsigned captureMinBufs = 6u;
    uint32_t pendingCopies = 0;
    SurfaceView firstView = {};
    uint64_t firstAnchorPa = 0;
    bool haveFirstSurface = false;
    bool tileCanvasSession = false;
    QcomIrisVideoUbwcInfo ubwcTemplate = {};
    thread_t worker = nullptr;

    MappedBuf output[kDecOutputBuffers];
    MappedBuf capture[kMaxCaptureBuffers];
    unsigned captureCount = 0;
    unsigned directNextVictim = 0;

    AvcSynthParams avcParams;
    AvcIdrCand avcCands[16] = {};
    unsigned avcCandCount = 0;
    uint8_t *avcIdrAnnexB = nullptr;
    uint32_t avcIdrAnnexBLen = 0;
    HevcSynthParams hevcParams;
    struct HevcDpbSlot {
        bool used = false;
        bool isRef = false;
        uint64_t keyA = 0;
        uint64_t keyB = 0;
        uint64_t colMvKey = 0;
        int32_t poc = 0;
    };
    HevcDpbSlot hevcDpb[16] = {};
    int32_t hevcLastPoc = 0;
    int32_t hevcMaxPoc = 0;
    bool hevcHavePoc = false;
    uint8_t av1SeqHdr[256] = {};
    uint32_t av1SeqHdrLen = 0;
    uint32_t av1SlotIosid[8] = {};
    bool av1SeqParsed = false;
    bool av1ReducedStill = false;
    bool av1FrameIdPresent = false;
    bool av1OrderHintEn = false;
    uint32_t av1FrameIdBits = 0;
    uint32_t av1OrderHintBits = 0;
    uint32_t av1ForceScreenContent = 2;
    uint32_t av1ForceIntegerMv = 2;
    bool paramSetsSent = false;
    bool unsupportedStream = false;

    struct FrameJob {
        uint32_t frameNum = 0;
        uint32_t targetIosid = 0;
        uint64_t anchorPa = 0;
        uint64_t dstYOff = 0;
        uint64_t dstUVOff = 0;
        uint8_t *bytes = nullptr;
        uint32_t size = 0;
        uint32_t cap = 0;
        bool isIdr = false;
        bool hasTileOff = false;
    };
    FrameJob inQueue[64] = {};
    unsigned inHead = 0, inTail = 0;

    struct InFlight {
        bool used = false;
        bool outputDone = false;
        uint32_t frameNum = 0;
        uint32_t targetIosid = 0;
        uint64_t dstYOff = 0;
        uint64_t dstUVOff = 0;
        bool hasTileOff = false;
        uint64_t outDoneAt = 0;
    };
    InFlight inFlight[48] = {};

    static bool surfaceIsCanvasMismatch(const SurfaceView &v, uint32_t decW, uint32_t decH) {
        if (!v.id || !decW || !decH) return false;
        if (v.plane[0].width > uint64_t(decW) + 64ULL || v.plane[0].height > uint64_t(decH) + 64ULL)
            return true;
        if (v.planes == 2u && v.plane[0].bytesPerRow > 0ULL && v.plane[1].offset > v.plane[0].offset) {
            const uint64_t yScan = (v.plane[1].offset - v.plane[0].offset) / v.plane[0].bytesPerRow;
            if (yScan > uint64_t(decH) + 128ULL) return true;
        }
        return false;
    }

    int ioctl(uint32_t code, void *payload, uint32_t out, uint32_t in) {
        return iris_media_ioctl(sink.device, sink.v4l2, code, payload, out, in);
    }

    static uint32_t fourccForAvdCodec(uint32_t c) {
        switch (c) {
        case 1u: return 0x34363248u; // H264
        case 2u: return 0x43564548u; // HEVC
        case 3u: return 0x30395056u; // VP90
        case 4u: return 0x31305641u; // AV01
        default: return 0u;
        }
    }

    bool open(task_t t, SurfaceCache *sc, uint32_t codecType, uint32_t w, uint32_t h,
              CompleteFn cb, void *ctx) {
        task = t; surfCache = sc; avdCodec = codecType;
        width = w < 128u ? 128u : w;
        height = h < 128u ? 128u : h;
        onComplete = cb; completeCtx = ctx;
        __atomic_store_n(&ubwcSessionId, __atomic_add_fetch(&gNextUbwcSessionId, 1ULL, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
        registerDecSession(this);

        const uint32_t fourcc = fourccForAvdCodec(avdCodec);
        const unsigned dev = findDecoderDevice();
        if (!fourcc || dev == ~0u) { recordErr(1, -1); return false; }

        sink.lock = IOLockAlloc();
        if (!sink.lock) return false;
        sink.device = dev;
        int r = iris_media_open(dev, &sink.v4l2);
        if (r) { recordErr(2, r); IOLockFree(sink.lock); sink.lock = nullptr; return false; }
        sink.active = true;
        registerSink(&sink);

        uint32_t sub[8] = {EventSourceChange, 0, 0, 0, 0, 0, 0, 0};
        (void)ioctl(IocSubscribeEvent, sub, sizeof sub, 0);
        sub[0] = EventEos;
        (void)ioctl(IocSubscribeEvent, sub, sizeof sub, 0);

        V4l2Format f = {};
        f.type = TypeOutputMplane;
        f.width = width;
        f.height = height;
        f.pixelformat = fourcc;
        f.num_planes = 1;
        f.planes[0].sizeimage = kDecOutputBytes;
        r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
        if (r) { recordErr(3, r); teardown(); return false; }

        uint32_t ctrl[2] = {CidSessionPriority, 0u};
        (void)ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl);
        ctrl[0] = CidDecDisplayDelayEnable;
        ctrl[1] = 1u;
        decodeOrder = (ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl) == 0);
        ctrl[0] = CidDecDisplayDelay;
        ctrl[1] = 0u;
        if (decodeOrder) decodeOrder = (ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl) == 0);

        uint32_t req[5] = {kDecOutputBuffers, TypeOutputMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, req, sizeof req, sizeof req);
        if (r || req[0] < 2u) { recordErr(4, r); teardown(); return false; }
        const unsigned outCnt = req[0] < kDecOutputBuffers ? req[0] : kDecOutputBuffers;
        for (unsigned i = 0; i < outCnt; ++i) {
            if (!mapUserptrBuf(sink.device, sink.v4l2, TypeOutputMplane, i, output[i])) {
                teardown(); return false;
            }
        }
        uint32_t type = TypeOutputMplane;
        r = ioctl(IocStreamon, &type, 4, 0);
        if (r) { recordErr(5, r); teardown(); return false; }
        outputStreaming = true;

        workerRunning = true;
        if (kernel_thread_start_priority(workerEntry, this, CopyPool::kWorkerPri, &worker) != KERN_SUCCESS) {
            workerRunning = false;
            recordErr(6, -1);
            teardown();
            return false;
        }
        thread_deallocate(worker);
        worker = nullptr;
        return true;
    }

    void noteHwConsumer() {
        __atomic_store_n(&hwConsumerDetected, true, __ATOMIC_RELEASE);
    }

    bool enqueueFrame(uint32_t frameNum, uint32_t targetIosid, uint8_t *bytes, uint32_t size, uint32_t cap,
                      const SurfaceView *view = nullptr, uint64_t anchorPa = 0, bool isIdr = false,
                      uint64_t dstYOff = 0, uint64_t dstUVOff = 0, bool hasTileOff = false) {
        if (anchorPa && irisVideoHasHwConsumer(anchorPa)) {
            noteHwConsumer();
        }
        IOLockLock(sink.lock);
        if (stopping || (inHead - inTail) >= 64u) {
            IOLockUnlock(sink.lock);
            IOFree(bytes, cap);
            return false;
        }
        if (!haveFirstSurface && view && view->id) {
            firstView = *view;
            firstAnchorPa = anchorPa;
            haveFirstSurface = true;
        } else if (!firstAnchorPa && anchorPa) {
            firstAnchorPa = anchorPa;
        }
        if (hasTileOff) tileCanvasSession = true;
        inQueue[inHead++ % 64u] = {frameNum, targetIosid, anchorPa, dstYOff, dstUVOff, bytes, size, cap, isIdr, hasTileOff};
        IOLockUnlock(sink.lock);
        IOLockWakeup(sink.lock, &sink.ring, false);
        return true;
    }

    void trackInFlightLocked(uint32_t frameNum, uint32_t targetIosid,
                             uint64_t dstYOff = 0, uint64_t dstUVOff = 0, bool hasTileOff = false) {
        for (InFlight &f : inFlight) {
            if (!f.used) {
                f = {true, false, frameNum, targetIosid, dstYOff, dstUVOff, hasTileOff, 0};
                return;
            }
        }
        inFlight[0] = {true, false, frameNum, targetIosid, dstYOff, dstUVOff, hasTileOff, 0};
    }

    bool popInFlightLocked(uint32_t frameNum, uint32_t &targetIosid,
                           uint64_t *outYOff = nullptr, uint64_t *outUVOff = nullptr, bool *outHasTileOff = nullptr) {
        for (InFlight &f : inFlight) {
            if (f.used && f.frameNum == frameNum) {
                targetIosid = f.targetIosid;
                if (outYOff) *outYOff = f.dstYOff;
                if (outUVOff) *outUVOff = f.dstUVOff;
                if (outHasTileOff) *outHasTileOff = f.hasTileOff;
                f.used = false;
                return true;
            }
        }
        return false;
    }

    bool anyInFlightLocked() const {
        for (const InFlight &f : inFlight) if (f.used) return true;
        return false;
    }

    void waitPendingCopiesLocked() {
        while (pendingCopies > 0u)
            IOLockSleep(sink.lock, &pendingCopies, THREAD_UNINT);
    }

    void buildBounceCopyJob(const MappedBuf &from, const SurfaceView &to, uint8_t *dst, CopyJob &job,
                            uint64_t frameYOff = 0, uint64_t frameUVOff = 0, bool hasTileOff = false) const {
        const uint32_t effDecW = dispWidth ? (dispWidth < captureWidth ? dispWidth : captureWidth) : captureWidth;
        const uint32_t effDecH = dispHeight ? (dispHeight < captureHeight ? dispHeight : captureHeight) : captureHeight;
        const bool subTile = hasTileOff || tileCanvasSession || surfaceIsCanvasMismatch(to, effDecW, effDecH);
        const bool wide = (to.format == cc("x420") || to.format == cc("xf20"));
        const bool packed10 = (to.format == cc("p420") || to.format == cc("pf20"));
        const bool p010 = captureP010;
        uint64_t yOff = to.plane[0].offset;
        uint64_t uvOff = to.plane[1].offset;
        uint32_t w = captureWidth < to.plane[0].width ? captureWidth : uint32_t(to.plane[0].width);
        uint32_t h = captureHeight < to.plane[0].height ? captureHeight : uint32_t(to.plane[0].height);
        uint32_t cRows = (h + 1u) / 2u < to.plane[1].height ? (h + 1u) / 2u : uint32_t(to.plane[1].height);
        uint32_t rowBytes = 0;
        bool fastMemcpy = false;

        if (subTile && to.planes == 2u && to.plane[0].bytesPerRow > 0ULL && to.plane[1].bytesPerRow > 0ULL) {
            if (hasTileOff && frameYOff >= to.plane[0].offset && frameYOff < to.plane[1].offset)
                yOff = frameYOff;
            if (hasTileOff && frameUVOff >= to.plane[1].offset && frameUVOff < to.size)
                uvOff = frameUVOff;
            const uint64_t yBpr = to.plane[0].bytesPerRow;
            const uint64_t uvBpr = to.plane[1].bytesPerRow;
            const uint64_t yCol = (yOff - to.plane[0].offset) % yBpr;
            const uint64_t uvCol = (uvOff - to.plane[1].offset) % uvBpr;
            const uint64_t yRoom = (yBpr > yCol) ? (yBpr - yCol) : 0ULL;
            const uint64_t uvRoom = (uvBpr > uvCol) ? (uvBpr - uvCol) : 0ULL;
            const uint64_t minRoom = yRoom < uvRoom ? yRoom : uvRoom;
            const uint64_t maxW = packed10 ? ((minRoom / 4ULL) * 3ULL) : (wide ? (minRoom / 2ULL) : minRoom);
            w = effDecW;
            if (w > maxW) w = uint32_t(maxW);
            rowBytes = packed10 ? (((w + 2u) / 3u) * 4u) : (wide ? (w * 2u) : w);
            h = effDecH;
            const uint64_t yLimit = (to.plane[1].offset <= to.size) ? to.plane[1].offset : to.size;
            if (!rowBytes || yOff + rowBytes > yLimit) {
                h = 0u;
            } else {
                const uint64_t maxYRows = 1ULL + (yLimit - yOff - rowBytes) / yBpr;
                if (h > maxYRows) h = uint32_t(maxYRows);
            }
            cRows = (h + 1u) / 2u;
            if (!rowBytes || uvOff + rowBytes > to.size) {
                cRows = 0u;
            } else {
                const uint64_t maxUvRows = 1ULL + (to.size - uvOff - rowBytes) / uvBpr;
                if (cRows > maxUvRows) cRows = uint32_t(maxUvRows);
            }
        } else {
            fastMemcpy = (p010 && wide &&
                          to.plane[0].bytesPerRow == captureStride &&
                          to.plane[1].bytesPerRow == captureStride) ||
                         (!p010 && !wide && !packed10 &&
                          to.plane[0].bytesPerRow == captureStride &&
                          to.plane[1].bytesPerRow == captureStride);
        }
        job = {};
        job.mode = CopyJob::DecCopy;
        job.luma = from.bytes;
        job.chroma = from.bytes + uint64_t(captureStride) * captureHeight;
        job.dstY = dst + yOff;
        job.dstUV = dst + uvOff;
        job.w = w;
        job.h = h;
        job.cRows = cRows;
        job.captureStride = captureStride;
        job.dstBpr0 = to.plane[0].bytesPerRow;
        job.dstBpr1 = to.plane[1].bytesPerRow;
        job.dstRowBytes0 = rowBytes;
        job.dstRowBytes1 = rowBytes;
        job.p010 = p010;
        job.wide = wide;
        job.packed10 = packed10;
        job.fastMemcpy = fastMemcpy;
        job.srcCoherent = irisCoherent();
        job.skipDstCvac = false; // Keep dc cvac on client IOSurface for non-coherent DPU
    }

    static void onAsyncCopyDone(void *ctx, unsigned capIdx, uint32_t fn, bool ok) {
        AvdIrisDec *self = static_cast<AvdIrisDec *>(ctx);
        if (!self) return;
        __atomic_fetch_add(&qcom_iris_apple_video_stats[6], 1, __ATOMIC_RELAXED);
        if (self->onComplete) self->onComplete(self->completeCtx, fn, ok ? 0 : 0x13c);

        bool doRequeue = false;
        IOLockLock(self->sink.lock);
        if (capIdx < self->captureCount) {
            if (self->capMode == CapMode::UbwcCompanion) {
                self->capture[capIdx].boundAnchorPa = 0ULL;
                self->capture[capIdx].boundCompId = 0ULL;
            }
            doRequeue = (!self->stopping && !self->drcPending && !self->upgradeInProgress &&
                         self->captureStreaming &&
                         (self->capMode == CapMode::BounceAsync || self->capMode == CapMode::UbwcCompanion) &&
                         !self->capture[capIdx].queued);
            if (doRequeue) self->capture[capIdx].queued = true;
            __atomic_store_n(&self->capture[capIdx].copyInFlight, false, __ATOMIC_RELEASE);
        }
        if (self->pendingCopies > 0u) --self->pendingCopies;
        if (self->pendingCopies == 0u) IOLockWakeup(self->sink.lock, &self->pendingCopies, false);
        IOLockUnlock(self->sink.lock);

        if (doRequeue) {
            V4l2Buffer b = {};
            b.index = capIdx; b.type = TypeCaptureMplane;
            const int r = queueMappedBuf(self->sink.device, self->sink.v4l2, b, self->capture[capIdx]);
            if (r) {
                recordErr(54, r);
                IOLockLock(self->sink.lock);
                if (capIdx < self->captureCount) self->capture[capIdx].queued = false;
                IOLockUnlock(self->sink.lock);
            }
        }
    }

    bool surfaceMatchesDirect(const SurfaceView &v) const {
        if (v.planes != 2u || v.plane[0].offset != 0ULL) return false;
        const bool fmtOk = captureP010
            ? (v.format == cc("x420") || v.format == cc("xf20"))
            : (v.format == cc("420v") || v.format == cc("420f"));
        if (!fmtOk) return false;
        if (v.plane[0].bytesPerRow != captureStride || v.plane[1].bytesPerRow != captureStride) return false;
        if (v.plane[1].offset != uint64_t(captureStride) * uint64_t(captureHeight)) return false;
        return v.size >= captureBufBytes;
    }

    bool queueDirectCaptureForSurface(uint32_t iosid, uint32_t frameNum) {
        if (capMode != CapMode::DirectLinear || !captureCount) return false;
        SurfaceView view = {};
        SurfaceMapRef *mapRef = nullptr;
        bool useClient = (iosid != 0u && frameNum != 0xffffffffu && surfCache &&
                          surfCache->lookupMapped(iosid, view, mapRef, false) &&
                          surfaceMatchesDirect(view));
        if (!useClient && mapRef) { mapRef->release(); mapRef = nullptr; }

        // Pick a CAPTURE slot: prefer one previously pinned to the same iosid for 100% SMMU cache hit!
        unsigned slot = captureCount;
        if (useClient) {
            for (unsigned i = 0; i < captureCount; ++i) {
                if (!capture[i].queued && capture[i].pinnedIosid == iosid) { slot = i; break; }
            }
        }
        if (slot == captureCount) {
            for (unsigned k = 0; k < captureCount; ++k) {
                const unsigned i = (directNextVictim + k) % captureCount;
                if (!capture[i].queued && !capture[i].pinnedMap) {
                    slot = i;
                    directNextVictim = (i + 1u) % captureCount;
                    break;
                }
            }
        }
        if (slot == captureCount) {
            if (mapRef) mapRef->release();
            return false;
        }

        MappedBuf &m = capture[slot];
        if (useClient) {
            // Release any bounce buffer if previously used on this slot
            if (m.buffer) { m.buffer->complete(); m.buffer->release(); m.buffer = nullptr; }
            if (m.pinnedMap) { m.pinnedMap->release(); m.pinnedMap = nullptr; }
            m.pinnedMap = mapRef;
            m.pinnedIosid = iosid;
            m.boundFrameNum = frameNum;
            m.bytes = mapRef->kva;
            m.length = captureBufBytes;
        } else {
            if (m.pinnedMap) { m.pinnedMap->release(); m.pinnedMap = nullptr; }
            m.pinnedIosid = 0u;
            m.boundFrameNum = frameNum;
            if (!m.buffer) {
                if (!mapUserptrBuf(sink.device, sink.v4l2, TypeCaptureMplane, slot, m)) return false;
            }
        }

        V4l2Buffer b = {};
        b.index = slot;
        b.type = TypeCaptureMplane;
        const int r = queueMappedBuf(sink.device, sink.v4l2, b, m);
        if (r) {
            recordErr(55, r);
            if (m.pinnedMap) { m.pinnedMap->release(); m.pinnedMap = nullptr; }
            return false;
        }
        m.queued = true;
        return true;
    }

    void releaseUbwcAnchor(uint64_t anchorPa) {
        if (capMode != CapMode::UbwcCompanion || !anchorPa) return;
        for (unsigned i = 0; i < captureCount; ++i) {
            if (!__atomic_load_n(&capture[i].copyInFlight, __ATOMIC_ACQUIRE) &&
                capture[i].boundAnchorPa == anchorPa) {
                const uint64_t cid = capture[i].boundCompId;
                capture[i].boundAnchorPa = 0ULL;
                capture[i].boundCompId = 0ULL;
                irisVideoReleaseUbwcSlot(anchorPa, cid);
                if (!capture[i].queued && !drcPending && captureStreaming) {
                    requeueCaptureSlot(i);
                }
            }
        }
    }

    void ensureUbwcQueuedBudget() {
        if (capMode != CapMode::UbwcCompanion || !captureStreaming || drcPending) return;
        unsigned queuedN = 0;
        for (unsigned i = 0; i < captureCount; ++i) if (capture[i].queued) ++queuedN;
        const unsigned targetMin = captureMinBufs + 2u;
        while (queuedN < targetMin) {
            unsigned victim = captureCount;
            for (unsigned i = 0; i < captureCount; ++i) {
                if (!capture[i].queued && !__atomic_load_n(&capture[i].copyInFlight, __ATOMIC_ACQUIRE) &&
                    capture[i].boundAnchorPa != 0ULL) {
                    if (victim == captureCount || capture[i].boundSeq < capture[victim].boundSeq)
                        victim = i;
                }
            }
            if (victim == captureCount) break;
            const uint64_t pa = capture[victim].boundAnchorPa;
            const uint64_t cid = capture[victim].boundCompId;
            capture[victim].boundAnchorPa = 0ULL;
            capture[victim].boundCompId = 0ULL;
            // Plan A: check PER-FRAME hwConsumed on the exact live slot (pa, cid), NEVER session-wide
            // hwConsumerDetected or sticky anchor hwConsumer! When AVPlayer pre-rolls >captureCount
            // frames ahead of display (e.g. 4K 240fps Lockscreen Aerial), unconsumed frames must be
            // eagerly materialized into their client linear IOSurface BEFORE Iris33 overwrites compDesc,
            // otherwise WindowServer/CARenderer later misses VIDQ and draws an all-zero green surface.
            const bool slotConsumed = irisVideoSlotHwConsumed(pa, cid);
            if (!slotConsumed && irisVideoMaterializerReady()) {
                (void)irisVideoMaterializeByAnchor(pa);
            }
            irisVideoReleaseUbwcSlot(pa, cid);
            requeueCaptureSlot(victim);
            if (capture[victim].queued) ++queuedN;
            else break;
        }
    }

    void tearDownCapture() {
        IOLockLock(sink.lock);
        waitPendingCopiesLocked();
        IOLockUnlock(sink.lock);
        const uint64_t sid = __atomic_load_n(&ubwcSessionId, __ATOMIC_ACQUIRE);
        if (capMode == CapMode::UbwcCompanion && sid) {
            // Plan A: immediately clear HW-consumed entries, keep bounded orphans (<=16) for
            // post-teardown / post-DRC CPU readback until materialized or LRU-evicted.
            irisVideoDetachUbwcSession(sid, 16u);
        }
        if (captureStreaming) {
            uint32_t type = TypeCaptureMplane;
            (void)ioctl(IocStreamoff, &type, 4, 0);
            captureStreaming = false;
        }
        for (unsigned i = 0; i < captureCount; ++i) unmapMappedBuf(capture[i]);
        captureCount = 0;
        capMode = CapMode::None;
    }

    bool startCapture(bool forceUbwc = false, bool forceLinear = false) {
        V4l2Format f = {};
        f.type = TypeCaptureMplane;
        int r = ioctl(IocGFmt, &f, sizeof f, sizeof f);
        if (r) { recordErr(50, r); return false; }
        captureWidth = f.width;
        captureHeight = f.height;
        captureStride = f.planes[0].bytesperline ? f.planes[0].bytesperline : f.width;
        captureP010 = (f.pixelformat == FourccP010 || f.pixelformat == FourccQc10c);
        captureFullRange = (f.quantization == QuantizationFullRange);

        uint32_t sel[16] = {TypeCaptureMplane, SelTgtCompose};
        if (!ioctl(IocGSelection, sel, sizeof sel, sizeof sel) && sel[5] && sel[6]) {
            dispWidth = sel[5];
            dispHeight = sel[6];
        } else {
            dispWidth = width ? width : captureWidth;
            dispHeight = height ? height : captureHeight;
        }

        uint32_t ctrl[2] = {CidMinBuffersForCapture, 0};
        captureMinBufs = ioctl(IocGCtrl, ctrl, sizeof ctrl, sizeof ctrl) ? 6u : ctrl[1];
        if (captureMinBufs < 4u) captureMinBufs = 4u;
        if (captureMinBufs > 20u) captureMinBufs = 20u;

        const int32_t ubwcMode = ubwcHooks() ? __atomic_load_n(&qcom_iris_apple_video_ubwc, __ATOMIC_RELAXED) : 0;
        const bool cpuReader = __atomic_load_n(&cpuReaderDetected, __ATOMIC_ACQUIRE);
        const bool matReady = irisVideoMaterializerReady();
        const bool consumerReady = __atomic_load_n(&hwConsumerDetected, __ATOMIC_ACQUIRE) ||
                                   (firstAnchorPa && irisVideoHasHwConsumer(firstAnchorPa));
        const bool canvasMismatch = tileCanvasSession ||
                                    (haveFirstSurface && surfaceIsCanvasMismatch(firstView, dispWidth, dispHeight));
        // Plan A (ubwcMode==1): default to Frame-1 OPB=0 UBWC as soon as kernel A750 materializer
        // is ready (0 process whitelists, 100% CPU-reader safe), unless this session already
        // detected a CPU reader and downgraded to linear, or targets a larger tiled canvas
        // (e.g. CMPhoto 512x512 HEIC tiles into a 2048x1536 linear '420f' IOSurface).
        const bool tryUbwc = !canvasMismatch &&
                             ((ubwcMode == 2) ||
                              (ubwcMode == 1 && !forceLinear &&
                               (forceUbwc || (!cpuReader && (matReady || consumerReady)))));

        // --- Phase 2: Combined Mode (OPB=0) TP10C_UBWC / NV12_UBWC Companion Pool ---
        if (tryUbwc && dispWidth * dispHeight >= 640u * 360u) {
            // Assign a fresh globally unique session ID so DRC never aliases NativeMetal's compId LRU cache!
            __atomic_store_n(&ubwcSessionId, __atomic_add_fetch(&gNextUbwcSessionId, 1ULL, __ATOMIC_RELAXED), __ATOMIC_RELEASE);
            V4l2Format uf = {};
            uf.type = TypeCaptureMplane;
            uf.width = dispWidth;
            uf.height = dispHeight;
            uf.pixelformat = captureP010 ? FourccQc10c : FourccQc08c;
            uf.num_planes = 1;
            const uint32_t uFmtEnum = captureP010 ? kQcomIrisVideoUbwcTp10 : kQcomIrisVideoUbwcNv12;
            QcomIrisVideoUbwcInfo layout = {};
            if (ioctl(IocSFmt, &uf, sizeof uf, sizeof uf) == 0 &&
                uf.pixelformat == (captureP010 ? FourccQc10c : FourccQc08c) &&
                computeVideoUbwcLayout(uFmtEnum, dispWidth, dispHeight, layout)) {
                const bool is4K = (uint64_t(dispWidth) * dispHeight > 2097152ULL);
                unsigned reqCnt = captureMinBufs + (is4K ? 12u : 14u);
                const unsigned minUbwc = 24u;
                const unsigned maxUbwc = is4K ? 26u : kDecUbwcCaptures;
                if (reqCnt < minUbwc) reqCnt = minUbwc;
                if (reqCnt > maxUbwc) reqCnt = maxUbwc;
                if (reqCnt < captureMinBufs + 2u) reqCnt = captureMinBufs + 2u;
                if (reqCnt > kDecUbwcCaptures) reqCnt = kDecUbwcCaptures;
                uint32_t req[5] = {reqCnt, TypeCaptureMplane, MemoryUserPtr, 0, 0};
                if (ioctl(IocReqbufs, req, sizeof req, sizeof req) == 0 && req[0] >= captureMinBufs) {
                    captureCount = req[0] < kDecUbwcCaptures ? req[0] : kDecUbwcCaptures;
                    bool ok = true;
                    for (unsigned i = 0; i < captureCount; ++i) {
                        if (!mapUserptrBuf(sink.device, sink.v4l2, TypeCaptureMplane, i, capture[i],
                                           /*cleanOnce=*/true, /*noKernelMap=*/true) ||
                            capture[i].length < layout.totalBytes) {
                            ok = false;
                            break;
                        }
                        V4l2Buffer b = {};
                        b.index = i; b.type = TypeCaptureMplane;
                        if (queueMappedBuf(sink.device, sink.v4l2, b, capture[i]) != 0) {
                            ok = false;
                            break;
                        }
                        capture[i].queued = true;
                    }
                    uint32_t type = TypeCaptureMplane;
                    if (ok && ioctl(IocStreamon, &type, 4, 0) == 0) {
                        captureWidth = uf.width;
                        captureHeight = uf.height;
                        captureStride = uf.planes[0].bytesperline;
                        captureBufBytes = uint32_t(capture[0].length);
                        ubwcTemplate = layout;
                        ubwcTemplate.colorMatrix = 0u; // Let DPU/Metal read authoritative YCbCrMatrix from IOSurface
                        ubwcTemplate.fullRange = captureFullRange ? 1u : 0u;
                        ubwcTemplate.transfer = 0u;
                        capMode = CapMode::UbwcCompanion;
                        captureStreaming = true;
                        captureFailed = false;
                        captureStartedAt = mach_absolute_time();
                        IOLog("[qcom-iris-avd] Iris33 capture UBWC OPB=0 %ux%u (%ux%u) %s sz=%u bufs=%u coh=%d\n",
                              dispWidth, dispHeight, captureWidth, captureHeight,
                              captureP010 ? "TP10C" : "NV12C", captureBufBytes, captureCount,
                              irisCoherent() ? 1 : 0);
                        return true;
                    }
                    for (unsigned j = 0; j < captureCount; ++j) unmapMappedBuf(capture[j]);
                    captureCount = 0;
                    uint32_t zeroReq[5] = {0, TypeCaptureMplane, MemoryUserPtr, 0, 0};
                    (void)ioctl(IocReqbufs, zeroReq, sizeof zeroReq, sizeof zeroReq);
                }
            }
            // Restore linear G_FMT before falling through to Phase 1
            V4l2Format lf = {};
            lf.type = TypeCaptureMplane;
            lf.width = dispWidth;
            lf.height = dispHeight;
            lf.pixelformat = captureP010 ? FourccP010 : FourccNv12;
            lf.num_planes = 1;
            (void)ioctl(IocSFmt, &lf, sizeof lf, sizeof lf);
            f = {};
            f.type = TypeCaptureMplane;
            (void)ioctl(IocGFmt, &f, sizeof f, sizeof f);
            captureWidth = f.width;
            captureHeight = f.height;
            captureStride = f.planes[0].bytesperline ? f.planes[0].bytesperline : f.width;
        }

        // --- Phase 1A: Direct Zero-Copy Linear Capture into Client IOSurface (x420/xf20/420v/420f) ---
        if (!canvasMismatch && (avdCodec == 1u || avdCodec == 2u) && decodeOrder && haveFirstSurface && firstView.planes == 2u &&
            firstView.plane[0].offset == 0ULL &&
            firstView.plane[0].bytesPerRow == firstView.plane[1].bytesPerRow) {
            const bool fmtMatch = captureP010
                ? (firstView.format == cc("x420") || firstView.format == cc("xf20"))
                : (firstView.format == cc("420v") || firstView.format == cc("420f"));
            const uint32_t strideAlign = captureP010 ? 256u : 128u;
            const uint32_t minStride = captureP010 ? alignUpU32Local(dispWidth * 2u, 256u)
                                                   : alignUpU32Local(dispWidth, 128u);
            const uint64_t bpr = firstView.plane[0].bytesPerRow;
            const uint64_t uvOff = firstView.plane[1].offset;
            if (fmtMatch && bpr >= minStride && (bpr % strideAlign) == 0ULL &&
                uvOff > 0ULL && (uvOff % bpr) == 0ULL) {
                const uint32_t scan = uint32_t(uvOff / bpr);
                const uint32_t minScan = alignUpU32Local(dispHeight, 32u);
                if (scan >= minScan && (scan % 32u) == 0u) {
                    V4l2Format df = {};
                    df.type = TypeCaptureMplane;
                    df.width = dispWidth;
                    df.height = scan;
                    df.pixelformat = captureP010 ? FourccP010 : FourccNv12;
                    df.num_planes = 1;
                    df.planes[0].bytesperline = uint32_t(bpr);
                    if (ioctl(IocSFmt, &df, sizeof df, sizeof df) == 0 &&
                        df.planes[0].bytesperline == uint32_t(bpr) &&
                        df.height == scan &&
                        firstView.size >= df.planes[0].sizeimage) {
                        uint32_t req[5] = {kDecDirectCaptures, TypeCaptureMplane, MemoryUserPtr, 0, 0};
                        if (ioctl(IocReqbufs, req, sizeof req, sizeof req) == 0 && req[0] >= captureMinBufs) {
                            captureWidth = dispWidth;
                            captureHeight = scan;
                            captureStride = uint32_t(bpr);
                            captureBufBytes = df.planes[0].sizeimage;
                            captureCount = req[0] < kMaxCaptureBuffers ? req[0] : kMaxCaptureBuffers;
                            capMode = CapMode::DirectLinear;
                            directNextVictim = 0;

                            // Queue CAPTURE slots for all already-in-flight frames before STREAMON.
                            uint32_t initFns[48], initIos[48];
                            unsigned initN = 0;
                            IOLockLock(sink.lock);
                            for (const InFlight &fl : inFlight) {
                                if (fl.used && initN < 48u) {
                                    initFns[initN] = fl.frameNum;
                                    initIos[initN] = fl.targetIosid;
                                    ++initN;
                                }
                            }
                            IOLockUnlock(sink.lock);
                            bool qOk = true;
                            for (unsigned k = 0; k < initN; ++k) {
                                if (!queueDirectCaptureForSurface(initIos[k], initFns[k])) { qOk = false; break; }
                            }
                            uint32_t type = TypeCaptureMplane;
                            if (qOk && ioctl(IocStreamon, &type, 4, 0) == 0) {
                                captureStreaming = true;
                                captureFailed = false;
                                captureStartedAt = mach_absolute_time();
                                IOLog("[qcom-iris-avd] Iris33 capture DIRECT linear %ux%u stride=%u scan=%u %s slots=%u initQ=%u coh=%d\n",
                                      dispWidth, dispHeight, captureStride, captureHeight,
                                      captureP010 ? "P010" : "NV12", captureCount, initN, irisCoherent() ? 1 : 0);
                                return true;
                            }
                            for (unsigned j = 0; j < captureCount; ++j) unmapMappedBuf(capture[j]);
                            captureCount = 0;
                            capMode = CapMode::None;
                            uint32_t zeroReq[5] = {0, TypeCaptureMplane, MemoryUserPtr, 0, 0};
                            (void)ioctl(IocReqbufs, zeroReq, sizeof zeroReq, sizeof zeroReq);
                        }
                    }
                } else {
                    avdTrace("AVD direct-skip fmt=0x%x bpr=%llu uvOff=%llu scan=%u minScan=%u",
                             firstView.format, bpr, uvOff, scan, minScan);
                }
            }
        }

        // --- Phase 1B: Deep Bounce Pool + Async Decoupled CopyPool ---
        const bool is4KBounce = (uint64_t(captureWidth) * captureHeight > 2097152ULL);
        const unsigned maxBounce = is4KBounce ? 6u : 10u;
        unsigned reqCount = captureMinBufs + (is4KBounce ? 2u : 4u);
        if (!is4KBounce && reqCount < kDecBounceCaptures) reqCount = kDecBounceCaptures;
        if (reqCount > maxBounce) reqCount = maxBounce;
        if (reqCount < captureMinBufs) reqCount = captureMinBufs;
        uint32_t req[5] = {reqCount, TypeCaptureMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, req, sizeof req, sizeof req);
        if (r || !req[0]) { recordErr(51, r); captureFailed = true; return false; }
        captureCount = req[0] < 16u ? req[0] : 16u;

        for (unsigned i = 0; i < captureCount; ++i) {
            if (!mapUserptrBuf(sink.device, sink.v4l2, TypeCaptureMplane, i, capture[i])) {
                for (unsigned j = 0; j <= i; ++j) unmapMappedBuf(capture[j]);
                captureCount = 0;
                captureFailed = true;
                return false;
            }
            V4l2Buffer b = {};
            b.index = i; b.type = TypeCaptureMplane;
            r = queueMappedBuf(sink.device, sink.v4l2, b, capture[i]);
            if (r) {
                recordErr(52, r);
                for (unsigned j = 0; j <= i; ++j) unmapMappedBuf(capture[j]);
                captureCount = 0;
                captureFailed = true;
                return false;
            }
            capture[i].queued = true;
        }
        uint32_t type = TypeCaptureMplane;
        r = ioctl(IocStreamon, &type, 4, 0);
        if (r) {
            recordErr(53, r);
            for (unsigned j = 0; j < captureCount; ++j) unmapMappedBuf(capture[j]);
            captureCount = 0;
            captureFailed = true;
            return false;
        }
        captureBufBytes = uint32_t(capture[0].length);
        capMode = CapMode::BounceAsync;
        captureStreaming = true;
        captureFailed = false;
        captureStartedAt = mach_absolute_time();
        IOLog("[qcom-iris-avd] Iris33 capture BOUNCE-ASYNC %ux%u stride=%u %s bufs=%u decodeOrder=%d coh=%d\n",
              captureWidth, captureHeight, captureStride, captureP010 ? "P010" : "NV12",
              captureCount, decodeOrder ? 1 : 0, irisCoherent() ? 1 : 0);
        return true;
    }

    void requeueCaptureSlot(unsigned i) {
        V4l2Buffer b = {};
        b.index = i; b.type = TypeCaptureMplane;
        const int r = queueMappedBuf(sink.device, sink.v4l2, b, capture[i]);
        if (r) recordErr(54, r);
        else capture[i].queued = true;
    }

    void cacheParamSets(const uint8_t *ps, uint32_t len) {
        if (!ps || !len || len > sizeof cachedPs) return;
        IOLockLock(sink.lock);
        memcpy(cachedPs, ps, len);
        cachedPsLen = len;
        IOLockUnlock(sink.lock);
    }

    // Reopen the Iris33 decoder session cleanly at an IDR boundary to toggle OPB=1 <-> OPB=0
    // without violating HFI Gen2's rule against toggling HFI_PROP_OPB_ENABLE on a streaming OUTPUT port.
    bool reopenSession(bool wantUbwc) {
        const uint32_t fourcc = fourccForAvdCodec(avdCodec);
        const unsigned dev = sink.device;
        if (!fourcc || dev == ~0u) return false;

        tearDownCapture();
        if (outputStreaming) {
            uint32_t type = TypeOutputMplane;
            (void)ioctl(IocStreamoff, &type, 4, 0);
            outputStreaming = false;
        }
        for (MappedBuf &m : output) unmapMappedBuf(m);
        if (sink.active) {
            unregisterSink(&sink);
            iris_media_close(sink.device, sink.v4l2);
            sink.active = false;
        }
        IOLockLock(sink.lock);
        sink.head = sink.tail = 0;
        IOLockUnlock(sink.lock);

        int r = iris_media_open(dev, &sink.v4l2);
        if (r) { recordErr(72, r); return false; }
        sink.active = true;
        registerSink(&sink);

        uint32_t sub[8] = {EventSourceChange, 0, 0, 0, 0, 0, 0, 0};
        (void)ioctl(IocSubscribeEvent, sub, sizeof sub, 0);
        sub[0] = EventEos;
        (void)ioctl(IocSubscribeEvent, sub, sizeof sub, 0);

        V4l2Format f = {};
        f.type = TypeOutputMplane;
        f.width = width;
        f.height = height;
        f.pixelformat = fourcc;
        f.num_planes = 1;
        f.planes[0].sizeimage = kDecOutputBytes;
        r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
        if (r) { recordErr(73, r); return false; }

        uint32_t ctrl[2] = {CidSessionPriority, 0u};
        (void)ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl);
        ctrl[0] = CidDecDisplayDelayEnable;
        ctrl[1] = 1u;
        decodeOrder = (ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl) == 0);
        ctrl[0] = CidDecDisplayDelay;
        ctrl[1] = 0u;
        if (decodeOrder) decodeOrder = (ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl) == 0);

        uint32_t req[5] = {kDecOutputBuffers, TypeOutputMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, req, sizeof req, sizeof req);
        if (r || req[0] < 2u) { recordErr(74, r); return false; }
        const unsigned outCnt = req[0] < kDecOutputBuffers ? req[0] : kDecOutputBuffers;
        for (unsigned i = 0; i < outCnt; ++i) {
            if (!mapUserptrBuf(sink.device, sink.v4l2, TypeOutputMplane, i, output[i])) {
                recordErr(75, -1); return false;
            }
        }
        uint32_t type = TypeOutputMplane;
        r = ioctl(IocStreamon, &type, 4, 0);
        if (r) { recordErr(76, r); return false; }
        outputStreaming = true;
        forceUbwcNextCapture = wantUbwc;
        forceLinearNextCapture = !wantUbwc;
        prependPsOnce = true;
        IOLog("[qcom-iris-avd] Reopened Iris33 session %u at IDR for clean %s (ps=%u)\n",
              sink.v4l2, wantUbwc ? "OPB=0 UBWC upgrade" : "OPB=1 linear downgrade", cachedPsLen);
        return true;
    }

    bool feedNextLocked(bool allowReopen = true) {
        if (inHead == inTail) return false;
        if (captureFailed) {
            const FrameJob job = inQueue[inTail++ % 64u];
            IOLockUnlock(sink.lock);
            IOFree(job.bytes, job.cap);
            if (onComplete) onComplete(completeCtx, job.frameNum, 0x13c);
            IOLockLock(sink.lock);
            return true;
        }

        // Seamless mid-stream OPB=1 <-> OPB=0 toggle at IDR via clean session reopen:
        // - Upgrade OPB=1 -> OPB=0 if an early-boot session started before GPU published and saw HW consumer.
        // - Downgrade OPB=0 -> OPB=1 if this session saw a CPU reader (AVAssetReader / CVPixelBufferLock).
        if (!__atomic_load_n(&hwConsumerDetected, __ATOMIC_ACQUIRE) &&
            firstAnchorPa && irisVideoHasHwConsumer(firstAnchorPa)) {
            noteHwConsumer();
        }
        const FrameJob &peek = inQueue[inTail % 64u];
        const int32_t uMode = ubwcHooks() ? __atomic_load_n(&qcom_iris_apple_video_ubwc, __ATOMIC_RELAXED) : 0;
        const bool cpuR = __atomic_load_n(&cpuReaderDetected, __ATOMIC_ACQUIRE);
        const bool matReady = irisVideoMaterializerReady();
        const bool canvasMismatch = tileCanvasSession ||
                                    (haveFirstSurface && surfaceIsCanvasMismatch(firstView, dispWidth, dispHeight));
        const bool wantUpgrade = (!canvasMismatch && uMode == 1 && capMode != CapMode::UbwcCompanion && !cpuR &&
                                  __atomic_load_n(&hwConsumerDetected, __ATOMIC_ACQUIRE));
        // Once kernel A750 materializer is ready (~0.9ms overlapped on gAsyncCopyQueue with OPB=0 Iris33),
        // staying in OPB=0 UBWC + proactiveMat beats OPB=1 linear (~400 vs ~300 fps) and avoids
        // multi-GOP IDR reopen stalls; only downgrade to OPB=1 if !matReady.
        const bool wantDowngrade = (uMode == 1 && capMode == CapMode::UbwcCompanion && cpuR && !matReady);
        if (!drcPending && captureStreaming && (wantUpgrade || wantDowngrade) &&
            peek.isIdr && dispWidth * dispHeight >= 640u * 360u &&
            (avdCodec == 3u || cachedPsLen > 0u || (avdCodec == 4u && av1SeqHdrLen > 0u))) {
            // Never tear down capture[] mid-DQBUF while caller still holds capture[e.index]!
            if (!allowReopen) return false;
            if (!upgradeInProgress) {
                upgradeInProgress = true;
                upgradeWaitStartNs = nowNs();
            }
            if (anyInFlightLocked()) {
                if (nowNs() - upgradeWaitStartNs < 120000000ULL) return false; // let current GOP finish cleanly
                upgradeInProgress = false; // timeout: don't stall, continue in current mode
            } else {
                waitPendingCopiesLocked();
                IOLockUnlock(sink.lock);
                const bool upOk = reopenSession(wantUpgrade);
                IOLockLock(sink.lock);
                upgradeInProgress = false;
                if (!upOk) captureFailed = true;
            }
        }

        unsigned idx = kDecOutputBuffers;
        for (unsigned i = 0; i < kDecOutputBuffers; ++i)
            if (output[i].buffer && !output[i].queued) { idx = i; break; }
        if (idx == kDecOutputBuffers) return false;
        const FrameJob job = inQueue[inTail++ % 64u];
        const bool doPrependPs = prependPsOnce;
        prependPsOnce = false;
        uint8_t psLocal[512];
        uint32_t psLocalLen = 0;
        if (doPrependPs) {
            if (cachedPsLen > 0u && cachedPsLen <= sizeof psLocal) {
                memcpy(psLocal, cachedPs, cachedPsLen);
                psLocalLen = cachedPsLen;
            } else if (avdCodec == 4u && av1SeqHdrLen > 0u && av1SeqHdrLen <= sizeof psLocal) {
                memcpy(psLocal, av1SeqHdr, av1SeqHdrLen);
                psLocalLen = av1SeqHdrLen;
            }
        }
        output[idx].queued = true;
        trackInFlightLocked(job.frameNum, job.targetIosid, job.dstYOff, job.dstUVOff, job.hasTileOff);
        IOLockUnlock(sink.lock);

        // In UBWC companion mode, recycling anchorPa means consumer returned CVPixelBuffer to pool -> free its UBWC slot!
        if (capMode == CapMode::UbwcCompanion) {
            if (job.anchorPa) releaseUbwcAnchor(job.anchorPa);
            ensureUbwcQueuedBudget();
        } else if (capMode == CapMode::DirectLinear && captureStreaming) {
            (void)queueDirectCaptureForSurface(job.targetIosid, job.frameNum);
        }

        MappedBuf &out = output[idx];
        uint32_t off = 0;
        if (psLocalLen > 0u && psLocalLen < out.length) {
            bool alreadyHasPs = false;
            if (job.size >= 5u && job.bytes[0] == 0 && job.bytes[1] == 0 && job.bytes[2] == 0 && job.bytes[3] == 1) {
                const uint8_t b0 = job.bytes[4];
                if (avdCodec == 1u && (b0 & 0x1fu) == 7u) alreadyHasPs = true;
                if (avdCodec == 2u && (((b0 >> 1) & 0x3fu) == 32u || ((b0 >> 1) & 0x3fu) == 33u)) alreadyHasPs = true;
            }
            if (!alreadyHasPs) {
                memcpy(out.bytes, psLocal, psLocalLen);
                off = psLocalLen;
            }
        }
        const uint32_t avail = uint32_t(out.length) > off ? (uint32_t(out.length) - off) : 0u;
        const uint32_t sz = job.size < avail ? job.size : avail;
        memcpy(out.bytes + off, job.bytes, sz);
        IOFree(job.bytes, job.cap);
        V4l2Buffer b = {};
        b.index = idx; b.type = TypeOutputMplane;
        b.sec = int64_t(job.frameNum);
        b.plane.bytesused = off + sz;
        const int r = queueMappedBuf(sink.device, sink.v4l2, b, out);

        IOLockLock(sink.lock);
        if (r) {
            recordErr(8, r);
            out.queued = false;
            uint32_t dummy = 0;
            if (popInFlightLocked(job.frameNum, dummy)) {
                IOLockUnlock(sink.lock);
                if (onComplete) onComplete(completeCtx, job.frameNum, 0x13c);
                IOLockLock(sink.lock);
            }
        }
        return true;
    }

    void flushStaleInFlightLocked() {
        const uint64_t now = mach_absolute_time();
        uint64_t thresh = 0;
        const bool hasAltRef = (avdCodec == 3u || avdCodec == 4u);
        const uint64_t ms = captureFailed ? 10ULL : (captureStreaming ? (hasAltRef ? 250ULL : 1500ULL) : 2500ULL);
        nanoseconds_to_absolutetime(ms * 1000000ULL, &thresh);
        const int32_t st = captureStreaming ? 0 : 0x13c;
        uint32_t doneFns[8];
        unsigned doneN = 0;
        for (InFlight &f : inFlight) {
            const uint64_t baseTs = (captureStreaming && captureStartedAt > f.outDoneAt) ? captureStartedAt : f.outDoneAt;
            if (f.used && (captureFailed || (f.outputDone && baseTs && now >= baseTs && (now - baseTs) >= thresh)) && doneN < 8u) {
                if (f.frameNum != 0xffffffffu) doneFns[doneN++] = f.frameNum;
                f.used = false;
            }
        }
        if (doneN) {
            IOLockUnlock(sink.lock);
            for (unsigned i = 0; i < doneN; ++i) {
                if (onComplete) onComplete(completeCtx, doneFns[i], st);
            }
            IOLockLock(sink.lock);
        }
    }

    void workerLoop() {
        for (;;) {
            IOLockLock(sink.lock);
            for (;;) {
                if (stopping || sink.head != sink.tail) break;
                if (inHead != inTail && feedNextLocked()) {
                    continue;
                }
                flushStaleInFlightLocked();
                AbsoluteTime dl;
                clock_interval_to_deadline(15, kMillisecondScale, &dl);
                IOLockSleepDeadline(sink.lock, &sink.ring, dl, THREAD_UNINT);
            }
            if (stopping) {
                workerRunning = false;
                IOLockUnlock(sink.lock);
                IOLockWakeup(sink.lock, &workerRunning, false);
                return;
            }
            const V4l2Event e = sink.ring[sink.tail++ % kSinkRingSize];
            IOLockUnlock(sink.lock);

            if (e.kind == MediaEvtEvent && e.type == EventSourceChange) {
                if (captureStreaming) {
                    drcPending = true;
                } else {
                    const bool wantUbwc = forceUbwcNextCapture;
                    const bool wantLin = forceLinearNextCapture;
                    forceUbwcNextCapture = false;
                    forceLinearNextCapture = false;
                    (void)startCapture(wantUbwc, wantLin);
                }
            } else if (e.kind == MediaEvtDqbuf && e.type == TypeOutputMplane && e.index < kDecOutputBuffers) {
                IOLockLock(sink.lock);
                output[e.index].queued = false;
                const uint64_t now = mach_absolute_time();
                for (InFlight &f : inFlight) {
                    if (f.used && f.frameNum == uint32_t(e.sec)) {
                        f.outputDone = true;
                        f.outDoneAt = now;
                        break;
                    }
                }
                IOLockUnlock(sink.lock);
            } else if (e.kind == MediaEvtDqbuf && e.type == TypeCaptureMplane && e.index < captureCount) {
                capture[e.index].queued = false;
                const uint32_t fn = uint32_t(e.sec);
                const bool doDrc = ((e.flags & BufFlagLast) && drcPending);
                uint32_t targetIosid = 0;
                uint64_t frameYOff = 0, frameUVOff = 0;
                bool frameHasTileOff = false;
                IOLockLock(sink.lock);
                const bool matched = popInFlightLocked(fn, targetIosid, &frameYOff, &frameUVOff, &frameHasTileOff);
                // Keep Iris33 pipeline fed before handling completed frame (never reopen mid-DQBUF!)
                if (!doDrc) {
                    while (inHead != inTail && feedNextLocked(/*allowReopen=*/false)) {}
                }
                IOLockUnlock(sink.lock);

                bool asyncHandedOff = false;
                bool okFrame = false;

                if (fn == 0xffffffffu) {
                    // Internal IDR re-seed after SPS refinement: discard silently.
                    if (capMode == CapMode::DirectLinear && capture[e.index].pinnedMap) {
                        capture[e.index].pinnedMap->release();
                        capture[e.index].pinnedMap = nullptr;
                    }
                } else if (e.bytesused && !(e.flags & BufFlagError) && matched && targetIosid) {
                    if (capMode == CapMode::UbwcCompanion) {
                        SurfaceView view = {};
                        SurfaceMapRef *mapRef = nullptr;
                        if (surfCache && surfCache->lookupMapped(targetIosid, view, mapRef, false) && mapRef->pa0) {
                            const uint64_t anchorPa = mapRef->pa0;
                            // Unbind any older companion previously attached to this same anchorPa (wait if materializing)
                            for (unsigned k = 0; k < captureCount; ++k) {
                                if (k != e.index && !__atomic_load_n(&capture[k].copyInFlight, __ATOMIC_ACQUIRE) &&
                                    capture[k].boundAnchorPa == anchorPa) {
                                    const uint64_t oldCid = capture[k].boundCompId;
                                    capture[k].boundAnchorPa = 0ULL;
                                    capture[k].boundCompId = 0ULL;
                                    irisVideoReleaseUbwcSlot(anchorPa, oldCid);
                                    if (!capture[k].queued && !doDrc) requeueCaptureSlot(k);
                                }
                            }
                            const uint64_t sid = __atomic_load_n(&ubwcSessionId, __ATOMIC_ACQUIRE);
                            QcomIrisVideoUbwcInfo info = ubwcTemplate;
                            info.compId = (sid << 8) | uint64_t(e.index + 1u);
                            info.gen = ++ubwcGen;
                            if (view.format == cc("420f") || view.format == cc("xf20") || view.format == cc("pf20"))
                                info.fullRange = 1u;

                            QcomIrisVideoLinearTarget tgt = {};
                            const bool hasLinearTgt = (mapRef->mem != nullptr && view.planes == 2u &&
                                (view.format == cc("420v") || view.format == cc("420f") ||
                                 view.format == cc("x420") || view.format == cc("xf20") ||
                                 view.format == cc("p420") || view.format == cc("pf20")));
                            if (hasLinearTgt) {
                                tgt.iosid = targetIosid;
                                tgt.dstFormat = view.format;
                                tgt.dstWidth = uint32_t(view.plane[0].width);
                                tgt.dstHeight = uint32_t(view.plane[0].height);
                                tgt.dstYOff = uint32_t(view.plane[0].offset);
                                tgt.dstYBpr = uint32_t(view.plane[0].bytesPerRow);
                                tgt.dstUVOff = uint32_t(view.plane[1].offset);
                                tgt.dstUVBpr = uint32_t(view.plane[1].bytesPerRow);
                                tgt.dstSize = uint32_t(view.size);
                            }

                            const bool noted = hasLinearTgt
                                ? irisVideoNoteUbwcEx(anchorPa, sid, capture[e.index].buffer, &info, mapRef->mem, &tgt)
                                : irisVideoNoteUbwc(anchorPa, sid, capture[e.index].buffer, &info);
                            if (noted) {
                                capture[e.index].boundAnchorPa = anchorPa;
                                capture[e.index].boundCompId = info.compId;
                                capture[e.index].boundSeq = ++ubwcBindSeq;
                                __atomic_fetch_add(&qcom_iris_apple_video_ext_stats[0], 1u, __ATOMIC_RELAXED);
                                // Plan A single-IDR CPU throughput: once this session detected a CPU reader in
                                // ubwcMode==1, proactively pipeline A750 materialization on gAsyncCopyQueue so
                                // Iris33 HW decode overlaps 100% and IOSurfaceLock becomes an instant 0 us no-op!
                                const bool proactiveMat = (hasLinearTgt && !doDrc && gAsyncCopyQueue.ready &&
                                    __atomic_load_n(&qcom_iris_apple_video_ubwc, __ATOMIC_RELAXED) == 1 &&
                                    __atomic_load_n(&cpuReaderDetected, __ATOMIC_ACQUIRE) &&
                                    irisVideoMaterializerReady());
                                if (proactiveMat) {
                                    IOLockLock(sink.lock);
                                    __atomic_store_n(&capture[e.index].copyInFlight, true, __ATOMIC_RELEASE);
                                    ++pendingCopies;
                                    IOLockUnlock(sink.lock);
                                    AsyncCopyItem item = {};
                                    item.doneFn = onAsyncCopyDone;
                                    item.doneCtx = this;
                                    item.capIdx = e.index;
                                    item.frameNum = fn;
                                    item.materializeUbwc = true;
                                    item.anchorPa = anchorPa;
                                    if (gAsyncCopyQueue.push(item)) {
                                        __atomic_fetch_add(&qcom_iris_apple_video_ext_stats[1], 1u, __ATOMIC_RELAXED);
                                        asyncHandedOff = true;
                                        okFrame = true;
                                    } else {
                                        IOLockLock(sink.lock);
                                        __atomic_store_n(&capture[e.index].copyInFlight, false, __ATOMIC_RELEASE);
                                        if (pendingCopies > 0u) --pendingCopies;
                                        if (pendingCopies == 0u) IOLockWakeup(sink.lock, &pendingCopies, false);
                                        IOLockUnlock(sink.lock);
                                    }
                                }
                                if (!asyncHandedOff) {
                                    __atomic_fetch_add(&qcom_iris_apple_video_stats[5], 1, __ATOMIC_RELAXED);
                                    okFrame = true;
                                }
                            } else {
                                recordErr(62, int32_t(e.index));
                            }
                            mapRef->release();
                        } else {
                            if (mapRef) mapRef->release();
                            avdTrace("AVD ubwc-miss c=%u fn=%u ios=%u", avdCodec, fn, targetIosid);
                        }
                        if (!okFrame && !doDrc) requeueCaptureSlot(e.index);
                        if (!doDrc) ensureUbwcQueuedBudget();
                    } else if (capMode == CapMode::DirectLinear) {
                        MappedBuf &slot = capture[e.index];
                        SurfaceMapRef *slotMap = slot.pinnedMap;
                        slot.pinnedMap = nullptr;
                        if (slotMap && slot.pinnedIosid == targetIosid) {
                            if (slotMap->pa0) irisVideoClearUbwcByAnchor(slotMap->pa0);
                            slotMap->release();
                            __atomic_fetch_add(&qcom_iris_apple_video_stats[5], 1, __ATOMIC_RELAXED);
                            okFrame = true;
                        } else {
                            // Safety fallback if Iris33 returned an unexpected slot/surface pairing
                            SurfaceView dstView = {};
                            SurfaceMapRef *dstMap = nullptr;
                            if (surfCache && surfCache->lookupMapped(targetIosid, dstView, dstMap, false)) {
                                if (dstMap->pa0) irisVideoClearUbwcByAnchor(dstMap->pa0);
                                CopyJob job = {};
                                MappedBuf srcProxy = slot;
                                if (slotMap) srcProxy.bytes = slotMap->kva;
                                if (srcProxy.bytes) {
                                    buildBounceCopyJob(srcProxy, dstView, dstMap->kva, job,
                                                       frameYOff, frameUVOff, frameHasTileOff);
                                    gCopyPool.execute(job, dstView.format);
                                    __atomic_fetch_add(&qcom_iris_apple_video_stats[6], 1, __ATOMIC_RELAXED);
                                    okFrame = true;
                                }
                                dstMap->release();
                            }
                            if (slotMap) slotMap->release();
                        }
                    } else if (capMode == CapMode::BounceAsync && capture[e.index].bytes) {
                        // BounceAsync mode: decouple CopyPool onto gAsyncCopyQueue so VPU HW overlaps 100%!
                        SurfaceView view = {};
                        SurfaceMapRef *mapRef = nullptr;
                        if (surfCache && surfCache->lookupMapped(targetIosid, view, mapRef, false)) {
                            if (mapRef->pa0) irisVideoClearUbwcByAnchor(mapRef->pa0);
                            CopyJob job = {};
                            buildBounceCopyJob(capture[e.index], view, mapRef->kva, job,
                                               frameYOff, frameUVOff, frameHasTileOff);
                            if (!doDrc && gAsyncCopyQueue.ready) {
                                IOLockLock(sink.lock);
                                capture[e.index].copyInFlight = true;
                                ++pendingCopies;
                                IOLockUnlock(sink.lock);
                                AsyncCopyItem item = {job, view.format, mapRef, onAsyncCopyDone, this, e.index, fn};
                                if (gAsyncCopyQueue.push(item)) {
                                    __atomic_fetch_add(&qcom_iris_apple_video_ext_stats[1], 1u, __ATOMIC_RELAXED);
                                    asyncHandedOff = true;
                                    okFrame = true;
                                } else {
                                    IOLockLock(sink.lock);
                                    capture[e.index].copyInFlight = false;
                                    if (pendingCopies > 0u) --pendingCopies;
                                    if (pendingCopies == 0u) IOLockWakeup(sink.lock, &pendingCopies, false);
                                    IOLockUnlock(sink.lock);
                                }
                            }
                            if (!asyncHandedOff) {
                                gCopyPool.execute(job, view.format);
                                mapRef->release();
                                __atomic_fetch_add(&qcom_iris_apple_video_stats[6], 1, __ATOMIC_RELAXED);
                                okFrame = true;
                            }
                        } else {
                            avdTrace("AVD cap-miss c=%u fn=%u ios=%u", avdCodec, fn, targetIosid);
                        }
                    }
                } else {
                    if (capMode == CapMode::DirectLinear && capture[e.index].pinnedMap) {
                        capture[e.index].pinnedMap->release();
                        capture[e.index].pinnedMap = nullptr;
                    }
                    avdTrace("AVD cap-skip c=%u fn=%u bu=%u fl=0x%x m=%d ios=%u",
                             avdCodec, fn, e.bytesused, e.flags, matched ? 1 : 0, targetIosid);
                }

                if (!asyncHandedOff) {
                    if (!doDrc && capMode == CapMode::BounceAsync) requeueCaptureSlot(e.index);
                    if (fn != 0xffffffffu && matched && onComplete)
                        onComplete(completeCtx, fn, okFrame ? 0 : 0x13c);
                }

                if (doDrc) {
                    drcPending = false;
                    tearDownCapture();
                    (void)startCapture();
                    continue;
                }
            } else if (e.kind == MediaEvtError) {
                IOLog("[qcom-iris-avd] Iris33 MediaEvtError codec=%u %ux%u captureStreaming=%d\n",
                      avdCodec, width, height, captureStreaming ? 1 : 0);
                captureFailed = true;
                recordErr(70, 0);
            }
        }
    }

    static void workerEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "iris-avd-hw");
        static_cast<AvdIrisDec *>(arg)->workerLoop();
        thread_terminate(current_thread());
    }

    void teardown() {
        unregisterDecSession(this);
        if (sink.lock && workerRunning) {
            IOLockLock(sink.lock);
            stopping = true;
            IOLockWakeup(sink.lock, &sink.ring, false);
            while (workerRunning) IOLockSleep(sink.lock, &workerRunning, THREAD_UNINT);
            IOLockUnlock(sink.lock);
            stopping = false;
        }
        if (sink.lock) {
            IOLockLock(sink.lock);
            waitPendingCopiesLocked();
            IOLockUnlock(sink.lock);
        }
        const uint64_t sid = __atomic_load_n(&ubwcSessionId, __ATOMIC_ACQUIRE);
        if (sid) {
            irisVideoDetachUbwcSession(sid, 16u);
        }
        if (sink.active) {
            uint32_t type = TypeOutputMplane;
            if (outputStreaming) (void)ioctl(IocStreamoff, &type, 4, 0);
            type = TypeCaptureMplane;
            if (captureStreaming) (void)ioctl(IocStreamoff, &type, 4, 0);
            for (MappedBuf &m : output) unmapMappedBuf(m);
            for (unsigned i = 0; i < captureCount; ++i) unmapMappedBuf(capture[i]);
            unregisterSink(&sink);
            iris_media_close(sink.device, sink.v4l2);
            sink.active = false;
        }
        while (inTail != inHead) {
            const FrameJob &j = inQueue[inTail++ % 64u];
            IOFree(j.bytes, j.cap);
        }
        if (avcIdrAnnexB) { IOFree(avcIdrAnnexB, avcIdrAnnexBLen); avcIdrAnnexB = nullptr; avcIdrAnnexBLen = 0; }
        if (sink.lock) { IOLockFree(sink.lock); sink.lock = nullptr; }
        outputStreaming = captureStreaming = drcPending = upgradeInProgress = false;
        capMode = CapMode::None;
        captureCount = 0;
    }
};

static void registerDecSession(AvdIrisDec *s) {
    if (!gDecSessLock || !s) return;
    IOLockLock(gDecSessLock);
    for (unsigned i = 0; i < kMaxActiveDecSessions; ++i) {
        if (!gActiveDecSessions[i]) { gActiveDecSessions[i] = s; break; }
    }
    IOLockUnlock(gDecSessLock);
}

static void unregisterDecSession(AvdIrisDec *s) {
    if (!gDecSessLock || !s) return;
    IOLockLock(gDecSessLock);
    for (unsigned i = 0; i < kMaxActiveDecSessions; ++i) {
        if (gActiveDecSessions[i] == s) { gActiveDecSessions[i] = nullptr; break; }
    }
    IOLockUnlock(gDecSessLock);
}

static void onVideoCpuReaderCb(uint64_t sessionId, uint32_t /*iosid*/) {
    if (!gDecSessLock || !sessionId) return;
    IOLockLock(gDecSessLock);
    for (unsigned i = 0; i < kMaxActiveDecSessions; ++i) {
        AvdIrisDec *s = gActiveDecSessions[i];
        if (s && __atomic_load_n(&s->ubwcSessionId, __ATOMIC_ACQUIRE) == sessionId) {
            __atomic_store_n(&s->cpuReaderDetected, true, __ATOMIC_RELEASE);
            break;
        }
    }
    IOLockUnlock(gDecSessLock);
}

// ============================================================================
// Encoder Session State (owned by AppleAVE2UserClient, backed by Qcom Iris33)
// ============================================================================
static constexpr uint32_t kAvePoolCount = 8u;
static constexpr uint32_t kAveBestInputQueue = 8u;
static constexpr uint32_t kAveMinInputQueue = 1u;
static constexpr uint32_t kAveCodedDataBytes = 4u * 1024u * 1024u;
static constexpr uint32_t kAveCodedHeaderBytes = 64u * 1024u;
static constexpr uint32_t kAveFrameInfoStride = 0x11d80u;

inline const uint8_t *findAnnexBStartCode3(const uint8_t *cur, const uint8_t *end) {
    while (cur + 3 <= end) {
        const uint8_t *z = static_cast<const uint8_t *>(memchr(cur, 0, size_t((end - 2) - cur)));
        if (!z) return end;
        if (z[1] == 0u) {
            if (z[2] == 1u) return z;
            if (z + 3 < end && z[2] == 0u && z[3] == 1u) return z;
        }
        cur = z + 1;
    }
    return end;
}

bool copyToTask(task_t task, uint64_t userAddr, const void *src, uint32_t size) {
    if (!task || !userAddr || !src || !size) return false;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(userAddr, size, kIODirectionInOut, task);
    if (!md) return false;
    bool ok = false;
    if (md->prepare(kIODirectionInOut) == kIOReturnSuccess) {
        ok = (md->writeBytes(0, src, size) == size);
        if (ok) md->performOperation(kIOMemoryIncoherentIOFlush, 0, size);
        md->complete(kIODirectionInOut);
    }
    md->release();
    return ok;
}

struct EncSession {
    typedef void (*NotifyFn)(void *ctx, uint32_t err, uint32_t dataType, uint32_t ucIdx);

    task_t task = TASK_NULL;
    SurfaceCache *surfCache = nullptr;
    NotifyFn onNotify = nullptr;
    void *notifyCtx = nullptr;

    uint32_t aveCodec = 1u; // 1 = H.264, 2 = HEVC
    uint32_t width = 0, height = 0;
    uint32_t stride = 0, scanline = 0;
    uint32_t inBufBytes = 0;
    uint32_t bitrate = 0, fps = 30u, gopSize = 30u;
    bool tenBit = false;
    bool encUbwcInput = false;
    bool encZeroCopyLinear = false;
    bool hwStarted = false;
    bool hwFailed = false;
    bool draining = false;
    bool eosReceived = false;
    uint64_t drainWaitStartNs = 0;
    uint64_t drainStartNs = 0;

    SurfaceView ucInfo = {};
    SurfaceMapRef *ucInfoMap = nullptr;
    SurfaceView codedData[kAvePoolCount] = {};
    SurfaceMapRef *codedDataMap[kAvePoolCount] = {};
    SurfaceView codedHeader[kAvePoolCount] = {};
    SurfaceMapRef *codedHeaderMap[kAvePoolCount] = {};
    uint32_t poolCount = 0;
    uint32_t encodedCount = 0;

    MediaSessionSink sink;
    bool outputStreaming = false, captureStreaming = false;
    bool stopping = false, workerRunning = false, copyWorkerRunning = false;
    int copyWake = 0;
    MappedBuf output[kEncOutputBuffers];
    bool outCopying[kEncOutputBuffers] = {};
    MappedBuf capture[kEncCaptureBuffers];
    unsigned outCount = 0;
    unsigned captureCount = 0;
    unsigned outNextVictim = 0;

    struct EncJob {
        uint32_t ucIdx = 0;
        uint32_t dataType = 0;
        uint32_t frameNum = 0;
        uint32_t yuvIosid = 0;
        SurfaceView yuv = {};
        SurfaceMapRef *yuvMap = nullptr;
        bool yuvValid = false;
        bool forceKey = false;
    };
    EncJob jobQueue[64] = {};
    unsigned jobHead = 0, jobTail = 0;

    struct ReadyJob {
        uint32_t dataType = 0;
        uint32_t ucIdx = 0;
        uint32_t frameNum = 0;
        unsigned outIdx = kEncOutputBuffers;
        uint32_t bytesUsed = 0;
        bool forceKey = false;
        bool usedZeroCopy = false;
        bool prepOk = false;
    };
    ReadyJob readyQueue[64] = {};
    unsigned readyHead = 0, readyTail = 0;

    struct InFlight {
        bool used = false;
        uint32_t ucIdx = 0;
        uint32_t frameNum = 0;
    };
    InFlight inFlight[32] = {};

    uint8_t vps[256] = {}, sps[256] = {}, pps[256] = {};
    uint32_t vpsSize = 0, spsSize = 0, ppsSize = 0;

    int ioctl(uint32_t code, void *payload, uint32_t out, uint32_t in) {
        return iris_media_ioctl(sink.device, sink.v4l2, code, payload, out, in);
    }

    bool isHevc() const { return aveCodec == 2u; }

    bool startWorker(task_t t, SurfaceCache *sc, uint32_t codec, const SurfaceView &uc,
                     SurfaceMapRef *ucMap, uint32_t br, uint32_t fr, NotifyFn cb, void *ctx) {
        task = t;
        surfCache = sc;
        aveCodec = (codec == 2u) ? 2u : 1u;
        ucInfo = uc;
        ucInfoMap = ucMap;
        if (ucInfoMap) ucInfoMap->retain();
        bitrate = br;
        if (fr >= (1u << 16) && fr <= (240u << 16) && (fr & 0xffffu) == 0u) fr >>= 16;
        fps = (fr >= 1u && fr <= 240u) ? fr : 30u;
        onNotify = cb;
        notifyCtx = ctx;
        sink.lock = IOLockAlloc();
        if (!sink.lock) {
            if (ucInfoMap) { ucInfoMap->release(); ucInfoMap = nullptr; }
            return false;
        }
        stopping = false;
        workerRunning = true;
        copyWorkerRunning = true;
        thread_t th = nullptr;
        if (kernel_thread_start_priority(workerEntry, this, CopyPool::kWorkerPri, &th) != KERN_SUCCESS) {
            workerRunning = false;
            copyWorkerRunning = false;
            IOLockFree(sink.lock);
            sink.lock = nullptr;
            if (ucInfoMap) { ucInfoMap->release(); ucInfoMap = nullptr; }
            return false;
        }
        thread_deallocate(th);
        thread_t cth = nullptr;
        if (kernel_thread_start_priority(copyWorkerEntry, this, CopyPool::kWorkerPri, &cth) != KERN_SUCCESS) {
            IOLockLock(sink.lock);
            copyWorkerRunning = false;
            stopping = true;
            IOLockWakeup(sink.lock, &sink.ring, false);
            while (workerRunning) IOLockSleep(sink.lock, &workerRunning, THREAD_UNINT);
            IOLockUnlock(sink.lock);
            IOLockFree(sink.lock);
            sink.lock = nullptr;
            if (ucInfoMap) { ucInfoMap->release(); ucInfoMap = nullptr; }
            return false;
        }
        thread_deallocate(cth);
        return true;
    }

    bool allocPools() {
        if (!surfCache) return false;
        for (uint32_t i = 0; i < kAvePoolCount; ++i) {
            if (!surfCache->createGlobal(kAveCodedDataBytes, codedData[i]) ||
                !surfCache->createGlobal(kAveCodedHeaderBytes, codedHeader[i])) {
                releasePools();
                return false;
            }
            SurfaceView dummy = {};
            (void)surfCache->lookupAnyMapped(codedData[i].id, dummy, codedDataMap[i]);
            (void)surfCache->lookupAnyMapped(codedHeader[i].id, dummy, codedHeaderMap[i]);
            if (codedHeaderMap[i] && codedHeaderMap[i]->kva) {
                memset(codedHeaderMap[i]->kva, 0, kAveCodedHeaderBytes);
            }
            poolCount = i + 1u;
        }
        return true;
    }

    void releasePools() {
        for (uint32_t i = 0; i < poolCount; ++i) {
            if (codedDataMap[i]) { codedDataMap[i]->release(); codedDataMap[i] = nullptr; }
            if (codedHeaderMap[i]) { codedHeaderMap[i]->release(); codedHeaderMap[i] = nullptr; }
            if (surfCache) {
                if (codedData[i].id) surfCache->releaseId(codedData[i].id);
                if (codedHeader[i].id) surfCache->releaseId(codedHeader[i].id);
            }
            codedData[i] = {};
            codedHeader[i] = {};
        }
        poolCount = 0;
        if (ucInfoMap) { ucInfoMap->release(); ucInfoMap = nullptr; }
    }

    bool enqueueJob(const EncJob &job) {
        if (!sink.lock || !workerRunning || !copyWorkerRunning) return false;
        IOLockLock(sink.lock);
        if (stopping || jobHead - jobTail >= 64u) {
            IOLockUnlock(sink.lock);
            return false;
        }
        jobQueue[jobHead++ % 64u] = job;
        IOLockWakeup(sink.lock, &copyWake, false);
        IOLockUnlock(sink.lock);
        return true;
    }

    void requeueCaptureSlot(unsigned i) {
        V4l2Buffer b = {};
        b.index = i; b.type = TypeCaptureMplane;
        const int r = queueMappedBuf(sink.device, sink.v4l2, b, capture[i]);
        if (r) recordErr(94, r, true);
        else capture[i].queued = true;
    }

    bool surfaceMatchesEncLinear(const SurfaceView &yuv) const {
        if (yuv.planes != 2u || yuv.plane[0].offset != 0ULL) return false;
        const bool fmtOk = tenBit
            ? (yuv.format == cc("x420") || yuv.format == cc("xf20"))
            : (yuv.format == cc("420v") || yuv.format == cc("420f"));
        if (!fmtOk) return false;
        if (yuv.plane[0].bytesPerRow != stride || yuv.plane[1].bytesPerRow != stride) return false;
        if (yuv.plane[1].offset != uint64_t(stride) * uint64_t(scanline)) return false;
        return yuv.size >= inBufBytes;
    }

    bool ensureHwStarted(const SurfaceView &firstYuv, const SurfaceMapRef *firstMap) {
        if (hwStarted) return true;
        if (hwFailed) return false;
        const uint32_t w = uint32_t(firstYuv.plane[0].width);
        const uint32_t h = uint32_t(firstYuv.plane[0].height);
        const bool is10 = (firstYuv.format == cc("x420") || firstYuv.format == cc("xf20") ||
                           firstYuv.format == cc("p420") || firstYuv.format == cc("pf20"));
        width = (w + 1u) & ~1u;
        height = (h + 1u) & ~1u;
        if (width < 128u) width = 128u;
        if (height < 128u) height = 128u;
        tenBit = is10 && isHevc();

        const unsigned dev = findEncoderDevice();
        if (dev == ~0u) { recordErr(90, -1, true); hwFailed = true; return false; }
        uint32_t handle = 0;
        int r = iris_media_open(dev, &handle);
        if (r) { recordErr(90, r, true); hwFailed = true; return false; }
        sink.device = dev;
        sink.v4l2 = handle;
        sink.active = true;
        registerSink(&sink);

        uint32_t sub[8] = {EventEos, 0, 0, 0, 0, 0, 0, 0};
        (void)ioctl(IocSubscribeEvent, sub, sizeof sub, 0);

        V4l2Format f = {};
        f.type = TypeCaptureMplane;
        f.width = width;
        f.height = height;
        f.pixelformat = isHevc() ? cc("CVEH") : cc("462H");
        f.num_planes = 1;
        const uint32_t capWant = (uint64_t(width) * height > 2097152ULL) ? kAveCodedDataBytes : (width * height / 2u + 262144u);
        f.planes[0].sizeimage = capWant;
        r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
        if (r) { recordErr(91, r, true); hwFailed = true; return false; }

        // Check if input IOSurface carries a live Video UBWC companion (zero-copy transcode!)
        QcomIrisVideoUbwcInfo uInfo = {};
        const bool haveUbwc = (firstMap && firstMap->pa0 && irisVideoQueryUbwc(firstMap->pa0, &uInfo));
        const bool ubwcMatch = haveUbwc &&
            ((uInfo.format == kQcomIrisVideoUbwcTp10 && isHevc()) ||
             (uInfo.format == kQcomIrisVideoUbwcNv12 && !tenBit)) &&
            uInfo.width == width && uInfo.height == height;

        encUbwcInput = false;
        encZeroCopyLinear = false;

        if (ubwcMatch) {
            if (uInfo.format == kQcomIrisVideoUbwcTp10) tenBit = true;
            V4l2Format uf = {};
            uf.type = TypeOutputMplane;
            uf.width = width;
            uf.height = height;
            uf.pixelformat = (uInfo.format == kQcomIrisVideoUbwcTp10) ? FourccQc10c : FourccQc08c;
            uf.num_planes = 1;
            uf.planes[0].sizeimage = uInfo.totalBytes;
            if (ioctl(IocSFmt, &uf, sizeof uf, sizeof uf) == 0 &&
                uf.pixelformat == ((uInfo.format == kQcomIrisVideoUbwcTp10) ? FourccQc10c : FourccQc08c)) {
                stride = uf.planes[0].bytesperline ? uf.planes[0].bytesperline : uInfo.yStride;
                scanline = uf.height >= height ? uf.height : height;
                inBufBytes = uf.planes[0].sizeimage ? uf.planes[0].sizeimage : uInfo.totalBytes;
                encUbwcInput = true;
                irisVideoNoteHwConsumer(firstMap->pa0);
            }
        }

        if (!encUbwcInput) {
            // Try custom aligned linear stride/scanline matching client IOSurface for true zero-copy encode!
            uint32_t reqStride = tenBit ? alignUpU32Local(width * 2u, 256u) : alignUpU32Local(width, 128u);
            uint32_t reqScan = alignUpU32Local(height, 32u);
            const bool linFmt = tenBit
                ? (firstYuv.format == cc("x420") || firstYuv.format == cc("xf20"))
                : (firstYuv.format == cc("420v") || firstYuv.format == cc("420f"));
            const uint32_t sAlign = tenBit ? 256u : 128u;
            if (linFmt && firstYuv.planes == 2u && firstYuv.plane[0].offset == 0ULL &&
                firstYuv.plane[0].bytesPerRow == firstYuv.plane[1].bytesPerRow &&
                firstYuv.plane[0].bytesPerRow >= reqStride &&
                (firstYuv.plane[0].bytesPerRow % sAlign) == 0ULL &&
                firstYuv.plane[1].offset > 0ULL &&
                (firstYuv.plane[1].offset % firstYuv.plane[0].bytesPerRow) == 0ULL) {
                const uint32_t candScan = uint32_t(firstYuv.plane[1].offset / firstYuv.plane[0].bytesPerRow);
                if (candScan >= reqScan && (candScan % 32u) == 0u) {
                    reqStride = uint32_t(firstYuv.plane[0].bytesPerRow);
                    reqScan = candScan;
                }
            }

            f = {};
            f.type = TypeOutputMplane;
            f.width = width;
            f.height = reqScan;
            f.pixelformat = tenBit ? FourccP010 : FourccNv12;
            f.num_planes = 1;
            f.planes[0].bytesperline = reqStride;
            f.planes[0].sizeimage = reqStride * reqScan * 3u / 2u;
            r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
            if (r) { recordErr(92, r, true); hwFailed = true; return false; }
            stride = f.planes[0].bytesperline ? f.planes[0].bytesperline : reqStride;
            scanline = f.height >= height ? f.height : reqScan;
            inBufBytes = f.planes[0].sizeimage ? f.planes[0].sizeimage : (stride * scanline * 3u / 2u);
            encZeroCopyLinear = surfaceMatchesEncLinear(firstYuv);
        }

        auto setCtrl = [&](uint32_t id, uint32_t val) {
            uint32_t ctrl[2] = {id, val};
            (void)ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl);
        };
        const uint64_t pixels = uint64_t(width) * uint64_t(height);
        const uint32_t defaultBr = (pixels >= 3840ULL * 2160ULL) ? (tenBit ? 40000000u : 35000000u)
                                 : (pixels >= 1920ULL * 1080ULL) ? 12000000u
                                 : (uint32_t(pixels * 4ULL) > 2000000u ? uint32_t(pixels * 4ULL) : 2000000u);
        const uint32_t targetBr = (bitrate >= 100000u && bitrate <= 160000000u) ? bitrate : defaultBr;
        const uint32_t peakBr = (targetBr <= 106000000u) ? (targetBr + targetBr / 2u) : 160000000u;

        setCtrl(CidSessionPriority, 0u);
        setCtrl(CidEncFrameRate, fps);
        setCtrl(CidEncBitrateMode, 0u); // VBR
        setCtrl(CidEncBitrate, targetBr);
        setCtrl(CidEncBitratePeak, peakBr);
        setCtrl(CidEncGopSize, gopSize > 1u ? gopSize - 1u : 29u);
        if (isHevc()) {
            setCtrl(CidEncHevcProfile, tenBit ? 2u : 0u); // Main10 or Main
            setCtrl(CidEncHevcTier, (pixels >= 3840ULL * 2160ULL) ? 1u : 0u);
        } else {
            setCtrl(CidEncH264Profile, 4u); // High
            setCtrl(CidEncEntropyMode, 1u); // CABAC
        }
        setCtrl(CidEncRealTime, 1u);
        const bool fullRange = (firstYuv.format == cc("420f") || firstYuv.format == cc("xf20") || firstYuv.format == cc("pf20"));
        const uint32_t cPrim = tenBit ? 9u : 1u;  // BT.2020 or BT.709
        const uint32_t cXfer = tenBit ? 16u : 1u; // PQ or BT.709
        const uint32_t cMat  = tenBit ? 9u : 1u;  // BT.2020 or BT.709
        setCtrl(CidEncColorInfo, (uint32_t(fullRange ? 1u : 0u) << 24) | (cPrim << 16) | (cXfer << 8) | cMat);

        const bool is4KEnc = (pixels > 2097152ULL);
        const unsigned wantOut = is4KEnc ? 8u : kEncOutputBuffers;
        const unsigned wantCap = is4KEnc ? 10u : kEncCaptureBuffers;
        uint32_t reqOut[5] = {wantOut, TypeOutputMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, reqOut, sizeof reqOut, sizeof reqOut);
        if (r || reqOut[0] < 4u) { recordErr(93, r, true); hwFailed = true; return false; }
        outCount = reqOut[0] < kEncOutputBuffers ? reqOut[0] : kEncOutputBuffers;
        // For zero-copy input modes, allocate bounce buffers lazily only if a frame needs conversion!
        if (!encZeroCopyLinear && !encUbwcInput) {
            for (unsigned i = 0; i < outCount; ++i) {
                if (!mapUserptrBuf(sink.device, sink.v4l2, TypeOutputMplane, i, output[i])) {
                    recordErr(93, -2, true); hwFailed = true; return false;
                }
            }
        }

        uint32_t reqCap[5] = {wantCap, TypeCaptureMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, reqCap, sizeof reqCap, sizeof reqCap);
        if (r || !reqCap[0]) { recordErr(94, r, true); hwFailed = true; return false; }
        captureCount = reqCap[0] < kEncCaptureBuffers ? reqCap[0] : kEncCaptureBuffers;
        for (unsigned i = 0; i < captureCount; ++i) {
            if (!mapUserptrBuf(sink.device, sink.v4l2, TypeCaptureMplane, i, capture[i])) {
                recordErr(94, -2, true); hwFailed = true; return false;
            }
            requeueCaptureSlot(i);
        }

        uint32_t type = TypeOutputMplane;
        r = ioctl(IocStreamon, &type, 4, 0);
        if (r) { recordErr(95, r, true); hwFailed = true; return false; }
        outputStreaming = true;
        type = TypeCaptureMplane;
        r = ioctl(IocStreamon, &type, 4, 0);
        if (r) { recordErr(96, r, true); hwFailed = true; return false; }
        captureStreaming = true;
        hwStarted = true;
        IOLog("[pad-ave] Iris33 encoder started %s %ux%u stride=%u scan=%u br=%u fps=%u%s mode=%s slots=%u/%u coh=%d\n",
              isHevc() ? "HEVC" : "H264", width, height, stride, scanline, targetBr, fps,
              tenBit ? " 10bit" : "",
              encUbwcInput ? "ZC-UBWC" : (encZeroCopyLinear ? "ZC-LIN" : "COPY"),
              outCount, captureCount, irisCoherent() ? 1 : 0);
        return true;
    }

    bool copyYuvToOutput(const SurfaceView &yuv, const SurfaceMapRef *srcMap, MappedBuf &out) {
        const uint32_t need = inBufBytes ? inBufBytes : (stride * scanline * 3u / 2u);
        if (!out.buffer || !out.bytes || need > out.length || !srcMap || !srcMap->kva) return false;
        const uint8_t *src = srcMap->kva;
        const bool srcBgra = (yuv.format == cc("BGRA"));
        const bool srcP010 = (yuv.format == cc("x420") || yuv.format == cc("xf20"));
        const bool srcP420 = (yuv.format == cc("p420") || yuv.format == cc("pf20"));
        const uint32_t copyH = height < yuv.plane[0].height ? height : uint32_t(yuv.plane[0].height);
        const uint32_t copyCh = srcBgra ? (copyH / 2u)
            : ((height / 2u) < yuv.plane[1].height ? (height / 2u) : uint32_t(yuv.plane[1].height));

        CopyJob job = {};
        job.luma = src + yuv.plane[0].offset;
        job.chroma = srcBgra ? nullptr : (src + yuv.plane[1].offset);
        job.dstY = out.bytes;
        job.dstUV = out.bytes + uint64_t(stride) * scanline;
        job.w = width;
        job.h = copyH;
        job.cRows = copyCh;
        job.captureStride = uint32_t(yuv.plane[0].bytesPerRow);
        job.srcBpr1 = srcBgra ? 0u : uint32_t(yuv.plane[1].bytesPerRow);
        job.dstBpr0 = stride;
        job.dstBpr1 = stride;
        job.srcCoherent = true;
        job.skipDstCvac = irisCoherent();

        if (srcBgra) {
            job.mode = CopyJob::EncBgraToNv12;
        } else if (srcP420) {
            job.mode = tenBit ? CopyJob::EncUnpackP420ToP010 : CopyJob::EncUnpackP420ToNv12;
        } else {
            job.mode = CopyJob::DecCopy;
            job.p010 = srcP010;
            job.wide = tenBit;
            job.packed10 = false;
            job.fastMemcpy = (srcP010 == tenBit &&
                              yuv.plane[0].bytesPerRow == stride &&
                              yuv.plane[1].bytesPerRow == stride);
        }
        gCopyPool.execute(job, yuv.format);
        return true;
    }

    bool writeCodedToPoolDirect(uint32_t bufIdx, uint32_t ucIdx, bool isKey,
                                const uint8_t *const *nalPtrs, const uint32_t *nalLens,
                                uint32_t sliceCount, uint32_t &outTotalBytes) {
        const bool hevc = isHevc();
        static const uint8_t kSc4[4] = {0, 0, 0, 1};
        uint32_t sliceOffs[32] = {}, sliceSizes[32] = {};
        uint32_t vclOff = 0;
        bool okData = false;

        if (codedDataMap[bufIdx] && codedDataMap[bufIdx]->kva) {
            uint8_t *dst = codedDataMap[bufIdx]->kva;
            const uint64_t dstCap = codedDataMap[bufIdx]->size < kAveCodedDataBytes
                ? codedDataMap[bufIdx]->size : uint64_t(kAveCodedDataBytes);
            for (uint32_t i = 0; i < sliceCount; ++i) {
                const uint32_t sz4 = 4u + nalLens[i];
                if (uint64_t(vclOff) + sz4 > dstCap) break;
                memcpy(dst + vclOff, kSc4, 4u);
                memcpy(dst + vclOff + 4u, nalPtrs[i], nalLens[i]);
                sliceOffs[i] = vclOff;
                sliceSizes[i] = sz4;
                vclOff += sz4;
            }
            okData = (vclOff > 0u);
        } else {
            uint32_t need = 0;
            for (uint32_t i = 0; i < sliceCount; ++i) need += 4u + nalLens[i];
            if (need > 0u && need <= kAveCodedDataBytes) {
                uint8_t *tmp = static_cast<uint8_t *>(IOMalloc(need));
                if (tmp) {
                    for (uint32_t i = 0; i < sliceCount; ++i) {
                        const uint32_t sz4 = 4u + nalLens[i];
                        memcpy(tmp + vclOff, kSc4, 4u);
                        memcpy(tmp + vclOff + 4u, nalPtrs[i], nalLens[i]);
                        sliceOffs[i] = vclOff;
                        sliceSizes[i] = sz4;
                        vclOff += sz4;
                    }
                    okData = copyToTask(task, codedData[bufIdx].base, tmp, vclOff);
                    IOFree(tmp, need);
                }
            }
        }
        outTotalBytes = vclOff;

        bool okHdr = false;
        if (codedHeaderMap[bufIdx] && codedHeaderMap[bufIdx]->kva && codedHeaderMap[bufIdx]->size >= kAveCodedHeaderBytes) {
            uint8_t *h = codedHeaderMap[bufIdx]->kva;
            memcpy(h + 0x118u, &sliceCount, 4);
            for (uint32_t i = 0; i < sliceCount; ++i) {
                const uint32_t eOff = 0x11cu + i * 16u;
                const uint32_t z = 0u;
                memcpy(h + eOff + 0u, &sliceOffs[i], 4);
                memcpy(h + eOff + 4u, &sliceSizes[i], 4);
                memcpy(h + eOff + 8u, &z, 4);
                memcpy(h + eOff + 12u, &z, 4);
            }
            uint32_t psCount = 0;
            if (isKey || encodedCount == 1u) {
                uint32_t psOff = 0;
                auto addPs = [&](uint32_t eType, const uint8_t *nalBytes, uint32_t nalSz) {
                    if (!nalSz || 0xb2fcu + psOff + 4u + nalSz > kAveCodedHeaderBytes || psCount >= 8u) return;
                    const uint32_t sz4 = 4u + nalSz;
                    const uint32_t eOff = 0xb1acu + psCount * 16u;
                    const uint32_t layer0 = 0u;
                    memcpy(h + eOff + 0u, &eType, 4);
                    memcpy(h + eOff + 4u, &layer0, 4);
                    memcpy(h + eOff + 8u, &psOff, 4);
                    memcpy(h + eOff + 12u, &sz4, 4);
                    memcpy(h + 0xb2fcu + psOff, kSc4, 4);
                    memcpy(h + 0xb2fcu + psOff + 4u, nalBytes, nalSz);
                    psOff += sz4;
                    ++psCount;
                };
                if (hevc && vpsSize) addPs(1u, vps, vpsSize);
                if (spsSize) addPs(2u, sps, spsSize);
                if (ppsSize) addPs(3u, pps, ppsSize);
            }
            memcpy(h + 0xb1a8u, &psCount, 4);
            okHdr = true;
        } else {
            uint8_t *hdrBuf = static_cast<uint8_t *>(IOMallocZero(kAveCodedHeaderBytes));
            if (hdrBuf) {
                memcpy(hdrBuf + 0x118u, &sliceCount, 4);
                for (uint32_t i = 0; i < sliceCount; ++i) {
                    const uint32_t eOff = 0x11cu + i * 16u;
                    memcpy(hdrBuf + eOff + 0u, &sliceOffs[i], 4);
                    memcpy(hdrBuf + eOff + 4u, &sliceSizes[i], 4);
                }
                if (isKey || encodedCount == 1u) {
                    uint32_t psCount = 0, psOff = 0;
                    auto addPs = [&](uint32_t eType, const uint8_t *nalBytes, uint32_t nalSz) {
                        if (!nalSz || 0xb2fcu + psOff + 4u + nalSz > kAveCodedHeaderBytes || psCount >= 8u) return;
                        const uint32_t sz4 = 4u + nalSz;
                        const uint32_t eOff = 0xb1acu + psCount * 16u;
                        const uint32_t layer0 = 0u;
                        memcpy(hdrBuf + eOff + 0u, &eType, 4);
                        memcpy(hdrBuf + eOff + 4u, &layer0, 4);
                        memcpy(hdrBuf + eOff + 8u, &psOff, 4);
                        memcpy(hdrBuf + eOff + 12u, &sz4, 4);
                        memcpy(hdrBuf + 0xb2fcu + psOff, kSc4, 4);
                        memcpy(hdrBuf + 0xb2fcu + psOff + 4u, nalBytes, nalSz);
                        psOff += sz4;
                        ++psCount;
                    };
                    if (hevc && vpsSize) addPs(1u, vps, vpsSize);
                    if (spsSize) addPs(2u, sps, spsSize);
                    if (ppsSize) addPs(3u, pps, ppsSize);
                    memcpy(hdrBuf + 0xb1a8u, &psCount, 4);
                }
                okHdr = copyToTask(task, codedHeader[bufIdx].base, hdrBuf, kAveCodedHeaderBytes);
                IOFree(hdrBuf, kAveCodedHeaderBytes);
            }
        }

        const uint64_t slotOff = uint64_t(ucIdx) * kAveFrameInfoStride;
        const uint32_t fType = isKey ? 3u : 2u; // 3 = IDR/I sync sample, 2 = P frame
        bool okSlot = false;
        if (ucInfoMap && ucInfoMap->kva && slotOff + 0x1000u <= ucInfoMap->size) {
            memcpy(ucInfoMap->kva + slotOff + 0xcb4u, &bufIdx, 4u);
            memcpy(ucInfoMap->kva + slotOff + 0x998u, &fType, 4u);
            okSlot = true;
        } else if (slotOff + 0x1000u <= ucInfo.size) {
            okSlot = copyToTask(task, ucInfo.base + slotOff + 0xcb4u, &bufIdx, 4u) &&
                     copyToTask(task, ucInfo.base + slotOff + 0x998u, &fType, 4u);
        }
        __asm__ volatile("dsb ish" ::: "memory");
        return okData && okHdr && okSlot;
    }

    void handleCodedCapture(unsigned capIdx, uint32_t bytesused, uint32_t flags, int64_t secTag) {
        const uint32_t ucIdx = uint32_t(secTag);
        if ((flags & BufFlagError) != 0u) {
            bool matched = false;
            IOLockLock(sink.lock);
            for (InFlight &f : inFlight) {
                if (f.used && f.ucIdx == ucIdx) { f.used = false; matched = true; break; }
            }
            if (drainWaitStartNs) drainWaitStartNs = nowNs();
            IOLockUnlock(sink.lock);
            recordErr(99, int32_t(ucIdx), true);
            if (matched && onNotify) onNotify(notifyCtx, 1u, 7u, ucIdx);
            return;
        }
        if (!bytesused) return;
        if (capture[capIdx].buffer && !irisCoherent())
            capture[capIdx].buffer->performOperation(kIOMemoryIncoherentIOFlush, 0, bytesused);
        const uint8_t *p = capture[capIdx].bytes;
        const uint8_t *end = p + bytesused;

        const uint8_t *nalPtrs[32] = {};
        uint32_t nalLens[32] = {};
        uint32_t sliceCount = 0;
        uint32_t totalEst = 0;
        bool hasPicture = false;
        bool isKey = (flags & BufFlagKeyframe) != 0;
        const bool hevc = isHevc();

        while (p < end) {
            const uint8_t *start = findAnnexBStartCode3(p, end);
            if (start + 3 > end) break;
            const uint8_t *nal = (start[2] == 1u) ? (start + 3) : (start + 4);
            if (nal >= end) break;
            const uint8_t *next = findAnnexBStartCode3(nal, end);
            const uint32_t n = uint32_t(next - nal);
            p = next;
            if (!n) continue;

            const uint32_t type = hevc ? ((nal[0] >> 1) & 0x3fu) : (nal[0] & 0x1fu);
            if (hevc && type == 32u) {
                if (n <= sizeof vps) { memcpy(vps, nal, n); vpsSize = n; }
                continue;
            }
            if (hevc ? (type == 33u) : (type == 7u)) {
                if (n <= sizeof sps) { memcpy(sps, nal, n); spsSize = n; }
                continue;
            }
            if (hevc ? (type == 34u) : (type == 8u)) {
                if (n <= sizeof pps) { memcpy(pps, nal, n); ppsSize = n; }
                continue;
            }
            if (hevc ? (type == 35u) : (type == 9u)) continue; // AUD

            const bool vcl = hevc ? (type < 32u) : (type >= 1u && type <= 5u);
            if (!vcl) continue;
            hasPicture = true;
            if (hevc ? (type >= 16u && type <= 21u) : (type == 5u)) isKey = true;

            if (sliceCount < 32u && totalEst + 4u + n <= kAveCodedDataBytes) {
                nalPtrs[sliceCount] = nal;
                nalLens[sliceCount] = n;
                totalEst += 4u + n;
                ++sliceCount;
            }
        }

        // Standalone parameter-set packet (no VCL slices): keep cached VPS/SPS/PPS, do NOT consume inFlight!
        if (!hasPicture || sliceCount == 0u) return;

        bool matched = false;
        IOLockLock(sink.lock);
        for (InFlight &f : inFlight) {
            if (f.used && f.ucIdx == ucIdx) { f.used = false; matched = true; break; }
        }
        if (drainWaitStartNs) drainWaitStartNs = nowNs();
        IOLockUnlock(sink.lock);

        if (matched && poolCount > 0u) {
            const uint32_t bufIdx = (encodedCount++) % poolCount;
            uint32_t vclOff = 0;
            const bool okWrite = writeCodedToPoolDirect(bufIdx, ucIdx, isKey, nalPtrs, nalLens, sliceCount, vclOff);
            if (okWrite) {
                __atomic_fetch_add(&qcom_iris_apple_video_stats[11], 1, __ATOMIC_RELAXED);
            } else {
                recordErr(98, 0, true);
            }
            if (encodedCount <= 4u || !okWrite) {
                IOLog("[pad-ave] frame#%u idx=%u buf=%u key=%d slices=%u bytes=%u ps=(%u,%u,%u) ok=%d\n",
                      encodedCount, ucIdx, bufIdx, isKey ? 1 : 0, sliceCount, vclOff,
                      vpsSize, spsSize, ppsSize, okWrite ? 1 : 0);
            }
            if (onNotify) onNotify(notifyCtx, okWrite ? 0u : 1u, 7u, ucIdx);
        }
    }

    unsigned pickOutSlotLocked(uint32_t iosid) {
        if (iosid) {
            for (unsigned i = 0; i < outCount; ++i) {
                if (!output[i].queued && !outCopying[i] && output[i].pinnedIosid == iosid) return i;
            }
        }
        for (unsigned k = 0; k < outCount; ++k) {
            const unsigned i = (outNextVictim + k) % outCount;
            if (!output[i].queued && !outCopying[i]) {
                outNextVictim = (i + 1u) % outCount;
                return i;
            }
        }
        return outCount;
    }

    // Decoupled pre-copy / surface-prep worker: runs copyYuvToOutput() (6-thread NEON CopyPool)
    // completely off workerLoop() so YUV copy overlaps 100% with Iris33 HW STAGE_2 encode!
    void copyWorkerLoop() {
        for (;;) {
            IOLockLock(sink.lock);
            for (;;) {
                if (stopping) {
                    copyWorkerRunning = false;
                    IOLockWakeup(sink.lock, &copyWorkerRunning, false);
                    IOLockUnlock(sink.lock);
                    return;
                }
                if (jobHead != jobTail && (readyHead - readyTail) < 64u) {
                    const EncJob &peek = jobQueue[jobTail % 64u];
                    if (peek.dataType != 7u) break;
                    if (!hwStarted && !hwFailed && peek.yuvValid) break;
                    if (!hwStarted || !peek.yuvValid) break;
                    if (pickOutSlotLocked(peek.yuvIosid) < outCount) break;
                }
                IOLockSleep(sink.lock, &copyWake, THREAD_UNINT);
            }

            const EncJob &peek = jobQueue[jobTail % 64u];
            if (peek.dataType != 7u) {
                const EncJob passJob = jobQueue[jobTail++ % 64u];
                ReadyJob rj = {};
                rj.dataType = passJob.dataType;
                rj.ucIdx = passJob.ucIdx;
                rj.frameNum = passJob.frameNum;
                readyQueue[readyHead++ % 64u] = rj;
                IOLockWakeup(sink.lock, &sink.ring, false);
                IOLockUnlock(sink.lock);
                if (passJob.yuvMap) passJob.yuvMap->release();
                continue;
            }

            if (!hwStarted && !hwFailed && peek.yuvValid) {
                const EncJob firstJob = peek;
                IOLockUnlock(sink.lock);
                (void)ensureHwStarted(firstJob.yuv, firstJob.yuvMap);
                continue;
            }

            if (!hwStarted || !peek.yuvValid) {
                const EncJob badJob = jobQueue[jobTail++ % 64u];
                ReadyJob rj = {};
                rj.dataType = 7u;
                rj.ucIdx = badJob.ucIdx;
                rj.frameNum = badJob.frameNum;
                rj.prepOk = false;
                readyQueue[readyHead++ % 64u] = rj;
                IOLockWakeup(sink.lock, &sink.ring, false);
                IOLockUnlock(sink.lock);
                if (badJob.yuvMap) badJob.yuvMap->release();
                continue;
            }

            const unsigned outIdx = pickOutSlotLocked(peek.yuvIosid);
            if (outIdx >= outCount) {
                IOLockUnlock(sink.lock);
                continue;
            }
            const EncJob job = jobQueue[jobTail++ % 64u];
            outCopying[outIdx] = true;
            IOLockUnlock(sink.lock);

            MappedBuf &slot = output[outIdx];
            bool prepOk = false;
            bool usedZeroCopy = false;
            uint32_t bytesUsed = inBufBytes ? inBufBytes : (stride * scanline * 3u / 2u);

            if (encUbwcInput && job.yuvMap && job.yuvMap->pa0) {
                IOMemoryDescriptor *compDesc = nullptr;
                QcomIrisVideoUbwcInfo uInfo = {};
                if (irisVideoRetainUbwc(job.yuvMap->pa0, &compDesc, &uInfo) && compDesc) {
                    irisVideoNoteHwConsumer(job.yuvMap->pa0);
                    if (slot.extComp) { slot.extComp->complete(); slot.extComp->release(); slot.extComp = nullptr; }
                    if (slot.pinnedMap) { slot.pinnedMap->release(); slot.pinnedMap = nullptr; }
                    slot.extComp = compDesc;
                    slot.pinnedIosid = job.yuvIosid;
                    slot.bytes = nullptr;
                    slot.length = uInfo.totalBytes;
                    bytesUsed = uInfo.totalBytes;
                    prepOk = true;
                    usedZeroCopy = true;
                    __atomic_fetch_add(&qcom_iris_apple_video_ext_stats[3], 1u, __ATOMIC_RELAXED);
                }
            } else if (encZeroCopyLinear && job.yuvMap && surfaceMatchesEncLinear(job.yuv)) {
                if (job.yuvMap->pa0 && irisVideoQueryUbwc(job.yuvMap->pa0, nullptr)) {
                    (void)irisVideoMaterializeByAnchor(job.yuvMap->pa0);
                }
                if (slot.extComp) { slot.extComp->complete(); slot.extComp->release(); slot.extComp = nullptr; }
                if (slot.pinnedMap) { slot.pinnedMap->release(); slot.pinnedMap = nullptr; }
                slot.pinnedMap = job.yuvMap;
                slot.pinnedMap->retain();
                slot.pinnedIosid = job.yuvIosid;
                slot.bytes = job.yuvMap->kva;
                slot.length = bytesUsed;
                prepOk = true;
                usedZeroCopy = true;
            } else if (!encUbwcInput) {
                if (job.yuvMap && job.yuvMap->pa0 && irisVideoQueryUbwc(job.yuvMap->pa0, nullptr)) {
                    (void)irisVideoMaterializeByAnchor(job.yuvMap->pa0);
                }
                if (slot.extComp) { slot.extComp->complete(); slot.extComp->release(); slot.extComp = nullptr; }
                if (slot.pinnedMap) { slot.pinnedMap->release(); slot.pinnedMap = nullptr; }
                if (!slot.buffer) {
                    (void)mapUserptrBuf(sink.device, sink.v4l2, TypeOutputMplane, outIdx, slot);
                }
                prepOk = copyYuvToOutput(job.yuv, job.yuvMap, slot);
                if (prepOk) __atomic_fetch_add(&qcom_iris_apple_video_ext_stats[2], 1u, __ATOMIC_RELAXED);
            }

            if (job.yuvMap) job.yuvMap->release();

            IOLockLock(sink.lock);
            outCopying[outIdx] = false;
            if (prepOk) {
                slot.queued = true;
            } else {
                if (slot.pinnedMap) { slot.pinnedMap->release(); slot.pinnedMap = nullptr; }
                if (slot.extComp) { slot.extComp->complete(); slot.extComp->release(); slot.extComp = nullptr; }
            }
            ReadyJob rj = {};
            rj.dataType = 7u;
            rj.ucIdx = job.ucIdx;
            rj.frameNum = job.frameNum;
            rj.outIdx = outIdx;
            rj.bytesUsed = bytesUsed;
            rj.forceKey = job.forceKey;
            rj.usedZeroCopy = usedZeroCopy;
            rj.prepOk = prepOk;
            readyQueue[readyHead++ % 64u] = rj;
            IOLockWakeup(sink.lock, &sink.ring, false);
            IOLockUnlock(sink.lock);
        }
    }

    static void copyWorkerEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "iris-ave-cp");
        static_cast<EncSession *>(arg)->copyWorkerLoop();
        thread_terminate(current_thread());
    }

    void workerLoop() {
        for (;;) {
            IOLockLock(sink.lock);
            for (;;) {
                if (stopping || sink.head != sink.tail) break;
                if (readyHead != readyTail) {
                    const ReadyJob &peek = readyQueue[readyTail % 64u];
                    if (peek.dataType == 6u || peek.dataType == 8u) {
                        bool anyPending = false;
                        for (const InFlight &f : inFlight) if (f.used) { anyPending = true; break; }
                        if (hwFailed && anyPending) {
                            uint32_t failIdxs[32];
                            unsigned failN = 0;
                            for (InFlight &f : inFlight) {
                                if (f.used && failN < 32u) { failIdxs[failN++] = f.ucIdx; f.used = false; }
                            }
                            IOLockUnlock(sink.lock);
                            for (unsigned i = 0; i < failN; ++i)
                                if (onNotify) onNotify(notifyCtx, 1u, 7u, failIdxs[i]);
                            IOLockLock(sink.lock);
                            anyPending = false;
                        }
                        if (anyPending && hwStarted && !draining) {
                            if (!drainWaitStartNs) drainWaitStartNs = nowNs();
                            // Reset on each DQBUF capture completion; if Iris33 holds a final frame
                            // >15ms (e.g. STAGE_2 tail), issue EncCmdStop to flush cleanly!
                            if ((nowNs() - drainWaitStartNs) >= 15000000ULL) {
                                draining = true;
                                eosReceived = false;
                                drainStartNs = nowNs();
                                IOLockUnlock(sink.lock);
                                uint32_t cmd[2] = {EncCmdStop, 0};
                                (void)ioctl(IocEncoderCmd, cmd, sizeof cmd, 0);
                                IOLockLock(sink.lock);
                            }
                        }
                        const bool drainTimedOut = draining && (eosReceived || (nowNs() - drainStartNs) > 1000000000ULL);
                        if (!anyPending || drainTimedOut) {
                            const ReadyJob doneJob = readyQueue[readyTail++ % 64u];
                            IOLockWakeup(sink.lock, &copyWake, false);
                            const bool wasDraining = draining;
                            draining = false;
                            eosReceived = false;
                            drainWaitStartNs = 0;
                            if (drainTimedOut && anyPending) {
                                uint32_t staleIdxs[32];
                                unsigned staleN = 0;
                                for (InFlight &f : inFlight) {
                                    if (f.used && staleN < 32u) { staleIdxs[staleN++] = f.ucIdx; f.used = false; }
                                }
                                IOLockUnlock(sink.lock);
                                for (unsigned i = 0; i < staleN; ++i)
                                    if (onNotify) onNotify(notifyCtx, 1u, 7u, staleIdxs[i]);
                                IOLockLock(sink.lock);
                            }
                            IOLockUnlock(sink.lock);
                            if (wasDraining && doneJob.dataType == 8u && hwStarted && !hwFailed) {
                                uint32_t cmd[2] = {EncCmdStart, 0};
                                (void)ioctl(IocEncoderCmd, cmd, sizeof cmd, 0);
                            }
                            if (onNotify) onNotify(notifyCtx, 0u, doneJob.dataType, doneJob.ucIdx);
                            IOLockLock(sink.lock);
                            continue;
                        }
                    } else if (peek.dataType == 7u) {
                        const ReadyJob rj = readyQueue[readyTail++ % 64u];
                        IOLockWakeup(sink.lock, &copyWake, false);
                        if (!rj.prepOk || rj.outIdx >= outCount) {
                            IOLockUnlock(sink.lock);
                            if (onNotify) onNotify(notifyCtx, 1u, 7u, rj.ucIdx);
                            IOLockLock(sink.lock);
                            continue;
                        }
                        for (InFlight &f : inFlight) {
                            if (!f.used) { f = {true, rj.ucIdx, rj.frameNum}; break; }
                        }
                        IOLockUnlock(sink.lock);

                        if (rj.forceKey) {
                            uint32_t ctrl[2] = {CidEncForceKeyFrame, 1u};
                            (void)ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl);
                        }

                        MappedBuf &slot = output[rj.outIdx];
                        V4l2Buffer b = {};
                        b.index = rj.outIdx;
                        b.type = TypeOutputMplane;
                        b.sec = int64_t(rj.ucIdx);
                        b.plane.bytesused = rj.bytesUsed;
                        const int qr = queueMappedBuf(sink.device, sink.v4l2, b, slot);
                        if (!qr && rj.usedZeroCopy) {
                            __atomic_fetch_add(&qcom_iris_apple_video_stats[12], 1, __ATOMIC_RELAXED);
                        }

                        IOLockLock(sink.lock);
                        if (qr) {
                            slot.queued = false;
                            if (slot.pinnedMap) { slot.pinnedMap->release(); slot.pinnedMap = nullptr; }
                            if (slot.extComp) { slot.extComp->complete(); slot.extComp->release(); slot.extComp = nullptr; }
                            for (InFlight &f : inFlight) if (f.used && f.ucIdx == rj.ucIdx) { f.used = false; break; }
                            IOLockWakeup(sink.lock, &copyWake, false);
                            recordErr(97, qr, true);
                            IOLockUnlock(sink.lock);
                            if (onNotify) onNotify(notifyCtx, 1u, 7u, rj.ucIdx);
                            IOLockLock(sink.lock);
                        }
                        continue;
                    } else {
                        const ReadyJob miscJob = readyQueue[readyTail++ % 64u];
                        IOLockWakeup(sink.lock, &copyWake, false);
                        IOLockUnlock(sink.lock);
                        if (onNotify) onNotify(notifyCtx, 0u, miscJob.dataType, miscJob.ucIdx);
                        IOLockLock(sink.lock);
                        continue;
                    }
                }
                AbsoluteTime dl;
                clock_interval_to_deadline(15, kMillisecondScale, &dl);
                IOLockSleepDeadline(sink.lock, &sink.ring, dl, THREAD_UNINT);
            }
            if (stopping) {
                workerRunning = false;
                IOLockWakeup(sink.lock, &workerRunning, false);
                IOLockUnlock(sink.lock);
                return;
            }
            const auto e = sink.ring[sink.tail++ % kSinkRingSize];
            IOLockUnlock(sink.lock);

            if (e.kind == MediaEvtDqbuf && e.type == TypeOutputMplane && e.index < outCount) {
                SurfaceMapRef *dropMap = nullptr;
                IOMemoryDescriptor *dropComp = nullptr;
                IOLockLock(sink.lock);
                output[e.index].queued = false;
                dropMap = output[e.index].pinnedMap;
                output[e.index].pinnedMap = nullptr;
                dropComp = output[e.index].extComp;
                output[e.index].extComp = nullptr;
                IOLockWakeup(sink.lock, &copyWake, false);
                IOLockUnlock(sink.lock);
                if (dropMap) dropMap->release();
                if (dropComp) { dropComp->complete(); dropComp->release(); }
            } else if (e.kind == MediaEvtDqbuf && e.type == TypeCaptureMplane && e.index < captureCount) {
                capture[e.index].queued = false;
                if (e.bytesused || (e.flags & BufFlagError))
                    handleCodedCapture(e.index, e.bytesused, e.flags, e.sec);
                if (e.flags & BufFlagLast) {
                    IOLockLock(sink.lock);
                    eosReceived = true;
                    IOLockUnlock(sink.lock);
                }
                requeueCaptureSlot(e.index);
            } else if (e.kind == MediaEvtEvent && e.type == EventEos) {
                IOLockLock(sink.lock);
                eosReceived = true;
                IOLockUnlock(sink.lock);
            } else if (e.kind == MediaEvtError) {
                recordErr(99, 0, true);
                hwFailed = true;
            }
        }
    }

    static void workerEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "iris-ave-hw");
        static_cast<EncSession *>(arg)->workerLoop();
        thread_terminate(current_thread());
    }

    void teardown() {
        if (sink.lock && (workerRunning || copyWorkerRunning)) {
            IOLockLock(sink.lock);
            stopping = true;
            IOLockWakeup(sink.lock, &copyWake, false);
            IOLockWakeup(sink.lock, &sink.ring, false);
            while (copyWorkerRunning) IOLockSleep(sink.lock, &copyWorkerRunning, THREAD_UNINT);
            while (workerRunning) IOLockSleep(sink.lock, &workerRunning, THREAD_UNINT);
            IOLockUnlock(sink.lock);
            stopping = false;
        }
        while (jobTail != jobHead) {
            EncJob &j = jobQueue[jobTail++ % 64u];
            if (j.yuvMap) { j.yuvMap->release(); j.yuvMap = nullptr; }
        }
        readyHead = readyTail = 0;
        memset(outCopying, 0, sizeof outCopying);
        if (sink.active) {
            uint32_t type = TypeOutputMplane;
            if (outputStreaming) (void)ioctl(IocStreamoff, &type, 4, 0);
            type = TypeCaptureMplane;
            if (captureStreaming) (void)ioctl(IocStreamoff, &type, 4, 0);
            for (unsigned i = 0; i < kEncOutputBuffers; ++i) unmapMappedBuf(output[i]);
            for (unsigned i = 0; i < captureCount; ++i) unmapMappedBuf(capture[i]);
            unregisterSink(&sink);
            iris_media_close(sink.device, sink.v4l2);
            sink.active = false;
        }
        releasePools();
        if (sink.lock) { IOLockFree(sink.lock); sink.lock = nullptr; }
        outputStreaming = captureStreaming = hwStarted = hwFailed = draining = eosReceived = false;
        outCount = captureCount = 0;
        vpsSize = spsSize = ppsSize = 0;
    }
};

} // namespace

// ============================================================================
// Live ABI Trace Ring Buffer (readable via `sysctl -n kern.iris_apple_video_trace`)
// ============================================================================
namespace {

constexpr uint32_t kTraceBufSize = 16384u;
char gTraceBuf[kTraceBufSize];
uint32_t gTracePos = 0;
IOLock *gTraceLock = nullptr;

void avdTrace(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void avdTrace(const char *fmt, ...) {
    if (!gTraceLock) return;
    char line[384];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    uint32_t len = uint32_t(n) < sizeof(line) - 1u ? uint32_t(n) : uint32_t(sizeof(line) - 1u);
    IOLockLock(gTraceLock);
    if (gTracePos + len + 2u >= kTraceBufSize) {
        // Keep the newest half of the ring so recent calls remain readable
        const uint32_t keep = kTraceBufSize / 2u;
        const uint32_t drop = gTracePos > keep ? gTracePos - keep : 0u;
        if (drop > 0 && drop < gTracePos) {
            memmove(gTraceBuf, gTraceBuf + drop, gTracePos - drop);
            gTracePos -= drop;
        } else {
            gTracePos = 0;
        }
    }
    memcpy(gTraceBuf + gTracePos, line, len);
    gTracePos += len;
    if (len == 0 || line[len - 1] != '\n') gTraceBuf[gTracePos++] = '\n';
    gTraceBuf[gTracePos] = '\0';
    IOLockUnlock(gTraceLock);
}

bool copyFromTask(task_t task, uint64_t userAddr, void *dst, uint32_t size) {
    if (!task || !userAddr || !dst || !size) return false;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(userAddr, size, kIODirectionOut, task);
    if (!md) return false;
    bool ok = false;
    if (md->prepare(kIODirectionOut) == kIOReturnSuccess) {
        ok = (md->readBytes(0, dst, size) == size);
        md->complete(kIODirectionOut);
    }
    md->release();
    return ok;
}

// Build exact 26C62 AppleAVD capability dictionary:
// { "VTSupportedProfileArray": [profiles...],
//   "VTPerProfileDetails": { "<prof>": { "VTMaxDecodeLevel": <level> }, ... } }
OSDictionary *makeAvdCapsDict(const uint32_t *profiles, const uint32_t *levels, unsigned count) {
    OSDictionary *dict = OSDictionary::withCapacity(2);
    OSArray *profArr = OSArray::withCapacity(count);
    OSDictionary *details = OSDictionary::withCapacity(count);
    if (!dict || !profArr || !details) {
        OSSafeReleaseNULL(dict);
        OSSafeReleaseNULL(profArr);
        OSSafeReleaseNULL(details);
        return nullptr;
    }
    for (unsigned i = 0; i < count; ++i) {
        if (OSNumber *pnum = OSNumber::withNumber(profiles[i], 32)) {
            profArr->setObject(pnum);
            pnum->release();
        }
        if (OSDictionary *entry = OSDictionary::withCapacity(1)) {
            if (OSNumber *lnum = OSNumber::withNumber(levels[i], 32)) {
                entry->setObject("VTMaxDecodeLevel", lnum);
                lnum->release();
            }
            char key[16];
            snprintf(key, sizeof key, "%u", profiles[i]);
            details->setObject(key, entry);
            entry->release();
        }
    }
    dict->setObject("VTSupportedProfileArray", profArr);
    dict->setObject("VTPerProfileDetails", details);
    profArr->release();
    details->release();
    return dict;
}

OSDictionary *makeAveResCapsDict(uint32_t minW, uint32_t minH, uint32_t maxW, uint32_t maxH) {
    OSDictionary *dict = OSDictionary::withCapacity(2);
    auto makeArr = [](uint32_t w, uint32_t h) -> OSArray * {
        OSArray *arr = OSArray::withCapacity(1);
        OSDictionary *d = OSDictionary::withCapacity(2);
        if (!arr || !d) { OSSafeReleaseNULL(arr); OSSafeReleaseNULL(d); return nullptr; }
        if (OSNumber *nw = OSNumber::withNumber(w, 32)) { d->setObject("Width", nw); nw->release(); }
        if (OSNumber *nh = OSNumber::withNumber(h, 32)) { d->setObject("Height", nh); nh->release(); }
        arr->setObject(d);
        d->release();
        return arr;
    };
    if (!dict) return nullptr;
    if (OSArray *a = makeArr(minW, minH)) { dict->setObject("MinResolutions", a); a->release(); }
    if (OSArray *a = makeArr(maxW, maxH)) { dict->setObject("MaxResolutions", a); a->release(); }
    return dict;
}

OSArray *makeAveChromaArray() {
    OSArray *arr = OSArray::withCapacity(1);
    if (!arr) return nullptr;
    if (OSString *s = OSString::withCString("420")) {
        arr->setObject(s);
        s->release();
    }
    return arr;
}

struct SharedUserBuf {
    IOBufferMemoryDescriptor *desc = nullptr;
    IOMemoryMap *userMap = nullptr;
    uint8_t *kaddr = nullptr;
    uint64_t uaddr = 0;
    uint32_t size = 0;

    bool alloc(task_t task, uint32_t bytes) {
        teardown();
        const uint32_t aligned = (bytes + uint32_t(page_size) - 1u) & ~(uint32_t(page_size) - 1u);
        desc = IOBufferMemoryDescriptor::inTaskWithOptions(
            kernel_task,
            IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryKernelUserShared) | IOOptionBits(kIOMemoryPageable),
            aligned, page_size);
        if (!desc) return false;
        if (desc->prepare() != kIOReturnSuccess) { OSSafeReleaseNULL(desc); return false; }
        kaddr = static_cast<uint8_t *>(desc->getBytesNoCopy());
        if (!kaddr) { desc->complete(); OSSafeReleaseNULL(desc); return false; }
        memset(kaddr, 0, aligned);
        userMap = desc->createMappingInTask(task, 0, kIOMapAnywhere);
        if (!userMap) { desc->complete(); OSSafeReleaseNULL(desc); kaddr = nullptr; return false; }
        uaddr = userMap->getAddress();
        size = aligned;
        return uaddr != 0;
    }

    void teardown() {
        if (userMap) { userMap->release(); userMap = nullptr; }
        if (desc) { desc->complete(); desc->release(); desc = nullptr; }
        kaddr = nullptr;
        uaddr = 0;
        size = 0;
    }
};

constexpr uint32_t kAvdDeviceTypeIxora = 0x192u;           // Apple M3 (AVC + HEVC + VP9 + AV1)
constexpr uint64_t kAvdSupportBitsIxora = 0x010000000000370fULL;
constexpr uint32_t kAvdRespBufBytes = 0xe500u;             // 16 * 0xe50
constexpr uint32_t kAvdRespSlotStride = 0xe50u;
constexpr uint32_t kAvdDecryptBufBytes = 0xfcu;
constexpr uint32_t kAvdAnalyticsBufBytes = 0x3cu;
constexpr unsigned kMaxAvdMappings = 256u;

} // namespace

// ============================================================================
// True Native macOS 27.3 AppleAVD / AppleAVDUserClient (backed by Qcom Iris33)
// ============================================================================

class AppleAVD : public IOService {
    OSDeclareDefaultStructors(AppleAVD)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOUserClientClass", "AppleAVDUserClient");
        setProperty("AVCSupported", kAvdSupportBitsIxora, 64);
        setProperty("HEVCSupported", kAvdSupportBitsIxora, 64);
        setProperty("H264DecoderCanDo444", kOSBooleanFalse);
        setProperty("H264DecoderCanDo422", kOSBooleanFalse);
        setProperty("HEVCDecoderCanDo444", kOSBooleanFalse);
        setProperty("HEVCDecoderCanDo422", kOSBooleanFalse);
        setProperty("H264DecoderSupportsTileDecode", kOSBooleanFalse);
        setProperty("HEVCCanDecodeTileToCanvas", kOSBooleanFalse);

        static constexpr uint32_t kHevcProfs[2] = {1, 2};
        static constexpr uint32_t kHevcLvls[2] = {186, 186};
        if (OSDictionary *d = makeAvdCapsDict(kHevcProfs, kHevcLvls, 2)) {
            setProperty("IOAVDHEVCDecodeCapabilities", d);
            d->release();
        }
        static constexpr uint32_t kAvcProfs[4] = {66, 77, 88, 100};
        static constexpr uint32_t kAvcLvls[4] = {80, 80, 80, 80};
        if (OSDictionary *d = makeAvdCapsDict(kAvcProfs, kAvcLvls, 4)) {
            setProperty("IOAVDH264DecodeCapabilities", d);
            d->release();
        }
        static constexpr uint32_t kAv1Profs[1] = {0};
        static constexpr uint32_t kAv1Lvls[1] = {63};
        if (OSDictionary *d = makeAvdCapsDict(kAv1Profs, kAv1Lvls, 1)) {
            setProperty("IOAVDAV1DecodeCapabilities", d);
            d->release();
        }

        registerService(kIOServiceSynchronous);
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleAVD, IOService)

class AppleAVDUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleAVDUserClient)
    typedef IOUserClient super;

    struct AvdMapping {
        bool inUse = false;
        uint32_t iosid = 0;
        uint64_t userVA = 0;
        uint32_t memType = 0;
        uint32_t mapType = 0;
        uint64_t size = 0;
        uint64_t offset = 0;
        uint64_t dva = 0;
    };

    task_t owner = TASK_NULL;
    int pid = 0;
    IOLock *clientLock = nullptr;
    SurfaceCache surfCache;
    AvdIrisDec *session = nullptr;

    uint32_t state = 0;
    uint32_t width = 0, height = 0, avdCodec = 0, codecRaw = 0;
    uint32_t mapTraceCount = 0;
    uint32_t submitTraceCount = 0;
    bool hasCallback = false;
    io_user_reference_t asyncRef[kIOAsyncCalloutCount] = {};

    SharedUserBuf respBuf;
    SharedUserBuf decryptBuf;
    SharedUserBuf analyticsBuf;
    AvdMapping *mappings = nullptr;
    uint64_t nextDva = 0x10000000ULL;

    // Reusable per-client decode submission scratch buffers (eliminates 5 IOMalloc/IOFree pairs/frame)
    IOLock *submitScratchLock = nullptr;
    uint8_t *patchScratch = nullptr;
    uint8_t *decBufScratch = nullptr;
    uint32_t decBufScratchCap = 0;
    HevcRewriteScratch *hevcScratch = nullptr;
    uint8_t *rawInScratch = nullptr;
    uint32_t rawInScratchCap = 0;

    void freeSubmitScratchLocked() {
        if (patchScratch) { IOFree(patchScratch, 256u * 48u); patchScratch = nullptr; }
        if (decBufScratch) { IOFree(decBufScratch, decBufScratchCap); decBufScratch = nullptr; decBufScratchCap = 0; }
        if (hevcScratch) { IOFree(hevcScratch, sizeof(HevcRewriteScratch)); hevcScratch = nullptr; }
        if (rawInScratch) { IOFree(rawInScratch, rawInScratchCap); rawInScratch = nullptr; rawInScratchCap = 0; }
    }

    static void onHwFrameComplete(void *ctx, uint32_t frameNum, int32_t status);
    void completeFrame(uint32_t frameNum, int32_t status);
    void teardownSessionLocked();
    IOReturn handleCreateDecoder(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz);
    IOReturn handleDestroyDecoder(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz);
    IOReturn handleSubmitDecode(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz);
    IOReturn handleMapMemory(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz);
    IOReturn handleUnmapMemory(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz);
    IOReturn handleGetDeviceType(uint8_t *out, uint32_t &outSz);
    IOReturn handleSetCallback(IOExternalMethodArguments *args, const uint8_t *in, uint32_t inSz,
                               uint8_t *out, uint32_t &outSz);
public:
    bool initWithTask(task_t task, void *token, UInt32 type, OSDictionary *props) override;
    bool start(IOService *provider) override;
    IOReturn clientClose() override;
    void free() override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *dispatch, OSObject *target, void *ref) override;
};
OSDefineMetaClassAndStructors(AppleAVDUserClient, IOUserClient)

bool AppleAVDUserClient::initWithTask(task_t task, void *token, UInt32 type, OSDictionary *props) {
    if (!super::initWithTask(task, token, type, props)) return false;
    owner = task;
    pid = proc_selfpid();
    clientLock = IOLockAlloc();
    submitScratchLock = IOLockAlloc();
    mappings = IONewData(AvdMapping, kMaxAvdMappings);
    if (mappings) memset(mappings, 0, sizeof(AvdMapping) * kMaxAvdMappings);
    avdTrace("AVD open pid=%d type=%u", pid, uint32_t(type));
    return clientLock && submitScratchLock && mappings && surfCache.init(task, pid);
}

bool AppleAVDUserClient::start(IOService *provider) {
    if (!super::start(provider)) return false;
    __atomic_fetch_add(&qcom_iris_apple_video_stats[1], 1, __ATOMIC_RELAXED);
    return true;
}

void AppleAVDUserClient::onHwFrameComplete(void *ctx, uint32_t frameNum, int32_t status) {
    if (ctx) static_cast<AppleAVDUserClient *>(ctx)->completeFrame(frameNum, status);
}

void AppleAVDUserClient::completeFrame(uint32_t frameNum, int32_t status) {
    IOLockLock(clientLock);
    io_user_reference_t localAsyncRef[kIOAsyncCalloutCount];
    const bool doCb = hasCallback;
    if (doCb) memcpy(localAsyncRef, asyncRef, sizeof localAsyncRef);
    // AppleVideoDecoder already populated respBuf[slot] (including cvPixBufIndex at 0xd70/0xd74/0xd78/0xd7c)
    // before calling decodeFrame; ONLY update the frame status word at +0xd68!
    uint8_t *slotPtr = respBuf.kaddr ? (respBuf.kaddr + (frameNum & 0xfu) * kAvdRespSlotStride) : nullptr;
    if (slotPtr) {
        wrU32(slotPtr, 0xd68, uint32_t(status)); // 0 = OK, 0x13b/0x13c = error
    }
    IOLockUnlock(clientLock);

    if (doCb) {
        // Exact IOAsyncCallback64 ABI of AppleVideoDecoder FrameEvent (0x1224bc -> 0x117348):
        // args[0]=0 (FrameDone event), args[1]=frameNum, args[2]=status, args[3]=respSlot, args[4]=0, args[5]=0
        io_user_reference_t cbArgs[6] = {
            0ULL,
            uint64_t(frameNum),
            uint64_t(uint32_t(status)),
            uint64_t(frameNum & 0xfu),
            0ULL,
            0ULL
        };
        (void)sendAsyncResult64(localAsyncRef, kIOReturnSuccess, cbArgs, 6u);
    }
    __atomic_fetch_add(&qcom_iris_apple_video_stats[4], 1, __ATOMIC_RELAXED);
}

void AppleAVDUserClient::teardownSessionLocked() {
    AvdIrisDec *s = session;
    session = nullptr;
    if (s) {
        IOLockUnlock(clientLock);
        s->teardown();
        delete s;
        IOLockLock(clientLock);
    }
    if (mappings) memset(mappings, 0, sizeof(AvdMapping) * kMaxAvdMappings);
    respBuf.teardown();
    decryptBuf.teardown();
    analyticsBuf.teardown();
    state = hasCallback ? 1u : 0u;
}

IOReturn AppleAVDUserClient::handleGetDeviceType(uint8_t *out, uint32_t &outSz) {
    if (!out || outSz < 4u) return kIOReturnBadArgument;
    wrU32(out, 0, kAvdDeviceTypeIxora);
    outSz = 4u;
    avdTrace("AVD getDeviceType pid=%d -> 0x%x", pid, kAvdDeviceTypeIxora);
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::handleSetCallback(IOExternalMethodArguments *args,
                                               const uint8_t *in, uint32_t inSz,
                                               uint8_t *out, uint32_t &outSz) {
    if (!in || inSz < 16u || !args->asyncWakePort || !args->asyncReference) {
        avdTrace("AVD setCallback bad arg inSz=%u wake=%p ref=%p", inSz, args->asyncWakePort, args->asyncReference);
        return kIOReturnBadArgument;
    }
    IOLockLock(clientLock);
    const uint64_t cbFn = rdU64(in, 0);
    const uint64_t cbRef = rdU64(in, 8);
    memset(asyncRef, 0, sizeof asyncRef);
    const uint32_t copyN = args->asyncReferenceCount < kIOAsyncCalloutCount ? args->asyncReferenceCount : kIOAsyncCalloutCount;
    for (uint32_t i = 0; i < copyN; ++i) asyncRef[i] = args->asyncReference[i];
    setAsyncReference64(asyncRef, args->asyncWakePort, cbFn, cbRef);
    hasCallback = true;
    if (state == 0) state = 1u;
    IOLockUnlock(clientLock);
    if (out && outSz >= 4u) { wrU32(out, 0, 0); outSz = 4u; }
    avdTrace("AVD setCallback pid=%d fn=0x%llx ref=0x%llx wake=%p", pid, cbFn, cbRef, args->asyncWakePort);
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::handleCreateDecoder(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz) {
    if (!in || inSz < 0x1d0u || !out || outSz < 0xc8u) return kIOReturnBadArgument;
    memset(out, 0, 0xc8u);
    outSz = 0xc8u;

    IOLockLock(clientLock);
    teardownSessionLocked();

    width = rdU32(in, 0x00);
    height = rdU32(in, 0x04);
    const uint32_t w08 = rdU32(in, 0x08);
    const uint32_t w0c = rdU32(in, 0x0c);
    const uint32_t w10 = rdU32(in, 0x10);
    avdCodec = rdU32(in, 0x15c); // 1=AVC, 2=HEVC, 3=VP9, 4=AV1
    codecRaw = rdU32(in, 0x164);

    if (!respBuf.alloc(owner, kAvdRespBufBytes) ||
        !decryptBuf.alloc(owner, kAvdDecryptBufBytes) ||
        !analyticsBuf.alloc(owner, kAvdAnalyticsBufBytes)) {
        teardownSessionLocked();
        IOLockUnlock(clientLock);
        recordErr(10, -1);
        return kIOReturnNoMemory;
    }

    wrU64(out, 0x10, respBuf.uaddr);
    wrU64(out, 0x18, decryptBuf.uaddr);
    wrU64(out, 0x28, analyticsBuf.uaddr);
    wrU64(out, 0x38, 0x10000ULL);              // vpInstrFifoEntrySize
    wrU32(out, 0x40, kAvdDeviceTypeIxora);     // hwDeviceType
    wrU32(out, 0xb4, 0u);
    wrU32(out, 0xb8, 0u);
    out[0xc4] = 0u;                            // onDemandDVAMap = false

    state = 3u;
    mapTraceCount = 0;
    submitTraceCount = 0;
    __atomic_fetch_add(&qcom_iris_apple_video_stats[2], 1, __ATOMIC_RELAXED);
    IOLockUnlock(clientLock);

    avdTrace("AVD createDec pid=%d %ux%u w08=0x%x w0c=%u w10=%u w15c=%u codec=%u resp=0x%llx",
             pid, width, height, w08, w0c, w10, avdCodec, codecRaw, respBuf.uaddr);
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::handleMapMemory(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz) {
    if (!in || inSz < 0x30u || !out || outSz < 0xb0u) return kIOReturnBadArgument;
    memset(out, 0, 0xb0u);
    outSz = 0xb0u;

    // Exact 26C62 _sAppleAVDMapMemoryIn layout (verified against kc-avd-map.asm + live v580 trace):
    // +0x00: uint32_t iosid (0 or 0xffffffff for non-IOSurface user VA)
    // +0x08: uint64_t argSize (or 1 for IOSurface)
    // +0x10: uint32_t memType (0=surface/input, 1=cmd/patch)
    // +0x14: uint32_t mapType (3=IOSurface, 6=decodeBuffer, 7=patchList/inputBuffer)
    // +0x18: uint64_t userVA
    // +0x20: uint64_t actualSize
    const uint32_t iosid = rdU32(in, 0x00);
    const uint64_t argSize = rdU64(in, 0x08);
    const uint32_t memType = rdU32(in, 0x10);
    const uint32_t mapType = rdU32(in, 0x14);
    const uint64_t userVA = rdU64(in, 0x18);
    const uint64_t actualSize = rdU64(in, 0x20);
    const uint64_t effSize = actualSize ? actualSize : argSize;
    const bool isSurface = (iosid != 0u && iosid != 0xffffffffu && mapType == 3u);
    SurfaceView sv = {};
    const bool svOk = isSurface && surfCache.lookup(iosid, sv, false);
    const uint64_t mappedSize = (svOk && sv.size) ? sv.size : effSize;

    IOLockLock(clientLock);
    int found = -1;
    for (unsigned i = 0; i < kMaxAvdMappings; ++i) {
        if (!mappings[i].inUse) continue;
        if (isSurface) {
            if (mappings[i].iosid == iosid && mappings[i].mapType == mapType) { found = int(i); break; }
        } else if (userVA && mappings[i].userVA == userVA && mappings[i].memType == memType && mappings[i].mapType == mapType) {
            found = int(i); break;
        }
    }
    if (found < 0) {
        for (unsigned i = 0; i < kMaxAvdMappings; ++i) {
            if (!mappings[i].inUse) { found = int(i); break; }
        }
    }
    if (found < 0) {
        IOLockUnlock(clientLock);
        return kIOReturnNoMemory;
    }

    AvdMapping &m = mappings[found];
    if (!m.inUse) {
        m.inUse = true;
        m.iosid = isSurface ? iosid : 0u;
        m.userVA = userVA;
        m.memType = memType;
        m.mapType = mapType;
        m.size = mappedSize;
        m.offset = 0;
        m.dva = nextDva;
        nextDva += ((mappedSize ? mappedSize : 0x100000ULL) + 0xFFFFFULL) & ~0xFFFFFULL;
        if (nextDva > 0xF0000000ULL) nextDva = 0x10000000ULL;
    } else if (svOk && sv.size && m.size <= 1ULL) {
        m.size = sv.size;
    }

    // Exact 26C62 _avd_client_mem_info (0xb0 bytes, verified against AppleAVD + AppleVideoDecoder):
    // +0x00: uint64_t userVA (echoed back by AppleVideoDecoder into submitDecodeCMD!)
    // +0x08..+0x27: scrubbed kernel pointers (0)
    // +0x2c/+0x30: uint32_t size / size2
    // +0x34..+0x3c: uint32_t planeOffset[3]      (IOSurface::getPlaneOffset)
    // +0x4c..+0x54: uint32_t planeBytesPerRow[3] (IOSurface::getPlaneBytesPerRow; used by calcLumaChromaTileOffset)
    // +0x64..+0x6c: uint32_t planeWidth[3]       (IOSurface::getPlaneWidth)
    // +0x70..+0x78: uint32_t planeHeight[3]      (IOSurface::getPlaneHeight)
    // +0x7c..+0x84: uint32_t planeSize[3]        (IOSurface::getPlaneSize)
    // +0x94: uint32_t pixelFormat                (IOSurface::getPixelFormat)
    // +0x98: uint32_t iosid
    // +0x9c: uint32_t avdsmID (0)
    // +0xa0: uint8_t isCompressed (0 = uncompressed linear)
    // +0xa4: uint32_t memType
    // +0xa8: uint32_t mapType
    wrU64(out, 0x00, m.userVA);
    wrU32(out, 0x2c, uint32_t(m.size));
    wrU32(out, 0x30, uint32_t(m.size));
    if (svOk) {
        const uint32_t pCount = sv.planes >= 2u ? 2u : 1u;
        for (uint32_t p = 0; p < pCount; ++p) {
            const uint64_t pOff = sv.plane[p].offset;
            const uint64_t pEnd = (p + 1u < pCount && sv.plane[p + 1u].offset > pOff)
                ? sv.plane[p + 1u].offset
                : sv.size;
            const uint64_t pSz = (pEnd > pOff) ? (pEnd - pOff) : 0ULL;
            wrU32(out, 0x34u + p * 4u, uint32_t(pOff));
            wrU32(out, 0x4cu + p * 4u, uint32_t(sv.plane[p].bytesPerRow));
            wrU32(out, 0x64u + p * 4u, uint32_t(sv.plane[p].width));
            wrU32(out, 0x70u + p * 4u, uint32_t(sv.plane[p].height));
            wrU32(out, 0x7cu + p * 4u, uint32_t(pSz));
        }
        wrU32(out, 0x94, sv.format);
    } else {
        wrU32(out, 0x94, 0u);
    }
    wrU32(out, 0x98, m.iosid);
    wrU32(out, 0x9c, 0u);
    wrU32(out, 0xa4, m.memType);
    wrU32(out, 0xa8, m.mapType);

    const uint32_t tc = ++mapTraceCount;
    IOLockUnlock(clientLock);

    if (tc <= 12u) {
        avdTrace("AVD map[%u] pid=%d ios=%u va=0x%llx memT=%u mapT=%u sz=0x%llx sv=%d bpr=%llu/%llu uvOff=%llu",
                 tc, pid, iosid, userVA, memType, mapType, mappedSize, svOk ? 1 : 0,
                 sv.plane[0].bytesPerRow, sv.plane[1].bytesPerRow, sv.plane[1].offset);
    }
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::handleUnmapMemory(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz) {
    if (!in || inSz < 0xb8u) return kIOReturnBadArgument;
    if (out && outSz >= 4u) { wrU32(out, 0, 0); outSz = 4u; }

    const uint64_t uaddr = rdU64(in, 0x00);
    const uint32_t iosid = rdU32(in, 0x98);
    IOLockLock(clientLock);
    for (unsigned i = 0; mappings && i < kMaxAvdMappings; ++i) {
        AvdMapping &m = mappings[i];
        if (!m.inUse) continue;
        if ((iosid && m.iosid == iosid) || (!iosid && uaddr && m.userVA == uaddr)) {
            m = {};
            break;
        }
    }
    IOLockUnlock(clientLock);
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::handleSubmitDecode(const uint8_t *in, uint32_t inSz, uint8_t *out, uint32_t &outSz) {
    if (!in || inSz < 0xb48u) return kIOReturnBadArgument;
    if (out && outSz >= 4u) { wrU32(out, 0, 0); outSz = 4u; }

    const uint64_t decBufVA = rdU64(in, 0x00);
    const uint32_t decBufSz = rdU32(in, 0x08);
    const uint64_t inBufVA = rdU64(in, 0x10);
    const uint32_t frameNum = rdU32(in, 0x12c);
    const uint32_t showExist = rdU32(in, 0x130);
    const uint32_t inOff = rdU32(in, 0x15c);
    const uint32_t inDataSz = rdU32(in, 0x160);
    const uint64_t patchListVA = rdU64(in, 0x978);
    const uint32_t numPatches = rdU32(in, 0x99c);

    __atomic_fetch_add(&qcom_iris_apple_video_stats[3], 1, __ATOMIC_RELAXED);

    IOLockLock(clientLock);
    const uint32_t tc = ++submitTraceCount;
    const uint32_t codec = avdCodec;
    const uint32_t curW = width, curH = height;
    AvdIrisDec *hw = session;
    IOLockUnlock(clientLock);

    // 1. Parse patchList to find exact Display Output IOSurfaceID (prefer linear shift=6 display pipe over tiled shift=7 recon/DPB pipe!)
    // Verified in AppleVideoDecoder.arm64e Ixora builders:
    //   H.264: recon(shift=7)=0x120/0x128, display(shift=6)=0x168/0x16c
    //   HEVC:  recon(shift=7)=0x160/0x168, display(shift=6)=0x1a8/0x1ac
    //   VP9:   recon(shift=7)=0x160/0x168, display(shift=6)=0x1a8/0x1ac
    //   AV1:   recon(shift=7)=0x334/0x344, display(shift=6)=0x354/0x360
    uint32_t dispIosid = 0, dispFallback = 0;
    uint32_t reconIosid = 0, reconFallback = 0;
    uint32_t slice0DataOff = 0;
    bool haveSlice0Off = false;
    uint64_t hevcCurKeyA = 0, hevcCurKeyB = 0, hevcCurColMvKey = 0;
    uint64_t hevcRefKeyA[8] = {}, hevcRefKeyB[8] = {};
    uint32_t hevcSliceDataOff[8] = {};
    bool hevcHaveSliceOff[8] = {};
    bool hevcHaveSliceOffD20[8] = {};
    uint32_t hevcSliceOffD28[8] = {};
    uint64_t hevcSliceColMvKey[8] = {};
    const uint32_t dispOff1  = (codec == 1u) ? 0x168u : (codec == 4u) ? 0x354u : 0x1a8u;
    const uint32_t dispOff2  = (codec == 1u) ? 0x16cu : (codec == 4u) ? 0x360u : 0x1acu;
    const uint32_t reconOff1 = (codec == 1u) ? 0x120u : (codec == 4u) ? 0x334u : 0x160u;
    const uint32_t reconOff2 = (codec == 1u) ? 0x128u : (codec == 4u) ? 0x344u : 0x168u;
    const uint32_t sliceOffCmd = (codec == 1u) ? 0xc54u : (codec == 2u) ? 0xd20u : 0xffffffffu;
    struct SurfPatchRec { uint32_t ios, cmdOff, addend, shift; };
    SurfPatchRec dispPatches[16] = {};
    SurfPatchRec reconPatches[16] = {};
    uint32_t dispPatchN = 0, reconPatchN = 0;

    const uint32_t scanN = numPatches < 256u ? numPatches : 256u;
    if (scanN > 0u && patchListVA > 0x10000ULL) {
        const uint32_t pBytes = scanN * 48u;
        IOLockLock(submitScratchLock);
        if (!patchScratch) patchScratch = static_cast<uint8_t *>(IOMalloc(256u * 48u));
        uint8_t *pBuf = patchScratch;
        if (pBuf) {
            if (copyFromTask(owner, patchListVA, pBuf, pBytes)) {
                for (uint32_t p = 0; p < scanN; ++p) {
                    const uint8_t *pe = pBuf + p * 48u;
                    const uint32_t pIos = rdU32(pe, 16u);
                    const uint32_t cmdOff = rdU32(pe, 24u);
                    const uint32_t addend = rdU32(pe, 28u);
                    const uint32_t pShift = rdU32(pe, 32u);
                    if (pIos != 0u && pIos != 0xffffffffu) {
                        if (pShift == 6u) {
                            if (dispPatchN < 16u) dispPatches[dispPatchN++] = {pIos, cmdOff, addend, pShift};
                            if ((cmdOff == dispOff1 || cmdOff == dispOff2) && (!dispIosid || addend == 0u)) dispIosid = pIos;
                            else if (!dispFallback) dispFallback = pIos;
                        } else if (pShift == 7u) {
                            if (reconPatchN < 16u) reconPatches[reconPatchN++] = {pIos, cmdOff, addend, pShift};
                            if (cmdOff == reconOff1 && (!reconIosid || addend == 0u)) reconIosid = pIos;
                            else if (cmdOff == reconOff2 && !reconFallback) reconFallback = pIos;
                        }
                    }
                    if (!haveSlice0Off && cmdOff == sliceOffCmd) {
                        slice0DataOff = addend;
                        haveSlice0Off = true;
                    }
                    if (!haveSlice0Off && codec == 2u && cmdOff == 0xd28u) {
                        slice0DataOff = addend;
                        haveSlice0Off = true;
                    }
                    if (codec == 2u) {
                        const uint64_t pKey = (pIos != 0u && pIos != 0xffffffffu)
                            ? ((1ULL << 63) | uint64_t(pIos))
                            : rdU64(pe, 0u);
                        if (pKey) {
                            if (pShift == 7u) {
                                if (cmdOff == 0x14cu && !hevcCurKeyA) hevcCurKeyA = pKey;
                                else if (cmdOff == 0x150u && !hevcCurKeyB) hevcCurKeyB = pKey;
                                else if (cmdOff >= 0x17cu && cmdOff < 0x19cu && ((cmdOff - 0x17cu) & 3u) == 0u) {
                                    const uint32_t ri = (cmdOff - 0x17cu) >> 2;
                                    if (!hevcRefKeyA[ri]) hevcRefKeyA[ri] = pKey;
                                } else if (cmdOff >= 0x19cu && cmdOff < 0x1bcu && ((cmdOff - 0x19cu) & 3u) == 0u) {
                                    const uint32_t ri = (cmdOff - 0x19cu) >> 2;
                                    if (!hevcRefKeyB[ri]) hevcRefKeyB[ri] = pKey;
                                }
                            } else if (pShift == 8u) {
                                if (cmdOff == 0x140u && !hevcCurColMvKey) hevcCurColMvKey = pKey;
                                else if (cmdOff >= 0xd1cu && ((cmdOff - 0xd1cu) % 0x170u) == 0u) {
                                    const uint32_t si = (cmdOff - 0xd1cu) / 0x170u;
                                    if (si < 8u && !hevcSliceColMvKey[si]) hevcSliceColMvKey[si] = pKey;
                                }
                            }
                        }
                        if (cmdOff >= 0xd20u && ((cmdOff - 0xd20u) % 0x170u) == 0u) {
                            const uint32_t si = (cmdOff - 0xd20u) / 0x170u;
                            if (si < 8u && !hevcHaveSliceOffD20[si]) {
                                hevcSliceDataOff[si] = addend;
                                hevcHaveSliceOff[si] = true;
                                hevcHaveSliceOffD20[si] = true;
                            }
                        } else if (cmdOff >= 0xd28u && ((cmdOff - 0xd28u) % 0x170u) == 0u) {
                            const uint32_t si = (cmdOff - 0xd28u) / 0x170u;
                            if (si < 8u) {
                                hevcSliceOffD28[si] = addend;
                                if (!hevcHaveSliceOff[si]) {
                                    hevcSliceDataOff[si] = addend;
                                    hevcHaveSliceOff[si] = true;
                                }
                            }
                        }
                    }
                }
            }
        }
        IOLockUnlock(submitScratchLock);
    }
    uint32_t targetIosid = dispIosid ? dispIosid : (dispFallback ? dispFallback : (reconIosid ? reconIosid : reconFallback));

    // Pre-cache target IOSurface mapping & physical anchor PA on the calling VTDecoderXPCService thread
    // so both zero-copy direct capture and Phase 2 UBWC companion binding have O(1) lookup!
    SurfaceView preView = {};
    uint64_t preAnchorPa = 0;
    bool preOk = false;
    if (targetIosid) {
        SurfaceMapRef *preMap = nullptr;
        preOk = surfCache.lookupMapped(targetIosid, preView, preMap, false);
        if (preMap) {
            preAnchorPa = preMap->pa0;
            preMap->release();
        } else if (!preOk) {
            preOk = surfCache.lookup(targetIosid, preView, false);
        }
        if (!preOk && tc <= 4u) {
            avdTrace("AVD pre-miss pid=%d disp=%u/%u recon=%u/%u tgt=%u codec=%u",
                     pid, dispIosid, dispFallback, reconIosid, reconFallback, targetIosid, codec);
        }
    }

    // Resolve per-frame Y/UV byte addends for targetIosid (supports CMPhoto HEIC tile-to-canvas).
    uint64_t frameYOff = preOk ? preView.plane[0].offset : 0ULL;
    uint64_t frameUVOff = (preOk && preView.planes >= 2u) ? preView.plane[1].offset : 0ULL;
    bool frameHasTileOff = false;
    uint32_t dbgP0Cmd = 0, dbgP0Sh = 0, dbgP0Add = 0;
    uint32_t dbgP1Cmd = 0, dbgP1Sh = 0, dbgP1Add = 0;
    if (preOk && preView.planes == 2u && targetIosid && (dispPatchN > 0u || reconPatchN > 0u)) {
        bool hasShift6 = false;
        for (uint32_t i = 0; i < dispPatchN; ++i) {
            if (dispPatches[i].ios == targetIosid) { hasShift6 = true; break; }
        }
        const SurfPatchRec *arr = hasShift6 ? dispPatches : reconPatches;
        const uint32_t arrN = hasShift6 ? dispPatchN : reconPatchN;
        bool gotY = false, gotUV = false;
        uint64_t candY = preView.plane[0].offset;
        uint64_t candUV = preView.plane[1].offset;
        for (uint32_t i = 0; i < arrN; ++i) {
            const SurfPatchRec &sp = arr[i];
            if (sp.ios != targetIosid) continue;
            const uint64_t add = sp.addend;
            if (add >= preView.plane[0].offset && add < preView.plane[1].offset) {
                if (!gotY || (candY == preView.plane[0].offset && add > preView.plane[0].offset)) {
                    candY = add; gotY = true;
                    dbgP0Cmd = sp.cmdOff; dbgP0Sh = sp.shift; dbgP0Add = sp.addend;
                }
            } else if (add >= preView.plane[1].offset && add < preView.size) {
                if (!gotUV || (candUV == preView.plane[1].offset && add > preView.plane[1].offset)) {
                    candUV = add; gotUV = true;
                    dbgP1Cmd = sp.cmdOff; dbgP1Sh = sp.shift; dbgP1Add = sp.addend;
                }
            }
        }
        if (gotY && !gotUV && candY > preView.plane[0].offset && preView.plane[0].bytesPerRow > 0ULL) {
            const uint64_t yRel = candY - preView.plane[0].offset;
            const uint64_t yBpr = preView.plane[0].bytesPerRow;
            const uint64_t uvBpr = preView.plane[1].bytesPerRow ? preView.plane[1].bytesPerRow : yBpr;
            const uint64_t tileY = yRel / yBpr;
            const uint64_t tileXBytes = yRel % yBpr;
            // For 4:2:0 semi-planar ('420f'/'420v'/'x420'/'xf20'/'p420'/'pf20'), UV shares the same
            // horizontal byte offset per luma-column pair and half the vertical rows (tileY / 2).
            const uint64_t derivedUV = preView.plane[1].offset + (tileY / 2ULL) * uvBpr + tileXBytes;
            if (tileXBytes < uvBpr && derivedUV >= preView.plane[1].offset && derivedUV < preView.size) {
                candUV = derivedUV;
                gotUV = true;
            }
        }
        if (gotY && gotUV && (candY > preView.plane[0].offset || candUV > preView.plane[1].offset)) {
            frameYOff = candY;
            frameUVOff = candUV;
            frameHasTileOff = true;
        }
    }

    // Reject non-4:2:0 target IOSurface formats (e.g. 4:4:4 '444f'/'444v', 4:2:2 '422f'/'422v',
    // monochrome 'L008'/'L010') BEFORE opening Iris33: Qualcomm Iris33 HW decoder only supports
    // 4:2:0 (chroma_format_idc==1), and feeding 4:4:4 triggers HFI 0x4000008 / SMMU fault.
    // Completing with 0x13c lets VideoToolbox cleanly fall back to its software decoder.
    if (preOk && (preView.format == cc("444f") || preView.format == cc("444v") ||
                  preView.format == cc("422f") || preView.format == cc("422v") ||
                  preView.format == cc("L008") || preView.format == cc("L010") ||
                  preView.format == cc("y416") || preView.format == cc("v408") ||
                  preView.format == cc("2vuy") || preView.format == cc("yuvs"))) {
        if (tc <= 4u) {
            avdTrace("AVD reject-fmt[%u] pid=%d c=%u fn=%u fmt=0x%x %ux%u",
                     tc, pid, codec, frameNum, preView.format, curW, curH);
        }
        completeFrame(frameNum, 0x13c);
        return kIOReturnSuccess;
    }

    // 2. If no compressed payload, complete immediately (keep AV1 show_existing_frame OBUs so Iris33 outputs them!)
    if (!inDataSz || inDataSz > kDecOutputBytes || inBufVA <= 0x10000ULL) {
        completeFrame(frameNum, 0);
        return kIOReturnSuccess;
    }

    // 3. Lazily open Qualcomm Iris33 hardware decoder session
    if (!hw) {
        AvdIrisDec *newHw = new AvdIrisDec();
        if (newHw && newHw->open(owner, &surfCache, codec, curW, curH, onHwFrameComplete, this)) {
            IOLockLock(clientLock);
            if (!session) {
                session = newHw;
                hw = newHw;
                newHw = nullptr;
            } else {
                hw = session;
            }
            IOLockUnlock(clientLock);
        }
        if (newHw) { newHw->teardown(); delete newHw; }
    }
    if (!hw) {
        completeFrame(frameNum, 0);
        return kIOReturnSuccess;
    }
    if (hw->unsupportedStream) {
        completeFrame(frameNum, 0x13c);
        return kIOReturnSuccess;
    }

    // 4. Copy raw compressed frame from client inputBuffer into reusable per-client scratch
    struct ScopedScratchLock {
        IOLock *l;
        explicit ScopedScratchLock(IOLock *lk) : l(lk) { if (l) IOLockLock(l); }
        ~ScopedScratchLock() { if (l) IOLockUnlock(l); }
    };
    const uint32_t outCap = inDataSz + ((codec == 2u) ? 4096u : 1024u);
    uint8_t *hwBuf = static_cast<uint8_t *>(IOMalloc(outCap));
    if (!hwBuf) {
        completeFrame(frameNum, 0);
        return kIOReturnSuccess;
    }
    uint32_t hwLen = 0;
    bool isIdrFrame = false;

    {
        ScopedScratchLock scratchGuard(submitScratchLock);
        if (inDataSz > rawInScratchCap) {
            if (rawInScratch) { IOFree(rawInScratch, rawInScratchCap); rawInScratch = nullptr; rawInScratchCap = 0; }
            const uint32_t newCap = (inDataSz + 65535u) & ~65535u;
            rawInScratch = static_cast<uint8_t *>(IOMalloc(newCap));
            if (rawInScratch) rawInScratchCap = newCap;
        }
        uint8_t *rawIn = rawInScratch;
        if (!rawIn || !copyFromTask(owner, inBufVA + inOff, rawIn, inDataSz)) {
            IOFree(hwBuf, outCap);
            completeFrame(frameNum, 0);
            return kIOReturnSuccess;
        }

        // 5. Build codec-specific hardware bitstream for Qualcomm Iris33

    if (codec == 3u) {
        // VP9: raw compressed frame straight to Iris33!
        memcpy(hwBuf, rawIn, inDataSz);
        hwLen = inDataSz;
        if (inDataSz >= 1u && ((rawIn[0] & 0x04u) == 0u)) isIdrFrame = true;
    } else if (codec == 4u) {
        // AV1: scan OBUs, cache & parse Sequence Header, track 8 reference slots for show_existing_frame,
        // and prepend Temporal Delimiter (12 00) if missing.
        bool hasSeq = false, hasTd = false;
        const uint8_t *seqP = nullptr;
        uint32_t seqL = 0;
        av1ScanObus(rawIn, rawIn + inDataSz, hasSeq, hasTd, &seqP, &seqL);
        if (hasSeq && seqP && seqL > 0u && seqL <= sizeof hw->av1SeqHdr) {
            memcpy(hw->av1SeqHdr, seqP, seqL);
            hw->av1SeqHdrLen = seqL;
            // Parse OBU_SEQUENCE_HEADER payload (skip 1B hdr + optional 1B ext + optional leb128 size)
            uint32_t off = 1u;
            if (seqP[0] & 0x04u) ++off;
            if (seqP[0] & 0x02u) {
                uint32_t sh = 0;
                while (off < seqL && sh < 28u) {
                    const uint8_t b = seqP[off++];
                    sh += 7u;
                    if (!(b & 0x80u)) break;
                }
            }
            if (off < seqL) {
                BitReader br = {seqP + off, (seqL - off) * 8u, 0, false};
                (void)br.getBits(3u); // seq_profile
                (void)br.getBits(1u); // still_picture
                const uint32_t reducedStill = br.getBits(1u);
                hw->av1ReducedStill = (reducedStill != 0u);
                if (!reducedStill) {
                    const uint32_t timingInfo = br.getBits(1u);
                    bool decModel = false;
                    if (timingInfo) {
                        (void)br.getBits(32u); (void)br.getBits(32u);
                        if (br.getBits(1u)) (void)br.getBits(1u); // equal_picture_interval (uvlc approx)
                        decModel = (br.getBits(1u) != 0u);
                        if (decModel) { (void)br.getBits(5u); (void)br.getBits(32u); (void)br.getBits(5u); (void)br.getBits(5u); }
                    }
                    const uint32_t initDispDelay = br.getBits(1u);
                    const uint32_t opCntM1 = br.getBits(5u);
                    for (uint32_t i = 0; i <= opCntM1 && !br.err; ++i) {
                        (void)br.getBits(12u); // operating_point_idc
                        const uint32_t lvl = br.getBits(5u);
                        if (lvl > 7u) (void)br.getBits(1u);
                        if (decModel && br.getBits(1u)) { /* skip unsupported decModel */ br.err = true; }
                        if (initDispDelay && br.getBits(1u)) (void)br.getBits(4u);
                    }
                }
                const uint32_t fwBitsM1 = br.getBits(4u);
                const uint32_t fhBitsM1 = br.getBits(4u);
                (void)br.getBits(fwBitsM1 + 1u);
                (void)br.getBits(fhBitsM1 + 1u);
                hw->av1FrameIdPresent = (!reducedStill && br.getBits(1u) != 0u);
                hw->av1FrameIdBits = 0;
                if (hw->av1FrameIdPresent) {
                    const uint32_t deltaM2 = br.getBits(4u);
                    const uint32_t addM1 = br.getBits(3u);
                    hw->av1FrameIdBits = (deltaM2 + 2u) + (addM1 + 1u);
                }
                (void)br.getBits(1u); // use_128x128_superblock
                (void)br.getBits(1u); // enable_filter_intra
                (void)br.getBits(1u); // enable_intra_edge_filter
                if (!reducedStill) {
                    (void)br.getBits(1u); // enable_interintra_compound
                    (void)br.getBits(1u); // enable_masked_compound
                    (void)br.getBits(1u); // enable_warped_motion
                    (void)br.getBits(1u); // enable_dual_filter
                    hw->av1OrderHintEn = (br.getBits(1u) != 0u);
                    if (hw->av1OrderHintEn) {
                        (void)br.getBits(1u); // enable_jnt_comp
                        (void)br.getBits(1u); // enable_ref_frame_mvs
                    }
                    const uint32_t chooseSc = br.getBits(1u);
                    hw->av1ForceScreenContent = chooseSc ? 2u : br.getBits(1u);
                    if (hw->av1ForceScreenContent > 0u) {
                        const uint32_t chooseImv = br.getBits(1u);
                        hw->av1ForceIntegerMv = chooseImv ? 2u : br.getBits(1u);
                    } else {
                        hw->av1ForceIntegerMv = 2u;
                    }
                    hw->av1OrderHintBits = hw->av1OrderHintEn ? (br.getBits(3u) + 1u) : 0u;
                }
                if (!br.err) hw->av1SeqParsed = true;
            }
        }
        // Scan frame OBUs to track av1SlotIosid[0..7] and resolve show_existing_frame target IOSurfaceID!
        if (hw->av1SeqParsed && !hw->av1ReducedStill) {
            const uint8_t *p = rawIn, *end = rawIn + inDataSz;
            while (p < end) {
                const uint8_t hdr = *p++;
                const uint32_t obuType = (hdr >> 3) & 0x0fu;
                const bool hasExt = (hdr & 0x04u) != 0u;
                const bool hasSz = (hdr & 0x02u) != 0u;
                if (hasExt && p < end) ++p;
                uint32_t payLen = uint32_t(end - p);
                if (hasSz) {
                    uint32_t sz = 0, sh = 0;
                    while (p < end && sh < 28u) {
                        const uint8_t b = *p++;
                        sz |= uint32_t(b & 0x7fu) << sh;
                        sh += 7u;
                        if (!(b & 0x80u)) break;
                    }
                    payLen = sz < uint32_t(end - p) ? sz : uint32_t(end - p);
                }
                if ((obuType == 3u || obuType == 6u) && payLen > 0u) {
                    BitReader br = {p, payLen * 8u, 0, false};
                    const uint32_t showExisting = br.getBits(1u);
                    if (showExisting) {
                        const uint32_t slotIdx = br.getBits(3u);
                        if (!br.err && slotIdx < 8u && hw->av1SlotIosid[slotIdx] != 0u) {
                            targetIosid = hw->av1SlotIosid[slotIdx];
                            SurfaceMapRef *sm = nullptr;
                            preOk = surfCache.lookupMapped(targetIosid, preView, sm, false);
                            if (sm) { preAnchorPa = sm->pa0; sm->release(); }
                            frameYOff = preOk ? preView.plane[0].offset : 0ULL;
                            frameUVOff = (preOk && preView.planes >= 2u) ? preView.plane[1].offset : 0ULL;
                            frameHasTileOff = false;
                        }
                    } else {
                        const uint32_t fType = br.getBits(2u);
                        const uint32_t showFrame = br.getBits(1u);
                        if (fType == 0u) isIdrFrame = true;
                        const bool isIntraOnly = (fType == 0u || fType == 2u);
                        uint32_t refreshFlags = 0u;
                        if (fType == 0u && showFrame) {
                            refreshFlags = 0xffu;
                        } else {
                            if (!showFrame) (void)br.getBits(1u); // showable_frame
                            const uint32_t errRes = (fType == 3u || (fType == 0u && showFrame)) ? 1u : br.getBits(1u);
                            (void)br.getBits(1u); // disable_cdf_update
                            const uint32_t allowSc = (hw->av1ForceScreenContent == 2u) ? br.getBits(1u) : hw->av1ForceScreenContent;
                            if (allowSc && hw->av1ForceIntegerMv == 2u) (void)br.getBits(1u);
                            if (hw->av1FrameIdPresent) (void)br.getBits(hw->av1FrameIdBits);
                            if (fType != 3u) (void)br.getBits(1u); // frame_size_override_flag
                            if (hw->av1OrderHintBits) (void)br.getBits(hw->av1OrderHintBits);
                            if (!isIntraOnly && !errRes) (void)br.getBits(3u); // primary_ref_frame
                            if (fType == 3u) refreshFlags = 0xffu;
                            else refreshFlags = br.getBits(8u);
                        }
                        if (!br.err && targetIosid) {
                            for (uint32_t b = 0; b < 8u; ++b) {
                                if (refreshFlags & (1u << b)) hw->av1SlotIosid[b] = targetIosid;
                            }
                        }
                    }
                    break;
                }
                p += payLen;
            }
        }
        if (!hasTd) {
            hwBuf[hwLen++] = 0x12u;
            hwBuf[hwLen++] = 0x00u;
        }
        if (!hw->paramSetsSent && !hasSeq && hw->av1SeqHdrLen > 0u) {
            memcpy(hwBuf + hwLen, hw->av1SeqHdr, hw->av1SeqHdrLen);
            hwLen += hw->av1SeqHdrLen;
        }
        memcpy(hwBuf + hwLen, rawIn, inDataSz);
        hwLen += inDataSz;
        hw->paramSetsSent = true;
    } else if (codec == 1u || codec == 2u) {
        // H.264 / HEVC: 0-copy header scan over 4-byte BE length-prefixed AVCC/HVCC NALUs;
        // build Annex-B lazily directly into hwBuf ONLY when HEVC slice rewrite did not run!
        uint32_t firstVclOff = 0, firstVclLen = 0, firstVclType = 0;
        bool foundVcl = false;
        bool hasInbandSps = false;

        {
            uint32_t pos = 0;
            while (pos + 4u <= inDataSz) {
                const uint32_t nlen = rdBE32(rawIn + pos);
                pos += 4u;
                if (nlen == 0u || nlen > inDataSz - pos) break;
                const uint8_t b0 = rawIn[pos];
                const uint32_t nt = (codec == 1u) ? (b0 & 0x1fu) : ((b0 >> 1) & 0x3fu);
                if (codec == 1u && nt == 7u) hasInbandSps = true;
                if (codec == 2u && nt == 33u) hasInbandSps = true;
                if (!foundVcl) {
                    const bool isVcl = (codec == 1u) ? (nt >= 1u && nt <= 5u) : (nt <= 31u);
                    if (isVcl) {
                        foundVcl = true;
                        firstVclOff = pos;
                        firstVclLen = nlen;
                        firstVclType = nt;
                    }
                }
                pos += nlen;
            }
        }

        auto ensureDecBufScratch = [&](uint32_t need) -> uint8_t * {
            if (need > decBufScratchCap) {
                if (decBufScratch) { IOFree(decBufScratch, decBufScratchCap); decBufScratch = nullptr; decBufScratchCap = 0; }
                const uint32_t nc = (need + 4095u) & ~4095u;
                decBufScratch = static_cast<uint8_t *>(IOMalloc(nc));
                if (decBufScratch) decBufScratchCap = nc;
            }
            return decBufScratch;
        };

        auto emitRawInAsAnnexB = [&](uint8_t *dst, uint32_t cap) -> uint32_t {
            uint32_t pos = 0, outN = 0;
            while (pos + 4u <= inDataSz) {
                const uint32_t nlen = rdBE32(rawIn + pos);
                pos += 4u;
                if (nlen == 0u || nlen > inDataSz - pos) break;
                if (outN + 4u + nlen > cap) break;
                dst[outN++] = 0; dst[outN++] = 0; dst[outN++] = 0; dst[outN++] = 1;
                memcpy(dst + outN, rawIn + pos, nlen);
                outN += nlen;
                pos += nlen;
            }
            return outN;
        };

        // Synthesize parameter sets from decodeBuffer on first frame (or IDR if not yet sent)
        if (!hasInbandSps && !hw->paramSetsSent && decBufVA > 0x10000ULL && decBufSz >= 0xe00u) {
            uint8_t *db = ensureDecBufScratch(0xe00u);
            if (db && copyFromTask(owner, decBufVA, db, 0xe00u)) {
                if (codec == 1u) {
                    AvcSynthParams &p = hw->avcParams;
                    const uint32_t w28 = rdU32(db, 0x28u);
                    const uint32_t w2c = rdU32(db, 0x2cu);
                    const uint32_t w3c = rdU32(db, 0x3cu);
                    const uint32_t w44 = rdU32(db, 0x44u);
                    const uint32_t w48 = rdU32(db, 0x48u);
                    const uint8_t *sl = db + 0x8b0u;
                    const uint32_t s04 = rdU32(sl, 0x04u);
                    const uint32_t s8c = rdU32(sl, 0x8cu);
                    const uint32_t s390 = rdU32(sl, 0x390u);
                    const uint32_t s394 = rdU32(sl, 0x394u);
                    const uint32_t s39c = rdU32(sl, 0x39cu);

                    p.mbW = ((w28 >> 1) & 0xfffu) + 1u;
                    p.mbH = ((w28 >> 17) & 0xfffu) + 1u;
                    p.frameMbsOnly = w2c & 1u;
                    p.transform8x8 = (w2c >> 7) & 1u;
                    p.bdChroma = (w2c >> 15) & 0xfu;
                    p.bdLuma = (w2c >> 19) & 0xfu;
                    p.chromaFmt = (w2c >> 24) & 3u;
                    p.cropW = (w3c & 0xffffu) + 1u;
                    p.cropH = (w3c >> 16) + 1u;
                    p.qpprimeBypass = (w44 >> 18) & 1u;
                    p.constrainedIntra = (w44 >> 19) & 1u;
                    p.cabac = (w44 >> 20) & 1u;
                    p.chromaQpOff = sextBits((w48 >> 5) & 0x1fu, 5u);
                    p.secondChromaQpOff = sextBits(w48 & 0x1fu, 5u);
                    // On IDR (I-slice), AppleVideoDecoder populateSliceRegisters (0x204dc) writes
                    // pps->weighted_pred_flag into slice+0x8c[7:6], NEVER weighted_bipred_idc!
                    p.weightedPred = (s8c >> 6) & 1u;
                    p.weightedBipred = 0u;
                    const int32_t sliceQpY = int32_t((s390 >> 10) & 0x7fu);
                    const uint32_t debIdc = ((s394 >> 17) & 1u) ? 0u : (((s394 >> 16) & 1u) ? 2u : 1u);
                    const int32_t alphaD2 = sextBits((s394 >> 8) & 0xfu, 4u);
                    const int32_t betaD2 = sextBits((s394 >> 12) & 0xfu, 4u);
                    const uint32_t bitRem = (s39c >> 15) & 7u;
                    p.l0DefaultM1 = (s04 >> 11) & 0xfu;
                    p.l1DefaultM1 = (s04 >> 7) & 0xfu;

                    bool solved = false;
                    const uint32_t relSlice0Off = (haveSlice0Off && slice0DataOff >= inOff) ? (slice0DataOff - inOff) : 0u;
                    if (foundVcl && firstVclType == 5u && relSlice0Off > firstVclOff + 1u) {
                        const uint32_t rawHdrBytes = relSlice0Off - (firstVclOff + 1u);
                        if (rawHdrBytes <= 64u && firstVclLen > 1u) {
                            uint8_t rbspHdr[64] = {};
                            uint32_t epbCnt = 0;
                            const uint32_t scanSpan = firstVclLen - 1u < 64u ? (firstVclLen - 1u) : 64u;
                            (void)stripEpb(rawIn + firstVclOff + 1u, rawHdrBytes, rbspHdr, sizeof rbspHdr, &epbCnt);
                            const uint32_t rbspHdrLen = stripEpb(rawIn + firstVclOff + 1u, scanSpan, rbspHdr, sizeof rbspHdr);
                            const uint32_t targetBits = (rawHdrBytes - epbCnt) * 8u + bitRem;
                            solved = solveAvcIdrHeader(rbspHdr, rbspHdrLen, targetBits,
                                                       p.cabac != 0u, sliceQpY, debIdc, alphaD2, betaD2, p,
                                                       hw->avcCands, 16u, hw->avcCandCount);
                        }
                    }
                    p.valid = true;
                    p.interVerified = false;
                    if (inDataSz > 0u && inDataSz + 256u <= 512u * 1024u && hw->avcCandCount > 1u) {
                        if (hw->avcIdrAnnexB) { IOFree(hw->avcIdrAnnexB, hw->avcIdrAnnexBLen); hw->avcIdrAnnexB = nullptr; hw->avcIdrAnnexBLen = 0; }
                        uint32_t idrLen = 0, pPos = 0;
                        while (pPos + 4u <= inDataSz) {
                            const uint32_t nl = rdBE32(rawIn + pPos);
                            pPos += 4u;
                            if (nl == 0u || nl > inDataSz - pPos) break;
                            idrLen += 4u + nl;
                            pPos += nl;
                        }
                        if (idrLen > 0u && idrLen <= 512u * 1024u) {
                            uint8_t *idrBuf = static_cast<uint8_t *>(IOMalloc(idrLen));
                            if (idrBuf) {
                                const uint32_t written = emitRawInAsAnnexB(idrBuf, idrLen);
                                if (written == idrLen) {
                                    hw->avcIdrAnnexB = idrBuf;
                                    hw->avcIdrAnnexBLen = idrLen;
                                } else {
                                    IOFree(idrBuf, idrLen);
                                }
                            }
                        }
                    }
                    if (p.chromaFmt != 1u) {
                        hw->unsupportedStream = true;
                        avdTrace("AVD H264 reject non-420 pid=%d cf=%u %ux%u",
                                 pid, p.chromaFmt, p.mbW * 16u, p.mbH * 16u);
                    } else {
                        const uint32_t psLen = packH264ParamSets(p, hwBuf, outCap);
                        if (psLen) {
                            hwLen += psLen;
                            hw->paramSetsSent = true;
                            hw->cacheParamSets(hwBuf, psLen);
                        }
                        avdTrace("AVD H264 synth sol=%d(n=%u) %ux%u crop=%ux%u cf=%u cab=%u 8x8=%u fn=%u pocT=%u poc=%u bf=%u deb=%u wp=%u q=%d ps=%u",
                                 solved ? 1 : 0, hw->avcCandCount, p.mbW * 16u, p.mbH * 16u, p.cropW, p.cropH,
                                 p.chromaFmt, p.cabac, p.transform8x8, p.log2MaxFnM4, p.pocType, p.log2MaxPocM4,
                                 p.bottomFieldPocPresent, p.deblockCtrlPresent, p.weightedPred, p.picInitQpM26, psLen);
                    }
                } else {
                    // Canonical HEVC SPS/PPS synthesis paired with per-slice header rewriting from decBuf.
                    // This completely eliminates SPS/PPS mismatches (log2_max_pic_order_cnt_lsb_minus4,
                    // num_short_term_ref_pic_sets, l0/l1 defaults, temporal_mvp, sao, deblock, initQp).
                    HevcSynthParams &p = hw->hevcParams;
                    const uint32_t w34 = rdU32(db, 0x34u);
                    const uint32_t w38 = rdU32(db, 0x38u);
                    const uint32_t w3c = rdU32(db, 0x3cu);
                    const uint32_t w40 = rdU32(db, 0x40u);
                    const uint32_t w60 = rdU32(db, 0x60u);
                    const uint32_t w68 = rdU32(db, 0x68u);
                    const uint32_t w6c = rdU32(db, 0x6cu);
                    const uint32_t w30c = rdU32(db, 0x30cu);
                    const uint8_t *sl = db + 0xbccu;
                    const uint32_t s04 = rdU32(sl, 0x04u);
                    const uint32_t s84 = rdU32(sl, 0x84u);
                    const uint32_t s14c = rdU32(sl, 0x14cu);
                    const uint32_t st0 = (s04 >> 16) & 3u;

                    p.codedW = ((w34 & 0x1fffu) + 1u) * 8u;
                    p.codedH = (((w34 >> 16) & 0x1fffu) + 1u) * 8u;
                    p.amp = w38 & 1u;
                    p.maxTfIntra = (w38 >> 1) & 7u;
                    p.maxTfInter = (w38 >> 4) & 7u;
                    const uint32_t log2MaxTbM2 = (w38 >> 7) & 3u;
                    p.log2MinTbM2 = (w38 >> 9) & 3u;
                    p.log2DiffMaxMinTb = log2MaxTbM2 >= p.log2MinTbM2 ? (log2MaxTbM2 - p.log2MinTbM2) : 0u;
                    const uint32_t log2CtbM3 = (w38 >> 11) & 3u;
                    p.log2MinCbM3 = (w38 >> 13) & 3u;
                    p.log2DiffMaxMinCb = log2CtbM3 >= p.log2MinCbM3 ? (log2CtbM3 - p.log2MinCbM3) : 0u;
                    p.bdChroma = (w38 >> 15) & 0xfu;
                    p.bdLuma = (w38 >> 19) & 0xfu;
                    p.sepPlane = (w38 >> 23) & 1u;
                    p.chromaFmt = (w38 >> 24) & 3u;
                    p.pcm = (w3c >> 12) & 1u;
                    if (p.pcm) {
                        const uint32_t pcmMaxM3 = w3c & 3u;
                        p.pcmLog2MinM3 = (w3c >> 2) & 3u;
                        p.pcmLog2Diff = pcmMaxM3 >= p.pcmLog2MinM3 ? (pcmMaxM3 - p.pcmLog2MinM3) : 0u;
                        p.pcmBdChroma = (w3c >> 4) & 0xfu;
                        p.pcmBdLuma = (w3c >> 8) & 0xfu;
                        p.pcmLoopFilterDis = (s14c >> 19) & 1u;
                    }
                    p.strongIntra = (w40 >> 9) & 1u;
                    p.cropW = (w60 & 0xffffu) + 1u;
                    p.cropH = (w60 >> 16) + 1u;
                    const uint32_t rawLpm = (w68 >> 9) & 7u;
                    const uint32_t maxLpmM2 = log2CtbM3 + 1u; // H.265 §7.4.3.3.1: <= CtbLog2SizeY - 2
                    p.log2ParallelMergeM2 = (rawLpm > maxLpmM2)
                        ? ((rawLpm >= 2u && rawLpm - 2u <= maxLpmM2) ? (rawLpm - 2u) : maxLpmM2)
                        : rawLpm;
                    p.wpp = (w68 >> 12) & 1u;
                    p.tilesEn = (w68 >> 13) & 1u;
                    p.transquantBypass = (w68 >> 14) & 1u;
                    const uint32_t ctbMinusDiff = (w68 >> 15) & 3u;
                    p.cuQpDeltaEn = (w68 >> 17) & 1u;
                    p.diffCuQpDeltaDepth = (p.cuQpDeltaEn && log2CtbM3 >= ctbMinusDiff)
                                           ? (log2CtbM3 - ctbMinusDiff) : 0u;
                    p.transformSkip = (w68 >> 18) & 1u;
                    p.constrainedIntra = (w68 >> 19) & 1u;
                    p.signDataHiding = (w68 >> 20) & 1u;
                    p.numTileCols = w30c & 0xffffu;
                    p.numTileRows = w30c >> 16;
                    if (p.numTileCols > 1u || p.numTileRows > 1u) p.tilesEn = 1u;
                    p.tileUniform = true;
                    if (p.tilesEn && p.numTileCols <= 24u && p.numTileRows <= 24u) {
                        const uint32_t ctbSz = 1u << (log2CtbM3 + 3u);
                        const uint32_t picWCtb = (p.codedW + ctbSz - 1u) / ctbSz;
                        const uint32_t picHCtb = (p.codedH + ctbSz - 1u) / ctbSz;
                        for (uint32_t c = 0; c < p.numTileCols; ++c) {
                            const uint16_t b0 = rdU16(db, 0x310u + c * 2u);
                            const uint16_t b1 = rdU16(db, 0x310u + (c + 1u) * 2u);
                            p.tileColWidths[c] = (b1 > b0) ? uint16_t(b1 - b0) : 1u;
                            const uint32_t expW = ((c + 1u) * picWCtb) / p.numTileCols - (c * picWCtb) / p.numTileCols;
                            if (p.tileColWidths[c] != expW) p.tileUniform = false;
                        }
                        for (uint32_t r = 0; r < p.numTileRows; ++r) {
                            const uint16_t b0 = rdU16(db, 0x33au + r * 2u);
                            const uint16_t b1 = rdU16(db, 0x33au + (r + 1u) * 2u);
                            p.tileRowHeights[r] = (b1 > b0) ? uint16_t(b1 - b0) : 1u;
                            const uint32_t expH = ((r + 1u) * picHCtb) / p.numTileRows - (r * picHCtb) / p.numTileRows;
                            if (p.tileRowHeights[r] != expH) p.tileUniform = false;
                        }
                    }
                    p.crQpOff = sextBits(w6c & 0x1fu, 5u);
                    p.cbQpOff = sextBits((w6c >> 5) & 0x1fu, 5u);
                    p.loopAcrossTiles = (s14c >> 18) & 1u;
                    p.weightedPred = (st0 == 1u) ? ((s84 >> 6) & 1u) : 0u;
                    p.weightedBipred = (st0 == 0u) ? ((s84 >> 6) & 1u) : 0u;

                    // Enable canonical SPS/PPS + per-slice header rewriting whenever slice0DataOff is available.
                    p.rewriteSlices = hevcHaveSliceOff[0];
                    if (p.rewriteSlices) {
                        p.log2MaxPocM4 = 12u;
                        p.longTermPresent = 1u;
                        p.sao = 1u;
                        p.tempMvp = 1u;
                        p.ppsId = 0u;
                        p.cabacInitPresent = 1u;
                        p.l0DefaultM1 = 0u;
                        p.l1DefaultM1 = 0u;
                        p.initQpM26 = 0;
                        p.sliceChromaQp = 1u;
                        p.loopAcrossSlices = 1u;
                        p.deblockCtrlPresent = 1u;
                        p.deblockOverride = 1u;
                        p.listsModPresent = 1u;
                    } else {
                        p.log2MaxPocM4 = 4u;
                        p.longTermPresent = 0u;
                        p.sao = (((s14c >> 6) & 3u) != 0u || (s04 & 1u) != 0u) ? 1u : 0u;
                        p.tempMvp = (firstVclType >= 16u && firstVclType <= 23u) ? 1u : ((w68 >> 21) & 1u);
                        p.loopAcrossSlices = (s14c >> 17) & 1u;
                        p.listsModPresent = 0u;
                    }
                    p.valid = true;
                    if (p.chromaFmt != 1u) {
                        hw->unsupportedStream = true;
                        avdTrace("AVD HEVC reject non-420 pid=%d cf=%u %ux%u bd=%u",
                                 pid, p.chromaFmt, p.codedW, p.codedH, 8u + p.bdLuma);
                    } else {
                        const uint32_t psLen = packHevcParamSets(p, hwBuf, outCap);
                        if (psLen) {
                            hwLen += psLen;
                            hw->paramSetsSent = true;
                            hw->cacheParamSets(hwBuf, psLen);
                        }
                        avdTrace("AVD HEVC synth rw=%d %ux%u cf=%u bd=%u ctb=%u lpm=%u/%u wpp=%u cuQp=%u/%u sh=%u ts=%u tiles=%ux%u(u=%d) slOff=%u ps=%u",
                                 p.rewriteSlices ? 1 : 0, p.codedW, p.codedH, p.chromaFmt, 8u + p.bdLuma,
                                 1u << (log2CtbM3 + 3u), p.log2ParallelMergeM2, rawLpm,
                                 p.wpp, p.cuQpDeltaEn, p.diffCuQpDeltaDepth, p.signDataHiding, p.transformSkip,
                                 p.numTileCols, p.numTileRows, p.tileUniform ? 1 : 0,
                                 hevcHaveSliceOff[0] ? hevcSliceDataOff[0] : 0u, psLen);
                    }
                }
            }
        }

        // On H.264 non-IDR slices, verify synthesized SPS/PPS against exact slice0DataOff (first inter-slice)
        // and dynamically refine PPS fields that AppleVideoDecoder omits on IDR (weighted_bipred_idc on B-slices,
        // and num_ref_idx_l0/l1_default_active_minus1 whenever num_ref_idx_active_override_flag == 0).
        if (!hasInbandSps && hw->paramSetsSent && codec == 1u && foundVcl && firstVclType == 1u && firstVclLen > 1u &&
            decBufVA > 0x10000ULL && decBufSz >= 0xe00u) {
            uint32_t s04 = 0, s8c = 0, s39x[4] = {};
            if (copyFromTask(owner, decBufVA + 0x8b0u + 0x04u, &s04, 4u) &&
                copyFromTask(owner, decBufVA + 0x8b0u + 0x8cu, &s8c, 4u) &&
                copyFromTask(owner, decBufVA + 0x8b0u + 0x390u, s39x, sizeof s39x)) {
                AvcSynthParams &p = hw->avcParams;
                const uint32_t nalRefIdc = (rawIn[firstVclOff] >> 5) & 3u;
                const uint32_t wantL0 = (s04 >> 11) & 0xfu;
                const uint32_t wantL1 = (s04 >> 7) & 0xfu;
                const uint32_t wantCi = (s04 >> 5) & 3u;
                const uint32_t wpBits = (s8c >> 6) & 3u;
                const int32_t sliceQpY = int32_t((s39x[0] >> 10) & 0x7fu);
                const uint32_t debIdc = ((s39x[1] >> 17) & 1u) ? 0u : (((s39x[1] >> 16) & 1u) ? 2u : 1u);
                const int32_t alphaD2 = sextBits((s39x[1] >> 8) & 0xfu, 4u);
                const int32_t betaD2 = sextBits((s39x[1] >> 12) & 0xfu, 4u);
                const uint32_t bitRem = (s39x[3] >> 15) & 7u;

                uint8_t rbspHdr[64] = {};
                const uint32_t scanSpan = firstVclLen - 1u < 64u ? (firstVclLen - 1u) : 64u;
                const uint32_t rbspLen = stripEpb(rawIn + firstVclOff + 1u, scanSpan, rbspHdr, sizeof rbspHdr);

                BitReader brSt = {rbspHdr, rbspLen * 8u, 0, false};
                (void)brSt.getUE(); // first_mb_in_slice
                const uint32_t st = brSt.getUE();
                const uint32_t stMod = st % 5u;
                bool spsDirty = false;
                bool ppsDirty = false;

                if (!brSt.err && st <= 9u) {
                    if (stMod == 0u && p.weightedPred != (wpBits & 1u)) {
                        p.weightedPred = wpBits & 1u;
                        ppsDirty = true;
                    } else if (stMod == 1u && p.weightedBipred != wpBits) {
                        p.weightedBipred = wpBits;
                        ppsDirty = true;
                    }

                    // 1. Verify IDR-solved candidate against first inter-slice exact slice0DataOff
                    const uint32_t relSlice0Off = (haveSlice0Off && slice0DataOff >= inOff) ? (slice0DataOff - inOff) : 0u;
                    if (!p.interVerified && relSlice0Off > firstVclOff + 1u) {
                        const uint32_t rawHdrBytes = relSlice0Off - (firstVclOff + 1u);
                        if (rawHdrBytes <= 64u) {
                            uint8_t tmpBuf[64] = {};
                            uint32_t epbCnt = 0;
                            (void)stripEpb(rawIn + firstVclOff + 1u, rawHdrBytes, tmpBuf, sizeof tmpBuf, &epbCnt);
                            const uint32_t targetBits = (rawHdrBytes - epbCnt) * 8u + bitRem;
                            bool ovFlag = true;
                            bool curOk = matchAvcInterHeader(rbspHdr, rbspLen, targetBits, nalRefIdc,
                                                             p.cabac != 0u, p.chromaFmt,
                                                             p.log2MaxFnM4, p.pocType, p.log2MaxPocM4,
                                                             p.bottomFieldPocPresent, p.deblockCtrlPresent,
                                                             p.picInitQpM26, p.weightedPred, p.weightedBipred,
                                                             sliceQpY, wantL0, wantL1, wantCi, debIdc, alphaD2, betaD2,
                                                             ovFlag);
                            if (!curOk && hw->avcCandCount > 1u) {
                                for (unsigned ci = 1u; ci < hw->avcCandCount; ++ci) {
                                    const AvcIdrCand &c = hw->avcCands[ci];
                                    if (matchAvcInterHeader(rbspHdr, rbspLen, targetBits, nalRefIdc,
                                                            p.cabac != 0u, p.chromaFmt,
                                                            c.log2MaxFnM4, c.pocType, c.log2MaxPocM4,
                                                            c.bottomFieldPocPresent, c.deblockCtrlPresent,
                                                            c.picInitQpM26, p.weightedPred, p.weightedBipred,
                                                            sliceQpY, wantL0, wantL1, wantCi, debIdc, alphaD2, betaD2,
                                                            ovFlag)) {
                                        if (p.log2MaxFnM4 != c.log2MaxFnM4 || p.pocType != c.pocType ||
                                            p.log2MaxPocM4 != c.log2MaxPocM4) {
                                            spsDirty = true;
                                        } else {
                                            ppsDirty = true;
                                        }
                                        p.log2MaxFnM4 = c.log2MaxFnM4;
                                        p.pocType = c.pocType;
                                        p.log2MaxPocM4 = c.log2MaxPocM4;
                                        p.bottomFieldPocPresent = c.bottomFieldPocPresent;
                                        p.deblockCtrlPresent = c.deblockCtrlPresent;
                                        p.picInitQpM26 = c.picInitQpM26;
                                        avdTrace("AVD H264 inter-fix idx=%u fn=%u pocT=%u poc=%u bf=%u deb=%u q=%d sps=%d",
                                                 ci, p.log2MaxFnM4, p.pocType, p.log2MaxPocM4,
                                                 p.bottomFieldPocPresent, p.deblockCtrlPresent, p.picInitQpM26,
                                                 spsDirty ? 1 : 0);
                                        break;
                                    }
                                }
                            }
                        }
                        p.interVerified = true;
                        if (spsDirty && hw->avcIdrAnnexB && hw->avcIdrAnnexBLen > 0u) {
                            // Re-seed Iris33 DPB with corrected SPS+PPS+cached IDR silently before this inter-slice.
                            const uint32_t seedCap = hw->avcIdrAnnexBLen + 256u;
                            uint8_t *seedBuf = static_cast<uint8_t *>(IOMalloc(seedCap));
                            if (seedBuf) {
                                const uint32_t psN = packH264ParamSets(p, seedBuf, seedCap);
                                if (psN && psN + hw->avcIdrAnnexBLen <= seedCap) {
                                    memcpy(seedBuf + psN, hw->avcIdrAnnexB, hw->avcIdrAnnexBLen);
                                    (void)hw->enqueueFrame(0xffffffffu, 0u, seedBuf, psN + hw->avcIdrAnnexBLen, seedCap);
                                    spsDirty = false;
                                    ppsDirty = false;
                                } else {
                                    IOFree(seedBuf, seedCap);
                                }
                            }
                        }
                        if (hw->avcIdrAnnexB) {
                            IOFree(hw->avcIdrAnnexB, hw->avcIdrAnnexBLen);
                            hw->avcIdrAnnexB = nullptr;
                            hw->avcIdrAnnexBLen = 0;
                        }
                    }

                    // 2. Check num_ref_idx_active_override_flag == 0 on P/B slices to learn exact PPS default ref counts
                    if (stMod == 0u || stMod == 1u) {
                        BitReader brOv = {rbspHdr, rbspLen * 8u, brSt.pos, false};
                        (void)brOv.getUE(); // pps_id
                        (void)brOv.getBits(p.log2MaxFnM4 + 4u); // frame_num
                        if (p.pocType == 0u) {
                            (void)brOv.getBits(p.log2MaxPocM4 + 4u); // pic_order_cnt_lsb
                            if (p.bottomFieldPocPresent) (void)brOv.getSE(); // delta_pic_order_cnt_bottom
                        }
                        if (stMod == 1u) (void)brOv.getBits(1u); // direct_spatial_mv_pred_flag
                        const uint32_t ov = brOv.getBits(1u);
                        if (!brOv.err && ov == 0u) {
                            if (p.l0DefaultM1 != wantL0) {
                                p.l0DefaultM1 = wantL0;
                                ppsDirty = true;
                            }
                            if (stMod == 1u && p.l1DefaultM1 != wantL1) {
                                p.l1DefaultM1 = wantL1;
                                ppsDirty = true;
                            }
                        }
                    }
                }

                if (spsDirty) {
                    const uint32_t psLen = packH264ParamSets(p, hwBuf, outCap);
                    if (psLen) {
                        hwLen += psLen;
                        hw->cacheParamSets(hwBuf, psLen);
                        avdTrace("AVD H264 re-emit SPS+PPS fn=%u poc=%u bf=%u wp=%u wbp=%u l0=%u l1=%u ps=%u",
                                 p.log2MaxFnM4, p.log2MaxPocM4, p.bottomFieldPocPresent,
                                 p.weightedPred, p.weightedBipred, p.l0DefaultM1, p.l1DefaultM1, psLen);
                    }
                } else if (ppsDirty) {
                    const uint32_t psLen = packH264PpsOnly(p, hwBuf, outCap);
                    if (psLen) {
                        hwLen += psLen;
                        uint8_t fullPs[256];
                        const uint32_t fullN = packH264ParamSets(p, fullPs, sizeof fullPs);
                        if (fullN) hw->cacheParamSets(fullPs, fullN);
                        avdTrace("AVD H264 re-emit PPS wp=%u wbp=%u l0=%u l1=%u ps=%u",
                                 p.weightedPred, p.weightedBipred, p.l0DefaultM1, p.l1DefaultM1, psLen);
                    }
                }
            }
        }

        // HEVC canonical slice-header rewriter: rewrites every VCL slice header from AppleVideoDecoder's
        // decBuf (0x15c active DPB diffPocs + 0xbcc + s*0x170 slice registers) and appends raw CABAC bytes.
        bool hevcRewritten = false;
        if (!hasInbandSps && hw->paramSetsSent && codec == 2u && hw->hevcParams.rewriteSlices &&
            foundVcl && hevcHaveSliceOff[0] && decBufVA > 0x10000ULL && decBufSz >= 0xe00u) {
            uint16_t numSlicesHdr = 1u;
            (void)copyFromTask(owner, decBufVA + 0x1au, &numSlicesHdr, sizeof numSlicesHdr);
            uint32_t numSlices = numSlicesHdr > 0u ? uint32_t(numSlicesHdr) : 1u;
            if (numSlices > 8u) numSlices = 8u;
            uint32_t dbNeed = 0xbccu + numSlices * 0x170u;
            if (dbNeed < 0xe00u) dbNeed = 0xe00u;
            if (dbNeed > decBufSz) dbNeed = decBufSz;

            uint8_t *db = ensureDecBufScratch(dbNeed);
            if (!hevcScratch) hevcScratch = static_cast<HevcRewriteScratch *>(IOMalloc(sizeof(HevcRewriteScratch)));
            HevcRewriteScratch *sc = hevcScratch;
            if (db && sc && copyFromTask(owner, decBufVA, db, dbNeed)) {
                HevcSynthParams &p = hw->hevcParams;
                const uint8_t *sl0 = db + 0xbccu;
                const uint32_t s04_0 = rdU32(sl0, 0x04u);
                const uint32_t s84_0 = rdU32(sl0, 0x84u);
                const uint32_t st0 = (s04_0 >> 16) & 3u;
                const uint32_t wpEn0 = (s84_0 >> 6) & 1u;

                // Dynamically update PPS weighted_pred / weighted_bipred if enabled on first P/B slice
                bool ppsChanged = false;
                if (st0 == 1u && wpEn0 != p.weightedPred) { p.weightedPred = wpEn0; ppsChanged = true; }
                else if (st0 == 0u && wpEn0 != p.weightedBipred) { p.weightedBipred = wpEn0; ppsChanged = true; }
                if (ppsChanged) {
                    const uint32_t psLen = packHevcPpsOnly(p, hwBuf + hwLen, outCap - hwLen);
                    if (psLen) {
                        hwLen += psLen;
                        uint8_t fullPs[512];
                        const uint32_t fullN = packHevcParamSets(p, fullPs, sizeof fullPs);
                        if (fullN) hw->cacheParamSets(fullPs, fullN);
                        avdTrace("AVD HEVC re-emit PPS wp=%u wbp=%u psLen=%u", p.weightedPred, p.weightedBipred, psLen);
                    }
                }

                // 1. Read active reference pictures from decBuf + 0x15c[0..7]
                const uint32_t wRef0 = rdU32(db, 0x15cu);
                uint32_t numActive = (wRef0 & 0x01000000u) ? (((wRef0 >> 28) & 0xfu) + 1u) : 0u;
                if (numActive > 8u) numActive = 8u;
                int32_t actDiffPoc[8] = {};
                uint8_t actLongTerm[8] = {};
                for (uint32_t i = 0; i < numActive; ++i) {
                    const uint32_t w = rdU32(db, 0x15cu + i * 4u);
                    actDiffPoc[i] = sextBits(w & 0x1ffffu, 17u); // currPoc - refPoc[i]
                    actLongTerm[i] = uint8_t((w >> 17) & 1u);
                }

                // 2. Reconstruct exact currPoc from IDR reset or DPB reference POC + diffPoc
                int32_t currPoc = 0;
                bool matchedPoc = false;
                if (firstVclType == 19u || firstVclType == 20u) {
                    currPoc = 0;
                    matchedPoc = true;
                    memset(hw->hevcDpb, 0, sizeof hw->hevcDpb);
                    hw->hevcMaxPoc = 0;
                    hw->hevcHavePoc = true;
                } else if (numActive > 0u) {
                    for (uint32_t i = 0; i < numActive && !matchedPoc; ++i) {
                        for (unsigned d = 0; d < 16u; ++d) {
                            const AvdIrisDec::HevcDpbSlot &ds = hw->hevcDpb[d];
                            if (!ds.used) continue;
                            if ((hevcRefKeyA[i] && ds.keyA == hevcRefKeyA[i]) ||
                                (hevcRefKeyB[i] && ds.keyB == hevcRefKeyB[i])) {
                                currPoc = ds.poc + actDiffPoc[i];
                                matchedPoc = true;
                                break;
                            }
                        }
                    }
                    if (!matchedPoc) {
                        currPoc = hw->hevcHavePoc ? (hw->hevcLastPoc + 1) : 0;
                    }
                } else {
                    currPoc = hw->hevcHavePoc ? (hw->hevcMaxPoc + 1) : 0;
                    matchedPoc = true;
                }

                // 3. Build inline ST-RPS (active used=1 + live DPB StFoll used=0) and LT list
                const uint32_t maxDpbM1 = (p.codedW * p.codedH > 2097152u) ? 5u : 6u;
                HevcRpsEntry allSt[16] = {};
                uint32_t stCnt = 0;
                HevcLtEntry ltList[8] = {};
                uint32_t ltCnt = 0;

                if (firstVclType != 19u && firstVclType != 20u) {
                    for (uint32_t i = 0; i < numActive; ++i) {
                        const int32_t dPoc = -actDiffPoc[i]; // refPoc - currPoc
                        if (dPoc == 0) continue;
                        if (actLongTerm[i]) {
                            if (ltCnt < 8u) {
                                ltList[ltCnt++] = {uint32_t(currPoc + dPoc) & 0xffffu, 1u, uint8_t(i)};
                            }
                        } else {
                            bool dup = false;
                            for (uint32_t k = 0; k < stCnt; ++k) {
                                if (allSt[k].deltaPoc == dPoc) { dup = true; break; }
                            }
                            if (!dup && stCnt < 16u) {
                                allSt[stCnt++] = {dPoc, 1u, uint8_t(i)};
                            }
                        }
                    }

                    // Append live reference pictures from kernel DPB tracker as StFoll (used=0)
                    // so Iris33 never evicts references still needed by later frames in hierarchical B-GOPs.
                    int32_t follPocs[16] = {};
                    uint32_t follCnt = 0;
                    for (unsigned d = 0; d < 16u; ++d) {
                        const AvdIrisDec::HevcDpbSlot &ds = hw->hevcDpb[d];
                        if (!ds.used || !ds.isRef) continue;
                        if ((hevcCurKeyA && ds.keyA == hevcCurKeyA) ||
                            (hevcCurKeyB && ds.keyB == hevcCurKeyB)) continue;
                        if (ds.poc == currPoc) continue;
                        const int32_t dPoc = ds.poc - currPoc;
                        bool dup = false;
                        for (uint32_t k = 0; k < stCnt; ++k)
                            if (allSt[k].deltaPoc == dPoc) { dup = true; break; }
                        for (uint32_t k = 0; k < ltCnt && !dup; ++k)
                            if (ltList[k].pocLsb == (uint32_t(ds.poc) & 0xffffu)) { dup = true; break; }
                        for (uint32_t k = 0; k < follCnt && !dup; ++k)
                            if (follPocs[k] == ds.poc) { dup = true; break; }
                        if (!dup && follCnt < 16u) follPocs[follCnt++] = ds.poc;
                    }
                    // Sort follow refs by descending POC (keep newest refs, evict oldest/lowest POC first)
                    for (uint32_t a = 0; a < follCnt; ++a) {
                        for (uint32_t b = a + 1u; b < follCnt; ++b) {
                            if (follPocs[b] > follPocs[a]) {
                                const int32_t tmp = follPocs[a];
                                follPocs[a] = follPocs[b];
                                follPocs[b] = tmp;
                            }
                        }
                    }
                    const uint32_t totalUsed = stCnt + ltCnt;
                    const uint32_t maxFoll = (maxDpbM1 > totalUsed) ? (maxDpbM1 - totalUsed) : 0u;
                    const uint32_t addFoll = follCnt < maxFoll ? follCnt : maxFoll;
                    for (uint32_t f = 0; f < addFoll && stCnt < 16u; ++f) {
                        allSt[stCnt++] = {follPocs[f] - currPoc, 0u, 0xffu};
                    }
                }

                // Split ST-RPS into negative (increasing |deltaPoc|) and positive (increasing deltaPoc)
                HevcRpsEntry negRps[16] = {}, posRps[16] = {};
                uint32_t negCnt = 0, posCnt = 0;
                for (uint32_t k = 0; k < stCnt; ++k) {
                    if (allSt[k].deltaPoc < 0) negRps[negCnt++] = allSt[k];
                    else if (allSt[k].deltaPoc > 0) posRps[posCnt++] = allSt[k];
                }
                for (uint32_t a = 0; a < negCnt; ++a) {
                    for (uint32_t b = a + 1u; b < negCnt; ++b) {
                        if (-negRps[b].deltaPoc < -negRps[a].deltaPoc) {
                            HevcRpsEntry tmp = negRps[a]; negRps[a] = negRps[b]; negRps[b] = tmp;
                        }
                    }
                }
                for (uint32_t a = 0; a < posCnt; ++a) {
                    for (uint32_t b = a + 1u; b < posCnt; ++b) {
                        if (posRps[b].deltaPoc < posRps[a].deltaPoc) {
                            HevcRpsEntry tmp = posRps[a]; posRps[a] = posRps[b]; posRps[b] = tmp;
                        }
                    }
                }

                // 4. Rewrite all NALUs from rawIn into hwBuf
                uint32_t rwStartLen = hwLen;
                uint32_t pos = 0, vclIdx = 0;
                uint32_t dbgEp = 0;
                bool allOk = true;
                while (pos + 4u <= inDataSz) {
                    const uint32_t nlen = rdBE32(rawIn + pos);
                    pos += 4u;
                    if (nlen == 0u || nlen > inDataSz - pos) break;
                    const uint32_t nt = (rawIn[pos] >> 1) & 0x3fu;
                    if (nt <= 31u) {
                        const uint32_t si = vclIdx++;
                        const uint32_t slOff = 0xbccu + si * 0x170u;
                        if (si >= 8u || !hevcHaveSliceOff[si] || slOff + 0x170u > dbNeed) {
                            allOk = false;
                            break;
                        }
                        const uint32_t relDataOff = (hevcSliceDataOff[si] >= inOff)
                            ? (hevcSliceDataOff[si] - inOff) : hevcSliceDataOff[si];
                        uint32_t hdrRawBytes = 0u;
                        if (relDataOff >= pos + 2u && relDataOff < pos + nlen) {
                            hdrRawBytes = relDataOff - (pos + 2u);
                        } else if (!(p.tilesEn || p.wpp)) {
                            allOk = false;
                            break;
                        }
                        const uint8_t *sl = db + slOff;

                        // Resolve exact collocated_ref_idx from collocated MV buffer patch (0xd1c + si*0x170)
                        uint32_t colRefIdx = 0u;
                        if (hevcSliceColMvKey[si]) {
                            const uint32_t s04 = rdU32(sl, 0x04u);
                            const uint32_t st = (s04 >> 16) & 3u;
                            const uint32_t numL0 = ((s04 >> 11) & 0xfu) + 1u;
                            const uint32_t numL1 = (st == 0u) ? (((s04 >> 7) & 0xfu) + 1u) : 0u;
                            const uint32_t colFromL0 = (st == 0u) ? (((s04 >> 4) & 1u) ? 0u : 1u) : 1u;
                            int32_t colPoc = 0;
                            bool haveColPoc = false;
                            for (unsigned d = 0; d < 16u; ++d) {
                                if (hw->hevcDpb[d].used && hw->hevcDpb[d].colMvKey == hevcSliceColMvKey[si]) {
                                    colPoc = hw->hevcDpb[d].poc;
                                    haveColPoc = true;
                                    break;
                                }
                            }
                            if (haveColPoc) {
                                uint32_t targetAct = 0xffu;
                                for (uint32_t a = 0; a < numActive; ++a) {
                                    if (currPoc - actDiffPoc[a] == colPoc) { targetAct = a; break; }
                                }
                                if (targetAct != 0xffu) {
                                    const uint32_t listCnt = colFromL0 ? numL0 : numL1;
                                    const uint32_t listBase = colFromL0 ? 0u : numL0;
                                    for (uint32_t k = 0; k < listCnt; ++k) {
                                        if ((rdU32(sl, 0x08u + (listBase + k) * 4u) & 0xfu) == targetAct) {
                                            colRefIdx = k;
                                            break;
                                        }
                                    }
                                }
                            }
                        }

                        uint32_t epN = 0, usedHdr = 0;
                        const uint32_t outN = rewriteHevcSliceNal(
                            p, rawIn + pos, nlen, hdrRawBytes, sl, si == 0u, currPoc,
                            negRps, negCnt, posRps, posCnt, ltList, ltCnt, colRefIdx,
                            sc, hwBuf + hwLen, outCap - hwLen, &epN, &usedHdr);
                        if (!outN) { allOk = false; break; }
                        if (si == 0u) {
                            dbgEp = epN;
                            if (tc <= 4u && usedHdr != hdrRawBytes) {
                                avdTrace("AVD HEVC hdr-fix[%u] d20=%u d28=%u orig=%u->%u ep=%u cab=%u",
                                         tc, hevcSliceDataOff[0], hevcSliceOffD28[0],
                                         hdrRawBytes, usedHdr, epN, nlen - (2u + usedHdr));
                            }
                            if ((p.tilesEn || p.wpp) && epN == 0u && tc <= 4u) {
                                const uint32_t rLen = stripEpb(rawIn + pos + 2u, usedHdr, sc->origRbsp, sizeof sc->origRbsp);
                                const uint32_t t0 = rLen > 8u ? (rLen - 8u) : 0u;
                                uint8_t tb[8] = {};
                                for (uint32_t k = 0; k < 8u && t0 + k < rLen; ++k) tb[k] = sc->origRbsp[t0 + k];
                                avdTrace("AVD HEVC ep0[%u] pos=%u inOff=%u rel=%u hdr=%u rbsp=%u cab=%u tail=%02x%02x%02x%02x%02x%02x%02x%02x",
                                         tc, pos, inOff, relDataOff, usedHdr, rLen, nlen - (2u + usedHdr),
                                         tb[0], tb[1], tb[2], tb[3], tb[4], tb[5], tb[6], tb[7]);
                            }
                        }
                        hwLen += outN;
                    } else {
                        if (hwLen + 4u + nlen > outCap) { allOk = false; break; }
                        hwBuf[hwLen++] = 0; hwBuf[hwLen++] = 0; hwBuf[hwLen++] = 0; hwBuf[hwLen++] = 1;
                        memcpy(hwBuf + hwLen, rawIn + pos, nlen);
                        hwLen += nlen;
                    }
                    pos += nlen;
                }

                if (allOk && vclIdx > 0u) {
                    hevcRewritten = true;
                    // 5. Update kernel HEVC DPB tracker with current picture
                    const bool isRefPic = (firstVclType >= 16u && firstVclType <= 23u) || ((firstVclType & 1u) != 0u);
                    for (unsigned d = 0; d < 16u; ++d) {
                        if (!hw->hevcDpb[d].used) continue;
                        if ((hevcCurKeyA && hw->hevcDpb[d].keyA == hevcCurKeyA) ||
                            (hevcCurKeyB && hw->hevcDpb[d].keyB == hevcCurKeyB)) {
                            hw->hevcDpb[d] = {};
                        }
                    }
                    if (isRefPic && (hevcCurKeyA || hevcCurKeyB)) {
                        unsigned slot = 16u;
                        for (unsigned d = 0; d < 16u; ++d) {
                            if (!hw->hevcDpb[d].used) { slot = d; break; }
                        }
                        if (slot == 16u) {
                            slot = 0u;
                            for (unsigned d = 1u; d < 16u; ++d)
                                if (hw->hevcDpb[d].poc < hw->hevcDpb[slot].poc) slot = d;
                        }
                        hw->hevcDpb[slot] = {true, true, hevcCurKeyA, hevcCurKeyB, hevcCurColMvKey, currPoc};
                    }
                    hw->hevcLastPoc = currPoc;
                    if (!hw->hevcHavePoc || currPoc > hw->hevcMaxPoc) hw->hevcMaxPoc = currPoc;
                    hw->hevcHavePoc = true;

                    if (tc <= 8u) {
                        avdTrace("AVD HEVC rw[%u] nt=%u st=%u poc=%d(m=%d) act=%u rps=%u/%u/%u ep=%u sl=%u",
                                 tc, firstVclType, st0, currPoc, matchedPoc ? 1 : 0,
                                 numActive, negCnt, posCnt, ltCnt, dbgEp, vclIdx);
                    }
                } else {
                    hwLen = rwStartLen;
                    avdTrace("AVD HEVC rw-fallback[%u] nt=%u vcl=%u", tc, firstVclType, vclIdx);
                }
            }
        }

        if (!hevcRewritten && hwLen < outCap) {
            hwLen += emitRawInAsAnnexB(hwBuf + hwLen, outCap - hwLen);
        }
        if (foundVcl) {
            if (codec == 1u && firstVclType == 5u) isIdrFrame = true;
            else if (codec == 2u && (firstVclType == 19u || firstVclType == 20u)) isIdrFrame = true;
        }
    }
    } // end ScopedScratchLock

    if (tc <= 4u || (codec == 4u && tc <= 8u) || (frameHasTileOff && tc <= 12u)) {
        avdTrace("AVD sub[%u] pid=%d c=%u fn=%u se=%u idr=%d disp=%u tgt=%u ok=%d fmt=0x%x pl=%u %llux%llu bpr=%llu uvOff=%llu sz=%llu yAdd=%llu uvAdd=%llu t=%d p0=(0x%x,%u,%u) p1=(0x%x,%u,%u) hwLen=%u",
                 tc, pid, codec, frameNum, showExist, isIdrFrame ? 1 : 0, dispIosid, targetIosid, preOk ? 1 : 0,
                 preView.format, preView.planes, preView.plane[0].width, preView.plane[0].height,
                 preView.plane[0].bytesPerRow, preView.plane[1].offset, preView.size,
                 frameYOff, frameUVOff, frameHasTileOff ? 1 : 0,
                 dbgP0Cmd, dbgP0Sh, dbgP0Add, dbgP1Cmd, dbgP1Sh, dbgP1Add, hwLen);
    }

    if (hw->unsupportedStream) {
        IOFree(hwBuf, outCap);
        completeFrame(frameNum, 0x13c);
        return kIOReturnSuccess;
    }

    if (!hwLen || !hw->enqueueFrame(frameNum, targetIosid, hwBuf, hwLen, outCap,
                                    preOk ? &preView : nullptr, preAnchorPa, isIdrFrame,
                                    frameYOff, frameUVOff, frameHasTileOff)) {
        if (!hwLen) IOFree(hwBuf, outCap);
        completeFrame(frameNum, 0);
    }
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::handleDestroyDecoder(const uint8_t *, uint32_t, uint8_t *out, uint32_t &outSz) {
    if (out && outSz >= 0xdc8u) {
        memset(out, 0, 0xdc8u);
        outSz = 0xdc8u;
    }
    IOLockLock(clientLock);
    teardownSessionLocked();
    IOLockUnlock(clientLock);
    avdTrace("AVD destroyDec pid=%d", pid);
    return kIOReturnSuccess;
}

IOReturn AppleAVDUserClient::externalMethod(uint32_t sel, IOExternalMethodArguments *a,
                                            IOExternalMethodDispatch *, OSObject *, void *) {
    const uint8_t *in = static_cast<const uint8_t *>(a->structureInput);
    uint8_t *out = static_cast<uint8_t *>(a->structureOutput);
    uint32_t outSz = a->structureOutputSize;
    IOReturn r = kIOReturnUnsupported;
    switch (sel) {
    case 0: r = handleCreateDecoder(in, a->structureInputSize, out, outSz); break;
    case 1: r = handleDestroyDecoder(in, a->structureInputSize, out, outSz); break;
    case 2: r = handleSubmitDecode(in, a->structureInputSize, out, outSz); break;
    case 3: r = handleMapMemory(in, a->structureInputSize, out, outSz); break;
    case 4: r = handleUnmapMemory(in, a->structureInputSize, out, outSz); break;
    case 5: // _dumpDecoderState
    case 6: // _setCryptSession
        if (out && outSz >= 4u) { wrU32(out, 0, 0); outSz = 4u; }
        r = kIOReturnSuccess;
        break;
    case 7: r = handleGetDeviceType(out, outSz); break;
    case 8: r = handleSetCallback(a, in, a->structureInputSize, out, outSz); break;
    default:
        avdTrace("AVD unknown sel=%u inSz=%u outSz=%u", sel, a->structureInputSize, a->structureOutputSize);
        r = kIOReturnUnsupported;
        break;
    }
    a->structureOutputSize = outSz;
    return r;
}

IOReturn AppleAVDUserClient::clientClose() {
    IOLockLock(clientLock);
    teardownSessionLocked();
    IOLockUnlock(clientLock);
    surfCache.teardown();
    if (!isInactive()) terminate();
    return kIOReturnSuccess;
}

void AppleAVDUserClient::free() {
    if (clientLock) {
        IOLockLock(clientLock);
        teardownSessionLocked();
        IOLockUnlock(clientLock);
        IOLockFree(clientLock);
        clientLock = nullptr;
    }
    if (submitScratchLock) {
        IOLockLock(submitScratchLock);
        freeSubmitScratchLocked();
        IOLockUnlock(submitScratchLock);
        IOLockFree(submitScratchLock);
        submitScratchLock = nullptr;
    }
    if (mappings) { IODeleteData(mappings, AvdMapping, kMaxAvdMappings); mappings = nullptr; }
    surfCache.destroy();
    super::free();
}

// ============================================================================
// True Native macOS 27.3 AppleAVE2Driver / AppleAVE2UserClient (Qcom Iris33)
// ============================================================================

class AppleAVE2Driver : public IOService {
    OSDeclareDefaultStructors(AppleAVE2Driver)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOUserClientClass", "AppleAVE2UserClient");

        if (OSArray *a = makeAveChromaArray()) {
            setProperty("AVCEncoderChromaFormat", a);
            a->release();
        }
        if (OSArray *a = makeAveChromaArray()) {
            setProperty("HEVCEncoderChromaFormat", a);
            a->release();
        }
        if (OSDictionary *d = makeAveResCapsDict(128, 128, 4096, 2304)) {
            setProperty("IOAVEAVCEncoderCapabilities", d);
            d->release();
        }
        if (OSDictionary *d = makeAveResCapsDict(128, 128, 4096, 2304)) {
            setProperty("IOAVEHEVCEncoderCapabilities", d);
            d->release();
        }
        setProperty("AVCEncoderMaxPixelRate", 995328000ULL, 64);
        setProperty("HEVCEncoderMaxPixelRate", 995328000ULL, 64);

        registerService(kIOServiceSynchronous);
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleAVE2Driver, IOService)

class AppleAVE2UserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleAVE2UserClient)
    typedef IOUserClient super;

    task_t owner = TASK_NULL;
    int pid = 0;
    uint32_t clientType = 0;
    IOLock *clientLock = nullptr;
    SurfaceCache surfCache;
    EncSession *session = nullptr;
    bool hasCallback = false;
    io_user_reference_t asyncRef[kIOAsyncCalloutCount] = {};
    uint32_t callTraceCount = 0;

    void notifyClient(uint32_t err, uint32_t dataType, uint32_t ucIdx) {
        io_user_reference_t refCopy[kIOAsyncCalloutCount];
        bool ok = false;
        IOLockLock(clientLock);
        if (hasCallback) {
            memcpy(refCopy, asyncRef, sizeof refCopy);
            ok = true;
        }
        IOLockUnlock(clientLock);
        if (ok) {
            io_user_reference_t res[3] = {uint64_t(err), uint64_t(dataType), uint64_t(ucIdx)};
            sendAsyncResult64(refCopy, kIOReturnSuccess, res, 3);
        }
    }

    static void onEncNotify(void *ctx, uint32_t err, uint32_t dataType, uint32_t ucIdx) {
        static_cast<AppleAVE2UserClient *>(ctx)->notifyClient(err, dataType, ucIdx);
    }

    void teardownSessionLocked() {
        EncSession *s = session;
        session = nullptr;
        if (s) {
            IOLockUnlock(clientLock);
            s->teardown();
            delete s;
            IOLockLock(clientLock);
        }
    }

public:
    bool initWithTask(task_t task, void *token, UInt32 type, OSDictionary *props) override;
    bool start(IOService *provider) override;
    IOReturn clientClose() override;
    void free() override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *dispatch, OSObject *target, void *ref) override;
};
OSDefineMetaClassAndStructors(AppleAVE2UserClient, IOUserClient)

bool AppleAVE2UserClient::initWithTask(task_t task, void *token, UInt32 type, OSDictionary *props) {
    if (!super::initWithTask(task, token, type, props)) return false;
    owner = task;
    pid = proc_selfpid();
    clientType = uint32_t(type);
    clientLock = IOLockAlloc();
    avdTrace("AVE open pid=%d clientType=%u", pid, clientType);
    return clientLock && surfCache.init(task, pid);
}

bool AppleAVE2UserClient::start(IOService *provider) {
    if (!super::start(provider)) return false;
    __atomic_fetch_add(&qcom_iris_apple_video_stats[8], 1, __ATOMIC_RELAXED);
    return true;
}

IOReturn AppleAVE2UserClient::externalMethod(uint32_t sel, IOExternalMethodArguments *a,
                                             IOExternalMethodDispatch *, OSObject *, void *) {
    const uint8_t *in = static_cast<const uint8_t *>(a->structureInput);
    uint8_t *out = static_cast<uint8_t *>(a->structureOutput);
    const uint32_t inSz = a->structureInputSize;
    uint32_t outSz = a->structureOutputSize;

    IOLockLock(clientLock);
    const uint32_t tc = ++callTraceCount;
    IOLockUnlock(clientLock);

    if (out && outSz) memset(out, 0, outSz);

    if (tc <= 16u) {
        uint32_t w0 = (in && inSz >= 4) ? rdU32(in, 0) : 0;
        uint32_t w1 = (in && inSz >= 8) ? rdU32(in, 4) : 0;
        uint32_t w2 = (in && inSz >= 12) ? rdU32(in, 8) : 0;
        uint32_t w3 = (in && inSz >= 16) ? rdU32(in, 12) : 0;
        avdTrace("AVE sel=%u pid=%d ct=%u inSz=0x%x outSz=0x%x w=[%08x %08x %08x %08x]",
                 sel, pid, clientType, inSz, outSz, w0, w1, w2, w3);
    }

    switch (sel) {
    case 1: // IO_Open (in=0x768, out=0x38)
        if (!in || inSz < 0x768u || !out || outSz < 0x38u) return kIOReturnBadArgument;
        wrU64(out, 0x00, 0ULL);      // status = 0
        wrU32(out, 0x20, 0x10u);     // _E_AVE_DevID (valid 1..0x23)
        wrU64(out, 0x28, 0ULL);      // subIDFlag
        wrU32(out, 0x30, 1u);        // devRevision
        a->structureOutputSize = 0x38u;
        __atomic_fetch_add(&qcom_iris_apple_video_stats[9], 1, __ATOMIC_RELAXED);
        return kIOReturnSuccess;
    case 2: // IO_Close (in=0x28, out=0x20)
        IOLockLock(clientLock);
        teardownSessionLocked();
        IOLockUnlock(clientLock);
        a->structureOutputSize = outSz < 0x20u ? outSz : 0x20u;
        return kIOReturnSuccess;
    case 3: // IO_Config (async, in=0x38: fnPtr at +0x28, refcon at +0x30; out=0x20)
        if (a->asyncWakePort && in && inSz >= 0x38u) {
            const uint64_t fn = rdU64(in, 0x28u);
            const uint64_t ref = rdU64(in, 0x30u);
            IOLockLock(clientLock);
            memset(asyncRef, 0, sizeof asyncRef);
            if (a->asyncReference && a->asyncReferenceCount > 0u) {
                const uint32_t copyN = a->asyncReferenceCount < kIOAsyncCalloutCount ? a->asyncReferenceCount : kIOAsyncCalloutCount;
                for (uint32_t i = 0; i < copyN; ++i) asyncRef[i] = a->asyncReference[i];
            }
            setAsyncReference64(asyncRef, a->asyncWakePort, fn, ref, owner);
            hasCallback = (fn != 0ULL);
            IOLockUnlock(clientLock);
            avdTrace("AVE config pid=%d fn=0x%llx ref=0x%llx wake=%p", pid, fn, ref, a->asyncWakePort);
        }
        a->structureOutputSize = outSz < 0x20u ? outSz : 0x20u;
        return kIOReturnSuccess;
    case 4: { // IO_Prepare (in=0x12c10 via structureInputDescriptor, out=0x20)
        a->structureOutputSize = outSz < 0x20u ? outSz : 0x20u;
        return kIOReturnSuccess;
    }
    case 5: { // IO_Start (in=0x12c20 via structureInputDescriptor, out=0x150)
        uint64_t descLen = 0;
        uint32_t ucInfoIosid = 0, aveCodec = 1u, startIdx = 0, fpsHint = 30u, brHint = 0u;
        if (a->structureInputDescriptor) {
            descLen = a->structureInputDescriptor->getLength();
            if (a->structureInputDescriptor->prepare(kIODirectionOut) == kIOReturnSuccess) {
                uint8_t *hdr = static_cast<uint8_t *>(IOMallocZero(0x420u));
                if (hdr) {
                    const uint32_t rdLen = descLen < 0x420u ? uint32_t(descLen) : 0x420u;
                    a->structureInputDescriptor->readBytes(0, hdr, rdLen);
                    ucInfoIosid = rdU32(hdr, 0x28u);
                    aveCodec = rdU32(hdr, 0x398u); // SessionSettings + 0x58: 1=H264, 2=HEVC
                    fpsHint = rdU32(hdr, 0x35cu);
                    const uint32_t ss340 = rdU32(hdr, 0x340u);
                    const uint32_t ss344 = rdU32(hdr, 0x344u);
                    const uint32_t ss348 = rdU32(hdr, 0x348u);
                    const uint32_t ss350 = rdU32(hdr, 0x350u);
                    const uint32_t ss360 = rdU32(hdr, 0x360u);
                    const uint32_t ss364 = rdU32(hdr, 0x364u);
                    avdTrace("AVE SS codec=%u fps=%u [340=%x 344=%x 348=%x 350=%x 360=%x 364=%x]",
                             aveCodec, fpsHint, ss340, ss344, ss348, ss350, ss360, ss364);
                    IOFree(hdr, 0x420u);
                }
                if (descLen >= 0x12c1cu) {
                    a->structureInputDescriptor->readBytes(0x12c18u, &startIdx, 4u);
                }
                a->structureInputDescriptor->complete(kIODirectionOut);
            }
        }
        SurfaceView ucView = {};
        SurfaceMapRef *ucMap = nullptr;
        if (!ucInfoIosid || !surfCache.lookupAnyMapped(ucInfoIosid, ucView, ucMap)) {
            if (ucMap) ucMap->release();
            avdTrace("AVE START failed ucInfo lookup ios=%u len=0x%llx", ucInfoIosid, descLen);
            return kIOReturnBadArgument;
        }
        EncSession *s = new EncSession();
        if (!s || !s->startWorker(owner, &surfCache, aveCodec, ucView, ucMap, brHint, fpsHint, onEncNotify, this) ||
            !s->allocPools()) {
            if (ucMap) ucMap->release();
            avdTrace("AVE START failed pool/worker codec=%u ucIos=%u", aveCodec, ucInfoIosid);
            if (s) { s->teardown(); delete s; }
            return kIOReturnNoMemory;
        }
        // Publish CodedData[0..3] (+0xa84) and CodedHeader[0..3] (+0xafc) IOSurfaceIDs into UCInfo[startIdx]
        const uint64_t slotOff = uint64_t(startIdx) * kAveFrameInfoStride;
        uint32_t cdIds[kAvePoolCount] = {}, chIds[kAvePoolCount] = {};
        for (uint32_t i = 0; i < kAvePoolCount; ++i) {
            cdIds[i] = s->codedData[i].id;
            chIds[i] = s->codedHeader[i].id;
        }
        if (ucMap && ucMap->kva && slotOff + 0x1000u <= ucMap->size) {
            memcpy(ucMap->kva + slotOff + 0xa84u, cdIds, sizeof cdIds);
            memcpy(ucMap->kva + slotOff + 0xafcu, chIds, sizeof chIds);
            __asm__ volatile("dsb ish" ::: "memory");
        } else if (slotOff + 0x1000u <= ucView.size) {
            (void)copyToTask(owner, ucView.base + slotOff + 0xa84u, cdIds, sizeof cdIds);
            (void)copyToTask(owner, ucView.base + slotOff + 0xafcu, chIds, sizeof chIds);
        }
        if (ucMap) ucMap->release();
        IOLockLock(clientLock);
        teardownSessionLocked();
        session = s;
        IOLockUnlock(clientLock);
        avdTrace("AVE START ok pid=%d codec=%u ucIos=%u startIdx=%u cd=[%u,%u,%u,%u] ch=[%u,%u,%u,%u]",
                 pid, aveCodec, ucInfoIosid, startIdx,
                 cdIds[0], cdIds[1], cdIds[2], cdIds[3], chIds[0], chIds[1], chIds[2], chIds[3]);
        if (out && outSz >= 0x150u) {
            // Verified in AppleVideoEncoder.bundle AVE_USL_Drv_Start (0x195918) +
            // AVE_Perf_DecideInputQueueNum (0x5d56c):
            //   +0x20 = bestInputQueueNum (8 -> unlocks full STAGE_2 + CopyPool overlap!)
            //   +0x24 = minInputQueueNum  (1 -> preserves low-latency MaxFrameDelayCount=1 callers)
            //   +0x34 = codedData/codedHeader pool count (kAvePoolCount=8)
            wrU32(out, 0x20, kAveBestInputQueue);
            wrU32(out, 0x24, kAveMinInputQueue);
            wrU32(out, 0x34, kAvePoolCount);
            a->structureOutputSize = 0x150u;
        }
        notifyClient(0u, 5u, startIdx); // Notify(err=0, DataType_INIT=5, idx=startIdx)
        return kIOReturnSuccess;
    }
    case 6: // IO_Stop (in=0x30: ucIdx at +0x28, DataType=6)
    case 7: // IO_Process (in=0x30: ucIdx at +0x28, DataType=7)
    case 8: { // IO_Complete (in=0x30: ucIdx at +0x28, DataType=8)
        uint32_t ucIdx = 0;
        if (in && inSz >= 0x2cu) {
            ucIdx = rdU32(in, 0x28u);
        } else if (a->structureInputDescriptor && a->structureInputDescriptor->getLength() >= 0x2cu) {
            if (a->structureInputDescriptor->prepare(kIODirectionOut) == kIOReturnSuccess) {
                a->structureInputDescriptor->readBytes(0x28u, &ucIdx, 4u);
                a->structureInputDescriptor->complete(kIODirectionOut);
            }
        }
        if (sel == 7u) __atomic_fetch_add(&qcom_iris_apple_video_stats[10], 1, __ATOMIC_RELAXED);
        IOLockLock(clientLock);
        EncSession *s = session;
        IOLockUnlock(clientLock);
        if (!s || !s->ucInfo.base) {
            a->structureOutputSize = outSz < 0x20u ? outSz : 0x20u;
            return kIOReturnSuccess;
        }
        const uint64_t slotOff = uint64_t(ucIdx) * kAveFrameInfoStride;
        uint32_t dataType = (sel == 6u) ? 6u : ((sel == 8u) ? 8u : 7u);
        uint32_t frameNum = 0, yuvIosid = 0;
        if (s->ucInfoMap && s->ucInfoMap->kva && slotOff + 0x1000u <= s->ucInfoMap->size) {
            const uint8_t *sp = s->ucInfoMap->kva + slotOff;
            const uint32_t slotDt = rdU32(sp, 0x04u);
            if (slotDt) dataType = slotDt;
            frameNum = rdU32(sp, 0x28u);
            if (dataType == 7u) yuvIosid = rdU32(sp, 0x9ccu);
        } else if (slotOff + 0x1000u <= s->ucInfo.size) {
            const uint64_t slotBase = s->ucInfo.base + slotOff;
            uint32_t slotDt = 0;
            if (copyFromTask(owner, slotBase + 0x04u, &slotDt, 4u) && slotDt) dataType = slotDt;
            (void)copyFromTask(owner, slotBase + 0x28u, &frameNum, 4u);
            if (dataType == 7u) (void)copyFromTask(owner, slotBase + 0x9ccu, &yuvIosid, 4u);
        }
        EncSession::EncJob job = {};
        job.ucIdx = ucIdx;
        job.dataType = dataType;
        job.frameNum = frameNum;
        job.yuvIosid = yuvIosid;
        if (dataType == 7u && yuvIosid) {
            job.yuvValid = surfCache.lookupMapped(yuvIosid, job.yuv, job.yuvMap, false);
        }
        if (tc <= 20u) {
            avdTrace("AVE sel=%u pid=%d idx=%u dt=%u fn=%u yuv=%u ok=%d %llux%llu bpr=%llu uvOff=%llu fmt=0x%x",
                     sel, pid, ucIdx, dataType, frameNum, yuvIosid, job.yuvValid ? 1 : 0,
                     job.yuv.plane[0].width, job.yuv.plane[0].height,
                     job.yuv.plane[0].bytesPerRow, job.yuv.plane[1].offset, job.yuv.format);
        }
        if (!s->enqueueJob(job)) {
            if (job.yuvMap) job.yuvMap->release();
            notifyClient(1u, dataType, ucIdx);
        }
        a->structureOutputSize = outSz < 0x20u ? outSz : 0x20u;
        return kIOReturnSuccess;
    }
    case 9:  // IO_Flush
    case 10: // IO_Reset
        a->structureOutputSize = outSz < 0x20u ? outSz : 0x20u;
        return kIOReturnSuccess;
    case 11: // IO_Print
    case 12: // IO_PowerOn
    case 13: // IO_PowerOff
    case 14: // IO_StartUp
    case 15: // IO_ShutDown
        a->structureOutputSize = 0;
        return kIOReturnSuccess;
    default:
        return kIOReturnUnsupported;
    }
}

IOReturn AppleAVE2UserClient::clientClose() {
    IOLockLock(clientLock);
    teardownSessionLocked();
    IOLockUnlock(clientLock);
    surfCache.teardown();
    if (!isInactive()) terminate();
    return kIOReturnSuccess;
}

void AppleAVE2UserClient::free() {
    if (clientLock) {
        IOLockLock(clientLock);
        teardownSessionLocked();
        IOLockUnlock(clientLock);
        IOLockFree(clientLock);
        clientLock = nullptr;
    }
    surfCache.destroy();
    super::free();
}

// ============================================================================
// Late OSMetaClass registration + sysctls + service publication
// ============================================================================
#if !VT_NATIVE_KEXT
extern "C" void qcom_iris_late_init_AppleVideo(void) __asm__("__GLOBAL__sub_I_AppleVideo.cpp");
#endif

static int avd_stats_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[512];
    const uint32_t mCalls = irisVideoMatStat(0);
    const uint32_t mOk    = irisVideoMatStat(1);
    const uint32_t mFail  = irisVideoMatStat(2);
    const uint32_t mTotUs = irisVideoMatStat(3);
    const uint32_t mOrph  = irisVideoMatStat(5);
    const uint32_t mHooks = irisVideoMatStat(6);
    snprintf(buf, sizeof buf,
             "stage=%d dec(open=%d sess=%d in=%d out=%d direct=%d copy=%d ubwc=%u acp=%u err=%d) "
             "enc(open=%d sess=%d in=%d out=%d zc=%d cp=%u ubwc=%u err=%d) last_err=(%d,%d) "
             "ubwc_mode=%d coh=%d mat(rdy=%d c=%u/%u/%u avg=%uus orph=%u hook=%u) "
             "cp_us(fmt=0x%x tot=%u civac=%u cp=%u cvac=%u ch=%u/%u al=%u)",
             qcom_iris_apple_video_stats[0], qcom_iris_apple_video_stats[1], qcom_iris_apple_video_stats[2],
             qcom_iris_apple_video_stats[3], qcom_iris_apple_video_stats[4], qcom_iris_apple_video_stats[5],
             qcom_iris_apple_video_stats[6],
             __atomic_load_n(&qcom_iris_apple_video_ext_stats[0], __ATOMIC_RELAXED),
             __atomic_load_n(&qcom_iris_apple_video_ext_stats[1], __ATOMIC_RELAXED),
             qcom_iris_apple_video_stats[7], qcom_iris_apple_video_stats[8],
             qcom_iris_apple_video_stats[9], qcom_iris_apple_video_stats[10], qcom_iris_apple_video_stats[11],
             qcom_iris_apple_video_stats[12],
             __atomic_load_n(&qcom_iris_apple_video_ext_stats[2], __ATOMIC_RELAXED),
             __atomic_load_n(&qcom_iris_apple_video_ext_stats[3], __ATOMIC_RELAXED),
             qcom_iris_apple_video_stats[13],
             qcom_iris_apple_video_stats[14], qcom_iris_apple_video_stats[15],
             __atomic_load_n(&qcom_iris_apple_video_ubwc, __ATOMIC_RELAXED),
             irisCoherent() ? 1 : 0,
             irisVideoMaterializerReady() ? 1 : 0,
             mCalls, mOk, mFail, mOk ? (mTotUs / mOk) : 0u, mOrph, mHooks,
             __atomic_load_n(&gCopyProf.lastFmt, __ATOMIC_RELAXED),
             __atomic_load_n(&gCopyProf.lastTotalUs, __ATOMIC_RELAXED),
             __atomic_load_n(&gCopyProf.lastCivacUs, __ATOMIC_RELAXED),
             __atomic_load_n(&gCopyProf.lastCopyUs, __ATOMIC_RELAXED),
             __atomic_load_n(&gCopyProf.lastCvacUs, __ATOMIC_RELAXED),
             __atomic_load_n(&gCopyProf.lastMainChunks, __ATOMIC_RELAXED),
             CopyPool::kChunks,
             __atomic_load_n(&gCopyProf.lastAligned, __ATOMIC_RELAXED));
    return sysctl_io_string(req, buf, sizeof buf, 0, nullptr);
}

static int avd_ubwc_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    int32_t val = __atomic_load_n(&qcom_iris_apple_video_ubwc, __ATOMIC_RELAXED);
    int r = sysctl_io_number(req, val, sizeof(val), &val, nullptr);
    if (!r && req->newptr) {
        if (val < 0) val = 0;
        else if (val > 2) val = 2;
        __atomic_store_n(&qcom_iris_apple_video_ubwc, val, __ATOMIC_RELEASE);
    }
    return r;
}

static int avd_trace_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!gTraceLock) {
        char empty[2] = "";
        return sysctl_io_string(req, empty, sizeof empty, 0, nullptr);
    }
    char *snap = static_cast<char *>(IOMalloc(kTraceBufSize));
    if (!snap) return ENOMEM;
    IOLockLock(gTraceLock);
    const uint32_t len = gTracePos < kTraceBufSize ? gTracePos : (kTraceBufSize - 1u);
    memcpy(snap, gTraceBuf, len);
    snap[len] = '\0';
    IOLockUnlock(gTraceLock);
    int r = sysctl_io_string(req, snap, len + 1u, 0, nullptr);
    IOFree(snap, kTraceBufSize);
    return r;
}

static struct sysctl_oid avd_stats_oid;
static struct sysctl_oid avd_trace_oid;
static struct sysctl_oid avd_ubwc_oid;

int qcom_iris_apple_video_attach(void) {
    if (qcom_iris_apple_video_stats[0] != 0) return 0;

    uint32_t ubwcArg = 0;
    if (PE_parse_boot_argn("iris-ubwc", &ubwcArg, sizeof(ubwcArg))) {
        if (ubwcArg > 2u) ubwcArg = 2u;
        __atomic_store_n(&qcom_iris_apple_video_ubwc, int32_t(ubwcArg), __ATOMIC_RELEASE);
    }

    gSinkTableLock = IOLockAlloc();
    gTraceLock = IOLockAlloc();
    gDecSessLock = IOLockAlloc();
    if (!gSinkTableLock || !gTraceLock || !gDecSessLock) return -1;
    irisVideoRegisterCpuReaderCb(onVideoCpuReaderCb);
    gCopyPool.init();
    gAsyncCopyQueue.init();

    void *module = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!module) return -1;
#if !VT_NATIVE_KEXT
    qcom_iris_late_init_AppleVideo();
#endif
    if (OSMetaClass::postModLoad(module)) return -1;
    qcom_iris_apple_video_stats[0] = 1;

    avd_stats_oid.oid_parent = &sysctl__kern_children;
    avd_stats_oid.oid_number = OID_AUTO;
    avd_stats_oid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    avd_stats_oid.oid_name = "iris_apple_video_stats";
    avd_stats_oid.oid_handler = avd_stats_sysctl;
    avd_stats_oid.oid_fmt = "A";
    avd_stats_oid.oid_descr = "Qualcomm Iris native AppleAVD/AppleAVE2Driver telemetry";
    avd_stats_oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&avd_stats_oid);

    avd_trace_oid.oid_parent = &sysctl__kern_children;
    avd_trace_oid.oid_number = OID_AUTO;
    avd_trace_oid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    avd_trace_oid.oid_name = "iris_apple_video_trace";
    avd_trace_oid.oid_handler = avd_trace_sysctl;
    avd_trace_oid.oid_fmt = "A";
    avd_trace_oid.oid_descr = "Qualcomm Iris native AppleAVD/AppleAVE2Driver ABI trace";
    avd_trace_oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&avd_trace_oid);

    avd_ubwc_oid.oid_parent = &sysctl__kern_children;
    avd_ubwc_oid.oid_number = OID_AUTO;
    avd_ubwc_oid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    avd_ubwc_oid.oid_name = "iris_apple_video_ubwc";
    avd_ubwc_oid.oid_handler = avd_ubwc_sysctl;
    avd_ubwc_oid.oid_fmt = "I";
    avd_ubwc_oid.oid_descr = "Qualcomm Iris Video UBWC mode (0=linear, 1=auto, 2=force; requires board hooks)";
    avd_ubwc_oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&avd_ubwc_oid);

    uint32_t enabled = 1; // iris-apple-video=0 skips publishing AppleAVD/AppleAVE2Driver
    PE_parse_boot_argn("iris-apple-video", &enabled, sizeof enabled);
    if (!enabled) return 0;

    IOService *resources = IOService::getResourceService();
    if (!resources) return -1;

    bool published = false;
    if (findDecoderDevice() != ~0u) {
        AppleAVD *avd = OSTypeAlloc(AppleAVD);
        if (avd && avd->init() && avd->attach(resources)) {
            if (avd->start(resources)) {
                published = true;
            } else {
                avd->detach(resources);
            }
        }
        OSSafeReleaseNULL(avd);
    }

    if (findEncoderDevice() != ~0u) {
        AppleAVE2Driver *ave = OSTypeAlloc(AppleAVE2Driver);
        if (ave && ave->init() && ave->attach(resources)) {
            if (ave->start(resources)) {
                published = true;
            } else {
                ave->detach(resources);
            }
        }
        OSSafeReleaseNULL(ave);
    }

    if (published) {
        qcom_iris_apple_video_stats[0] = 2;
        IOLog("[qcom-iris-avd] Published native AppleAVD & AppleAVE2Driver (Qualcomm Iris)\n");
        return 0;
    }
    return -1;
}
