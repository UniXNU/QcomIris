// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS AppleAVD (AppleAVDUserClient) & AppleAVE2Driver (AppleAVE2UserClient) IOKit drivers
// backed by Qualcomm Iris VPU (VPU3.0 / VPU3.3 / HFI Gen2) via IrisMedia.h.
//
// Publishes stock Apple IOKit service/user-client classes directly driven by Apple's signed
// /System/Library/Video/Plug-Ins/AppleVideoDecoder.bundle and AppleVideoEncoder.bundle inside
// VTDecoderXPCService and VTEncoderXPCService (permitted natively by VTDecoderSandboxProfile.sb,
// VTEncoderSandboxProfile.sb, and browser GPU sandboxes such as Chrome with zero paravirtualization
// bridge, zero third-party VideoToolbox plug-ins, and zero sandbox workarounds).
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

extern "C" {
int proc_selfpid(void);
ipc_space_t get_task_ipcspace(task_t task);
kern_return_t mach_port_deallocate(ipc_space_t space, mach_port_name_t name);

// Telemetry exported via kern.iris_apple_video_stats
// [0]=stage (2=published), [1]=decOpens, [2]=decSessions, [3]=decFramesIn,
// [4]=decFramesOut, [5]=decDirectFrames, [6]=decCopyFrames, [7]=decErrors,
// [8]=encOpens, [9]=encSessions, [10]=encFramesIn, [11]=encFramesOut,
// [12]=encZeroCopyFrames, [13]=encErrors, [14]=lastErrStage, [15]=lastErrCode
volatile int32_t qcom_iris_apple_video_stats[16];
}

namespace {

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
    CidEncGopSize = 0x009909cb,
    CidEncBitrateMode = 0x009909ce,
    CidEncBitrate = 0x009909cf,
    CidEncBitratePeak = 0x009909d0,
    CidEncForceKeyFrame = 0x009909e5,
    CidEncEntropyMode = 0x00990a65,
    CidEncH264Profile = 0x00990a6b,
    CidEncHevcProfile = 0x00990b6d,
    CidEncHevcTier = 0x00990b6f,
    CidEncPrependSpsPpsToIdr = 0x00990b84,
    CidEncFrameRate = 0x00990f01,
    CidEncRealTime = 0x00990f02,
    CidEncFrameRateQ16 = 0x00990f03,
    CidEncQuality = 0x00990f04,
    CidEncColorInfo = 0x00990f05,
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

constexpr unsigned kOutputBuffers = 4;
constexpr unsigned kMaxCaptureBuffers = 16;
constexpr unsigned kCaptureInFlight = 6;
constexpr unsigned kMaxSurfaceCache = 64;
constexpr uint32_t kDecOutputBytes = 4u << 20;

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

struct SurfaceCache {
    IOLock *lock = nullptr;
    IOUserClient *surfaces = nullptr;
    IOUserClient *holder = nullptr;
    task_t task = TASK_NULL;
    int pid = 0;
    struct Entry { uint32_t id; SurfaceView view; uint64_t seq; } entries[kMaxSurfaceCache] = {};
    unsigned count = 0;
    uint64_t seq = 0;

    bool init(task_t t, int p) {
        task = t; pid = p;
        lock = IOLockAlloc();
        return lock != nullptr;
    }

    void teardown() {
        if (lock) IOLockLock(lock);
        if (surfaces) {
            surfaces->clientClose();
            OSSafeReleaseNULL(surfaces);
        }
        OSSafeReleaseNULL(holder);
        count = 0;
        seq = 0;
        if (lock) IOLockUnlock(lock);
    }

    void destroy() {
        teardown();
        if (lock) { IOLockFree(lock); lock = nullptr; }
    }

    bool lookup(uint32_t id, SurfaceView &view, bool preferHolder) {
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
                entries[count++] = {id, view, ++seq};
            } else {
                unsigned victim = 0;
                for (unsigned i = 1; i < kMaxSurfaceCache; ++i)
                    if (entries[i].seq < entries[victim].seq) victim = i;
                releaseSurfaceRef(surfaces, entries[victim].id);
                entries[victim] = {id, view, ++seq};
            }
        }
        IOLockUnlock(lock);
        return ok;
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
        if (ok && count < kMaxSurfaceCache) {
            entries[count++] = {id, view, ++seq};
        }
        IOLockUnlock(lock);
        return ok;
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

// --- Shared IrisMedia event routing table ---------------------------------------------------
struct MediaSessionSink {
    unsigned device = ~0u;
    uint32_t v4l2 = 0;
    bool active = false;
    IOLock *lock = nullptr;
    V4l2Event ring[64] = {};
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

void padMediaSink(void *context, const uint8_t *event, uint32_t size) {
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
        if (s->head - s->tail < 64) s->ring[s->head++ % 64] = e;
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
        iris_media_set_sink(d, padMediaSink, reinterpret_cast<void *>(uintptr_t(d)));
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
        iris_media_set_sink(d, padMediaSink, reinterpret_cast<void *>(uintptr_t(d)));
        dev = d;
        break;
    }
    return dev;
}

struct MappedBuf {
    uint64_t length = 0;
    IOBufferMemoryDescriptor *buffer = nullptr;
    IOMemoryDescriptor *memory = nullptr;   // Direct IOSurface memory descriptor
    uint8_t *bytes = nullptr;
    bool queued = false;
    uint64_t userToken = 0;
};

void unmapMappedBuf(MappedBuf &m) {
    if (m.buffer) { m.buffer->complete(); m.buffer->release(); }
    if (m.memory) { m.memory->complete(); m.memory->release(); }
    m = MappedBuf();
}

bool mapUserptrBuf(unsigned dev, uint32_t v4l2, uint32_t type, uint32_t index, MappedBuf &m) {
    V4l2Buffer b = {};
    b.index = index; b.type = type; b.memory = MemoryUserPtr; b.length = 1;
    int r = iris_media_ioctl(dev, v4l2, IocQuerybuf, &b, sizeof b, sizeof b);
    if (r || !b.plane.length) { recordErr(10, r ? r : -1); return false; }
    m.length = b.plane.length;
    m.buffer = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable),
        m.length, 16384);
    if (!m.buffer || m.buffer->prepare() != kIOReturnSuccess) {
        OSSafeReleaseNULL(m.buffer);
        recordErr(11, int32_t(m.length));
        return false;
    }
    m.bytes = static_cast<uint8_t *>(m.buffer->getBytesNoCopy());
    return true;
}

int queueMappedBuf(unsigned dev, uint32_t v4l2, V4l2Buffer &b, const MappedBuf &m) {
    b.memory = MemoryUserPtr;
    b.length = 1;
    b.plane.m = uint64_t(uintptr_t(m.bytes));
    b.plane.length = uint32_t(m.length);
    return iris_media_qbuf(dev, v4l2, &b, m.buffer ? static_cast<IOMemoryDescriptor *>(m.buffer) : m.memory);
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
    uint32_t codedW = 0, codedH = 0, cropW = 0, cropH = 0;
    uint32_t chromaFmt = 1, sepPlane = 0, bdLuma = 0, bdChroma = 0;
    uint32_t log2MinCbM3 = 0, log2DiffMaxMinCb = 3;
    uint32_t log2MinTbM2 = 0, log2DiffMaxMinTb = 3;
    uint32_t maxTfInter = 1, maxTfIntra = 1;
    uint32_t amp = 0, sao = 1, pcm = 0, strongIntra = 1, tempMvp = 1;
    uint32_t log2MaxPocM4 = 4; // standard 8-bit POC
    uint32_t ppsId = 0;
    uint32_t signDataHiding = 1, cabacInitPresent = 0;
    uint32_t l0DefaultM1 = 0, l1DefaultM1 = 0;
    int32_t initQpM26 = 0;
    uint32_t constrainedIntra = 0, transformSkip = 0, transquantBypass = 0;
    uint32_t cuQpDeltaEn = 1, diffCuQpDeltaDepth = 1;
    int32_t cbQpOff = 0, crQpOff = 0;
    uint32_t weightedPred = 0, weightedBipred = 0;
    uint32_t tilesEn = 0, numTileCols = 1, numTileRows = 1;
    uint32_t wpp = 0, deblockCtrlPresent = 0, deblockOverride = 0;
    uint32_t sliceChromaQp = 0;
    uint32_t loopAcrossSlices = 1, loopAcrossTiles = 1;
    uint32_t log2ParallelMergeM2 = 0;
};

// Solve HEVC IDR slice header flags (wpp, loopAcrossSlices, sliceChromaQp, deblockOverride)
// against the exact CABAC byte offset slice0DataOff provided by AppleVideoDecoder.
bool solveHevcIdrHeader(const uint8_t *rbsp, uint32_t rbspLen, uint32_t targetBytes,
                        uint32_t firstVclType, int32_t sliceQpY, HevcSynthParams &p) {
    if (!rbsp || !rbspLen || !targetBytes || targetBytes > rbspLen) return false;
    const uint32_t targetBits = targetBytes * 8u;
    const uint32_t loopChoices[2] = {p.loopAcrossSlices & 1u, (p.loopAcrossSlices & 1u) ^ 1u};
    const uint32_t wppChoices[2] = {p.wpp & 1u, (p.wpp & 1u) ^ 1u};

    for (uint32_t sc = 0; sc <= 1u; ++sc) {
        for (uint32_t dov = 0; dov <= 1u; ++dov) {
            for (unsigned li = 0; li < 2u; ++li) {
                const uint32_t las = loopChoices[li];
                for (unsigned wi = 0; wi < 2u; ++wi) {
                    const uint32_t wpp = wppChoices[wi];
                    BitReader br = {rbsp, rbspLen * 8u, 0, false};
                    const uint32_t firstSlice = br.getBits(1u);
                    if (firstSlice != 1u) continue;
                    if (firstVclType >= 16u && firstVclType <= 23u) (void)br.getBits(1u); // no_output_of_prior_pics
                    const uint32_t ppsId = br.getUE();
                    const uint32_t st = br.getUE();
                    if (br.err || ppsId >= 64u || st != 2u) continue;
                    if (p.sao) { (void)br.getBits(2u); } // sao_luma, sao_chroma
                    const int32_t qpDelta = br.getSE();
                    if (br.err || qpDelta < -51 || qpDelta > 51) continue;
                    const int32_t initQp = sliceQpY - 26 - qpDelta;
                    if (initQp < -26 || initQp > 25) continue;
                    if (sc) {
                        const int32_t cbD = br.getSE();
                        const int32_t crD = br.getSE();
                        if (br.err || cbD < -12 || cbD > 12 || crD < -12 || crD > 12) continue;
                    }
                    if (dov) {
                        const uint32_t ov = br.getBits(1u);
                        if (ov) {
                            const uint32_t dis = br.getBits(1u);
                            if (!dis) {
                                const int32_t bOff = br.getSE();
                                const int32_t tOff = br.getSE();
                                if (br.err || bOff < -6 || bOff > 6 || tOff < -6 || tOff > 6) continue;
                            }
                        }
                    }
                    if (las) { (void)br.getBits(1u); } // slice_loop_filter_across_slices_enabled_flag
                    if (wpp || p.tilesEn) {
                        const uint32_t numEp = br.getUE();
                        if (br.err || numEp > 256u) continue;
                        if (numEp > 0u) {
                            const uint32_t lenM1 = br.getUE();
                            if (br.err || lenM1 >= 32u) continue;
                            const uint32_t skipBits = numEp * (lenM1 + 1u);
                            if (br.pos + skipBits >= br.bitLen) continue;
                            br.pos += skipBits;
                        }
                    }
                    if (br.err) continue;
                    // byte_alignment(): 1 bit equal to 1, followed by zero bits to next byte boundary
                    if (br.getBits(1u) != 1u) continue;
                    const uint32_t rem = (8u - (br.pos & 7u)) & 7u;
                    if (rem && br.getBits(rem) != 0u) continue;
                    if (!br.err && br.pos == targetBits) {
                        p.ppsId = ppsId;
                        p.initQpM26 = initQp;
                        p.sliceChromaQp = sc;
                        p.deblockOverride = dov;
                        if (dov) p.deblockCtrlPresent = 1u;
                        p.loopAcrossSlices = las;
                        p.wpp = wpp;
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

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
    uint8_t rbsp[192] = {};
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
        bw.putUE(p.numTileCols > 0u ? p.numTileCols - 1u : 0u);
        bw.putUE(p.numTileRows > 0u ? p.numTileRows - 1u : 0u);
        bw.putBits(1u, 1);      // uniform_spacing_flag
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
    bw.putBits(0u, 1);          // lists_modification_present
    bw.putUE(p.log2ParallelMergeM2);
    bw.putBits(0u, 1);          // slice_segment_header_extension_present
    bw.putBits(0u, 1);          // pps_extension_present
    bw.finishRbsp();
    const uint8_t hdr[2] = {0x44u, 0x01u};
    return emitAnnexBNal(out, cap, hdr, 2u, rbsp, bw.byteLen());
}

uint32_t packHevcParamSets(const HevcSynthParams &p, uint8_t *out, uint32_t cap) {
    uint8_t rbsp[192] = {};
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
        bw.putBits(0u, 1);          // pcm_enabled
        bw.putUE(0u);               // num_short_term_ref_pic_sets
        bw.putBits(0u, 1);          // long_term_ref_pics_present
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
    {
        memset(rbsp, 0, sizeof rbsp);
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
            bw.putUE(p.numTileCols > 0u ? p.numTileCols - 1u : 0u);
            bw.putUE(p.numTileRows > 0u ? p.numTileRows - 1u : 0u);
            bw.putBits(1u, 1);      // uniform_spacing_flag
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
        bw.putBits(0u, 1);          // lists_modification_present
        bw.putUE(p.log2ParallelMergeM2);
        bw.putBits(0u, 1);          // slice_segment_header_extension_present
        bw.putBits(0u, 1);          // pps_extension_present
        bw.finishRbsp();
        const uint8_t hdr[2] = {0x44u, 0x01u};
        const uint32_t n = emitAnnexBNal(out + total, cap - total, hdr, 2u, rbsp, bw.byteLen());
        if (!n) return 0;
        total += n;
    }
    return total;
}

void avdTrace(const char *fmt, ...);

// ============================================================================
// Native Qualcomm Iris Hardware Decoder Engine (for AppleAVDUserClient)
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
    bool outputStreaming = false, captureStreaming = false;
    bool captureFailed = false;
    bool drcPending = false;
    bool stopping = false, workerRunning = false;
    uint64_t captureStartedAt = 0;
    thread_t worker = nullptr;

    MappedBuf output[kOutputBuffers];
    MappedBuf capture[kMaxCaptureBuffers];
    unsigned captureCount = 0;

    AvcSynthParams avcParams;
    AvcIdrCand avcCands[16] = {};
    unsigned avcCandCount = 0;
    uint8_t *avcIdrAnnexB = nullptr;
    uint32_t avcIdrAnnexBLen = 0;
    HevcSynthParams hevcParams;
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

    struct FrameJob {
        uint32_t frameNum = 0;
        uint32_t targetIosid = 0;
        uint8_t *bytes = nullptr;
        uint32_t size = 0;
        uint32_t cap = 0;
    };
    FrameJob inQueue[64] = {};
    unsigned inHead = 0, inTail = 0;

    struct InFlight {
        bool used = false;
        bool outputDone = false;
        uint32_t frameNum = 0;
        uint32_t targetIosid = 0;
        uint64_t outDoneAt = 0;
    };
    InFlight inFlight[32] = {};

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

        uint32_t ctrl[2] = {CidDecDisplayDelayEnable, 1};
        decodeOrder = (ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl) == 0);
        ctrl[0] = CidDecDisplayDelay;
        ctrl[1] = 0;
        if (decodeOrder) decodeOrder = (ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl) == 0);

        uint32_t req[5] = {kOutputBuffers, TypeOutputMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, req, sizeof req, sizeof req);
        if (r || req[0] < 2u) { recordErr(4, r); teardown(); return false; }
        for (unsigned i = 0; i < kOutputBuffers; ++i) {
            if (!mapUserptrBuf(sink.device, sink.v4l2, TypeOutputMplane, i, output[i])) {
                teardown(); return false;
            }
        }
        uint32_t type = TypeOutputMplane;
        r = ioctl(IocStreamon, &type, 4, 0);
        if (r) { recordErr(5, r); teardown(); return false; }
        outputStreaming = true;

        workerRunning = true;
        if (kernel_thread_start(workerEntry, this, &worker) != KERN_SUCCESS) {
            workerRunning = false;
            recordErr(6, -1);
            teardown();
            return false;
        }
        thread_deallocate(worker);
        worker = nullptr;
        return true;
    }

    bool enqueueFrame(uint32_t frameNum, uint32_t targetIosid, uint8_t *bytes, uint32_t size, uint32_t cap) {
        IOLockLock(sink.lock);
        if (stopping || (inHead - inTail) >= 64u) {
            IOLockUnlock(sink.lock);
            IOFree(bytes, cap);
            return false;
        }
        inQueue[inHead++ % 64u] = {frameNum, targetIosid, bytes, size, cap};
        IOLockUnlock(sink.lock);
        IOLockWakeup(sink.lock, &sink.ring, false);
        return true;
    }

    void trackInFlightLocked(uint32_t frameNum, uint32_t targetIosid) {
        for (InFlight &f : inFlight) {
            if (!f.used) {
                f = {true, false, frameNum, targetIosid, 0};
                return;
            }
        }
        inFlight[0] = {true, false, frameNum, targetIosid, 0};
    }

    bool popInFlightLocked(uint32_t frameNum, uint32_t &targetIosid) {
        for (InFlight &f : inFlight) {
            if (f.used && f.frameNum == frameNum) {
                targetIosid = f.targetIosid;
                f.used = false;
                return true;
            }
        }
        return false;
    }

    void copyBounceToSurface(const MappedBuf &from, const SurfaceView &to) {
        IOMemoryDescriptor *mem = IOMemoryDescriptor::withAddressRange(to.base, to.size, kIODirectionInOut, task);
        if (!mem || mem->prepare() != kIOReturnSuccess) { OSSafeReleaseNULL(mem); recordErr(60, 0); return; }
        IOMemoryMap *map = mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
        uint8_t *dst = map ? reinterpret_cast<uint8_t *>(map->getVirtualAddress()) : nullptr;
        if (dst) {
            const uint32_t w = captureWidth < to.plane[0].width ? captureWidth : uint32_t(to.plane[0].width);
            const uint32_t h = captureHeight < to.plane[0].height ? captureHeight : uint32_t(to.plane[0].height);
            const uint8_t *luma = from.bytes;
            const uint8_t *chroma = from.bytes + uint64_t(captureStride) * captureHeight;
            const bool wide = (to.format == cc("x420") || to.format == cc("xf20"));
            const bool packed10 = (to.format == cc("p420") || to.format == cc("pf20"));
            const bool p010 = captureP010;
            auto copyRow = [&](uint8_t *out, const uint8_t *in, uint32_t samples, uint64_t room) {
                if (packed10) {
                    // Apple 'p420' (0x70343230): 3 x 10-bit samples packed into 32-bit LE word:
                    // word = s0 | (s1 << 10) | (s2 << 20) (verified via CoreVideo BlackBlock 0x04010040 / 0x20080200).
                    uint32_t *wdst = reinterpret_cast<uint32_t *>(out);
                    const uint32_t maxWords = uint32_t(room / 4u);
                    const uint32_t words = ((samples + 2u) / 3u) < maxWords ? ((samples + 2u) / 3u) : maxWords;
                    if (p010) {
                        const uint16_t *wsrc = reinterpret_cast<const uint16_t *>(in);
                        for (uint32_t g = 0; g < words; ++g) {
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
                    for (uint32_t x = 0; x < n; ++x) out[x] = uint8_t(wsrc[x] >> 8);
                } else if (!wide) {
                    const uint32_t n = samples < room ? samples : uint32_t(room);
                    memcpy(out, in, n);
                } else {
                    uint16_t *wdst = reinterpret_cast<uint16_t *>(out);
                    const uint32_t n = samples < room / 2 ? samples : uint32_t(room / 2);
                    for (uint32_t x = 0; x < n; ++x) wdst[x] = uint16_t(in[x]) << 8;
                }
            };
            const uint32_t cRows = (h + 1u) / 2u < to.plane[1].height ? (h + 1u) / 2u : uint32_t(to.plane[1].height);
            if (p010 && wide && to.plane[0].bytesPerRow == captureStride && to.plane[1].bytesPerRow == captureStride) {
                memcpy(dst + to.plane[0].offset, luma, uint64_t(captureStride) * h);
                memcpy(dst + to.plane[1].offset, chroma, uint64_t(captureStride) * cRows);
            } else {
                for (uint32_t y = 0; y < h; ++y)
                    copyRow(dst + to.plane[0].offset + y * to.plane[0].bytesPerRow,
                            luma + uint64_t(y) * captureStride, w, to.plane[0].bytesPerRow);
                for (uint32_t y = 0; y < cRows; ++y)
                    copyRow(dst + to.plane[1].offset + y * to.plane[1].bytesPerRow,
                            chroma + uint64_t(y) * captureStride, w, to.plane[1].bytesPerRow);
            }
            // Flush CPU writes so non-coherent Adreno GPU / DPU consumers immediately see the decoded frame.
            mem->performOperation(kIOMemoryIncoherentIOFlush, 0, to.size);
        }
        OSSafeReleaseNULL(map);
        mem->complete();
        mem->release();
    }

    bool startCapture() {
        V4l2Format f = {};
        f.type = TypeCaptureMplane;
        int r = ioctl(IocGFmt, &f, sizeof f, sizeof f);
        if (r) { recordErr(50, r); return false; }
        captureWidth = f.width;
        captureHeight = f.height;
        captureStride = f.planes[0].bytesperline ? f.planes[0].bytesperline : f.width;
        captureP010 = (f.pixelformat == 0x30313050u); // P010

        uint32_t ctrl[2] = {CidMinBuffersForCapture, 0};
        unsigned reqCount = ioctl(IocGCtrl, ctrl, sizeof ctrl, sizeof ctrl) ? 6u : ctrl[1] + 2u;
        if (reqCount > kMaxCaptureBuffers) reqCount = kMaxCaptureBuffers;
        uint32_t req[5] = {reqCount, TypeCaptureMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, req, sizeof req, sizeof req);
        if (r || !req[0]) { recordErr(51, r); captureFailed = true; return false; }
        const unsigned maxCap = (captureWidth * captureHeight > 2097152u) ? 4u : kCaptureInFlight;
        captureCount = req[0] < maxCap ? req[0] : maxCap;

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
        captureStreaming = true;
        captureFailed = false;
        captureStartedAt = mach_absolute_time();
        IOLog("[qcom-iris-avd] Iris capture %ux%u stride=%u %s bufs=%u decodeOrder=%d\n",
              captureWidth, captureHeight, captureStride, captureP010 ? "P010" : "NV12",
              captureCount, decodeOrder ? 1 : 0);
        return true;
    }

    void requeueCaptureSlot(unsigned i) {
        V4l2Buffer b = {};
        b.index = i; b.type = TypeCaptureMplane;
        const int r = queueMappedBuf(sink.device, sink.v4l2, b, capture[i]);
        if (r) recordErr(54, r);
        else capture[i].queued = true;
    }

    void feedNextLocked() {
        if (inHead == inTail) return;
        unsigned idx = kOutputBuffers;
        for (unsigned i = 0; i < kOutputBuffers; ++i)
            if (!output[i].queued) { idx = i; break; }
        if (idx == kOutputBuffers) return;
        const FrameJob job = inQueue[inTail++ % 64u];
        output[idx].queued = true;
        trackInFlightLocked(job.frameNum, job.targetIosid);
        IOLockUnlock(sink.lock);

        MappedBuf &out = output[idx];
        const uint32_t sz = job.size < out.length ? job.size : uint32_t(out.length);
        memcpy(out.bytes, job.bytes, sz);
        IOFree(job.bytes, job.cap);
        V4l2Buffer b = {};
        b.index = idx; b.type = TypeOutputMplane;
        b.sec = int64_t(job.frameNum);
        b.plane.bytesused = sz;
        const int r = queueMappedBuf(sink.device, sink.v4l2, b, out);

        IOLockLock(sink.lock);
        if (r) {
            recordErr(8, r);
            out.queued = false;
            uint32_t dummy = 0;
            if (popInFlightLocked(job.frameNum, dummy)) {
                IOLockUnlock(sink.lock);
                if (onComplete) onComplete(completeCtx, job.frameNum, 0);
                IOLockLock(sink.lock);
            }
        }
    }

    void flushStaleInFlightLocked() {
        // Only complete with status=0 when capture is actively streaming (invisible AV1/VP9 alt-ref).
        // Measure elapsed time from max(outDoneAt, captureStartedAt) so slow 4K capture buffer setup
        // never prematurely evicts frame 1 before Iris emits its decoded picture.
        // H.264/HEVC have no invisible alt-ref frames, so give them a generous 1500ms safety timeout.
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
                if (inHead != inTail) {
                    feedNextLocked();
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
            const V4l2Event e = sink.ring[sink.tail++ % 64u];
            IOLockUnlock(sink.lock);

            if (e.kind == MediaEvtEvent && e.type == EventSourceChange) {
                if (captureStreaming) {
                    drcPending = true;
                } else {
                    (void)startCapture();
                }
            } else if (e.kind == MediaEvtDqbuf && e.type == TypeOutputMplane && e.index < kOutputBuffers) {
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
                uint32_t targetIosid = 0;
                IOLockLock(sink.lock);
                const bool matched = popInFlightLocked(fn, targetIosid);
                IOLockUnlock(sink.lock);

                if (fn == 0xffffffffu) {
                    // Internal IDR re-seed after SPS refinement: discard output silently.
                } else if (e.bytesused && !(e.flags & BufFlagError) && matched && targetIosid) {
                    if (capture[e.index].buffer)
                        capture[e.index].buffer->performOperation(kIOMemoryIncoherentIOFlush, 0, e.bytesused);
                    SurfaceView view = {};
                    if (surfCache && surfCache->lookup(targetIosid, view, false)) {
                        copyBounceToSurface(capture[e.index], view);
                        __atomic_fetch_add(&qcom_iris_apple_video_stats[6], 1, __ATOMIC_RELAXED);
                    } else {
                        avdTrace("AVD cap-miss c=%u fn=%u ios=%u", avdCodec, fn, targetIosid);
                    }
                } else {
                    avdTrace("AVD cap-skip c=%u fn=%u bu=%u fl=0x%x m=%d ios=%u",
                             avdCodec, fn, e.bytesused, e.flags, matched ? 1 : 0, targetIosid);
                }
                if (fn != 0xffffffffu && matched && onComplete) onComplete(completeCtx, fn, 0);

                if ((e.flags & BufFlagLast) && drcPending) {
                    drcPending = false;
                    uint32_t type = TypeCaptureMplane;
                    (void)ioctl(IocStreamoff, &type, 4, 0);
                    for (unsigned i = 0; i < captureCount; ++i) unmapMappedBuf(capture[i]);
                    captureStreaming = false;
                    captureCount = 0;
                    (void)startCapture();
                    continue;
                }
                requeueCaptureSlot(e.index);
            } else if (e.kind == MediaEvtError) {
                IOLog("[qcom-iris-avd] Iris MediaEvtError codec=%u %ux%u captureStreaming=%d\n",
                      avdCodec, width, height, captureStreaming ? 1 : 0);
                captureFailed = true;
                recordErr(70, 0);
            }
        }
    }

    static void workerEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "qcom-iris-avd");
        static_cast<AvdIrisDec *>(arg)->workerLoop();
        thread_terminate(current_thread());
    }

    void teardown() {
        if (sink.lock && workerRunning) {
            IOLockLock(sink.lock);
            stopping = true;
            IOLockWakeup(sink.lock, &sink.ring, false);
            while (workerRunning) IOLockSleep(sink.lock, &workerRunning, THREAD_UNINT);
            IOLockUnlock(sink.lock);
            stopping = false;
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
        outputStreaming = captureStreaming = drcPending = false;
        captureCount = 0;
    }
};

// ============================================================================
// Encoder Session State (owned by AppleAVE2UserClient, backed by Qcom Iris)
// ============================================================================
static constexpr uint32_t kAvePoolCount = 4u;
static constexpr uint32_t kAveCodedDataBytes = 2u * 1024u * 1024u;
static constexpr uint32_t kAveCodedHeaderBytes = 64u * 1024u;
static constexpr uint32_t kAveFrameInfoStride = 0x11d80u;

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
    uint32_t bitrate = 0, fps = 30u, gopSize = 30u;
    bool tenBit = false;
    bool hwStarted = false;
    bool hwFailed = false;

    SurfaceView ucInfo = {};
    SurfaceView codedData[kAvePoolCount] = {};
    SurfaceView codedHeader[kAvePoolCount] = {};
    uint32_t poolCount = 0;
    uint32_t encodedCount = 0;

    MediaSessionSink sink;
    bool outputStreaming = false, captureStreaming = false;
    bool stopping = false, workerRunning = false;
    MappedBuf output[kOutputBuffers];
    MappedBuf capture[6];
    unsigned captureCount = 0;

    struct EncJob {
        uint32_t ucIdx = 0;
        uint32_t dataType = 0;
        uint32_t frameNum = 0;
        SurfaceView yuv = {};
        bool yuvValid = false;
    };
    EncJob jobQueue[32] = {};
    unsigned jobHead = 0, jobTail = 0;

    struct InFlight {
        bool used = false;
        uint32_t ucIdx = 0;
        uint32_t frameNum = 0;
    };
    InFlight inFlight[16] = {};

    uint8_t vps[256] = {}, sps[256] = {}, pps[256] = {};
    uint32_t vpsSize = 0, spsSize = 0, ppsSize = 0;

    int ioctl(uint32_t code, void *payload, uint32_t out, uint32_t in) {
        return iris_media_ioctl(sink.device, sink.v4l2, code, payload, out, in);
    }

    bool isHevc() const { return aveCodec == 2u; }

    bool startWorker(task_t t, SurfaceCache *sc, uint32_t codec, const SurfaceView &uc,
                     uint32_t br, uint32_t fr, NotifyFn cb, void *ctx) {
        task = t;
        surfCache = sc;
        aveCodec = (codec == 2u) ? 2u : 1u;
        ucInfo = uc;
        bitrate = br;
        fps = (fr >= 1u && fr <= 240u) ? fr : 30u;
        onNotify = cb;
        notifyCtx = ctx;
        sink.lock = IOLockAlloc();
        if (!sink.lock) return false;
        stopping = false;
        workerRunning = true;
        thread_t th = nullptr;
        if (kernel_thread_start(workerEntry, this, &th) != KERN_SUCCESS) {
            workerRunning = false;
            IOLockFree(sink.lock);
            sink.lock = nullptr;
            return false;
        }
        thread_deallocate(th);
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
            poolCount = i + 1u;
        }
        return true;
    }

    void releasePools() {
        for (uint32_t i = 0; i < poolCount; ++i) {
            if (surfCache) {
                if (codedData[i].id) surfCache->releaseId(codedData[i].id);
                if (codedHeader[i].id) surfCache->releaseId(codedHeader[i].id);
            }
            codedData[i] = {};
            codedHeader[i] = {};
        }
        poolCount = 0;
    }

    bool enqueueJob(const EncJob &job) {
        if (!sink.lock || !workerRunning) return false;
        IOLockLock(sink.lock);
        if (stopping || jobHead - jobTail >= 32u) {
            IOLockUnlock(sink.lock);
            return false;
        }
        jobQueue[jobHead++ % 32u] = job;
        IOLockWakeup(sink.lock, &sink.ring, false);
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

    bool ensureHwStarted(uint32_t w, uint32_t h, bool is10) {
        if (hwStarted) return true;
        if (hwFailed) return false;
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
        f.planes[0].sizeimage = width * height / 2u + 65536u;
        r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
        if (r) { recordErr(91, r, true); hwFailed = true; return false; }

        f = {};
        f.type = TypeOutputMplane;
        f.width = width;
        f.height = height;
        f.pixelformat = tenBit ? cc("010P") : cc("21VN");
        f.num_planes = 1;
        f.planes[0].bytesperline = tenBit ? width * 2u : width;
        f.planes[0].sizeimage = (tenBit ? width * 2u : width) * height * 3u / 2u;
        r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
        if (r && tenBit) {
            // Upstream IrisMedia encoder may only accept 8-bit NV12; down-convert in copyYuvToOutput().
            tenBit = false;
            f = {};
            f.type = TypeOutputMplane;
            f.width = width;
            f.height = height;
            f.pixelformat = cc("21VN");
            f.num_planes = 1;
            f.planes[0].bytesperline = width;
            f.planes[0].sizeimage = width * height * 3u / 2u;
            r = ioctl(IocSFmt, &f, sizeof f, sizeof f);
        }
        if (r) { recordErr(92, r, true); hwFailed = true; return false; }
        stride = f.planes[0].bytesperline ? f.planes[0].bytesperline : (tenBit ? width * 2u : width);
        scanline = f.height >= height ? f.height : height;

        auto setCtrl = [&](uint32_t id, uint32_t val) {
            uint32_t ctrl[2] = {id, val};
            (void)ioctl(IocSCtrl, ctrl, sizeof ctrl, sizeof ctrl);
        };
        const uint32_t targetBr = bitrate >= 100000u ? bitrate
            : ((uint64_t(width) * height * 4ULL > 2000000ULL) ? uint32_t(uint64_t(width) * height * 4ULL) : 2000000u);
        setCtrl(CidEncFrameRate, fps);
        setCtrl(CidEncBitrateMode, 0u); // VBR
        setCtrl(CidEncBitrate, targetBr);
        setCtrl(CidEncGopSize, gopSize > 1u ? gopSize - 1u : 29u);
        setCtrl(CidEncPrependSpsPpsToIdr, 1u);
        setCtrl(CidEncRealTime, 1u);

        uint32_t reqOut[5] = {kOutputBuffers, TypeOutputMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, reqOut, sizeof reqOut, sizeof reqOut);
        if (r || reqOut[0] < kOutputBuffers) { recordErr(93, r, true); hwFailed = true; return false; }
        for (unsigned i = 0; i < kOutputBuffers; ++i) {
            if (!mapUserptrBuf(sink.device, sink.v4l2, TypeOutputMplane, i, output[i])) {
                recordErr(93, -2, true); hwFailed = true; return false;
            }
        }

        uint32_t reqCap[5] = {6, TypeCaptureMplane, MemoryUserPtr, 0, 0};
        r = ioctl(IocReqbufs, reqCap, sizeof reqCap, sizeof reqCap);
        if (r || !reqCap[0]) { recordErr(94, r, true); hwFailed = true; return false; }
        captureCount = reqCap[0] < 6u ? reqCap[0] : 6u;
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
        IOLog("[qcom-iris-ave] Iris encoder started %s %ux%u stride=%u scan=%u br=%u fps=%u%s\n",
              isHevc() ? "HEVC" : "H264", width, height, stride, scanline, targetBr, fps,
              tenBit ? " 10bit" : "");
        return true;
    }

    bool copyYuvToOutput(const SurfaceView &yuv, MappedBuf &out) {
        const uint32_t need = stride * scanline * 3u / 2u;
        if (need > out.length) return false;
        IOMemoryDescriptor *mem = IOMemoryDescriptor::withAddressRange(yuv.base, yuv.size, kIODirectionOut, task);
        if (!mem || mem->prepare(kIODirectionOut) != kIOReturnSuccess) { OSSafeReleaseNULL(mem); return false; }
        IOMemoryMap *map = mem->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
        const uint8_t *src = map ? reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) : nullptr;
        bool ok = false;
        if (src) {
            const bool srcP010 = (yuv.format == cc("x420") || yuv.format == cc("xf20"));
            const bool srcP420 = (yuv.format == cc("p420") || yuv.format == cc("pf20"));
            const uint32_t rowBytes = tenBit ? width * 2u : width;
            const uint32_t copyH = height < yuv.plane[0].height ? height : uint32_t(yuv.plane[0].height);
            const uint32_t copyCh = (height / 2u) < yuv.plane[1].height ? (height / 2u) : uint32_t(yuv.plane[1].height);
            uint8_t *dstY = out.bytes;
            uint8_t *dstUV = out.bytes + uint64_t(stride) * scanline;
            if (!tenBit && !srcP010 && !srcP420) {
                const uint32_t n0 = rowBytes < yuv.plane[0].bytesPerRow ? rowBytes : uint32_t(yuv.plane[0].bytesPerRow);
                const uint32_t n1 = rowBytes < yuv.plane[1].bytesPerRow ? rowBytes : uint32_t(yuv.plane[1].bytesPerRow);
                for (uint32_t y = 0; y < copyH; ++y)
                    memcpy(dstY + uint64_t(y) * stride, src + yuv.plane[0].offset + y * yuv.plane[0].bytesPerRow, n0);
                for (uint32_t y = 0; y < copyCh; ++y)
                    memcpy(dstUV + uint64_t(y) * stride, src + yuv.plane[1].offset + y * yuv.plane[1].bytesPerRow, n1);
            } else if (tenBit && srcP010) {
                const uint32_t n0 = rowBytes < yuv.plane[0].bytesPerRow ? rowBytes : uint32_t(yuv.plane[0].bytesPerRow);
                const uint32_t n1 = rowBytes < yuv.plane[1].bytesPerRow ? rowBytes : uint32_t(yuv.plane[1].bytesPerRow);
                for (uint32_t y = 0; y < copyH; ++y)
                    memcpy(dstY + uint64_t(y) * stride, src + yuv.plane[0].offset + y * yuv.plane[0].bytesPerRow, n0);
                for (uint32_t y = 0; y < copyCh; ++y)
                    memcpy(dstUV + uint64_t(y) * stride, src + yuv.plane[1].offset + y * yuv.plane[1].bytesPerRow, n1);
            } else if (srcP420) {
                auto unpackRow = [&](uint8_t *dstRow, const uint8_t *srcRow, uint32_t samples, uint64_t srcBpr) {
                    const uint32_t *wsrc = reinterpret_cast<const uint32_t *>(srcRow);
                    const uint32_t maxW = uint32_t(srcBpr / 4u);
                    if (tenBit) {
                        uint16_t *wdst = reinterpret_cast<uint16_t *>(dstRow);
                        for (uint32_t x = 0; x < samples; ++x) {
                            const uint32_t g = x / 3u;
                            const uint32_t wv = (g < maxW) ? wsrc[g] : 0u;
                            wdst[x] = uint16_t(((wv >> ((x % 3u) * 10u)) & 0x3ffu) << 6);
                        }
                    } else {
                        for (uint32_t x = 0; x < samples; ++x) {
                            const uint32_t g = x / 3u;
                            const uint32_t wv = (g < maxW) ? wsrc[g] : 0u;
                            dstRow[x] = uint8_t(((wv >> ((x % 3u) * 10u)) & 0x3ffu) >> 2);
                        }
                    }
                };
                for (uint32_t y = 0; y < copyH; ++y)
                    unpackRow(dstY + uint64_t(y) * stride, src + yuv.plane[0].offset + y * yuv.plane[0].bytesPerRow, width, yuv.plane[0].bytesPerRow);
                for (uint32_t y = 0; y < copyCh; ++y)
                    unpackRow(dstUV + uint64_t(y) * stride, src + yuv.plane[1].offset + y * yuv.plane[1].bytesPerRow, width, yuv.plane[1].bytesPerRow);
            } else {
                // 10-bit P010 -> 8-bit NV12
                for (uint32_t y = 0; y < copyH; ++y) {
                    const uint16_t *inRow = reinterpret_cast<const uint16_t *>(src + yuv.plane[0].offset + y * yuv.plane[0].bytesPerRow);
                    uint8_t *outRow = dstY + uint64_t(y) * stride;
                    for (uint32_t x = 0; x < width; ++x) outRow[x] = uint8_t(inRow[x] >> 8);
                }
                for (uint32_t y = 0; y < copyCh; ++y) {
                    const uint16_t *inRow = reinterpret_cast<const uint16_t *>(src + yuv.plane[1].offset + y * yuv.plane[1].bytesPerRow);
                    uint8_t *outRow = dstUV + uint64_t(y) * stride;
                    for (uint32_t x = 0; x < width; ++x) outRow[x] = uint8_t(inRow[x] >> 8);
                }
            }
            ok = true;
        }
        OSSafeReleaseNULL(map);
        mem->complete(kIODirectionOut);
        mem->release();
        return ok;
    }

    void handleCodedCapture(unsigned capIdx, uint32_t bytesused, uint32_t flags, int64_t secTag) {
        if (capture[capIdx].buffer)
            capture[capIdx].buffer->performOperation(kIOMemoryIncoherentIOFlush, 0, bytesused);
        const uint8_t *p = capture[capIdx].bytes;
        const uint8_t *end = p + bytesused;

        uint8_t *vclBuf = static_cast<uint8_t *>(IOMalloc(bytesused + 256u));
        uint8_t *hdrBuf = static_cast<uint8_t *>(IOMallocZero(kAveCodedHeaderBytes));
        if (!vclBuf || !hdrBuf) {
            if (vclBuf) IOFree(vclBuf, bytesused + 256u);
            if (hdrBuf) IOFree(hdrBuf, kAveCodedHeaderBytes);
            return;
        }

        uint32_t vclOff = 0;
        uint32_t sliceCount = 0;
        bool hasPicture = false;
        bool isKey = (flags & BufFlagKeyframe) != 0;
        const bool hevc = isHevc();

        while (p < end) {
            const uint8_t *start = p;
            while (start + 3 <= end && !(start[0] == 0 && start[1] == 0 && start[2] == 1)) ++start;
            if (start + 3 > end) break;
            const uint8_t *nal = start + 3;
            const uint8_t *next = nal;
            while (next + 3 <= end && !(next[0] == 0 && next[1] == 0 &&
                   (next[2] == 1 || (next[2] == 0 && next + 3 < end && next[3] == 1)))) ++next;
            if (next + 3 > end) next = end;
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

            if (sliceCount < 32u && vclOff + 4u + n <= kAveCodedDataBytes) {
                static const uint8_t kSc4[4] = {0, 0, 0, 1};
                const uint32_t entryOff = 0x11cu + sliceCount * 16u;
                const uint32_t sliceSz = 4u + n;
                memcpy(vclBuf + vclOff, kSc4, 4);
                memcpy(vclBuf + vclOff + 4u, nal, n);
                memcpy(hdrBuf + entryOff + 0u, &vclOff, 4);
                memcpy(hdrBuf + entryOff + 4u, &sliceSz, 4);
                // headerOffset = 0, headerSize = 0 (already zeroed)
                vclOff += sliceSz;
                ++sliceCount;
            }
        }

        uint32_t ucIdx = uint32_t(secTag);
        bool matched = false;
        IOLockLock(sink.lock);
        for (InFlight &f : inFlight) {
            if (f.used && f.ucIdx == ucIdx) { f.used = false; matched = true; break; }
        }
        IOLockUnlock(sink.lock);

        if (hasPicture && sliceCount > 0u && matched && poolCount > 0u) {
            const uint32_t bufIdx = (encodedCount++) % poolCount;
            memcpy(hdrBuf + 0x118u, &sliceCount, 4);

            // Emit sPSInfo at +0xb1a8 and 4-byte Annex-B PS bytes at +0xb2fc on keyframe / first frame
            if (isKey || encodedCount == 1u) {
                uint32_t psCount = 0;
                uint32_t psOff = 0;
                static const uint8_t kSc4[4] = {0, 0, 0, 1};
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

            const bool okData = copyToTask(task, codedData[bufIdx].base, vclBuf, vclOff);
            const bool okHdr = copyToTask(task, codedHeader[bufIdx].base, hdrBuf, kAveCodedHeaderBytes);
            const uint64_t slotBase = ucInfo.base + uint64_t(ucIdx) * kAveFrameInfoStride;
            const uint32_t fType = isKey ? 3u : 2u; // 3 = IDR/I sync sample, 2 = P frame
            const bool okSlot = (slotBase + 0x1000u <= ucInfo.base + ucInfo.size) &&
                                copyToTask(task, slotBase + 0xcb4u, &bufIdx, 4u) &&
                                copyToTask(task, slotBase + 0x998u, &fType, 4u);
            if (okData && okHdr && okSlot) {
                __atomic_fetch_add(&qcom_iris_apple_video_stats[11], 1, __ATOMIC_RELAXED);
            } else {
                recordErr(98, 0, true);
            }
            if (!(okData && okHdr && okSlot)) {
                IOLog("[qcom-iris-ave] frame#%u idx=%u buf=%u ok=(%d,%d,%d)\n",
                      encodedCount, ucIdx, bufIdx, okData ? 1 : 0, okHdr ? 1 : 0, okSlot ? 1 : 0);
            }
            if (onNotify) onNotify(notifyCtx, (okData && okHdr && okSlot) ? 0u : 1u, 7u, ucIdx);
        } else if (matched) {
            if (onNotify) onNotify(notifyCtx, 0u, 7u, ucIdx);
        }

        IOFree(vclBuf, bytesused + 256u);
        IOFree(hdrBuf, kAveCodedHeaderBytes);
    }

    void workerLoop() {
        for (;;) {
            IOLockLock(sink.lock);
            for (;;) {
                if (stopping || sink.head != sink.tail) break;
                if (jobHead != jobTail) {
                    const EncJob job = jobQueue[jobTail % 32u];
                    if (job.dataType == 6u || job.dataType == 8u) {
                        // STOP (6) / COMPLETE (8): barrier until all in-flight frames complete
                        bool anyPending = false;
                        for (const InFlight &f : inFlight) if (f.used) { anyPending = true; break; }
                        if (!anyPending) {
                            ++jobTail;
                            IOLockUnlock(sink.lock);
                            if (onNotify) onNotify(notifyCtx, 0u, job.dataType, job.ucIdx);
                            IOLockLock(sink.lock);
                            continue;
                        }
                    } else if (job.dataType == 7u) {
                        // Find free OUTPUT slot
                        unsigned outIdx = kOutputBuffers;
                        for (unsigned i = 0; i < kOutputBuffers; ++i)
                            if (!output[i].queued) { outIdx = i; break; }
                        if (outIdx < kOutputBuffers) {
                            ++jobTail;
                            if (!hwStarted && !hwFailed && job.yuvValid) {
                                IOLockUnlock(sink.lock);
                                const bool is10 = (job.yuv.format == cc("x420") || job.yuv.format == cc("xf20") ||
                                                   job.yuv.format == cc("p420") || job.yuv.format == cc("pf20"));
                                (void)ensureHwStarted(uint32_t(job.yuv.plane[0].width),
                                                      uint32_t(job.yuv.plane[0].height), is10);
                                IOLockLock(sink.lock);
                            }
                            if (!hwStarted || !job.yuvValid) {
                                IOLockUnlock(sink.lock);
                                if (onNotify) onNotify(notifyCtx, 1u, 7u, job.ucIdx);
                                IOLockLock(sink.lock);
                                continue;
                            }
                            output[outIdx].queued = true;
                            for (InFlight &f : inFlight) {
                                if (!f.used) { f = {true, job.ucIdx, job.frameNum}; break; }
                            }
                            IOLockUnlock(sink.lock);

                            const bool cpOk = copyYuvToOutput(job.yuv, output[outIdx]);
                            int qr = -1;
                            if (cpOk) {
                                V4l2Buffer b = {};
                                b.index = outIdx;
                                b.type = TypeOutputMplane;
                                b.sec = int64_t(job.ucIdx);
                                b.plane.bytesused = stride * scanline * 3u / 2u;
                                qr = queueMappedBuf(sink.device, sink.v4l2, b, output[outIdx]);
                            }
                            IOLockLock(sink.lock);
                            if (!cpOk || qr) {
                                output[outIdx].queued = false;
                                for (InFlight &f : inFlight) if (f.used && f.ucIdx == job.ucIdx) { f.used = false; break; }
                                recordErr(97, qr, true);
                                IOLockUnlock(sink.lock);
                                if (onNotify) onNotify(notifyCtx, 1u, 7u, job.ucIdx);
                                IOLockLock(sink.lock);
                            }
                            continue;
                        }
                    } else {
                        ++jobTail;
                        IOLockUnlock(sink.lock);
                        if (onNotify) onNotify(notifyCtx, 0u, job.dataType, job.ucIdx);
                        IOLockLock(sink.lock);
                        continue;
                    }
                }
                AbsoluteTime dl;
                clock_interval_to_deadline(20, kMillisecondScale, &dl);
                IOLockSleepDeadline(sink.lock, &sink.ring, dl, THREAD_UNINT);
            }
            if (stopping) {
                workerRunning = false;
                IOLockWakeup(sink.lock, &workerRunning, false);
                IOLockUnlock(sink.lock);
                return;
            }
            const auto e = sink.ring[sink.tail++ % 64u];
            IOLockUnlock(sink.lock);

            if (e.kind == MediaEvtDqbuf && e.type == TypeOutputMplane && e.index < kOutputBuffers) {
                IOLockLock(sink.lock);
                output[e.index].queued = false;
                IOLockUnlock(sink.lock);
            } else if (e.kind == MediaEvtDqbuf && e.type == TypeCaptureMplane && e.index < captureCount) {
                capture[e.index].queued = false;
                if (e.bytesused && !(e.flags & BufFlagError))
                    handleCodedCapture(e.index, e.bytesused, e.flags, e.sec);
                requeueCaptureSlot(e.index);
            } else if (e.kind == MediaEvtError) {
                recordErr(99, 0, true);
                hwFailed = true;
            }
        }
    }

    static void workerEntry(void *arg, wait_result_t) {
        thread_set_thread_name(current_thread(), "qcom-iris-ave");
        static_cast<EncSession *>(arg)->workerLoop();
        thread_terminate(current_thread());
    }

    void teardown() {
        if (sink.lock && workerRunning) {
            IOLockLock(sink.lock);
            stopping = true;
            IOLockWakeup(sink.lock, &sink.ring, false);
            while (workerRunning) IOLockSleep(sink.lock, &workerRunning, THREAD_UNINT);
            IOLockUnlock(sink.lock);
            stopping = false;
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
        releasePools();
        if (sink.lock) { IOLockFree(sink.lock); sink.lock = nullptr; }
        outputStreaming = captureStreaming = hwStarted = hwFailed = false;
        captureCount = 0;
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
// True Native macOS 27.3 AppleAVD / AppleAVDUserClient (backed by Qcom Iris)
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
    mappings = IONewData(AvdMapping, kMaxAvdMappings);
    if (mappings) memset(mappings, 0, sizeof(AvdMapping) * kMaxAvdMappings);
    avdTrace("AVD open pid=%d type=%u", pid, uint32_t(type));
    return clientLock && mappings && surfCache.init(task, pid);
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

    // Exact 26C62 _sAppleAVDMapMemoryIn layout (macOS 27.3 / 26C62):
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
        m.size = effSize;
        m.offset = 0;
        m.dva = nextDva;
        nextDva += ((effSize ? effSize : 0x100000ULL) + 0xFFFFFULL) & ~0xFFFFFULL;
        if (nextDva > 0xF0000000ULL) nextDva = 0x10000000ULL;
    }

    // Exact 26C62 _avd_client_mem_info (0xb0 bytes, verified against lookupMapping & translateToKVA):
    // +0x00: uint64_t userVA (echoed back by AppleVideoDecoder into submitDecodeCMD!)
    // +0x08..+0x27: scrubbed kernel pointers (0)
    // +0x2c: uint32_t size
    // +0x94: uint32_t surfaceSizeOrId
    // +0x98: uint32_t iosid
    // +0x9c: uint32_t avdsmID (0)
    // +0xa4: uint32_t memType
    // +0xa8: uint32_t mapType
    wrU64(out, 0x00, m.userVA);
    wrU32(out, 0x2c, uint32_t(m.size));
    wrU32(out, 0x94, isSurface ? iosid : 0u);
    wrU32(out, 0x98, m.iosid);
    wrU32(out, 0x9c, 0u);
    wrU32(out, 0xa4, m.memType);
    wrU32(out, 0xa8, m.mapType);

    const uint32_t tc = ++mapTraceCount;
    IOLockUnlock(clientLock);

    if (tc <= 12u) {
        avdTrace("AVD map[%u] pid=%d ios=%u va=0x%llx memT=%u mapT=%u sz=0x%llx",
                 tc, pid, iosid, userVA, memType, mapType, effSize);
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
    const uint32_t dispOff1  = (codec == 1u) ? 0x168u : (codec == 4u) ? 0x354u : 0x1a8u;
    const uint32_t dispOff2  = (codec == 1u) ? 0x16cu : (codec == 4u) ? 0x360u : 0x1acu;
    const uint32_t reconOff1 = (codec == 1u) ? 0x120u : (codec == 4u) ? 0x334u : 0x160u;
    const uint32_t reconOff2 = (codec == 1u) ? 0x128u : (codec == 4u) ? 0x344u : 0x168u;
    const uint32_t sliceOffCmd = (codec == 1u) ? 0xc54u : (codec == 2u) ? 0xd20u : 0xffffffffu;

    const uint32_t scanN = numPatches < 256u ? numPatches : 256u;
    if (scanN > 0u && patchListVA > 0x10000ULL) {
        const uint32_t pBytes = scanN * 48u;
        uint8_t *pBuf = static_cast<uint8_t *>(IOMalloc(pBytes));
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
                            if ((cmdOff == dispOff1 || cmdOff == dispOff2) && (!dispIosid || addend == 0u)) dispIosid = pIos;
                            else if (!dispFallback) dispFallback = pIos;
                        } else if (pShift == 7u) {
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
                }
            }
            IOFree(pBuf, pBytes);
        }
    }
    uint32_t targetIosid = dispIosid ? dispIosid : (dispFallback ? dispFallback : (reconIosid ? reconIosid : reconFallback));

    // Pre-cache target IOSurface on the calling VTDecoderXPCService thread (current_task() == owner)
    // so cross-process Mach-port lookup succeeds cleanly before the Iris worker copies pixels.
    SurfaceView preView = {};
    bool preOk = false;
    if (targetIosid) {
        preOk = surfCache.lookup(targetIosid, preView, false);
        if (!preOk && tc <= 4u) {
            avdTrace("AVD pre-miss pid=%d disp=%u/%u recon=%u/%u tgt=%u codec=%u",
                     pid, dispIosid, dispFallback, reconIosid, reconFallback, targetIosid, codec);
        }
    }

    // 2. If no compressed payload, complete immediately (keep AV1 show_existing_frame OBUs so Iris outputs them!)
    if (!inDataSz || inDataSz > kDecOutputBytes || inBufVA <= 0x10000ULL) {
        completeFrame(frameNum, 0);
        return kIOReturnSuccess;
    }

    // 3. Lazily open Qualcomm Iris hardware decoder session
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

    // 4. Copy raw compressed frame from client inputBuffer
    uint8_t *rawIn = static_cast<uint8_t *>(IOMalloc(inDataSz));
    if (!rawIn || !copyFromTask(owner, inBufVA + inOff, rawIn, inDataSz)) {
        if (rawIn) IOFree(rawIn, inDataSz);
        completeFrame(frameNum, 0);
        return kIOReturnSuccess;
    }

    // 5. Build codec-specific hardware bitstream for Qualcomm Iris
    const uint32_t outCap = inDataSz + 1024u;
    uint8_t *hwBuf = static_cast<uint8_t *>(IOMalloc(outCap));
    if (!hwBuf) {
        IOFree(rawIn, inDataSz);
        completeFrame(frameNum, 0);
        return kIOReturnSuccess;
    }
    uint32_t hwLen = 0;

    if (codec == 3u) {
        // VP9: raw compressed frame straight to Iris
        memcpy(hwBuf, rawIn, inDataSz);
        hwLen = inDataSz;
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
                            preOk = surfCache.lookup(targetIosid, preView, false);
                        }
                    } else {
                        const uint32_t fType = br.getBits(2u);
                        const uint32_t showFrame = br.getBits(1u);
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
        // H.264 / HEVC: convert 4-byte BE length-prefixed AVCC/HVCC NALUs to Annex-B,
        // and synthesize Annex-B SPS+PPS (and VPS for HEVC) from AppleVideoDecoder decodeBuffer!
        uint8_t *annexB = static_cast<uint8_t *>(IOMalloc(inDataSz + 256u));
        uint32_t annexLen = 0;
        uint32_t firstVclOff = 0, firstVclLen = 0, firstVclType = 0;
        bool foundVcl = false;
        bool hasInbandSps = false;

        if (annexB) {
            uint32_t pos = 0;
            while (pos + 4u <= inDataSz) {
                const uint32_t nlen = rdBE32(rawIn + pos);
                pos += 4u;
                if (nlen == 0u || nlen > inDataSz - pos) break;
                if (annexLen + 4u + nlen > inDataSz + 256u) break;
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
                annexB[annexLen++] = 0; annexB[annexLen++] = 0; annexB[annexLen++] = 0; annexB[annexLen++] = 1;
                memcpy(annexB + annexLen, rawIn + pos, nlen);
                annexLen += nlen;
                pos += nlen;
            }
        }

        // Synthesize parameter sets from decodeBuffer on first frame (or IDR if not yet sent)
        if (!hasInbandSps && !hw->paramSetsSent && decBufVA > 0x10000ULL && decBufSz >= 0xe00u) {
            uint8_t *db = static_cast<uint8_t *>(IOMalloc(0xe00u));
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
                    if (annexB && annexLen > 0u && annexLen <= 512u * 1024u && hw->avcCandCount > 1u) {
                        if (hw->avcIdrAnnexB) { IOFree(hw->avcIdrAnnexB, hw->avcIdrAnnexBLen); hw->avcIdrAnnexB = nullptr; hw->avcIdrAnnexBLen = 0; }
                        hw->avcIdrAnnexB = static_cast<uint8_t *>(IOMalloc(annexLen));
                        if (hw->avcIdrAnnexB) {
                            memcpy(hw->avcIdrAnnexB, annexB, annexLen);
                            hw->avcIdrAnnexBLen = annexLen;
                        }
                    }
                    const uint32_t psLen = packH264ParamSets(p, hwBuf, outCap);
                    if (psLen) {
                        hwLen += psLen;
                        hw->paramSetsSent = true;
                    }
                    avdTrace("AVD H264 synth sol=%d(n=%u) %ux%u crop=%ux%u cab=%u 8x8=%u fn=%u pocT=%u poc=%u bf=%u deb=%u wp=%u q=%d ps=%u",
                             solved ? 1 : 0, hw->avcCandCount, p.mbW * 16u, p.mbH * 16u, p.cropW, p.cropH,
                             p.cabac, p.transform8x8, p.log2MaxFnM4, p.pocType, p.log2MaxPocM4,
                             p.bottomFieldPocPresent, p.deblockCtrlPresent, p.weightedPred, p.picInitQpM26, psLen);
                } else {
                    HevcSynthParams &p = hw->hevcParams;
                    const uint32_t w34 = rdU32(db, 0x34u);
                    const uint32_t w38 = rdU32(db, 0x38u);
                    const uint32_t w40 = rdU32(db, 0x40u);
                    const uint32_t w60 = rdU32(db, 0x60u);
                    const uint32_t w68 = rdU32(db, 0x68u);
                    const uint32_t w6c = rdU32(db, 0x6cu);
                    const uint32_t w30c = rdU32(db, 0x30cu);
                    const uint8_t *sl = db + 0xbccu;
                    const uint32_t s04 = rdU32(sl, 0x04u);
                    const uint32_t s84 = rdU32(sl, 0x84u);
                    const uint32_t s148 = rdU32(sl, 0x148u);
                    const uint32_t s14c = rdU32(sl, 0x14cu);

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
                    p.strongIntra = (w40 >> 9) & 1u;
                    p.cropW = (w60 & 0xffffu) + 1u;
                    p.cropH = (w60 >> 16) + 1u;
                    // Exact HEVC PPS/SPS bitfields verified in AppleVideoDecoder.arm64e (0x13024c..0x13030c):
                    //   w68[11:9]  = log2_parallel_merge_level_minus2
                    //   w68[12]    = entropy_coding_sync_enabled_flag (WPP)
                    //   w68[13]    = tiles_enabled_flag
                    //   w68[14]    = transquant_bypass_enabled_flag
                    //   w68[16:15] = log2CtbM3 - diff_cu_qp_delta_depth
                    //   w68[17]    = cu_qp_delta_enabled_flag
                    //   w68[18]    = transform_skip_enabled_flag
                    //   w68[19]    = constrained_intra_pred_flag
                    //   w68[20]    = sign_data_hiding_enabled_flag
                    //   w68[21]    = sps_temporal_mvp_enabled_flag
                    //   w6c[4:0]   = pps_cr_qp_offset, w6c[9:5] = pps_cb_qp_offset
                    p.log2ParallelMergeM2 = (w68 >> 9) & 7u;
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
                    // AppleVideoDecoder.arm64e (0x1302c4) forcibly zeroes w68[21] on IRAP/IDR frames;
                    // sps_temporal_mvp_enabled_flag is ignored by IDR slice headers and 1 in standard HEVC.
                    p.tempMvp = (firstVclType >= 16u && firstVclType <= 23u) ? 1u : ((w68 >> 21) & 1u);
                    p.numTileCols = w30c & 0xffffu;
                    p.numTileRows = w30c >> 16;
                    if (p.numTileCols == 0u || p.numTileRows == 0u) {
                        const uint32_t w278 = rdU32(db, 0x278u);
                        if ((w278 & 0xffffu) > 0u && (w278 >> 16) > 0u) {
                            p.numTileCols = w278 & 0xffffu;
                            p.numTileRows = w278 >> 16;
                        }
                    }
                    if (p.numTileCols > 1u || p.numTileRows > 1u) p.tilesEn = 1u;
                    p.sao = (((s14c >> 6) & 3u) != 0u || (s04 & 1u) != 0u) ? 1u : 0u;
                    p.weightedPred = (s84 >> 6) & 1u;
                    p.crQpOff = sextBits(w6c & 0x1fu, 5u);
                    p.cbQpOff = sextBits((w6c >> 5) & 0x1fu, 5u);
                    p.loopAcrossSlices = (s14c >> 17) & 1u;
                    p.loopAcrossTiles = (s14c >> 18) & 1u;
                    const int32_t sliceQpY = int32_t((s148 >> 10) & 0x7fu);

                    // Solve exact HEVC IDR slice header flags (wpp, loopAcrossSlices, sliceChromaQp, deblockOverride, initQpM26)
                    bool solvedHevc = false;
                    if (foundVcl && firstVclLen > 2u) {
                        uint8_t rbspHdr[128] = {};
                        const uint32_t scanSpan = firstVclLen - 2u < 128u ? (firstVclLen - 2u) : 128u;
                        uint32_t epbCnt = 0;
                        if (haveSlice0Off && slice0DataOff > firstVclOff + 2u) {
                            const uint32_t rawHdrBytes = slice0DataOff - (firstVclOff + 2u);
                            if (rawHdrBytes <= 128u) {
                                (void)stripEpb(rawIn + firstVclOff + 2u, rawHdrBytes, rbspHdr, sizeof rbspHdr, &epbCnt);
                                const uint32_t rbspLen = stripEpb(rawIn + firstVclOff + 2u, scanSpan, rbspHdr, sizeof rbspHdr);
                                solvedHevc = solveHevcIdrHeader(rbspHdr, rbspLen, rawHdrBytes - epbCnt, firstVclType, sliceQpY, p);
                            }
                        }
                        if (!solvedHevc) {
                            const uint32_t rbspLen = stripEpb(rawIn + firstVclOff + 2u, scanSpan, rbspHdr, sizeof rbspHdr);
                            BitReader br = {rbspHdr, rbspLen * 8u, 0, false};
                            const uint32_t firstSlice = br.getBits(1u);
                            if (firstVclType >= 16u && firstVclType <= 23u) (void)br.getBits(1u);
                            const uint32_t ppsId = br.getUE();
                            if (!br.err && firstSlice == 1u && ppsId < 64u) {
                                p.ppsId = ppsId;
                                const uint32_t st = br.getUE();
                                if (!br.err && st == 2u) {
                                    if (p.sao) { (void)br.getBits(2u); }
                                    const int32_t qpDelta = br.getSE();
                                    if (!br.err && qpDelta >= -51 && qpDelta <= 51) {
                                        const int32_t initQp = sliceQpY - 26 - qpDelta;
                                        if (initQp >= -26 && initQp <= 25) p.initQpM26 = initQp;
                                    }
                                }
                            }
                        }
                    }
                    p.valid = true;
                    const uint32_t psLen = packHevcParamSets(p, hwBuf, outCap);
                    if (psLen) {
                        hwLen += psLen;
                        hw->paramSetsSent = true;
                    }
                    avdTrace("AVD HEVC synth sol=%d %ux%u bd=%u sao=%u wpp=%u cuQp=%u/%u sh=%u ts=%u tiles=%ux%u slOff=%u initQp=%d ps=%u",
                             solvedHevc ? 1 : 0, p.codedW, p.codedH, 8u + p.bdLuma,
                             p.sao, p.wpp, p.cuQpDeltaEn, p.diffCuQpDeltaDepth, p.signDataHiding, p.transformSkip,
                             p.numTileCols, p.numTileRows, slice0DataOff, p.initQpM26, psLen);
                }
            }
            if (db) IOFree(db, 0xe00u);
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
                            // Re-seed Iris DPB with corrected SPS+PPS+cached IDR silently before this inter-slice.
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
                        avdTrace("AVD H264 re-emit SPS+PPS fn=%u poc=%u bf=%u wp=%u wbp=%u l0=%u l1=%u ps=%u",
                                 p.log2MaxFnM4, p.log2MaxPocM4, p.bottomFieldPocPresent,
                                 p.weightedPred, p.weightedBipred, p.l0DefaultM1, p.l1DefaultM1, psLen);
                    }
                } else if (ppsDirty) {
                    const uint32_t psLen = packH264PpsOnly(p, hwBuf, outCap);
                    if (psLen) {
                        hwLen += psLen;
                        avdTrace("AVD H264 re-emit PPS wp=%u wbp=%u l0=%u l1=%u ps=%u",
                                 p.weightedPred, p.weightedBipred, p.l0DefaultM1, p.l1DefaultM1, psLen);
                    }
                }
            }
        }

        // On HEVC first inter-slice (P/B), check slice+0x84 bit 6 for weighted_pred_flag (P) / weighted_bipred_flag (B)
        if (!hasInbandSps && hw->paramSetsSent && codec == 2u && foundVcl && firstVclLen > 2u &&
            decBufVA > 0x10000ULL && decBufSz >= 0xe00u) {
            uint32_t s84 = 0;
            if (copyFromTask(owner, decBufVA + 0xbccu + 0x84u, &s84, 4u) && ((s84 >> 6) & 1u)) {
                uint8_t rbspHdr[16] = {};
                const uint32_t scanSpan = firstVclLen - 2u < 16u ? (firstVclLen - 2u) : 16u;
                const uint32_t rbspLen = stripEpb(rawIn + firstVclOff + 2u, scanSpan, rbspHdr, sizeof rbspHdr);
                BitReader br = {rbspHdr, rbspLen * 8u, 0, false};
                const uint32_t firstSl = br.getBits(1u);
                if (firstVclType >= 16u && firstVclType <= 23u) (void)br.getBits(1u);
                (void)br.getUE(); // pps_id
                const uint32_t st = br.getUE();
                bool changed = false;
                if (!br.err && firstSl == 1u) {
                    if (st == 1u && !hw->hevcParams.weightedPred) { hw->hevcParams.weightedPred = 1u; changed = true; }
                    else if (st == 0u && !hw->hevcParams.weightedBipred) { hw->hevcParams.weightedBipred = 1u; changed = true; }
                }
                if (changed) {
                    const uint32_t psLen = packHevcPpsOnly(hw->hevcParams, hwBuf, outCap);
                    if (psLen) {
                        hwLen += psLen;
                        avdTrace("AVD HEVC re-emit PPS wp=%u wbp=%u psLen=%u",
                                 hw->hevcParams.weightedPred, hw->hevcParams.weightedBipred, psLen);
                    }
                }
            }
        }

        if (annexB && annexLen > 0u && hwLen + annexLen <= outCap) {
            memcpy(hwBuf + hwLen, annexB, annexLen);
            hwLen += annexLen;
        }
        if (annexB) IOFree(annexB, inDataSz + 256u);
    }

    IOFree(rawIn, inDataSz);

    if (tc <= 4u || (codec == 4u && tc <= 8u)) {
        avdTrace("AVD sub[%u] pid=%d c=%u fn=%u se=%u disp=%u tgt=%u ok=%d fmt=0x%x pl=%u bpr=%llu hwLen=%u",
                 tc, pid, codec, frameNum, showExist, dispIosid, targetIosid, preOk ? 1 : 0,
                 preView.format, preView.planes, preView.plane[0].bytesPerRow, hwLen);
    }

    if (!hwLen || !hw->enqueueFrame(frameNum, targetIosid, hwBuf, hwLen, outCap)) {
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
    if (mappings) { IODeleteData(mappings, AvdMapping, kMaxAvdMappings); mappings = nullptr; }
    surfCache.destroy();
    super::free();
}

// ============================================================================
// True Native macOS 27.3 AppleAVE2Driver / AppleAVE2UserClient (Qcom Iris)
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
        setProperty("AVCEncoderMaxPixelRate", 497664000ULL, 64);
        setProperty("HEVCEncoderMaxPixelRate", 497664000ULL, 64);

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
                    IOFree(hdr, 0x420u);
                }
                if (descLen >= 0x12c1cu) {
                    a->structureInputDescriptor->readBytes(0x12c18u, &startIdx, 4u);
                }
                a->structureInputDescriptor->complete(kIODirectionOut);
            }
        }
        SurfaceView ucView = {};
        if (!ucInfoIosid || !surfCache.lookupAny(ucInfoIosid, ucView)) {
            avdTrace("AVE START failed ucInfo lookup ios=%u len=0x%llx", ucInfoIosid, descLen);
            return kIOReturnBadArgument;
        }
        EncSession *s = new EncSession();
        if (!s || !s->startWorker(owner, &surfCache, aveCodec, ucView, brHint, fpsHint, onEncNotify, this) ||
            !s->allocPools()) {
            avdTrace("AVE START failed pool/worker codec=%u ucIos=%u", aveCodec, ucInfoIosid);
            if (s) { s->teardown(); delete s; }
            return kIOReturnNoMemory;
        }
        // Publish CodedData[0..3] (+0xa84) and CodedHeader[0..3] (+0xafc) IOSurfaceIDs into UCInfo[startIdx]
        const uint64_t slotBase = ucView.base + uint64_t(startIdx) * kAveFrameInfoStride;
        uint32_t cdIds[kAvePoolCount] = {}, chIds[kAvePoolCount] = {};
        for (uint32_t i = 0; i < kAvePoolCount; ++i) {
            cdIds[i] = s->codedData[i].id;
            chIds[i] = s->codedHeader[i].id;
        }
        if (slotBase + 0x1000u <= ucView.base + ucView.size) {
            (void)copyToTask(owner, slotBase + 0xa84u, cdIds, sizeof cdIds);
            (void)copyToTask(owner, slotBase + 0xafcu, chIds, sizeof chIds);
        }
        IOLockLock(clientLock);
        teardownSessionLocked();
        session = s;
        IOLockUnlock(clientLock);
        avdTrace("AVE START ok pid=%d codec=%u ucIos=%u startIdx=%u cd=[%u,%u,%u,%u] ch=[%u,%u,%u,%u]",
                 pid, aveCodec, ucInfoIosid, startIdx,
                 cdIds[0], cdIds[1], cdIds[2], cdIds[3], chIds[0], chIds[1], chIds[2], chIds[3]);
        if (out && outSz >= 0x150u) {
            wrU32(out, 0x20, 1u);
            wrU32(out, 0x24, 1u);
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
        const uint64_t slotBase = s->ucInfo.base + uint64_t(ucIdx) * kAveFrameInfoStride;
        uint32_t dataType = (sel == 6u) ? 6u : ((sel == 8u) ? 8u : 7u);
        uint32_t frameNum = 0, yuvIosid = 0;
        if (slotBase + 0x1000u <= s->ucInfo.base + s->ucInfo.size) {
            uint32_t slotDt = 0;
            if (copyFromTask(owner, slotBase + 0x04u, &slotDt, 4u) && slotDt) dataType = slotDt;
            (void)copyFromTask(owner, slotBase + 0x28u, &frameNum, 4u);
            if (dataType == 7u) (void)copyFromTask(owner, slotBase + 0x9ccu, &yuvIosid, 4u);
        }
        EncSession::EncJob job = {};
        job.ucIdx = ucIdx;
        job.dataType = dataType;
        job.frameNum = frameNum;
        if (dataType == 7u && yuvIosid) {
            job.yuvValid = surfCache.lookup(yuvIosid, job.yuv, false);
        }
        if (tc <= 20u) {
            avdTrace("AVE sel=%u pid=%d idx=%u dt=%u fn=%u yuv=%u ok=%d %llux%llu fmt=0x%x",
                     sel, pid, ucIdx, dataType, frameNum, yuvIosid, job.yuvValid ? 1 : 0,
                     job.yuv.plane[0].width, job.yuv.plane[0].height, job.yuv.format);
        }
        if (!s->enqueueJob(job)) {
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
    char buf[256];
    snprintf(buf, sizeof buf,
             "stage=%d dec(open=%d sess=%d in=%d out=%d direct=%d copy=%d err=%d) "
             "enc(open=%d sess=%d in=%d out=%d zc=%d err=%d) last_err=(%d,%d)",
             qcom_iris_apple_video_stats[0], qcom_iris_apple_video_stats[1], qcom_iris_apple_video_stats[2],
             qcom_iris_apple_video_stats[3], qcom_iris_apple_video_stats[4], qcom_iris_apple_video_stats[5],
             qcom_iris_apple_video_stats[6], qcom_iris_apple_video_stats[7], qcom_iris_apple_video_stats[8],
             qcom_iris_apple_video_stats[9], qcom_iris_apple_video_stats[10], qcom_iris_apple_video_stats[11],
             qcom_iris_apple_video_stats[12], qcom_iris_apple_video_stats[13],
             qcom_iris_apple_video_stats[14], qcom_iris_apple_video_stats[15]);
    return sysctl_io_string(req, buf, sizeof buf, 0, nullptr);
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

int qcom_iris_apple_video_attach(void) {
    if (qcom_iris_apple_video_stats[0] != 0) return 0;

    gSinkTableLock = IOLockAlloc();
    gTraceLock = IOLockAlloc();
    if (!gSinkTableLock || !gTraceLock) return -1;

#if !VT_NATIVE_KEXT
    void *module = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!module) return -1;
    qcom_iris_late_init_AppleVideo();
    if (OSMetaClass::postModLoad(module)) return -1;
#endif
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
