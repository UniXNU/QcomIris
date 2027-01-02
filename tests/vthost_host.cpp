/* SPDX-License-Identifier: GPL-2.0-only */
/* Full-stack ASan+UBSan host test linking real IrisBuffers + IrisHfi + IrisSession + IrisMedia + VtHost
 * against a simulated SM8550 Iris HFI Gen2 VPU firmware and simulated IOSurfaceRootUserClient.
 * Exercises:
 *   - AV1 decode (8-bit NV12 & 10-bit P010, av1C configOBUs dedup, OPSC props, NOSHOW recycle, decode order)
 *   - VP9 decode (8-bit NV12 & 10-bit P010, vpcC, 32-align, NOSHOW recycle)
 *   - H.264 decode (avcC Annex-B conversion, NV12, drain/resume)
 *   - HEVC decode (8-bit & 10-bit hvcC, HFI_PROP_TIER preserved, P010/NV12)
 *   - IrisMedia iris-encoder direct tests (H.264 portrait stride alignment, HEVC, controls, EncCmdStop/Start, STOP pause)
 *   - VtHost H.264 encode roundtrip (encs, +enc, esup, ecop, eset, esta, Epba, efrm, ForceKeyFrame, multi-chunk Eemt, avcC, efin, LRU SurfaceRelease, einv, -enc)
 *   - VtHost HEVC encode roundtrip (+enc, esta, efrm with Annex-B EPB SPS, hvcC general_level_idc check, ecfr, einv, -enc) */
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOKitKeys.h>
#include <libkern/c++/OSString.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>

#include <atomic>
#include <functional>
#include <map>
#include <mutex>
#include <condition_variable>
#include <string>
#include <vector>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "QcomIrisDevice.h"
#include "IrisMedia.h"
#include "VtWire.h"
extern "C" {
#include "QcomIrisCore.h"
#include "QcomIrisHfi.h"
#include "QcomIrisSession.h"
#include "QcomIrisBuffers.h"
}

using namespace vtwire;

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "vthost_host: FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); fflush(stderr); abort(); } } while (0)

extern "C" {
void *vt_host_client_open(void *transport, bool (*send)(void *, const uint8_t *, uint32_t), task_t task, int pid);
bool vt_host_available(void);
void vt_host_client_close(void *host);
int vt_host_message(void *host, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned surfaceCount);
extern volatile uint32_t vt_host_sessions, vt_host_replies, vt_host_frames_in, vt_host_frames_out, vt_host_errors;
#ifdef QCOM_IRIS_ENABLE_ENCODER
extern volatile uint32_t vt_host_enc_sessions, vt_host_enc_frames_in, vt_host_enc_frames_out;
extern volatile uint32_t vt_host_enc_lowlat_frames, vt_host_enc_errors, vt_host_enc_dropped;
#endif
extern volatile uint32_t iris_media_stats[14];
}

/* ---- XNU / IOKit kernel stubs ---- */
task_t kernel_task = reinterpret_cast<task_t>(0x1);
task_t current_task(void) { return reinterpret_cast<task_t>(0x2); }
extern "C" int proc_selfpid(void) { return 4242; }
static std::atomic<uint32_t> gWriterWaits{0};
static std::atomic<IOReturn> gWriterResult{kIOReturnSuccess};
extern "C" IOReturn native_adreno_service_wait_writers(uint64_t, uint32_t) { ++gWriterWaits; return gWriterResult; }
struct WrittenSurface : OSObject {};
static std::atomic<uint32_t> gDeviceLocks{0}, gDeviceUnlocks{0};
extern "C" OSObject *native_legacy_surface_lookup(OSObject *, uint32_t, task_t) { return new WrittenSurface; }
extern "C" IOReturn native_legacy_surface_device_lock(OSObject *, uint32_t) { ++gDeviceLocks; return kIOReturnSuccess; }
extern "C" IOReturn native_legacy_surface_device_unlock(OSObject *, uint32_t) { ++gDeviceUnlocks; return kIOReturnSuccess; }
// The JPEG session's stand-ins: a board without the camera's encoder.
extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *) { return nullptr; }
extern "C" uint32_t native_legacy_surface_format(OSObject *) { return 0; }
extern "C" uint32_t native_legacy_surface_planes(OSObject *) { return 0; }
extern "C" uint64_t fuxi_surface_plane_offset(OSObject *, uint32_t) { return 0; }
extern "C" uint64_t fuxi_surface_plane_stride(OSObject *, uint32_t) { return 0; }
extern "C" uint64_t fuxi_surface_plane_width(OSObject *, uint32_t) { return 0; }
extern "C" uint64_t fuxi_surface_plane_height(OSObject *, uint32_t) { return 0; }
extern "C" int qcom_camera_jpeg_available(void) { return 0; }
extern "C" int qcom_camera_jpeg_encode(IOMemoryDescriptor *, uint32_t, uint32_t, uint32_t, uint64_t, uint64_t, const uint16_t *,
                                       IOMemoryDescriptor *, uint32_t *) { return kIOReturnUnsupported; }
extern "C" void proc_selfname(char *name, int size) { snprintf(name, size_t(size), "vthost_host"); }
static std::atomic<IOReturn> gSurfaceWriterResult{kIOReturnSuccess};
extern "C" IOReturn native_adreno_service_surface_writers(uint64_t, uint32_t *) {
    return gSurfaceWriterResult.load(std::memory_order_acquire);
}
#ifdef QCOM_IRIS_ENABLE_ENCODER
// Countdown OOM injector for IOMalloc: 0=off, 1=fail next IOMalloc, k>1=pass k-1 then fail kth.
static std::atomic<int> gFailIoMallocCountdown{0};
extern "C" int vt_stub_should_fail_iomalloc(void) {
    int cur = gFailIoMallocCountdown.load(std::memory_order_acquire);
    while (cur > 0) {
        if (gFailIoMallocCountdown.compare_exchange_weak(cur, cur - 1, std::memory_order_acq_rel)) {
            return cur == 1 ? 1 : 0;
        }
    }
    return 0;
}
#endif
extern "C" ipc_space_t get_task_ipcspace(task_t) { return reinterpret_cast<ipc_space_t>(0x3); }
extern "C" kern_return_t mach_port_deallocate(ipc_space_t, mach_port_name_t) { return 0; }

bool PE_parse_boot_argn(const char *arg, void *ptr, int max_len) {
    if (!strcmp(arg, "vt-direct") && max_len >= 4) {
        /* Copy mode exercises cache flushes + NV12/P010 pixel copies explicitly. */
        int v = 0;
        memcpy(ptr, &v, 4);
        return true;
    }
    return false;
}

/* ---- Simulated IOSurfaceRoot & IOSurfaceRootUserClient ---- */
struct FakeSurface {
    uint32_t id;
    uint32_t format;
    uint32_t width, height;
    uint32_t stride;
    uint32_t plane0Off, plane1Off;
    uint8_t *mem;
    size_t size;
    bool requirePort;
    int refCount;
};

static std::mutex gSurfMu;
static std::map<uint32_t, FakeSurface> gSurfaces;
static std::atomic<uint32_t> gSurfaceReleases{0};

static FakeSurface *createSurface(uint32_t id, uint32_t format, uint32_t w, uint32_t h, bool requirePort = false) {
    const uint32_t bpp = (format == cc("x420") || format == cc("xf20")) ? 2 : 1;
    const uint32_t stride = ((w * bpp) + 255u) & ~255u;
    const uint32_t hAlign = (h + 31u) & ~31u;
    const uint32_t p0 = 4096;
    const uint32_t p1 = p0 + stride * hAlign;
    const size_t total = ((p1 + stride * (hAlign / 2)) + 4095u) & ~size_t(4095);
    void *mem = nullptr;
    CHECK(posix_memalign(&mem, 4096, total) == 0);
    memset(mem, 0, total);
    FakeSurface s{id, format, w, h, stride, p0, p1, static_cast<uint8_t *>(mem), total, requirePort, 0};
    std::lock_guard<std::mutex> lk(gSurfMu);
    gSurfaces[id] = s;
    return &gSurfaces[id];
}

static void destroyAllSurfaces() {
    std::lock_guard<std::mutex> lk(gSurfMu);
    for (auto &kv : gSurfaces) free(kv.second.mem);
    gSurfaces.clear();
}

static void fillLockResult(const FakeSurface &s, void *out) {
    uint8_t *r = static_cast<uint8_t *>(out);
    memset(r, 0, 0xc68);
    auto put64 = [&](uint32_t off, uint64_t v) { memcpy(r + off, &v, 8); };
    auto put32 = [&](uint32_t off, uint32_t v) { memcpy(r + off, &v, 4); };
    put64(0x00, uint64_t(uintptr_t(s.mem)));
    put32(0x18, s.id);
    put64(0x20, s.size);
    put32(0x48, s.format);
    put32(0x58, 2);
    put64(0x88 + 0x00, s.width);
    put64(0x88 + 0x08, s.height);
    put64(0x88 + 0x18, s.plane0Off);
    put64(0x88 + 0x20, s.stride);
    put64(0x88 + 0x98 + 0x00, s.width / 2);
    put64(0x88 + 0x98 + 0x08, s.height / 2);
    put64(0x88 + 0x98 + 0x18, s.plane1Off);
    put64(0x88 + 0x98 + 0x20, s.stride);
}

class FakeSurfaceClient : public IOUserClient2022 {
public:
    bool isHolder = false;
    OSString creator;
    FakeSurfaceClient(bool holder = false) : isHolder(holder) { creator.str = "pid 4242, test"; }
    const OSMetaClass *getMetaClass() const override {
        static const OSMetaClass m{"IOSurfaceRootUserClient"};
        return &m;
    }
    OSObject *getProperty(const char *k) const override {
        if (isHolder && !strcmp(k, kIOUserClientCreatorKey)) return const_cast<OSString *>(&creator);
        return nullptr;
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArgumentsOpaque *opaque) override {
        auto *a = reinterpret_cast<IOExternalMethodArguments *>(opaque);
        std::lock_guard<std::mutex> lk(gSurfMu);
        if (selector == 1) { /* SurfaceRelease */
            uint32_t id = uint32_t(a->scalarInput[0]);
            auto it = gSurfaces.find(id);
            if (it != gSurfaces.end()) {
                it->second.refCount--;
                gSurfaceReleases.fetch_add(1);
                return kIOReturnSuccess;
            }
            return kIOReturnBadArgument;
        }
        if (selector == 4) { /* SurfaceLookup */
            uint32_t id = uint32_t(a->scalarInput[0]);
            auto it = gSurfaces.find(id);
            if (it == gSurfaces.end()) return kIOReturnBadArgument;
            if (it->second.requirePort) return kIOReturnNotPermitted;
            it->second.refCount++;
            fillLockResult(it->second, a->structureOutput);
            return kIOReturnSuccess;
        }
        if (selector == 0x23) { /* SurfaceCreatePort */
            uint32_t id = uint32_t(a->scalarInput[0]);
            if (gSurfaces.find(id) == gSurfaces.end()) return kIOReturnBadArgument;
            a->scalarOutput[0] = 0x10000u + id;
            return kIOReturnSuccess;
        }
        if (selector == 0x22) { /* SurfaceLookupFromPort */
            uint32_t port = uint32_t(a->scalarInput[0]);
            uint32_t id = port >= 0x10000u ? port - 0x10000u : 0;
            auto it = gSurfaces.find(id);
            if (it == gSurfaces.end()) return kIOReturnBadArgument;
            it->second.refCount++;
            fillLockResult(it->second, a->structureOutput);
            return kIOReturnSuccess;
        }
        return kIOReturnBadArgument;
    }
};

class FakeClientIterator : public OSIterator {
public:
    FakeSurfaceClient *holder;
    bool done = false;
    explicit FakeClientIterator(FakeSurfaceClient *h) : holder(h) {}
    OSObject *getNextObject() override {
        if (done) return nullptr;
        done = true;
        return holder;
    }
};

class FakeSurfaceRoot : public IOService {
public:
    FakeSurfaceClient holder{true};
    IOReturn newUserClient(task_t, task_t, uint32_t, OSDictionary *, IOUserClient **out) override {
        *out = new FakeSurfaceClient(false);
        return kIOReturnSuccess;
    }
    OSIterator *getClientIterator() override { return new FakeClientIterator(&holder); }
};

static FakeSurfaceRoot *gSurfaceRoot;
OSDictionary *IOService::serviceMatching(const char *) { return new OSDictionary(); }
IOService *IOService::waitForMatchingService(OSDictionary *, uint64_t) {
    if (!gSurfaceRoot) gSurfaceRoot = new FakeSurfaceRoot();
    gSurfaceRoot->retain();
    return gSurfaceRoot;
}

/* ---- Simulated SM8550 Iris HFI Gen2 VPU3 firmware + QcomIrisDevice ---- */
struct MappedBuf {
    uint32_t iova;
    uint8_t *cpu;
    uint32_t bytes;
    IOMemoryDescriptor *desc;
};

struct FwBuf {
    uint32_t index;
    uint64_t addr;
    uint32_t size;
    uint32_t data_size;
    uint64_t timestamp;
};

struct FwSession {
    uint32_t id = 0;
    uint32_t codec = 0;
    bool encoder = false;
    bool inputStarted = false, outputStarted = false;
    bool sentSettingsChange = false;
    bool decodeOrder = false;
    bool sawPartialBuf = false, sawNonComvBuf = false;
    bool sawFilmGrainOpsc = false, sawSuperBlockOpsc = false;
    uint32_t sawTierVal = 99;
    uint32_t sawBitrate = 0, sawGop = 0, sawFrameRate = 0, sawProfile = 99, sawLevel = 0;
    uint32_t sawMaxBFrames = 99;
    uint32_t sawRateControl = 99, rateControlCount = 0, sawLtrCount = 0, sawLayerType = 99, sawLayerCount = 0;
    std::vector<uint32_t> sawQpPacked;
    std::vector<uint32_t> sawLtrMarks;
    std::vector<uint32_t> sawLtrUses;
    uint32_t sawSignalColorInfo = 0, signalColorInfoCount = 0;
    uint32_t sawStrideScanline = 0;
    uint32_t syncFrameRequests = 0;
    uint32_t width = 0, height = 0;
    uint32_t bitDepth = (8u << 16) | 8u;
    bool emitNoshowNext = false;
    bool emitBufErrorNext = false;
    bool emitParamSetOnlyBeforeNext = false;
    bool largeNextBitstream = false;
    bool nextFrameKey = true;
    bool stallEncoder = false;
    uint32_t encodedFrames = 0;
    uint32_t decodedFrames = 0;
    std::vector<uint8_t> lastInputData;
    uint32_t lastInputBytes = 0;
    std::vector<FwBuf> pendingInputs;
    std::vector<FwBuf> freeOutputs;
};

static IOLock gDeviceLock;
static struct qcom_iris_core gCore;
static std::map<uint32_t, MappedBuf> gIovaMap;
static uint32_t gNextIova = 0x20000000u;
static std::map<uint32_t, FwSession> gFwSessions;

/* Configure test expectations for the next opened session */
static uint32_t gNextDecBitDepth = (8u << 16) | 8u;
static bool gNextEmitNoshowOnce = false;
static bool gNextLargeEnc = false;

static uint8_t *iovaToCpu(uint64_t addr, uint32_t *outSize = nullptr) {
    auto it = gIovaMap.find(uint32_t(addr));
    if (it == gIovaMap.end()) return nullptr;
    if (outSize) *outSize = it->second.bytes;
    return it->second.cpu;
}

static struct qcom_iris_session *findCoreSession(uint32_t sid) {
    for (unsigned i = 0; i < QcomIrisMaxSessions; ++i)
        if (gCore.sessions[i] && gCore.sessions[i]->session_id == sid) return gCore.sessions[i];
    return nullptr;
}

static void fwDeliver(struct qcom_iris_session *s, const void *msg, uint32_t size) {
    CHECK(qcom_iris_hfi_valid(msg, size));
    qcom_iris_session_handle(s, msg);
}

static void fwDeliverBufferDone(struct qcom_iris_session *s, uint32_t hfiType, uint32_t port,
                                uint32_t index, uint64_t addr, uint32_t dataSize, uint32_t flags,
                                uint64_t ts, uint32_t pictureType) {
    uint8_t msg[512];
    struct qcom_iris_hfi_writer w;
    qcom_iris_hfi_begin(&w, msg, sizeof msg, s->session_id, 1);
    if (pictureType) qcom_iris_hfi_add(&w, HFI_PROP_PICTURE_TYPE, 0, HFI_PAYLOAD_U32, port, 0, &pictureType, 4);
    struct qcom_iris_hfi_buffer b = {};
    b.type = hfiType; b.index = index; b.base_address = addr;
    b.data_size = dataSize; b.flags = flags; b.timestamp = ts;
    qcom_iris_hfi_add(&w, HFI_CMD_BUFFER, HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_STRUCTURE, port, 0, &b, sizeof b);
    fwDeliver(s, msg, qcom_iris_hfi_size(&w));
}

/* Real Annex-B H.264 SPS (High 100, 1920x1080, level 4.0) + PPS + IDR / P slice */
static const uint8_t kH264Sps[] = {0x67, 0x64, 0x00, 0x28, 0xac, 0xd9, 0x40, 0x78, 0x02, 0x27, 0xe5, 0xc0, 0x44};
static const uint8_t kH264Pps[] = {0x68, 0xeb, 0xec, 0xb2, 0x2c};
static const uint8_t kH264Idr[] = {0x65, 0x88, 0x84, 0x00, 0x33, 0xff, 0xaa, 0xbb};
static const uint8_t kH264NonIdr[] = {0x41, 0x9a, 0x22, 0x11, 0x55, 0x66};

/* Real Annex-B HEVC VPS + SPS (WITH 00 00 03 emulation prevention bytes in general_constraint_indicator_flags!) + PPS + IDR/Trail.
 * SPS NAL:
 *   [0..1]   = 0x42, 0x01 (NAL type 33, nuh_temporal_id_plus1 = 1)
 *   [2]      = 0x01 (vps_id=0, max_sub_layers_minus1=0, nesting=1)
 *   [3]      = 0x01 (general_profile_space=0, tier=0, profile_idc=1 Main)
 *   [4..7]   = 0x60, 0x00, 0x00, 0x00 (compat flags) -> with EPB: 0x60, 0x00, 0x00, 0x03, 0x00!
 *   [8..13]  = 0x80, 0x00, 0x00, 0x00, 0x00, 0x00 (constraint flags) -> with EPB: 0x80, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00!
 *   [14]     = 0x78 (general_level_idc = 120 = Level 4.0!)
 */
static const uint8_t kHevcVps[] = {0x40, 0x01, 0x0c, 0x01, 0xff, 0xff, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0x80, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00, 0x78, 0xac, 0x09};
static const uint8_t kHevcSpsEpb[] = {
    0x42, 0x01, 0x01,
    0x01,                                                 /* profile_space/tier/idc = 1 */
    0x60, 0x00, 0x00, 0x03, 0x00,                         /* compat flags (EPB!) */
    0x80, 0x00, 0x00, 0x03, 0x00, 0x00, 0x03, 0x00,       /* constraint flags (2 EPBs!) */
    0x78,                                                 /* general_level_idc = 0x78 (120 = L4.0) */
    0xa0, 0x02, 0x80, 0x80, 0x2d, 0x16, 0x59, 0x59, 0xa4
};
static const uint8_t kHevcPps[] = {0x44, 0x01, 0xc1, 0x72, 0xb4, 0x62, 0x40};
static const uint8_t kHevcIdr[] = {0x26, 0x01, 0xaf, 0x08, 0x42, 0x10, 0xde, 0xad}; /* NAL type 19 = IDR_W_RADL */
static const uint8_t kHevcTrail[] = {0x02, 0x01, 0xd0, 0x11, 0x22, 0x33};          /* NAL type 1 = TRAIL_R */

static void appendStart(std::vector<uint8_t> &v, const uint8_t *nal, size_t n) {
    v.push_back(0); v.push_back(0); v.push_back(0); v.push_back(1);
    v.insert(v.end(), nal, nal + n);
}

static void fwProcessPending(struct qcom_iris_session *s, FwSession &fw) {
    if (!fw.encoder) {
        if (!fw.sentSettingsChange && !fw.pendingInputs.empty()) {
            fw.sentSettingsChange = true;
            uint8_t msg[512];
            struct qcom_iris_hfi_writer w;
            qcom_iris_hfi_begin(&w, msg, sizeof msg, s->session_id, 1);
            const uint32_t res = (fw.width << 16) | fw.height;
            const uint32_t crop[2] = {0, 0};
            const uint32_t frames = HFI_BITMASK_FRAME_MBS_ONLY_FLAG;
            const uint32_t minOut = 4;
            const uint32_t fg = 1, sb = 1;
            qcom_iris_hfi_add(&w, HFI_PROP_BITSTREAM_RESOLUTION, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 0, &res, 4);
            qcom_iris_hfi_add(&w, HFI_PROP_CROP_OFFSETS, 0, HFI_PAYLOAD_64_PACKED, HFI_PORT_BITSTREAM, 0, crop, 8);
            qcom_iris_hfi_add(&w, HFI_PROP_LUMA_CHROMA_BIT_DEPTH, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 0, &fw.bitDepth, 4);
            qcom_iris_hfi_add(&w, HFI_PROP_CODED_FRAMES, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 0, &frames, 4);
            qcom_iris_hfi_add(&w, HFI_PROP_BUFFER_FW_MIN_OUTPUT_COUNT, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 0, &minOut, 4);
            if (fw.codec == HFI_CODEC_DECODE_AV1) {
                qcom_iris_hfi_add(&w, HFI_PROP_AV1_FILM_GRAIN_PRESENT, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 0, &fg, 4);
                qcom_iris_hfi_add(&w, HFI_PROP_AV1_SUPER_BLOCK_ENABLED, 0, HFI_PAYLOAD_U32, HFI_PORT_BITSTREAM, 0, &sb, 4);
            }
            qcom_iris_hfi_add(&w, HFI_CMD_SETTINGS_CHANGE, HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_NONE, HFI_PORT_BITSTREAM, 0, NULL, 0);
            fwDeliver(s, msg, qcom_iris_hfi_size(&w));
            return;
        }
        while (fw.outputStarted && !fw.pendingInputs.empty() && !fw.freeOutputs.empty()) {
            if (fw.emitNoshowNext) {
                fw.emitNoshowNext = false;
                FwBuf ob = fw.freeOutputs.front();
                fw.freeOutputs.erase(fw.freeOutputs.begin());
                /* Return hidden alt-ref frame with HFI_GEN2_PICTURE_NOSHOW (non-zero size, must be recycled without error!). */
                fwDeliverBufferDone(s, HFI_BUFFER_RAW, HFI_PORT_RAW, ob.index, ob.addr, ob.size, 0,
                                    fw.pendingInputs.front().timestamp, HFI_GEN2_PICTURE_NOSHOW | HFI_GEN2_PICTURE_I);
                continue;
            }
            FwBuf ib = fw.pendingInputs.front();
            fw.pendingInputs.erase(fw.pendingInputs.begin());
            FwBuf ob = fw.freeOutputs.front();
            fw.freeOutputs.erase(fw.freeOutputs.begin());
            uint8_t *dst = iovaToCpu(ob.addr);
            if (dst && ob.size >= 64) {
                if ((fw.bitDepth & 0xffff) == 10) {
                    /* P010: top 10 bits carry pattern 0x5A00 */
                    uint16_t *w16 = reinterpret_cast<uint16_t *>(dst);
                    for (uint32_t k = 0; k < 32; ++k) w16[k] = 0x5A00u;
                } else {
                    memset(dst, 0x5A, 64);
                }
            }
            fw.decodedFrames++;
            fwDeliverBufferDone(s, HFI_BUFFER_BITSTREAM, HFI_PORT_BITSTREAM, ib.index, ib.addr, 0, 0, ib.timestamp, 0);
            fwDeliverBufferDone(s, HFI_BUFFER_RAW, HFI_PORT_RAW, ob.index, ob.addr, ob.size, 0, ib.timestamp, HFI_GEN2_PICTURE_IDR);
        }
    } else {
        while (!fw.stallEncoder && fw.inputStarted && fw.outputStarted && !fw.pendingInputs.empty() && !fw.freeOutputs.empty()) {
            FwBuf ib = fw.pendingInputs.front();
            fw.pendingInputs.erase(fw.pendingInputs.begin());
            FwBuf ob = fw.freeOutputs.front();
            fw.freeOutputs.erase(fw.freeOutputs.begin());
            if (fw.emitBufErrorNext) {
                fw.emitBufErrorNext = false;
                fw.encodedFrames++;
                fwDeliverBufferDone(s, HFI_BUFFER_RAW, HFI_PORT_RAW, ib.index, ib.addr, 0, 0, ib.timestamp, 0);
                fwDeliverBufferDone(s, HFI_BUFFER_BITSTREAM, HFI_PORT_BITSTREAM, ob.index, ob.addr, 0, 0, ib.timestamp, 0);
                continue;
            }
            if (fw.emitParamSetOnlyBeforeNext && !fw.freeOutputs.empty()) {
                fw.emitParamSetOnlyBeforeNext = false;
                FwBuf psOb = ob;
                ob = fw.freeOutputs.front();
                fw.freeOutputs.erase(fw.freeOutputs.begin());
                std::vector<uint8_t> psOnly;
                appendStart(psOnly, kH264Sps, sizeof kH264Sps);
                appendStart(psOnly, kH264Pps, sizeof kH264Pps);
                uint8_t *psDst = iovaToCpu(psOb.addr);
                CHECK(psDst && psOnly.size() <= psOb.size);
                memcpy(psDst, psOnly.data(), psOnly.size());
                fwDeliverBufferDone(s, HFI_BUFFER_BITSTREAM, HFI_PORT_BITSTREAM, psOb.index, psOb.addr,
                                    uint32_t(psOnly.size()), 0, ib.timestamp, 0);
            }
            const bool isHevc = fw.codec == HFI_CODEC_ENCODE_HEVC;
            const bool key = fw.encodedFrames == 0 || fw.nextFrameKey;
            fw.nextFrameKey = false;
            std::vector<uint8_t> bs;
            if (fw.encodedFrames == 0) {
                if (isHevc) {
                    appendStart(bs, kHevcVps, sizeof kHevcVps);
                    appendStart(bs, kHevcSpsEpb, sizeof kHevcSpsEpb);
                    appendStart(bs, kHevcPps, sizeof kHevcPps);
                } else {
                    appendStart(bs, kH264Sps, sizeof kH264Sps);
                    appendStart(bs, kH264Pps, sizeof kH264Pps);
                }
            }
            if (isHevc) {
                appendStart(bs, key ? kHevcIdr : kHevcTrail, key ? sizeof kHevcIdr : sizeof kHevcTrail);
            } else {
                std::vector<uint8_t> slice(key ? kH264Idr : kH264NonIdr,
                                           (key ? kH264Idr : kH264NonIdr) + (key ? sizeof kH264Idr : sizeof kH264NonIdr));
                if (fw.largeNextBitstream) {
                    fw.largeNextBitstream = false;
                    slice.resize(24000, 0x42);
                }
                appendStart(bs, slice.data(), slice.size());
            }
            uint8_t *dst = iovaToCpu(ob.addr);
            CHECK(dst && bs.size() <= ob.size);
            memcpy(dst, bs.data(), bs.size());
            fw.encodedFrames++;
            fwDeliverBufferDone(s, HFI_BUFFER_RAW, HFI_PORT_RAW, ib.index, ib.addr, 0, 0, ib.timestamp, 0);
            fwDeliverBufferDone(s, HFI_BUFFER_BITSTREAM, HFI_PORT_BITSTREAM, ob.index, ob.addr, uint32_t(bs.size()), 0,
                                ib.timestamp, key ? HFI_GEN2_PICTURE_IDR : HFI_GEN2_PICTURE_P);
        }
    }
}

bool QcomIrisDeviceReady(void) { return true; }
IOLock *QcomIrisDeviceLock(void) { return &gDeviceLock; }
struct qcom_iris_core *QcomIrisDeviceCore(void) { return &gCore; }

int QcomIrisDeviceMap(IOMemoryDescriptor *memory, uint64_t offset, uint64_t length, QcomIrisBuffer *b) {
    memset(b, 0, sizeof *b);
    b->memory = memory;
    b->offset = offset;
    b->bytes = length;
    b->iova = gNextIova;
    gNextIova += uint32_t(((length + 0x10000u) & ~0xfffu));
    gIovaMap[b->iova] = {b->iova, memory->backing + offset, uint32_t(length), memory};
    return 0;
}
void QcomIrisDeviceRelease(QcomIrisBuffer *b) {
    gIovaMap.erase(b->iova);
    memset(b, 0, sizeof *b);
}
int QcomIrisDeviceAllocateInternal(uint32_t bytes, uint64_t *device_addr, void **handle) {
    uint32_t *h = static_cast<uint32_t *>(malloc(sizeof(uint32_t)));
    *h = gNextIova;
    *device_addr = gNextIova;
    gNextIova += (bytes + 0x10000u) & ~0xfffu;
    *handle = h;
    return 0;
}
void QcomIrisDeviceReleaseInternal(void *handle) { free(handle); }
static std::mutex gFwCmdMu;
static std::condition_variable gFwCmdCv;
static std::vector<std::vector<uint8_t>> gFwCmdQueue;
static bool gFwThreadStarted = false;
static bool gFwThreadStop = false;
static pthread_t gFwThread;

static void fwHandleCmd(const void *message, uint32_t size);

static void *fwThreadMain(void *) {
    for (;;) {
        std::vector<uint8_t> cmd;
        {
            std::unique_lock<std::mutex> lk(gFwCmdMu);
            gFwCmdCv.wait(lk, [&] { return gFwThreadStop || !gFwCmdQueue.empty(); });
            if (gFwThreadStop && gFwCmdQueue.empty()) break;
            cmd = std::move(gFwCmdQueue.front());
            gFwCmdQueue.erase(gFwCmdQueue.begin());
        }
        IOLockLock(&gDeviceLock);
        fwHandleCmd(cmd.data(), uint32_t(cmd.size()));
        IOLockUnlock(&gDeviceLock);
    }
    return nullptr;
}

static void startFwThread() {
    if (!gFwThreadStarted) {
        gFwThreadStarted = true;
        CHECK(pthread_create(&gFwThread, nullptr, fwThreadMain, nullptr) == 0);
    }
}

static void stopFwThread() {
    if (gFwThreadStarted) {
        {
            std::lock_guard<std::mutex> lk(gFwCmdMu);
            gFwThreadStop = true;
        }
        gFwCmdCv.notify_all();
        pthread_join(gFwThread, nullptr);
        gFwThreadStarted = false;
    }
}

bool QcomIrisDeviceWait(struct qcom_iris_session *s, unsigned ms) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!s->responded) {
        if (IOLockSleepDeadline(&gDeviceLock, s, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) break;
    }
    return s->responded;
}
void QcomIrisDeviceSignal(struct qcom_iris_session *s) {
    IOLockWakeup(&gDeviceLock, s, false);
}

static std::atomic<uint32_t> gFailSendPacketType{0};

int QcomIrisDeviceSend(const void *message, uint32_t size) {
    CHECK(qcom_iris_hfi_valid(message, size));
    const uint32_t failType = gFailSendPacketType.load(std::memory_order_acquire);
    if (failType) {
        for (const struct qcom_iris_hfi_packet *p = qcom_iris_hfi_next(message, NULL); p; p = qcom_iris_hfi_next(message, p)) {
            if (p->type == failType) {
                gFailSendPacketType.store(0, std::memory_order_release);
                return -16; /* EBUSY / injected HFI transport error */
            }
        }
    }
    startFwThread();
    {
        std::lock_guard<std::mutex> lk(gFwCmdMu);
        const uint8_t *p = static_cast<const uint8_t *>(message);
        gFwCmdQueue.emplace_back(p, p + size);
    }
    gFwCmdCv.notify_all();
    return 0;
}

static void fwHandleCmd(const void *message, uint32_t size) {
    (void)size;
    const auto *hdr = static_cast<const struct qcom_iris_hfi_header *>(message);
    for (const struct qcom_iris_hfi_packet *p = qcom_iris_hfi_next(message, NULL); p; p = qcom_iris_hfi_next(message, p)) {
        if (p->type == HFI_CMD_OPEN) {
            const uint32_t sid = p->payload[0];
            FwSession fw;
            fw.id = sid;
            fw.bitDepth = gNextDecBitDepth;
            fw.emitNoshowNext = gNextEmitNoshowOnce;
            fw.largeNextBitstream = gNextLargeEnc;
            gFwSessions[sid] = fw;
            continue;
        }
        auto it = gFwSessions.find(hdr->session_id);
        if (it == gFwSessions.end()) continue;
        FwSession &fw = it->second;
        struct qcom_iris_session *s = findCoreSession(hdr->session_id);
        if (!s) continue;
        switch (p->type) {
        case HFI_PROP_CODEC:
            fw.codec = p->payload[0];
            fw.encoder = (fw.codec == HFI_CODEC_ENCODE_AVC || fw.codec == HFI_CODEC_ENCODE_HEVC);
            break;
        case HFI_PROP_BITSTREAM_RESOLUTION:
            fw.width = p->payload[0] >> 16;
            fw.height = p->payload[0] & 0xffff;
            break;
        case HFI_PROP_LINEAR_STRIDE_SCANLINE:
            fw.sawStrideScanline = p->payload[0];
            break;
        case 0x0300015b: /* HFI_PROP_DECODE_ORDER_OUTPUT */
            fw.decodeOrder = p->payload[0] != 0;
            break;
        case HFI_PROP_AV1_FILM_GRAIN_PRESENT:
            if (p->port == HFI_PORT_RAW) fw.sawFilmGrainOpsc = p->payload[0] != 0;
            break;
        case HFI_PROP_AV1_SUPER_BLOCK_ENABLED:
            if (p->port == HFI_PORT_RAW) fw.sawSuperBlockOpsc = p->payload[0] != 0;
            break;
        case HFI_PROP_TIER:
            fw.sawTierVal = p->payload[0];
            break;
        case HFI_PROP_TOTAL_BITRATE:
            fw.sawBitrate = p->payload[0];
            break;
        case HFI_PROP_MAX_GOP_FRAMES:
            fw.sawGop = p->payload[0];
            break;
        case HFI_PROP_FRAME_RATE:
            fw.sawFrameRate = p->payload[0];
            break;
        case HFI_PROP_PROFILE:
            fw.sawProfile = p->payload[0];
            break;
        case HFI_PROP_LEVEL:
            fw.sawLevel = p->payload[0];
            break;
        case HFI_PROP_MAX_B_FRAMES:
            fw.sawMaxBFrames = p->payload[0];
            break;
        case HFI_PROP_RATE_CONTROL:
            fw.sawRateControl = p->payload[0];
            fw.rateControlCount++;
            break;
        case HFI_PROP_QP_PACKED:
            fw.sawQpPacked.push_back(p->payload[0]);
            break;
        case HFI_PROP_LTR_COUNT:
            fw.sawLtrCount = p->payload[0];
            break;
        case HFI_PROP_LTR_MARK:
            fw.sawLtrMarks.push_back(p->payload[0]);
            break;
        case HFI_PROP_LTR_USE:
            fw.sawLtrUses.push_back(p->payload[0]);
            break;
        case HFI_PROP_LAYER_ENCODING_TYPE:
            fw.sawLayerType = p->payload[0];
            break;
        case HFI_PROP_LAYER_COUNT:
            fw.sawLayerCount = p->payload[0];
            break;
        case HFI_PROP_SIGNAL_COLOR_INFO:
            if (fw.encoder) {
                CHECK(p->port == HFI_PORT_RAW);
                CHECK(p->payload_info == HFI_PAYLOAD_32_PACKED);
                CHECK(!fw.inputStarted);
            }
            fw.sawSignalColorInfo = p->payload[0];
            fw.signalColorInfoCount++;
            break;
        case HFI_PROP_REQUEST_SYNC_FRAME:
            fw.syncFrameRequests++;
            fw.nextFrameKey = true;
            break;
        case HFI_CMD_START:
            if ((!fw.encoder && p->port == HFI_PORT_BITSTREAM) || (fw.encoder && p->port == HFI_PORT_RAW))
                fw.inputStarted = true;
            else
                fw.outputStarted = true;
            fwProcessPending(s, fw);
            break;
        case HFI_CMD_RESUME:
            fwProcessPending(s, fw);
            break;
        case HFI_CMD_STOP: {
            if ((!fw.encoder && p->port == HFI_PORT_BITSTREAM) || (fw.encoder && p->port == HFI_PORT_RAW))
                fw.inputStarted = false;
            else if ((!fw.encoder && p->port == HFI_PORT_RAW) || (fw.encoder && p->port == HFI_PORT_BITSTREAM))
                fw.outputStarted = false;
            uint8_t msg[128];
            struct qcom_iris_hfi_writer w;
            qcom_iris_hfi_begin(&w, msg, sizeof msg, s->session_id, 1);
            qcom_iris_hfi_add(&w, HFI_CMD_STOP, HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_NONE, p->port, 0, NULL, 0);
            fwDeliver(s, msg, qcom_iris_hfi_size(&w));
            break;
        }
        case HFI_CMD_CLOSE: {
            uint8_t msg[128];
            struct qcom_iris_hfi_writer w;
            qcom_iris_hfi_begin(&w, msg, sizeof msg, s->session_id, 1);
            qcom_iris_hfi_add(&w, HFI_CMD_CLOSE, HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_NONE, HFI_PORT_NONE, 0, NULL, 0);
            fwDeliver(s, msg, qcom_iris_hfi_size(&w));
            gFwSessions.erase(it);
            break;
        }
        case HFI_CMD_DRAIN: {
            uint8_t msg[256];
            struct qcom_iris_hfi_writer w;
            qcom_iris_hfi_begin(&w, msg, sizeof msg, s->session_id, 1);
            qcom_iris_hfi_add(&w, HFI_CMD_DRAIN, fw.encoder ? 0 : HFI_FW_FLAGS_SUCCESS, HFI_PAYLOAD_NONE, p->port, 0, NULL, 0);
            fwDeliver(s, msg, qcom_iris_hfi_size(&w));
            fwProcessPending(s, fw);
            if (!fw.stallEncoder && !fw.freeOutputs.empty()) {
                FwBuf ob = fw.freeOutputs.front();
                fw.freeOutputs.erase(fw.freeOutputs.begin());
                const uint32_t outPort = fw.encoder ? HFI_PORT_BITSTREAM : HFI_PORT_RAW;
                const uint32_t outType = fw.encoder ? HFI_BUFFER_BITSTREAM : HFI_BUFFER_RAW;
                fwDeliverBufferDone(s, outType, outPort, ob.index, ob.addr, 0, HFI_BUF_FW_FLAG_LAST, 0, 0);
            }
            break;
        }
        case HFI_CMD_BUFFER: {
            struct qcom_iris_hfi_buffer b;
            memcpy(&b, p->payload, sizeof b);
            if (b.type == HFI_BUFFER_PARTIAL_DATA) fw.sawPartialBuf = true;
            if (b.type == HFI_BUFFER_NON_COMV) fw.sawNonComvBuf = true;
            if (b.flags & HFI_BUF_HOST_FLAG_RELEASE) {
                fwDeliverBufferDone(s, b.type, p->port, b.index, b.base_address, 0, HFI_BUF_FW_FLAG_RELEASE_DONE, 0, 0);
                break;
            }
            const bool isClientIn = fw.encoder ? (b.type == HFI_BUFFER_RAW) : (b.type == HFI_BUFFER_BITSTREAM);
            const bool isClientOut = fw.encoder ? (b.type == HFI_BUFFER_BITSTREAM) : (b.type == HFI_BUFFER_RAW);
            if (isClientIn) {
                if (uint8_t *src = iovaToCpu(b.base_address)) {
                    fw.lastInputBytes = b.data_size;
                    fw.lastInputData.assign(src, src + b.data_size);
                }
                fw.pendingInputs.push_back({b.index, b.base_address, b.buffer_size, b.data_size, b.timestamp});
                fwProcessPending(s, fw);
            } else if (isClientOut) {
                fw.freeOutputs.push_back({b.index, b.base_address, b.buffer_size, 0, 0});
                fwProcessPending(s, fw);
            }
            break;
        }
        default: break;
        }
    }
}

/* Core stubs (real session table on gCore) */
extern "C" {
int qcom_iris_core_get(struct qcom_iris_core *) { return 0; }
void qcom_iris_core_put(struct qcom_iris_core *) {}
int qcom_iris_core_init(struct qcom_iris_core *c) { c->state = QcomIrisCoreInit; c->num_vpp_pipe = 4; return 0; }
uint32_t qcom_iris_core_session_id(struct qcom_iris_core *c) { return ++c->next_session_id; }
int qcom_iris_core_add_session(struct qcom_iris_core *c, struct qcom_iris_session *s) {
    for (unsigned i = 0; i < QcomIrisMaxSessions; ++i)
        if (!c->sessions[i]) { c->sessions[i] = s; return 0; }
    return -16;
}
void qcom_iris_core_remove_session(struct qcom_iris_core *c, struct qcom_iris_session *s) {
    for (unsigned i = 0; i < QcomIrisMaxSessions; ++i)
        if (c->sessions[i] == s) c->sessions[i] = nullptr;
}
}

/* ---- Simulated guest VideoToolbox transport ---- */
struct GuestMsg {
    Header h;
    std::vector<uint8_t> raw;
};

struct EemtRecord {
    int64_t frm = 0;
    int64_t ptsVal = 0;
    int32_t ptsScale = 0;
    int32_t err = 0;
    bool hasPts = false;
};

struct GuestHarness {
    void *host = nullptr;
    std::mutex mu;
    std::condition_variable cv;
    std::vector<GuestMsg> received;
    uint64_t nextReq = 1;
    uint32_t nextPoolSurfaceId = 100;
    uint32_t poolFormat = 875704438; /* '420v' */
    uint32_t poolWidth = 1920, poolHeight = 1080;
    uint32_t dbufCount = 0, demtCount = 0, demtDropCount = 0, efdsCount = 0, eemtCount = 0, epbaCount = 0;
    std::vector<uint8_t> lastEpbaRaw;
    std::vector<uint8_t> lastEfdsRecord;
    std::vector<uint8_t> assembledEemtSbuf;
    std::vector<uint8_t> lastEemtSbuf;
    std::vector<EemtRecord> eemtHistory;
    int32_t lastEemtErr = 0;
    int32_t nextEemtReplyErr = 0;
    bool delayDropOnce = false;
    uint32_t eemtChunks = 0;

    void resetStats() {
        std::lock_guard<std::mutex> lk(mu);
        received.clear();
        dbufCount = demtCount = demtDropCount = efdsCount = eemtCount = epbaCount = eemtChunks = 0;
        lastEpbaRaw.clear();
        lastEfdsRecord.clear();
        assembledEemtSbuf.clear();
        lastEemtSbuf.clear();
        eemtHistory.clear();
        lastEemtErr = 0;
        nextEemtReplyErr = 0;
        delayDropOnce = false;
    }

    static bool onHostSend(void *ctx, const uint8_t *bytes, uint32_t size) {
        auto *self = static_cast<GuestHarness *>(ctx);
        Header h;
        CHECK(header(bytes, size, h));
        GuestMsg gm;
        gm.h = h;
        gm.raw.assign(bytes, bytes + size);

        bool needReply = false;
        bool doDelayDrop = false;
        std::vector<uint8_t> replyBuf;
        uint32_t replySurface = 0;

        {
            std::lock_guard<std::mutex> lk(self->mu);
            if (h.type == cc("Epba")) {
                self->epbaCount++;
                self->lastEpbaRaw.assign(bytes, bytes + size);
            }
            if (h.type == cc("Dbuf") && (h.flags & FlagHostRequest)) {
                self->dbufCount++;
                uint32_t sid = self->nextPoolSurfaceId++;
                createSurface(sid, self->poolFormat, self->poolWidth, self->poolHeight, false);
                replySurface = sid;
                replyBuf.resize(160);
                Writer w(replyBuf.data(), uint32_t(replyBuf.size()));
                w.header(cc("Dbuf"), FlagGuestReply, h.uuid, h.request);
                w.s32(cc(",err"), 0);
                uint8_t pbUuid[16] = {};
                put32(pbUuid, sid);
                w.uuid(cc(",uui"), pbUuid);
                replyBuf.resize(w.size());
                needReply = true;
            } else if (h.type == cc("Demt")) {
                int32_t err = 0;
                int32_t inf = 0;
                paramS32(bytes, size, cc(",err"), err);
                paramS32(bytes, size, cc(",inf"), inf);
                if (inf & 2) self->demtDropCount++;
                else self->demtCount++;
                if (h.flags & FlagHostRequest) {
                    replyBuf.resize(96);
                    Writer w(replyBuf.data(), uint32_t(replyBuf.size()));
                    w.header(cc("Demt"), FlagGuestReply, h.uuid, h.request);
                    w.s32(cc(",err"), 0);
                    replyBuf.resize(w.size());
                    needReply = true;
                }
            } else if ((h.type == cc("Efds") || h.type == cc("TEcd")) && (h.flags & FlagHostRequest)) {
                self->efdsCount++;
                Param ext;
                if (param(bytes, size, cc(",ext"), ext))
                    self->lastEfdsRecord.assign(ext.value, ext.value + ext.size);
                replyBuf.resize(96);
                Writer w(replyBuf.data(), uint32_t(replyBuf.size()));
                w.header(h.type, FlagGuestReply, h.uuid, h.request);
                w.s32(cc(",err"), 0);
                replyBuf.resize(w.size());
                needReply = true;
            } else if (h.type == cc("TEem") && (h.flags & FlagHostRequest)) {
                replyBuf.resize(96);
                Writer w(replyBuf.data(), uint32_t(replyBuf.size()));
                w.header(cc("TEem"), FlagGuestReply, h.uuid, h.request);
                w.s32(cc(",err"), 0);
                replyBuf.resize(w.size());
                needReply = true;
            } else if (h.type == cc("Eemt")) {
                self->eemtChunks++;
                Param sbf;
                if (param(bytes, size, cc(",sbf"), sbf))
                    self->assembledEemtSbuf.insert(self->assembledEemtSbuf.end(), sbf.value, sbf.value + sbf.size);
                if (h.flags & FlagHostRequest) {
                    self->eemtCount++;
                    int32_t err = 0;
                    int64_t frm = 0;
                    paramS32(bytes, size, cc(",err"), err);
                    paramS64(bytes, size, cc(",frm"), frm);
                    self->lastEemtErr = err;
                    self->lastEemtSbuf = self->assembledEemtSbuf;
                    EemtRecord rec{};
                    rec.frm = frm;
                    rec.err = err;
                    if (self->lastEemtSbuf.size() >= 40 &&
                        !memcmp(self->lastEemtSbuf.data() + 4, "sbuf", 4) &&
                        !memcmp(self->lastEemtSbuf.data() + 12, "opts", 4)) {
                        memcpy(&rec.ptsVal, self->lastEemtSbuf.data() + 16, 8);
                        memcpy(&rec.ptsScale, self->lastEemtSbuf.data() + 24, 4);
                        rec.hasPts = true;
                    }
                    self->eemtHistory.push_back(rec);
                    self->assembledEemtSbuf.clear();
                    replyBuf.resize(96);
                    Writer w(replyBuf.data(), uint32_t(replyBuf.size()));
                    w.header(cc("Eemt"), FlagGuestReply, h.uuid, h.request);
                    const int32_t rerr = self->nextEemtReplyErr;
                    self->nextEemtReplyErr = 0;
                    w.s32(cc(",err"), rerr);
                    replyBuf.resize(w.size());
                    needReply = true;
                    if (err == -12912 && self->delayDropOnce) {
                        self->delayDropOnce = false;
                        doDelayDrop = true;
                    }
                }
            }
            self->received.push_back(std::move(gm));
        }
        self->cv.notify_all();
        if (doDelayDrop) usleep(20000);
        if (needReply) {
            /* Deliver guest reply from a helper call (vt_host_message handles FlagGuestReply without c->lock). */
            vt_host_message(self->host, replyBuf.data(), uint32_t(replyBuf.size()),
                            replySurface ? &replySurface : nullptr, replySurface ? 1u : 0u);
        }
        return true;
    }

    GuestMsg waitReply(uint32_t type, uint64_t req) {
        std::unique_lock<std::mutex> lk(mu);
        const bool ok = cv.wait_for(lk, std::chrono::seconds(5), [&] {
            for (const auto &m : received)
                if (m.h.type == type && (m.h.flags & FlagReply) && m.h.request == req) return true;
            return false;
        });
        CHECK(ok);
        for (const auto &m : received)
            if (m.h.type == type && (m.h.flags & FlagReply) && m.h.request == req) return m;
        abort();
    }

    void waitCondition(std::function<bool()> pred) {
        std::unique_lock<std::mutex> lk(mu);
        const bool ok = cv.wait_for(lk, std::chrono::seconds(5), pred);
        CHECK(ok);
    }

    uint64_t sendSimple(uint32_t type, const uint8_t *uuid) {
        uint8_t buf[128];
        const uint64_t req = nextReq++;
        Writer w(buf, sizeof buf);
        w.header(type, FlagRequest, uuid, req);
        CHECK(vt_host_message(host, buf, w.size(), nullptr, 0) == 0);
        return req;
    }
};

/* Helper: build a minimal ImageDescription (=fds) with one extension atom */
static std::vector<uint8_t> makeImageDesc(uint32_t codec, uint16_t w, uint16_t h, uint32_t extType, const uint8_t *ext, uint32_t extLen) {
    const uint32_t total = 86 + 8 + extLen;
    std::vector<uint8_t> d(total, 0);
    put32(d.data(), total);
    put32(d.data() + 4, codec);
    d[32] = uint8_t(w >> 8); d[33] = uint8_t(w);
    d[34] = uint8_t(h >> 8); d[35] = uint8_t(h);
    put32(d.data() + 86, 8 + extLen);
    put32(d.data() + 90, extType);
    if (extLen) memcpy(d.data() + 94, ext, extLen);
    return d;
}

static std::vector<uint8_t> makeSampleBuf(const uint8_t *sdat, uint32_t sdatLen) {
    const uint32_t total = 8 + 8 + sdatLen;
    std::vector<uint8_t> out(total, 0);
    put32(out.data(), total);
    put32(out.data() + 4, cc("sbuf"));
    put32(out.data() + 8, 8 + sdatLen);
    put32(out.data() + 12, cc("sdat"));
    memcpy(out.data() + 16, sdat, sdatLen);
    return out;
}

static void appendRawPara(std::vector<uint8_t> &msg, uint32_t key, uint32_t type, const uint8_t *val, uint32_t len) {
    const size_t at = msg.size();
    msg.resize(at + 16 + len);
    put32(msg.data() + at, 16 + len);
    put32(msg.data() + at + 4, cc("para"));
    put32(msg.data() + at + 8, key);
    put32(msg.data() + at + 12, type);
    if (len) memcpy(msg.data() + at + 16, val, len);
}

static bool containsBytes(const std::vector<uint8_t> &hay, const uint8_t *needle, size_t n) {
    if (!n || hay.size() < n) return false;
    for (size_t i = 0; i + n <= hay.size(); ++i)
        if (!memcmp(hay.data() + i, needle, n)) return true;
    return false;
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
/* ---- Direct iris-encoder device test (through real IrisMedia + IrisSession + IrisBuffers) ---- */
static void testDirectIrisEncoder() {
    CHECK(iris_media_devices() == 2);
    CHECK(iris_media_is_up(IrisMediaDecoder));
    CHECK(iris_media_is_up(IrisMediaEncoder));
    CHECK(!strcmp(iris_media_card(IrisMediaDecoder), "iris decoder"));
    CHECK(strstr(iris_media_card(IrisMediaEncoder), "encoder") != nullptr);

    struct EncSink {
        std::mutex mu;
        std::condition_variable cv;
        unsigned dqOut = 0, dqCap = 0, eos = 0;
        uint32_t lastCapFlags = 0, lastCapBytes = 0;
    } es;
    iris_media_set_sink(IrisMediaEncoder, [](void *ctx, const uint8_t *ev, uint32_t sz) {
        auto *s = static_cast<EncSink *>(ctx);
        uint32_t kind = 0; memcpy(&kind, ev, 4);
        std::lock_guard<std::mutex> lk(s->mu);
        if (kind == 1 && sz >= 8 + 152) {
            uint32_t type = 0, flags = 0, bytes = 0;
            memcpy(&type, ev + 8 + 4, 4);
            memcpy(&flags, ev + 8 + 12, 4);
            memcpy(&bytes, ev + 8 + 88, 4);
            if (type == 10) s->dqOut++;
            else if (type == 9) { s->dqCap++; s->lastCapFlags = flags; s->lastCapBytes = bytes; }
        } else if (kind == 2 && sz >= 12) {
            uint32_t evType = 0; memcpy(&evType, ev + 8, 4);
            if (evType == 2) s->eos++;
        }
        s->cv.notify_all();
    }, &es);

    uint32_t sid = 0;
    CHECK(iris_media_open(IrisMediaEncoder, &sid) == 0 && sid);
    /* Enum framesizes for H264, HEVC, NV12; reject AV1 on encoder */
    uint32_t sz[11] = {0, 0x34363248};
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 74, sz, sizeof sz, sizeof sz) == 0 && sz[3] == 128 && sz[4] == 8192);
    sz[1] = 0x43564548;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 74, sz, sizeof sz, sizeof sz) == 0);
    sz[1] = 0x31305641;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 74, sz, sizeof sz, sizeof sz) != 0);

    /* Portrait 1080x1920 H.264 encode: stride must align 1080 -> 1152 (128B), scanline 1920 (32B) */
    struct {
        uint32_t type, pad, width, height, pixelformat, field, colorspace;
        struct { uint32_t sizeimage, bytesperline; uint16_t reserved[6]; } planes[8];
        uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7], rest[8];
    } f = {};
    f.type = 9; f.width = 1080; f.height = 1920; f.pixelformat = 0x34363248; f.num_planes = 1;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 5, &f, sizeof f, sizeof f) == 0);
    const uint32_t capSize = f.planes[0].sizeimage;
    CHECK(capSize > 0 && (capSize & 4095) == 0);

    memset(&f, 0, sizeof f);
    f.type = 10; f.width = 1080; f.height = 1920; f.pixelformat = 0x3231564e; f.num_planes = 1;
    f.quantization = 1; /* V4L2_QUANTIZATION_FULL_RANGE */
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 5, &f, sizeof f, sizeof f) == 0);
    CHECK(f.width == 1152 && f.height == 1920 && f.planes[0].bytesperline == 1152 && f.quantization == 1);
    const uint32_t inSize = f.planes[0].sizeimage;
    CHECK(inSize == (((1152u * 1920u * 3u / 2u) + 4095u) & ~4095u));
    /* G_FMT echoes quantization on both OUTPUT and CAPTURE */
    {
        auto gf = f;
        memset(&gf, 0, sizeof gf); gf.type = 10;
        CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 4, &gf, sizeof gf, sizeof gf) == 0 && gf.quantization == 1);
        memset(&gf, 0, sizeof gf); gf.type = 9;
        CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 4, &gf, sizeof gf, sizeof gf) == 0 && gf.quantization == 1);
    }

    /* Controls: bitrate, GOP, QP, profile, level, prepend SPS/PPS, frame rate */
    uint32_t ctrl[2] = {0x009909cf, 10000000};
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[1] = 0;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 27, ctrl, sizeof ctrl, sizeof ctrl) == 0 && ctrl[1] == 10000000);
    ctrl[0] = 0x009909cb; ctrl[1] = 45;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990a6b; ctrl[1] = 4; /* H264 High */
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990a67; ctrl[1] = 14; /* H264 Level */
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990a5e; ctrl[1] = 22; /* H264 I-frame QP */
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b84; ctrl[1] = 1; /* Prepend SPS/PPS */
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    /* Reject HEVC control on H.264 session */
    ctrl[0] = 0x00990b67; ctrl[1] = 0;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) != 0);
    /* Frame rate via S_PARM */
    uint32_t parm[51] = {};
    parm[0] = 10; parm[3] = 1; parm[4] = 60;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 22, parm, sizeof parm, sizeof parm) == 0 && parm[4] == 60);

    uint32_t req[5] = {2, 10, 2, 0, 0};
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 8, req, sizeof req, sizeof req) == 0 && req[0] == 2);
    uint32_t reqC[5] = {2, 9, 2, 0, 0};
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 8, reqC, sizeof reqC, sizeof reqC) == 0 && reqC[0] == 2);

    IOBufferMemoryDescriptor *inBuf = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, inSize, 16384);
    IOBufferMemoryDescriptor *capBuf0 = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, capSize, 16384);
    IOBufferMemoryDescriptor *capBuf1 = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, kIODirectionInOut, capSize, 16384);
    struct {
        uint32_t index, type, bytesused, flags, field, pad0;
        int64_t sec, usec; uint8_t tc[16]; uint32_t seq, memory; uint64_t m; uint32_t length, r2, rfd, p1;
        struct { uint32_t bytesused, length; uint64_t m; uint32_t data_offset, res[11]; } plane;
    } b = {};
    /* Queue CAPTURE buffers before STREAMON */
    b.type = 9; b.memory = 2; b.length = 1; b.plane.length = capSize;
    b.index = 0; b.plane.m = 0x3000; CHECK(iris_media_qbuf(IrisMediaEncoder, sid, &b, capBuf0) == 0);
    b.index = 1; b.plane.m = 0x3001; CHECK(iris_media_qbuf(IrisMediaEncoder, sid, &b, capBuf1) == 0);

    uint32_t t = 10; CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 18, &t, 4, 0) == 0);
    t = 9; CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 18, &t, 4, 0) == 0);
    {
        /* Verify HFI_PROP_SIGNAL_COLOR_INFO carried full-range = 1 (0x36000003). */
        uint32_t colorInfo = 0;
        for (int tries = 0; tries < 200; ++tries) {
            IOLockLock(&gDeviceLock);
            if (gFwSessions.size() == 1 && gFwSessions.begin()->second.signalColorInfoCount >= 1)
                colorInfo = gFwSessions.begin()->second.sawSignalColorInfo;
            IOLockUnlock(&gDeviceLock);
            if (colorInfo) break;
            IOSleep(5);
        }
        CHECK(colorInfo == 0x36000003u);
    }

    /* Dynamic bitrate + force keyframe while streaming */
    ctrl[0] = 0x009909cf; ctrl[1] = 6000000;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x009909e5; ctrl[1] = 1;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    /* IrisCidUniformFrameQp MUST return EBUSY (16) while streaming in non-HFI_RC_OFF mode */
    ctrl[0] = IrisCidUniformFrameQp; ctrl[1] = 30;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 16);

    /* Submit 1 NV12 frame -> receive Annex-B bitstream + BufFlagKeyframe (0x8) */
    memset(&b, 0, sizeof b);
    b.type = 10; b.index = 0; b.memory = 2; b.length = 1; b.sec = 77;
    b.plane.length = inSize; b.plane.bytesused = inSize; b.plane.m = 0x4000;
    CHECK(iris_media_qbuf(IrisMediaEncoder, sid, &b, inBuf) == 0);
    {
        std::unique_lock<std::mutex> lk(es.mu);
        CHECK(es.cv.wait_for(lk, std::chrono::seconds(3), [&] { return es.dqOut >= 1 && es.dqCap >= 1; }));
        CHECK((es.lastCapFlags & 0x8u) != 0 && es.lastCapBytes > 0);
    }

    /* Drain with EncCmdStop (1) -> LAST + EOS, then resume with EncCmdStart (0) */
    uint32_t encCmd[10] = {1};
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 77, encCmd, sizeof encCmd, sizeof encCmd) == 0);
    {
        std::unique_lock<std::mutex> lk(es.mu);
        CHECK(es.cv.wait_for(lk, std::chrono::seconds(3), [&] { return es.eos >= 1 && (es.lastCapFlags & 0x00100000u); }));
    }
    encCmd[0] = 0;
    CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 77, encCmd, sizeof encCmd, sizeof encCmd) == 0);

    /* Verify STOP on encoder OUTPUT (HFI_PORT_RAW) pauses INPUT, NOT OUTPUT! */
    t = 10; CHECK(iris_media_ioctl(IrisMediaEncoder, sid, 19, &t, 4, 0) == 0);
    struct qcom_iris_session *curSess = nullptr;
    for (unsigned i = 0; i < QcomIrisMaxSessions; ++i)
        if (gCore.sessions[i] && gCore.sessions[i]->encoder) curSess = gCore.sessions[i];
    CHECK(curSess != nullptr);
    CHECK((curSess->sub_state & QcomIrisSubInputPause) != 0);
    CHECK((curSess->sub_state & QcomIrisSubOutputPause) == 0);

    CHECK(iris_media_close(IrisMediaEncoder, sid) == 0);
    inBuf->release(); capBuf0->release(); capBuf1->release();

    /* HEVC encoder direct controls: CBR/peak bitrate, HEVC profile/level, QP, temporal layers */
    uint32_t hevcSid = 0;
    CHECK(iris_media_open(IrisMediaEncoder, &hevcSid) == 0 && hevcSid);
    memset(&f, 0, sizeof f);
    f.type = 9; f.width = 1280; f.height = 720; f.pixelformat = 0x43564548; f.num_planes = 1;
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 5, &f, sizeof f, sizeof f) == 0);
    ctrl[0] = 0x009909ce; ctrl[1] = 1; /* CBR */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x009909d0; ctrl[1] = 15000000; /* peak bitrate */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b67; ctrl[1] = 0; /* HEVC Main */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b68; ctrl[1] = 7; /* HEVC Level */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b5a; ctrl[1] = 24; /* HEVC I-frame QP */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b58; ctrl[1] = 10; /* HEVC min QP */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b59; ctrl[1] = 44; /* HEVC max QP */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b5e; ctrl[1] = 1; /* HEVC hier coding type */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    ctrl[0] = 0x00990b5f; ctrl[1] = 2; /* HEVC hier coding layers */
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) == 0);
    /* Reject H.264 control on HEVC session */
    ctrl[0] = 0x00990a6b; ctrl[1] = 4;
    CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, ctrl, sizeof ctrl, sizeof ctrl) != 0);
    /* Full I/P/B rollback verification on IrisCidUniformFrameQp HFI_PROP_QP_PACKED send failure */
    {
        uint32_t rcOff[2] = {0x009909d7, 0}; /* CidFrameRcEnable = 0 -> HFI_RC_OFF */
        CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, rcOff, sizeof rcOff, sizeof rcOff) == 0);
        uint32_t uq[2] = {IrisCidUniformFrameQp, 24};
        CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, uq, sizeof uq, sizeof uq) == 0);
        memset(&f, 0, sizeof f);
        f.type = 10; f.width = 1280; f.height = 720; f.pixelformat = 0x3231564e; f.num_planes = 1;
        CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 5, &f, sizeof f, sizeof f) == 0);
        uint32_t rO[5] = {1, 10, 2, 0, 0}, rC[5] = {1, 9, 2, 0, 0};
        CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 8, rO, sizeof rO, sizeof rO) == 0);
        CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 8, rC, sizeof rC, sizeof rC) == 0);
        uint32_t stType = 10; CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 18, &stType, 4, 0) == 0);
        stType = 9; CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 18, &stType, 4, 0) == 0);
        gFailSendPacketType.store(HFI_PROP_QP_PACKED, std::memory_order_release);
        uq[1] = 38;
        CHECK(iris_media_ioctl(IrisMediaEncoder, hevcSid, 28, uq, sizeof uq, sizeof uq) != 0);
        /* Verify ALL THREE I/P/B QP caps rolled back cleanly to 24 (NOT torn to 38)! */
        struct qcom_iris_session *hs = nullptr;
        for (unsigned i = 0; i < QcomIrisMaxSessions; ++i)
            if (gCore.sessions[i] && gCore.sessions[i]->encoder) hs = gCore.sessions[i];
        CHECK(hs != nullptr);
        CHECK(hs->caps[QcomIrisCapIFrameQpHevc].value == 24);
        CHECK(hs->caps[QcomIrisCapPFrameQpHevc].value == 24);
        CHECK(hs->caps[QcomIrisCapBFrameQpHevc].value == 24);
        gFailSendPacketType.store(0, std::memory_order_release);
    }
    CHECK(iris_media_close(IrisMediaEncoder, hevcSid) == 0);
    CHECK(gIovaMap.empty());
    printf("direct iris-encoder (H.264 portrait 1080x1920 + HEVC controls, keyframe, EncCmdStop/Start, STOP pause): ok\n");
}
#endif

/* ---- Full VtHost decode test helper (AV1, VP9, H.264, HEVC; 8-bit & 10-bit) ---- */
static void testVtDecode(GuestHarness &g, uint32_t codec, uint16_t w, uint16_t h, bool tenBit,
                         uint32_t extType, const std::vector<uint8_t> &ext,
                         const std::vector<uint8_t> &frame1, const std::vector<uint8_t> &frame2,
                         bool testNoshow, bool expectDupSeqSuppressed = false) {
    g.resetStats();
    g.poolFormat = tenBit ? cc("x420") : 875704438;
    g.poolWidth = w;
    g.poolHeight = h;
    gNextDecBitDepth = tenBit ? ((10u << 16) | 10u) : ((8u << 16) | 8u);
    gNextEmitNoshowOnce = testNoshow;

    uint8_t uuid[16] = {};
    put32(uuid, codec);
    put32(uuid + 4, tenBit ? 10 : 8);

    /* +dec */
    {
        uint8_t buf[128];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("+dec"), FlagRequest, uuid, req);
        wr.s32(cc(",cod"), int32_t(codec));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("+dec"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }
    /* dsup & dcop */
    {
        const uint64_t req = g.sendSimple(cc("dsup"), uuid);
        GuestMsg rep = g.waitReply(cc("dsup"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);

        Plist p;
        const int key = p.string("UsingHardwareAcceleratedVideoDecoder");
        uint8_t buf[256];
        const uint64_t req2 = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("dcop"), FlagRequest, uuid, req2);
        wr.plist(cc(",key"), p, key);
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep2 = g.waitReply(cc("dcop"), req2);
        int32_t err2 = -1; CHECK(paramS32(rep2.raw.data(), uint32_t(rep2.raw.size()), cc(",err"), err2) && err2 == 0);
    }
    /* dsta */
    {
        auto fds = makeImageDesc(codec, w, h, extType, ext.data(), uint32_t(ext.size()));
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("dsta")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",fds"), cc("=fds"), fds.data(), uint32_t(fds.size()));
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("dsta"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }
    /* dfrm frame 1 & frame 2 (async) */
    auto sendDfrm = [&](int64_t fid, const std::vector<uint8_t> &sdat) {
        auto sbuf = makeSampleBuf(sdat.data(), uint32_t(sdat.size()));
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("dfrm")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        uint8_t fb[8]; put64(fb, uint64_t(fid));
        uint8_t fl[4]; put32(fl, 1); /* async */
        appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
        appendRawPara(msg, cc(",dfl"), cc("=s32"), fl, 4);
        appendRawPara(msg, cc(",sbf"), cc("=sbf"), sbuf.data(), uint32_t(sbuf.size()));
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("dfrm"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    };
    sendDfrm(1, frame1);
    g.waitCondition([&] { return g.demtCount >= 1; });
    CHECK(g.demtDropCount == 0);

    /* Inspect firmware session invariants while open */
    {
        IOLockLock(&gDeviceLock);
        CHECK(gFwSessions.size() == 1);
        const FwSession &fw = gFwSessions.begin()->second;
        CHECK(fw.decodeOrder);
        if (codec == cc("av01")) {
            CHECK(fw.sawPartialBuf && !fw.sawNonComvBuf);
            CHECK(fw.sawFilmGrainOpsc && fw.sawSuperBlockOpsc);
            if (expectDupSeqSuppressed) CHECK(fw.lastInputBytes == frame1.size());
        } else if (codec == cc("hvc1")) {
            CHECK(fw.sawTierVal == 1);
        }
        IOLockUnlock(&gDeviceLock);
    }

    sendDfrm(2, frame2);
    g.waitCondition([&] { return g.demtCount >= 2; });
    CHECK(g.demtDropCount == 0);

    /* Verify decoded pixel data landed in the last pool surface */
    {
        std::lock_guard<std::mutex> lk(gSurfMu);
        const FakeSurface &last = gSurfaces.rbegin()->second;
        if (tenBit) {
            uint16_t px = 0; memcpy(&px, last.mem + last.plane0Off, 2);
            CHECK(px == 0x5A00u);
        } else {
            CHECK(last.mem[last.plane0Off] == 0x5Au);
        }
    }

    /* dfin, dinv, -dec */
    {
        const uint64_t rFin = g.sendSimple(cc("dfin"), uuid);
        GuestMsg repFin = g.waitReply(cc("dfin"), rFin);
        int32_t err = -1; CHECK(paramS32(repFin.raw.data(), uint32_t(repFin.raw.size()), cc(",err"), err) && err == 0);
        const uint64_t rInv = g.sendSimple(cc("dinv"), uuid);
        GuestMsg repInv = g.waitReply(cc("dinv"), rInv);
        CHECK(paramS32(repInv.raw.data(), uint32_t(repInv.raw.size()), cc(",err"), err) && err == 0);
        g.sendSimple(cc("-dec"), uuid);
    }
    destroyAllSurfaces();
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
/* ---- Full VtHost encode test (H.264 and HEVC) ---- */
static void testVtEncode(GuestHarness &g, uint32_t codec, uint32_t w, uint32_t h, uint32_t finishFourcc) {
    g.resetStats();
    gNextLargeEnc = false;

    uint8_t uuid[16] = {};
    put32(uuid, codec);
    put32(uuid + 4, 0xE4C0);

    /* encs: must advertise both avc1 and hvc1 under Apple AVE encoder IDs for low-latency RC compatibility */
    {
        const uint64_t req = g.sendSimple(cc("encs"), uuid);
        GuestMsg rep = g.waitReply(cc("encs"), req);
        Param enc;
        CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",enc"), enc));
        std::vector<uint8_t> raw(enc.value, enc.value + enc.size);
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("com.apple.videotoolbox.videoencoder.ave.avc"), 43));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("com.apple.videotoolbox.videoencoder.ave.hevc"), 44));
    }

    /* +enc */
    {
        uint8_t buf[128];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("+enc"), FlagRequest, uuid, req);
        wr.s32(cc(",cod"), int32_t(codec));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("+enc"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }

    /* esup & ecop */
    {
        const uint64_t req = g.sendSimple(cc("esup"), uuid);
        GuestMsg rep = g.waitReply(cc("esup"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        Param sup;
        CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",sup"), sup));
        std::vector<uint8_t> supRaw(sup.value, sup.value + sup.size);
        CHECK(containsBytes(supRaw, reinterpret_cast<const uint8_t *>("EnableUserRefForFacetime"), 24));
        CHECK(containsBytes(supRaw, reinterpret_cast<const uint8_t *>("UseLongTermReference"), 20));
        CHECK(containsBytes(supRaw, reinterpret_cast<const uint8_t *>("NumberOfTemporalLayers"), 22));

        Plist p;
        const int key = p.string("UsingHardwareAcceleratedVideoEncoder");
        uint8_t buf[256];
        const uint64_t req2 = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("ecop"), FlagRequest, uuid, req2);
        wr.plist(cc(",key"), p, key);
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep2 = g.waitReply(cc("ecop"), req2);
        int32_t err2 = -1; CHECK(paramS32(rep2.raw.data(), uint32_t(rep2.raw.size()), cc(",err"), err2) && err2 == 0);

        /* Unknown ecop must return kVTPropertyNotSupportedErr (-12900) */
        Plist pBad;
        const int kBad = pBad.string("MVHEVCVideoLayerIDs");
        const uint64_t req3 = g.nextReq++;
        Writer wr3(buf, sizeof buf);
        wr3.header(cc("ecop"), FlagRequest, uuid, req3);
        wr3.plist(cc(",key"), pBad, kBad);
        CHECK(vt_host_message(g.host, buf, wr3.size(), nullptr, 0) == 0);
        GuestMsg rep3 = g.waitReply(cc("ecop"), req3);
        int32_t err3 = 0; CHECK(paramS32(rep3.raw.data(), uint32_t(rep3.raw.size()), cc(",err"), err3) && err3 == -12900);
    }

    /* eset: bitrate, GOP, FPS, ProfileLevel */
    auto sendEsetInt = [&](const char *k, int64_t v) {
        Plist pk, pv;
        const int nk = pk.string(k), nv = pv.integer(v);
        uint8_t buf[384];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, nk);
        wr.plist(cc(",val"), pv, nv);
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    };
    auto sendEsetStr = [&](const char *k, const char *v) {
        Plist pk, pv;
        const int nk = pk.string(k), nv = pv.string(v);
        uint8_t buf[384];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, nk);
        wr.plist(cc(",val"), pv, nv);
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    };
    auto sendEsetBool = [&](const char *k, bool v) {
        Plist pk, pv;
        const int nk = pk.string(k), nv = pv.boolean(v);
        uint8_t buf[384];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, nk);
        wr.plist(cc(",val"), pv, nv);
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    };
    const bool isHevc = (codec == cc("hvc1"));

    /* esta */
    {
        uint8_t vdi[8]; put32(vdi, w); put32(vdi + 4, h);
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("esta"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        CHECK(g.epbaCount == 1);
        /* Verify Epba advertises BOTH '420v' (875704438) and '420f' (875704422) pixel formats. */
        const uint8_t fmt420v[9] = {0x13, 0, 0, 0, 0, '4', '2', '0', 'v'};
        const uint8_t fmt420f[9] = {0x13, 0, 0, 0, 0, '4', '2', '0', 'f'};
        CHECK(containsBytes(g.lastEpbaRaw, fmt420v, sizeof fmt420v));
        CHECK(containsBytes(g.lastEpbaRaw, fmt420f, sizeof fmt420f));
    }

    /* The properties come after esta, as VTCompressionSessionCreate starts the session before the client can set any: one by one
     * (eset) and in a dictionary (emul), the frame rate a 4-byte real as a CFNumber made from a float is. */
    sendEsetInt("AverageBitRate", isHevc ? 12000000 : 8000000);
    {
        Plist d;
        const int keys[3] = {d.string("MaxKeyFrameInterval"), d.string("ExpectedFrameRate"), d.string("AllowFrameReordering")};
        const int values[3] = {d.integer(60), d.data(reinterpret_cast<const uint8_t *>("\x42\x70\x00\x00"), 4), d.boolean(true)};
        uint8_t pb[384];
        uint32_t pn = d.write(d.dict(keys, values, 3), pb, sizeof pb);
        CHECK(pn > 0);
        for (uint32_t i = 0; i + 5 <= pn; ++i)   /* 60.0f: the data node's marker made a 4-byte real's */
            if (pb[i] == 0x44 && !memcmp(pb + i + 1, "\x42\x70\x00\x00", 4)) { pb[i] = 0x22; break; }
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("emul")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",pro"), cc("=pls"), pb, pn);
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("emul"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }
    if (isHevc) {
        sendEsetStr("ColorPrimaries", "P3_D65");
        sendEsetStr("TransferFunction", "ITU_R_709_2");
        sendEsetStr("YCbCrMatrix", "ITU_R_709_2");
    }
    sendEsetBool("AllowFrameReordering", true);
    sendEsetStr("ProfileLevel", isHevc ? "HEVC_Main_AutoLevel" : "H264_High_4_1");

    const uint32_t expectStride = (w + 127u) & ~127u;
    const uint32_t expectScanline = (h + 31u) & ~31u;
    /* Create initial NV12 source surface: '420v' for H.264, '420f' (Camera full-range!) for HEVC Frame 1; requirePort=true tests XPC holder path too! */
    const uint32_t firstFmt = isHevc ? cc("420f") : cc("420v");
    FakeSurface *srcSurf = createSurface(500, firstFmt, w, h, !isHevc);
    for (uint32_t y = 0; y < h; ++y)
        memset(srcSurf->mem + srcSurf->plane0Off + y * srcSurf->stride, 0x33, w);
    for (uint32_t y = 0; y < h / 2; ++y)
        memset(srcSurf->mem + srcSurf->plane1Off + y * srcSurf->stride, 0xCC, w);

    auto sendEfrmExpect = [&](int64_t fid, uint32_t surfId, bool forceKey, int32_t expectErr) {
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        uint8_t fb[8]; put64(fb, uint64_t(fid));
        uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
        uint8_t dur[24] = {}; put64(dur, 1000); put32(dur + 8, 60000); put32(dur + 12, 1);
        uint8_t fu[16] = {}; put64(fu, uint64_t(fid));
        appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
        appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
        appendRawPara(msg, cc(",dur"), cc("=dat"), dur, 24);
        appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
        if (forceKey) {
            Plist prp;
            const int k = prp.string(isHevc ? "ForceKeyFrame" : "EncoderForceKeyframe");
            const int v = prp.boolean(true);
            const int d = prp.dict(&k, &v, 1);
            uint8_t pb[256];
            const uint32_t pn = prp.write(d, pb, sizeof pb);
            CHECK(pn > 0);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
        }
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &surfId, 1) == 0);
        GuestMsg rep = g.waitReply(cc("efrm"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expectErr);
    };
    auto sendEfrm = [&](int64_t fid, uint32_t surfId, bool forceKey) {
        sendEfrmExpect(fid, surfId, forceKey, 0);
    };

    /* Frame 1: IDR; the queues start with it, with everything set so far. */
    sendEfrm(1, 500, false);
    g.waitCondition([&] { return g.eemtCount >= 1; });
    CHECK(g.lastEemtErr == 0 && g.efdsCount == 1);
    {
        IOLockLock(&gDeviceLock);
        CHECK(gFwSessions.size() == 1);
        const FwSession &fw = gFwSessions.begin()->second;
        CHECK(fw.encoder);
        CHECK(fw.sawStrideScanline == ((expectStride << 16) | expectScanline));
        CHECK(fw.sawBitrate == (isHevc ? 12000000u : 8000000u));
        CHECK(fw.sawGop == 59u);   /* a period of 60 */
        CHECK(fw.sawFrameRate == (60u << 16));
        CHECK(fw.sawProfile == (isHevc ? 0u : 4u));
        CHECK(fw.sawLevel == (isHevc ? 0xffffffffu : 12u));   /* H.264 4.1 asked for, HEVC left to the firmware */
        CHECK(fw.sawMaxBFrames == 0u);
        IOLockUnlock(&gDeviceLock);
    }

    /* Verify firmware received NV12 with exact aligned stride/scanline chroma offset, matching color range, + CAPTURE DMA cache invalidation! */
    uint32_t colorCountAfterF1 = 0;
    {
        IOLockLock(&gDeviceLock);
        const FwSession &fw = gFwSessions.begin()->second;
        const uint32_t yBytes = expectStride * expectScanline;
        CHECK(fw.sawSignalColorInfo == (isHevc ? 0x370c0101u : 0x34000003u));
        colorCountAfterF1 = fw.signalColorInfoCount;
        CHECK(fw.lastInputData.size() >= yBytes + expectStride * (expectScanline / 2));
        CHECK(fw.lastInputData[0] == 0x33 && fw.lastInputData[w - 1] == 0x33);
        CHECK(fw.lastInputData[yBytes] == 0xCC && fw.lastInputData[yBytes + w - 1] == 0xCC);
        bool sawCaptureCacheInvalidate = false;
        for (const auto &kv : gIovaMap)
            if (kv.second.desc && kv.second.desc->flushes >= 2) sawCaptureCacheInvalidate = true;
        CHECK(sawCaptureCacheInvalidate);
        IOLockUnlock(&gDeviceLock);
    }

    /* Verify Efds config record: avcC for H.264, hvcC with EPB-stripped general_level_idc=0x78 for HEVC! */
    if (!isHevc) {
        const uint8_t avccHead[5] = {1, 0x64, 0x00, 0x28, 0xff};
        CHECK(containsBytes(g.lastEfdsRecord, avccHead, sizeof avccHead));
        CHECK(containsBytes(g.lastEemtSbuf, kH264Idr, sizeof kH264Idr));
        CHECK(!containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
    } else {
        /* hvcC header: version=1, general_ptl[0..11] = {0x01, 0x60,0,0,0, 0x80,0,0,0,0,0, 0x78}, ..., chroma=0xfd, luma8=0xf8, chroma8=0xf8! */
        const uint8_t hvccHead[19] = {1, 0x01, 0x60, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x78,
                                      0xf0, 0x00, 0xfc, 0xfd, 0xf8, 0xf8};
        CHECK(containsBytes(g.lastEfdsRecord, hvccHead, sizeof hvccHead));
        CHECK(containsBytes(g.lastEemtSbuf, kHevcIdr, sizeof kHevcIdr));
        CHECK(!containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
    }
    /* Verify Eemt sample timing info (stia) leaves DTS (bytes 48..71) invalid (all zero) to match B-frames=0. */
    {
        Atom sbuf, stia;
        CHECK(find(g.lastEemtSbuf.data(), uint32_t(g.lastEemtSbuf.size()), cc("sbuf"), sbuf));
        CHECK(find(sbuf.body, sbuf.size, cc("stia"), stia) && stia.size == 72);
        for (uint32_t k = 48; k < 72; ++k) CHECK(stia.body[k] == 0);
    }

    /* Frame 2: P-frame with same pixel format -> Efds NOT re-sent, NotSync present, zero redundant color-range reconfig */
    sendEfrm(2, 500, false);
    g.waitCondition([&] { return g.eemtCount >= 2; });
    CHECK(g.lastEemtErr == 0 && g.efdsCount == 1);
    CHECK(containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
    {
        IOLockLock(&gDeviceLock);
        CHECK(gFwSessions.begin()->second.signalColorInfoCount == colorCountAfterF1);
        IOLockUnlock(&gDeviceLock);
    }

    /* Unexpected 10-bit 'x420' surface must be rejected cleanly (-12902), released (refCount==0), and never fed to VPU! */
    {
        createSurface(501, cc("x420"), w, h, false);
        uint32_t encodedBefore = 0;
        IOLockLock(&gDeviceLock);
        encodedBefore = gFwSessions.begin()->second.encodedFrames;
        IOLockUnlock(&gDeviceLock);
        sendEfrmExpect(99, 501, false, -12902);
        {
            std::lock_guard<std::mutex> lk(gSurfMu);
            CHECK(gSurfaces[501].refCount == 0);
        }
        IOLockLock(&gDeviceLock);
        CHECK(gFwSessions.begin()->second.encodedFrames == encodedBefore);
        IOLockUnlock(&gDeviceLock);
    }

    /* Alternate range ('420f' <-> '420v') must reconfigure HFI_PROP_SIGNAL_COLOR_INFO cleanly! */
    {
        const uint32_t altFmt = isHevc ? cc("420v") : cc("420f");
        const uint32_t altColor = isHevc ? 0x350c0101u : 0x36000003u;
        const uint32_t origColor = isHevc ? 0x370c0101u : 0x34000003u;
        FakeSurface *altSurf = createSurface(502, altFmt, w, h, false);
        for (uint32_t y = 0; y < h; ++y)
            memset(altSurf->mem + altSurf->plane0Off + y * altSurf->stride, 0x44, w);
        for (uint32_t y = 0; y < h / 2; ++y)
            memset(altSurf->mem + altSurf->plane1Off + y * altSurf->stride, 0xBB, w);
        const uint32_t eemtBefore = g.eemtCount;
        sendEfrm(3, 502, false);
        g.waitCondition([&] { return g.eemtCount >= eemtBefore + 1; });
        CHECK(g.lastEemtErr == 0);
        CHECK(containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
        IOLockLock(&gDeviceLock);
        const FwSession &fw = gFwSessions.begin()->second;
        const uint32_t yBytes = expectStride * expectScanline;
        CHECK(fw.sawSignalColorInfo == altColor);
        CHECK(fw.syncFrameRequests == 0);
        CHECK(fw.lastInputData[0] == 0x44 && fw.lastInputData[w - 1] == 0x44);
        CHECK(fw.lastInputData[yBytes] == 0xBB && fw.lastInputData[yBytes + w - 1] == 0xBB);
        IOLockUnlock(&gDeviceLock);

        /* Switching back to original range must restore HFI_PROP_SIGNAL_COLOR_INFO! */
        sendEfrm(4, 500, false);
        g.waitCondition([&] { return g.eemtCount >= eemtBefore + 2; });
        CHECK(g.lastEemtErr == 0);
        CHECK(containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
        IOLockLock(&gDeviceLock);
        CHECK(gFwSessions.begin()->second.sawSignalColorInfo == origColor);
        CHECK(gFwSessions.begin()->second.syncFrameRequests == 0);
        IOLockUnlock(&gDeviceLock);
    }

    if (!isHevc) {
        /* Frame 5: ForceKeyFrame -> HFI_PROP_REQUEST_SYNC_FRAME + keyframe Eemt (no NotSync) */
        const uint32_t eemtBase = g.eemtCount;
        sendEfrm(5, 500, true);
        g.waitCondition([&] { return g.eemtCount >= eemtBase + 1; });
        CHECK(!containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
        {
            IOLockLock(&gDeviceLock);
            CHECK(gFwSessions.begin()->second.syncFrameRequests == 1);
            gFwSessions.begin()->second.largeNextBitstream = true;
            IOLockUnlock(&gDeviceLock);
        }
        /* Frame 6: Large 24 KiB bitstream -> multi-chunk Eemt (> 16 KiB) */
        const uint32_t chunksBefore = g.eemtChunks;
        sendEfrm(6, 500, false);
        g.waitCondition([&] { return g.eemtCount >= eemtBase + 2; });
        CHECK(g.eemtChunks - chunksBefore >= 2 && g.lastEemtSbuf.size() > 24000);

        /* Surface cache LRU eviction test: > 50 unique surface IDs must trigger SurfaceRelease! */
        const uint32_t relBefore = gSurfaceReleases.load();
        for (uint32_t i = 0; i < 52; ++i) {
            const uint32_t sid = 600 + i;
            createSurface(sid, 875704438, w, h, false);
            sendEfrm(10 + i, sid, false);
            g.waitCondition([&] { return g.eemtCount >= eemtBase + 3 + i; });
        }
        CHECK(gSurfaceReleases.load() > relBefore);
    }

    /* Drain with efin or ecfr -> reply with matching FourCC */
    {
        const uint64_t rFin = g.sendSimple(finishFourcc, uuid);
        GuestMsg repFin = g.waitReply(finishFourcc, rFin);
        int32_t err = -1; CHECK(paramS32(repFin.raw.data(), uint32_t(repFin.raw.size()), cc(",err"), err) && err == 0);
        const uint64_t rInv = g.sendSimple(cc("einv"), uuid);
        GuestMsg repInv = g.waitReply(cc("einv"), rInv);
        CHECK(paramS32(repInv.raw.data(), uint32_t(repInv.raw.size()), cc(",err"), err) && err == 0);
        g.sendSimple(cc("-enc"), uuid);
    }
    destroyAllSurfaces();
}

#include "VtLowLatencyRc.h"

/* Structural sbuf atom + bplist integer parser for verifying DecodedPictureBuffer attachments. */
struct ParsedDpb {
    bool found = false;
    int64_t numRefFrames = -1;
    std::vector<int64_t> frameNums;
    std::vector<int64_t> refTypes;
    uint32_t subDictCount = 0;
};

static bool decodeBplistInt(const uint8_t *p, uint32_t n, int64_t &out) {
    if (n < 40 || memcmp(p, "bplist00", 8) != 0) return false;
    const uint8_t offSz = p[n - 26], refSz = p[n - 25];
    if (!offSz || offSz > 8 || !refSz || refSz > 8) return false;
    auto readBE = [](const uint8_t *b, uint32_t sz) -> uint64_t {
        uint64_t v = 0; for (uint32_t i = 0; i < sz; ++i) v = (v << 8) | b[i]; return v;
    };
    const uint64_t numObj = readBE(p + n - 24, 8);
    const uint64_t topObj = readBE(p + n - 16, 8);
    const uint64_t tblOff = readBE(p + n - 8, 8);
    if (topObj >= numObj || tblOff + (topObj + 1) * offSz > n - 32) return false;
    const uint64_t off = readBE(p + tblOff + topObj * offSz, offSz);
    if (off >= n - 32) return false;
    const uint8_t m = p[off];
    if ((m & 0xf0) != 0x10) return false;
    const uint32_t bytes = 1u << (m & 0x0f);
    if (bytes > 8 || off + 1 + bytes > n - 32) return false;
    uint64_t v = readBE(p + off + 1, bytes);
    out = int64_t(v);
    return true;
}

static bool extractStrk(const uint8_t *p, uint32_t n, std::string &out) {
    if (n < 8) return false;
    const uint32_t sz = be32(p), ty = be32(p + 4);
    if (ty != cc("strk") || sz < 8 || sz > n) return false;
    const uint8_t *pl = p + 8; const uint32_t pn = sz - 8;
    if (pn < 40 || memcmp(pl, "bplist00", 8) != 0) return false;
    const uint8_t offSz = pl[pn - 26];
    auto readBE = [](const uint8_t *b, uint32_t s) -> uint64_t {
        uint64_t v = 0; for (uint32_t i = 0; i < s; ++i) v = (v << 8) | b[i]; return v;
    };
    const uint64_t topObj = readBE(pl + pn - 16, 8);
    const uint64_t tblOff = readBE(pl + pn - 8, 8);
    const uint64_t off = readBE(pl + tblOff + topObj * offSz, offSz);
    if ((pl[off] & 0xf0) != 0x50) return false;
    uint32_t len = pl[off] & 0x0f; uint64_t at = off + 1;
    if (len == 0x0f) {
        const uint32_t lb = 1u << (pl[at] & 0x0f);
        len = uint32_t(readBE(pl + at + 1, lb));
        at += 1 + lb;
    }
    if (at + len > pn - 32) return false;
    out.assign(reinterpret_cast<const char *>(pl + at), len);
    return true;
}

static void walkAtoms(const uint8_t *p, uint32_t n, const std::function<void(uint32_t, const uint8_t *, uint32_t)> &fn) {
    uint32_t pos = 0;
    while (pos + 8 <= n) {
        const uint32_t sz = be32(p + pos), ty = be32(p + pos + 4);
        if (sz < 8 || pos + sz > n) break;
        fn(ty, p + pos + 8, sz - 8);
        pos += sz;
    }
}

static ParsedDpb parseDpbFromSbuf(const std::vector<uint8_t> &sbuf) {
    ParsedDpb res;
    std::function<void(const uint8_t *, uint32_t)> scan = [&](const uint8_t *p, uint32_t n) {
        walkAtoms(p, n, [&](uint32_t ty, const uint8_t *body, uint32_t bsz) {
            if (ty == cc("sbuf") || ty == cc("sary") || ty == cc("aray") || ty == cc("dict")) {
                scan(body, bsz);
            } else if (ty == cc("keyv") && bsz >= 8) {
                std::string k;
                const uint32_t ksz = be32(body);
                if (extractStrk(body, bsz, k) && k == "DecodedPictureBuffer" && ksz + 8 <= bsz) {
                    const uint32_t dty = be32(body + ksz + 4);
                    const uint32_t dsz = be32(body + ksz);
                    if (dty == cc("dict") && ksz + dsz <= bsz) {
                        res.found = true;
                        walkAtoms(body + ksz + 8, dsz - 8, [&](uint32_t kty, const uint8_t *kb, uint32_t kbsz) {
                            if (kty != cc("keyv") || kbsz < 8) return;
                            std::string dk;
                            const uint32_t dksz = be32(kb);
                            if (!extractStrk(kb, kbsz, dk) || dksz + 8 > kbsz) return;
                            const uint32_t vty = be32(kb + dksz + 4), vsz = be32(kb + dksz);
                            if (dksz + vsz > kbsz) return;
                            if (dk == "NumberOfReferenceFrames" && vty == cc("nmbv")) {
                                decodeBplistInt(kb + dksz + 8, vsz - 8, res.numRefFrames);
                            } else if (dk == "DPBReferenceFrames" && vty == cc("aray")) {
                                walkAtoms(kb + dksz + 8, vsz - 8, [&](uint32_t ety, const uint8_t *eb, uint32_t ebsz) {
                                    if (ety != cc("dict")) return;
                                    int64_t fnum = -1, rtype = -1;
                                    walkAtoms(eb, ebsz, [&](uint32_t fty, const uint8_t *fb, uint32_t fbsz) {
                                        if (fty != cc("keyv") || fbsz < 8) return;
                                        std::string fk;
                                        const uint32_t fksz = be32(fb);
                                        if (!extractStrk(fb, fbsz, fk) || fksz + 8 > fbsz) return;
                                        const uint32_t fvty = be32(fb + fksz + 4), fvsz = be32(fb + fksz);
                                        if (fksz + fvsz > fbsz) return;
                                        if (fk == "FrameNumber" && fvty == cc("nmbv")) decodeBplistInt(fb + fksz + 8, fvsz - 8, fnum);
                                        else if (fk == "ReferenceType" && fvty == cc("nmbv")) decodeBplistInt(fb + fksz + 8, fvsz - 8, rtype);
                                        else if ((fk == "SWRCMetaData" || fk == "OriginalBuffer" || fk == "RVRABuffer") && fvty == cc("dict")) res.subDictCount++;
                                    });
                                    res.frameNums.push_back(fnum);
                                    res.refTypes.push_back(rtype);
                                });
                            }
                        });
                    }
                }
            }
        });
    };
    scan(sbuf.data(), uint32_t(sbuf.size()));
    return res;
}

static void testLowLatencyRefTrackerUnit() {
    using namespace qcomiris_vt_ll;
    LowLatencyRefTracker tr;
    FrameHfiPlan plan; DpbReport dpb;

    // 1. IDR + mark LTR slot 0 (frame 0)
    FrameRcInput f0; f0.forceKey = true; f0.markLtr = true; f0.attachDpb = true;
    f0.hasSliceQp = true; f0.sliceQp = 0; // must clamp to 1
    f0.hasPocLsb = true; f0.pocLsb = 0;
    CHECK(tr.planFrame(f0, 2, plan, dpb) == 0);
    CHECK(plan.setQp && plan.qp == 1u && plan.markLtrSlot == 0);
    CHECK(dpb.count == 1 && dpb.wireNumberOfReferenceFrames() == 0 && dpb.entries[0].frameNumber == 0 && dpb.entries[0].refType == 1u);

    // 2. Non-reference frame that ALSO marks LTR -> slot 1, refType=1, kept in history for next DPB!
    FrameRcInput f1; f1.nonReference = true; f1.markLtr = true; f1.attachDpb = true;
    f1.hasSliceQp = true; f1.sliceQp = 60; // clamps to 51
    f1.hasPocLsb = true; f1.pocLsb = 1;
    CHECK(tr.planFrame(f1, 2, plan, dpb) == 0);
    CHECK(plan.setQp && plan.qp == 51u && plan.markLtrSlot == 1);
    CHECK(tr.lastShortTerm() == 0 && tr.ltrSlot(1) == 1);
    CHECK(dpb.count == 2 && dpb.entries[0].frameNumber == 1 && dpb.entries[0].refType == 1u);

    // 3. Invalid FrameNumForLTRToReplace (999) MUST fail -12902 WITHOUT mutating tracker state!
    FrameRcInput badRep; badRep.markLtr = true; badRep.ltrReplaceFrame = 999;
    CHECK(tr.planFrame(badRep, 2, plan, dpb) == kVtParameterErr);
    CHECK(tr.ltrSlot(0) == 0 && tr.ltrSlot(1) == 1 && tr.lastShortTerm() == 0);

    // 4. Valid FrameNumForLTRToReplace (1 -> slot 1)
    FrameRcInput goodRep; goodRep.markLtr = true; goodRep.ltrReplaceFrame = 1; goodRep.attachDpb = true;
    goodRep.hasPocLsb = true; goodRep.pocLsb = 2;
    CHECK(tr.planFrame(goodRep, 2, plan, dpb) == 0);
    CHECK(plan.markLtrSlot == 1 && tr.ltrSlot(1) == 2 && tr.ltrSlot(0) == 0);

    // 5. 3rd LTR without explicit replace -> LRU evicts oldest (slot 0, frame 0)
    FrameRcInput lruEvict; lruEvict.markLtr = true; lruEvict.hasPocLsb = true; lruEvict.pocLsb = 15;
    CHECK(tr.planFrame(lruEvict, 2, plan, dpb) == 0);
    CHECK(plan.markLtrSlot == 0 && tr.ltrSlot(0) == 3 && tr.ltrSlot(1) == 2);

    // 6. HEVC POC wraparound: pocLsb wraps 15 -> 0 with RPS delta=1 must keep pocOrder=15 alive!
    FrameRcInput wrapF; wrapF.hasPocLsb = true; wrapF.pocLsb = 0; wrapF.hasRps = true;
    wrapF.rpsCount = 1; wrapF.rpsDeltaBack[0] = 1; wrapF.attachDpb = true;
    CHECK(tr.planFrame(wrapF, 2, plan, dpb) == 0);
    bool keptFrame3 = false;
    for (uint32_t i = 0; i < dpb.count; ++i) if (dpb.entries[i].frameNumber == 3) keptFrame3 = true;
    CHECK(keptFrame3);

    // 7. Frame-aware invalidateDroppedFrame():
    //    (a) dropping a non-reference frame MUST NOT wipe live lastShortTerm() or LTR slots!
    const int32_t stBefore = tr.lastShortTerm();
    CHECK(stBefore >= 0);
    FrameRcInput nonRefF; nonRefF.nonReference = true; nonRefF.hasPocLsb = true; nonRefF.pocLsb = 1;
    CHECK(tr.planFrame(nonRefF, 2, plan, dpb) == 0);
    CHECK(plan.plannedFrameNum == 5 && plan.markLtrSlot == -1 && tr.lastShortTerm() == stBefore);
    tr.invalidateDroppedFrame(plan.plannedFrameNum, plan.markLtrSlot);
    CHECK(tr.lastShortTerm() == stBefore && tr.ltrSlot(0) == 3 && tr.ltrSlot(1) == 2);

    //    (b) dropping an LTR frame clears its LTR slot and history so referencing it returns -12902!
    tr.invalidateDroppedFrame(3, 0);
    CHECK(tr.ltrSlot(0) == -1 && tr.ltrSlot(1) == 2);
    FrameRcInput staleLtr; staleLtr.refL0Count = 1; staleLtr.refL0[0] = 3;
    CHECK(tr.planFrame(staleLtr, 2, plan, dpb) == kVtParameterErr);

    //    (c) dropping lastShortTerm clears it so referencing it fails -12902!
    tr.invalidateDroppedFrame(stBefore, -1);
    CHECK(tr.lastShortTerm() == -1);
    FrameRcInput staleSt; staleSt.refL0Count = 1; staleSt.refL0[0] = stBefore;
    CHECK(tr.planFrame(staleSt, 2, plan, dpb) == kVtParameterErr);

    // 8. markLtr + activeLtrSlots==0 + explicit ltrReplaceFrame>=0 MUST fail -12902
    {
        FrameRcInput badNoLtr; badNoLtr.markLtr = true; badNoLtr.ltrReplaceFrame = 2;
        CHECK(tr.planFrame(badNoLtr, 0, plan, dpb) == kVtParameterErr);
    }

    // 9. History overflow (>16 frames) MUST preserve live LTR frame 0 in DPB, including when a
    //    non-reference frame (!keepInHistory) attaches DPB while history_ is full (kMaxEntries)
    //    and live LTR frame(s) sit at the tail of history_!
    {
        LowLatencyRefTracker ov;
        FrameRcInput idr; idr.forceKey = true; idr.markLtr = true; idr.attachDpb = true;
        CHECK(ov.planFrame(idr, 2, plan, dpb) == 0 && plan.plannedFrameNum == 0 && ov.ltrSlot(0) == 0);
        for (int i = 1; i <= 15; ++i) {
            FrameRcInput nf; nf.attachDpb = true;
            CHECK(ov.planFrame(nf, 2, plan, dpb) == 0);
        }
        // history_ now has 16 entries [15, 14, ..., 1, 0] with live LTR frame 0 at history_[15]!
        FrameRcInput nrFull; nrFull.nonReference = true; nrFull.attachDpb = true;
        CHECK(ov.planFrame(nrFull, 2, plan, dpb) == 0 && plan.plannedFrameNum == 16);
        CHECK(dpb.count == DpbReport::kMaxEntries && dpb.entries[0].frameNumber == 16);
        bool foundLtr0NonRef = false;
        for (uint32_t i = 0; i < dpb.count; ++i)
            if (dpb.entries[i].frameNumber == 0 && dpb.entries[i].refType == 1u) foundLtr0NonRef = true;
        CHECK(foundLtr0NonRef);

        // Continue past 20 ref frames and confirm LTR frame 0 still survives history eviction.
        for (int i = 17; i <= 22; ++i) {
            FrameRcInput nf; nf.attachDpb = true;
            CHECK(ov.planFrame(nf, 2, plan, dpb) == 0);
        }
        bool foundLtr0 = false;
        for (uint32_t i = 0; i < dpb.count; ++i)
            if (dpb.entries[i].frameNumber == 0 && dpb.entries[i].refType == 1u) foundLtr0 = true;
        CHECK(foundLtr0);

        // Two live LTR frames (0 and 1) sitting at history_[14..15] + non-ref attachDpb MUST keep BOTH!
        LowLatencyRefTracker ov2;
        FrameRcInput k0; k0.forceKey = true; k0.markLtr = true;
        CHECK(ov2.planFrame(k0, 2, plan, dpb) == 0 && ov2.ltrSlot(0) == 0);
        FrameRcInput k1; k1.markLtr = true;
        CHECK(ov2.planFrame(k1, 2, plan, dpb) == 0 && ov2.ltrSlot(1) == 1);
        for (int i = 2; i <= 15; ++i) {
            FrameRcInput nf;
            CHECK(ov2.planFrame(nf, 2, plan, dpb) == 0);
        }
        FrameRcInput nr2; nr2.nonReference = true; nr2.attachDpb = true;
        CHECK(ov2.planFrame(nr2, 2, plan, dpb) == 0 && dpb.count == DpbReport::kMaxEntries);
        bool f0 = false, f1 = false;
        for (uint32_t i = 0; i < dpb.count; ++i) {
            if (dpb.entries[i].frameNumber == 0 && dpb.entries[i].refType == 1u) f0 = true;
            if (dpb.entries[i].frameNumber == 1 && dpb.entries[i].refType == 1u) f1 = true;
        }
        CHECK(f0 && f1);
    }

    // 10. HEVC RPS pruning when historyCount_==1 and current frame is non-reference (!keepInHistory):
    //     rpsCount==0 MUST prune frame 0 and clear lastShortTerm()!
    {
        LowLatencyRefTracker rpsTr;
        FrameRcInput k0; k0.forceKey = true; k0.hasPocLsb = true; k0.pocLsb = 0; k0.attachDpb = true;
        CHECK(rpsTr.planFrame(k0, 2, plan, dpb) == 0 && rpsTr.lastShortTerm() == 0);
        FrameRcInput nr; nr.nonReference = true; nr.hasPocLsb = true; nr.pocLsb = 1;
        nr.hasRps = true; nr.rpsCount = 0; nr.attachDpb = true;
        CHECK(rpsTr.planFrame(nr, 2, plan, dpb) == 0);
        CHECK(rpsTr.lastShortTerm() == -1);
        CHECK(dpb.count == 1 && dpb.entries[0].frameNumber == 1); // frame 0 pruned!
    }
    printf("vthost: LowLatencyRefTracker unit tests (QP clamp, nonRef+LTR, replace, LRU, POC wrap, frame-aware drop, LTR overflow, RPS-1 prune): ok\n");
}

/* End-to-end low-latency software rate-control test (H.264 & HEVC):
 * exercises esup, eset (EnableUserRefForFacetime, UseLongTermReference, NumberOfTemporalLayers),
 * esta (HFI_RC_OFF + LTR_COUNT=2 + 2-layer HIER_P_SLIDING_WINDOW), per-frame ,fpr
 * (UserFrameType, SliceQP, MarkCurrentFrameAsLTR, ReferenceL0, TemporalID, AttachDPB, RPSInfo),
 * DecodedPictureBuffer Eemt attachment, and stale-reference -12902 recovery. */
static void testVtLowLatencyRateControl(GuestHarness &g, uint32_t codec, uint32_t w, uint32_t h) {
    g.resetStats();
    const bool isHevc = (codec == cc("hvc1"));
    uint8_t uuid[16] = {0x77, uint8_t(isHevc ? 2 : 1), 0x55};

    /* +enc */
    {
        uint8_t buf[128];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("+enc"), FlagRequest, uuid, req);
        wr.s32(cc(",cod"), int32_t(codec));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("+enc"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }

    /* esup: verify low-latency keys are advertised and invalid "String" PropertyType is omitted */
    {
        const uint64_t req = g.sendSimple(cc("esup"), uuid);
        GuestMsg rep = g.waitReply(cc("esup"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        Param sup; CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",sup"), sup));
        std::vector<uint8_t> raw(sup.value, sup.value + sup.size);
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("EnableUserRefForFacetime"), 24));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("UseLongTermReference"), 20));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("NumberOfTemporalLayers"), 22));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("ProfileLevel"), 12));
        CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("String"), 6));

        // ecop before eset must return defaults (false / 0) with err=0 AND exact decoded values
        for (const char *dk : {"EnableUserRefForFacetime", "UseLongTermReference", "NumberOfTemporalLayers"}) {
            Plist pk;
            uint8_t buf[256];
            const uint64_t rcop = g.nextReq++;
            Writer wr(buf, sizeof buf);
            wr.header(cc("ecop"), FlagRequest, uuid, rcop);
            wr.plist(cc(",key"), pk, pk.string(dk));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            GuestMsg crep = g.waitReply(cc("ecop"), rcop);
            int32_t cerr = -1; CHECK(paramS32(crep.raw.data(), uint32_t(crep.raw.size()), cc(",err"), cerr) && cerr == 0);
            Param val; CHECK(param(crep.raw.data(), uint32_t(crep.raw.size()), cc(",val"), val) && val.size >= 8);
            if (!strcmp(dk, "NumberOfTemporalLayers")) {
                int64_t got = -1; CHECK(decodeBplistInt(val.value, val.size, got) && got == 0);
            } else {
                // Decode exact bplist top object via trailer (offset-table-safe, never scans into offset table!)
                CHECK(val.size >= 41 && !memcmp(val.value, "bplist00", 8));
                const uint8_t *tr = val.value + val.size - 32;
                const uint8_t offSize = tr[6];
                uint64_t topIdx = 0, tblOff = 0;
                for (int k = 0; k < 8; ++k) {
                    topIdx = (topIdx << 8) | tr[16 + k];
                    tblOff = (tblOff << 8) | tr[24 + k];
                }
                CHECK(offSize >= 1 && offSize <= 8 && tblOff + (topIdx + 1) * offSize <= val.size - 32);
                uint64_t topOff = 0;
                for (uint8_t k = 0; k < offSize; ++k) topOff = (topOff << 8) | val.value[tblOff + topIdx * offSize + k];
                CHECK(topOff >= 8 && topOff < tblOff);
                CHECK(val.value[topOff] == 0x08); // exact boolean false marker
            }
        }
    }

    /* ProfileLevel validation: accept representative H.265 Table A.8 levels & reject 4:4:4 / Main12 / invalid levels */
    auto sendStrExpect = [&](const char *k, const char *v, int32_t expectErr) {
        Plist pk, pv;
        uint8_t buf[384];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, pk.string(k));
        wr.plist(cc(",val"), pv, pv.string(v));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expectErr);
    };
    if (isHevc) {
        sendStrExpect("ProfileLevel", "HEVC_Main_1_0", 0);
        sendStrExpect("ProfileLevel", "HEVC_Main10_3_0", 0);
        sendStrExpect("ProfileLevel", "HEVC_Main10_6_2", 0);
        sendStrExpect("ProfileLevel", "HEVC_Main_5_1", 0);
        sendStrExpect("ProfileLevel", "HEVC_Main444_AutoLevel", -12902);
        sendStrExpect("ProfileLevel", "HEVC_Main12_AutoLevel", -12902);
        sendStrExpect("ProfileLevel", "HEVC_Main_7_0", -12902);
    } else {
        sendStrExpect("ProfileLevel", "H264_High_4_1", 0);
        sendStrExpect("ProfileLevel", "H264_Baseline_AutoLevel", 0);
        sendStrExpect("ProfileLevel", "H264_Bogus_9_9", -12902);
    }

    /* emul with ,prp + malformed bplist negative control + NumberOfTemporalLayers clamp & negative reject */
    {
        Plist p;
        int ks[2] = {p.string("EnableUserRefForFacetime"), p.string("UseLongTermReference")};
        int vs[2] = {p.boolean(true), p.boolean(true)};
        uint8_t pb[512];
        const uint32_t pn = p.write(p.dict(ks, vs, 2), pb, sizeof pb);
        CHECK(pn > 0);
        std::vector<uint8_t> msg(48, 0);
        uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("emul")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",prp"), cc("=pls"), pb, pn);
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("emul"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);

        // Malformed bplist to emul must return -12902 (not 0)
        std::vector<uint8_t> badMsg(48, 0);
        req = g.nextReq++;
        put32(badMsg.data(), 48); put32(badMsg.data() + 4, cc("vtpv"));
        put32(badMsg.data() + 8, cc("emul")); put32(badMsg.data() + 12, FlagRequest);
        memcpy(badMsg.data() + 16, uuid, 16); put64(badMsg.data() + 32, req);
        const uint8_t junk[8] = {'N', 'O', 'T', 'P', 'L', 'I', 'S', 'T'};
        appendRawPara(badMsg, cc(",pro"), cc("=pls"), junk, sizeof junk);
        CHECK(vt_host_message(g.host, badMsg.data(), uint32_t(badMsg.size()), nullptr, 0) == 0);
        GuestMsg badRep = g.waitReply(cc("emul"), req);
        int32_t berr = 0; CHECK(paramS32(badRep.raw.data(), uint32_t(badRep.raw.size()), cc(",err"), berr) && berr == -12902);
    }
    // Negative NumberOfTemporalLayers rejected with -12902; value 5 clamped to 2 and reflected by ecop
    {
        Plist pk, pv; uint8_t buf[384]; uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf); wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, pk.string("NumberOfTemporalLayers"));
        wr.plist(cc(",val"), pv, pv.integer(-1));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = 0; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == -12902);
    }
    {
        Plist pk, pv; uint8_t buf[384]; uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf); wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, pk.string("NumberOfTemporalLayers"));
        wr.plist(cc(",val"), pv, pv.integer(5));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);

        Plist ck; uint8_t cbuf[256]; req = g.nextReq++;
        Writer cwr(cbuf, sizeof cbuf); cwr.header(cc("ecop"), FlagRequest, uuid, req);
        cwr.plist(cc(",key"), ck, ck.string("NumberOfTemporalLayers"));
        CHECK(vt_host_message(g.host, cbuf, cwr.size(), nullptr, 0) == 0);
        GuestMsg crep = g.waitReply(cc("ecop"), req);
        Param val; CHECK(param(crep.raw.data(), uint32_t(crep.raw.size()), cc(",val"), val));
        int64_t gotLayers = -1; CHECK(decodeBplistInt(val.value, val.size, gotLayers) && gotLayers == 2);
    }

    /* esta */
    {
        uint8_t vdi[8]; put32(vdi, w); put32(vdi + 4, h);
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("esta"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }

    FakeSurface *surf = createSurface(880, cc("420v"), w, h, false);
    memset(surf->mem + surf->plane0Off, 0x55, surf->stride * h);
    memset(surf->mem + surf->plane1Off, 0x80, surf->stride * (h / 2));

    auto sendLlFrame = [&](int64_t fid, int frameType, int qp, bool markLtr, int64_t refFrame, int tid, int32_t expectErr) {
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        uint8_t fb[8]; put64(fb, uint64_t(fid));
        uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1500)); put32(pts + 8, 90000); put32(pts + 12, 1);
        uint8_t dur[24] = {}; put64(dur, 1500); put32(dur + 8, 90000); put32(dur + 12, 1);
        uint8_t fu[16] = {}; put64(fu, uint64_t(fid));
        appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
        appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
        appendRawPara(msg, cc(",dur"), cc("=dat"), dur, 24);
        appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);

        Plist fpr;
        int keys[8], vals[8]; unsigned cnt = 0;
        keys[cnt] = fpr.string("UserFrameType"); vals[cnt++] = fpr.integer(frameType);
        keys[cnt] = fpr.string("SliceQP"); vals[cnt++] = fpr.integer(qp);
        keys[cnt] = fpr.string("AttachDPB"); vals[cnt++] = fpr.boolean(true);
        if (markLtr) { keys[cnt] = fpr.string("MarkCurrentFrameAsLTR"); vals[cnt++] = fpr.boolean(true); }
        if (tid > 0) { keys[cnt] = fpr.string("TemporalID"); vals[cnt++] = fpr.integer(tid); }
        if (refFrame >= 0) {
            const int rk = fpr.string("ReferenceFrameNumDriver");
            const int rv = fpr.integer(refFrame);
            const int item = fpr.dict(&rk, &rv, 1);
            keys[cnt] = fpr.string("ReferenceL0"); vals[cnt++] = fpr.array(&item, 1);
        }
        if (isHevc) {
            keys[cnt] = fpr.string("POCLsb"); vals[cnt++] = fpr.integer(fid);
            const int sk[2] = {fpr.string("ShortTermRefPicSetIdx"), fpr.string("ShortTermRefPicSetSPSFlag")};
            const int sv[2] = {fpr.integer(0), fpr.boolean(true)};
            keys[cnt] = fpr.string("RPSInfo"); vals[cnt++] = fpr.dict(sk, sv, 2);
        }
        uint8_t pb[1024];
        const uint32_t pn = fpr.write(fpr.dict(keys, vals, cnt), pb, sizeof pb);
        CHECK(pn > 0);
        appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);

        uint32_t sid = 880;
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
        GuestMsg rep = g.waitReply(cc("efrm"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expectErr);
    };

    /* Frame 1: IDR (UserFrameType=3), QP=31, MarkCurrentFrameAsLTR=true -> LTR slot 0 (starts queues lazily) */
    const uint32_t llInBefore = __atomic_load_n(&vt_host_enc_frames_in, __ATOMIC_RELAXED);
    const uint32_t llOutBefore = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
    const uint32_t llLowBefore = __atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED);
    const uint32_t llErrBefore = __atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED);
    const uint32_t llDropBefore = __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED);

    sendLlFrame(1, 3, 31, true, -1, 0, 0);
    g.waitCondition([&] { return g.eemtCount >= 1; });
    CHECK(g.lastEemtErr == 0);
    /* Verify SM8550 HFI session received HFI_RC_OFF (3), LTR_COUNT=2, HIER_P_SLIDING_WINDOW, LAYER_COUNT=2, and explicit HEVC level */
    {
        IOLockLock(&gDeviceLock);
        const FwSession &fw = gFwSessions.begin()->second;
        CHECK(fw.outputStarted);
        CHECK(fw.sawRateControl == HFI_RC_OFF);
        CHECK(fw.sawLtrCount == 2u);
        CHECK(fw.sawLayerType == HFI_HIER_P_SLIDING_WINDOW);
        CHECK(fw.sawLayerCount == 2u);
        if (isHevc) CHECK(fw.sawLevel == 8u); /* HEVC_Main_5_1 (index 8), not HFI_LEVEL_NONE (0xffffffffu) */
        IOLockUnlock(&gDeviceLock);
    }
    {
        const ParsedDpb dpb = parseDpbFromSbuf(g.lastEemtSbuf);
        CHECK(dpb.found && dpb.numRefFrames == 0 && dpb.frameNums.size() == 1);
        CHECK(dpb.frameNums[0] == 0 && dpb.refTypes[0] == 1 && dpb.subDictCount == 3);
    }

    /* Mid-stream RC mode toggle must be rejected with -12902 once streaming has started */
    {
        Plist pk, pv; uint8_t buf[384]; uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf); wr.header(cc("eset"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime"));
        wr.plist(cc(",val"), pv, pv.boolean(false));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("eset"), req);
        int32_t err = 0; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == -12902);
    }

    /* Frame 2: P-frame referencing LTR frame 0, QP=40, TemporalID=1, MarkCurrentFrameAsLTR=true -> LTR slot 1 */
    sendLlFrame(2, 1, 40, true, 0, 1, 0);
    g.waitCondition([&] { return g.eemtCount >= 2; });
    CHECK(g.lastEemtErr == 0);
    {
        const ParsedDpb dpb = parseDpbFromSbuf(g.lastEemtSbuf);
        CHECK(dpb.found && dpb.numRefFrames == 1 && dpb.frameNums.size() == 2);
        CHECK(dpb.frameNums[0] == 1 && dpb.refTypes[0] == 1 && dpb.frameNums[1] == 0 && dpb.refTypes[1] == 1);
    }

    /* Frame 2b: P-frame NOT using LTR, SliceQP=0 (clamped to 1), proving CidUseLtr clears back to 0 and single QP packet */
    sendLlFrame(20, 1, 0, false, -1, 0, 0);
    g.waitCondition([&] { return g.eemtCount >= 3; });
    CHECK(g.lastEemtErr == 0);

    /* Frame 3: stale reference (frame 99 not held by firmware) -> must reject with -12902! */
    sendLlFrame(3, 1, 35, false, 99, 0, -12902);

    /* ReferenceL0 > 4 entries & RPSData count mismatch must reject with -12902 */
    {
        auto sendRawFprExpect = [&](const std::vector<uint8_t> &pl, int32_t expErr) {
            std::vector<uint8_t> msg(48, 0);
            const uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, 30);
            uint8_t pts[24] = {}; put64(pts, 45000); put32(pts + 8, 90000); put32(pts + 12, 1);
            uint8_t fu[16] = {30}; uint32_t sid = 880;
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pl.data(), uint32_t(pl.size()));
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = 0; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expErr);
        };
        // 5 ReferenceL0 entries -> -12902
        {
            Plist p; int items[5];
            for (int i = 0; i < 5; ++i) {
                int rk = p.string("ReferenceFrameNumDriver"), rv = p.integer(0);
                items[i] = p.dict(&rk, &rv, 1);
            }
            int k = p.string("ReferenceL0"), v = p.array(items, 5);
            std::vector<uint8_t> pb(1024); uint32_t pn = p.write(p.dict(&k, &v, 1), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // Crafted RPSData: NumNegativePics=4 with only 1 delta -> -12902
        {
            Plist p; int d0 = p.integer(0);
            int dks[2] = {p.string("NumNegativePics"), p.string("DeltaPOCS0Minus1")};
            int dvs[2] = {p.integer(4), p.array(&d0, 1)};
            int rk = p.string("RPSData"), rv = p.dict(dks, dvs, 2);
            int ik = p.string("RPSInfo"), iv = p.dict(&rk, &rv, 1);
            std::vector<uint8_t> pb(1024); uint32_t pn = p.write(p.dict(&ik, &iv, 1), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // ASan stack-overflow regression B1: duplicate "ReferenceL0" keys (2 x 4 items) -> -12902, zero OOB
        {
            Plist p; int itemsA[4], itemsB[4];
            for (int i = 0; i < 4; ++i) {
                int rk = p.string("ReferenceFrameNumDriver"), rv = p.integer(0);
                itemsA[i] = p.dict(&rk, &rv, 1);
                int rk2 = p.string("ReferenceFrameNumDriver"), rv2 = p.integer(0);
                itemsB[i] = p.dict(&rk2, &rv2, 1);
            }
            int ks[2] = {p.string("ReferenceL0"), p.string("ReferenceL0")};
            int vs[2] = {p.array(itemsA, 4), p.array(itemsB, 4)};
            std::vector<uint8_t> pb(2048); uint32_t pn = p.write(p.dict(ks, vs, 2), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // ASan stack-overflow regression B2: duplicate "DeltaPOCS0Minus1" keys (2 x 16 items) -> -12902, zero OOB
        {
            Plist p; int dA[16], dB[16];
            for (int i = 0; i < 16; ++i) { dA[i] = p.integer(0); dB[i] = p.integer(0); }
            int dks[3] = {p.string("NumNegativePics"), p.string("DeltaPOCS0Minus1"), p.string("DeltaPOCS0Minus1")};
            int dvs[3] = {p.integer(16), p.array(dA, 16), p.array(dB, 16)};
            int rk = p.string("RPSData"), rv = p.dict(dks, dvs, 3);
            int ik = p.string("RPSInfo"), iv = p.dict(&rk, &rv, 1);
            std::vector<uint8_t> pb(4096); uint32_t pn = p.write(p.dict(&ik, &iv, 1), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // Duplicate ReferenceFrameNumDriver inside ReferenceL0[0] {0, -1} -> -12902
        {
            Plist p;
            int rks[2] = {p.string("ReferenceFrameNumDriver"), p.string("ReferenceFrameNumDriver")};
            int rvs[2] = {p.integer(0), p.integer(-1)};
            int item = p.dict(rks, rvs, 2);
            int k = p.string("ReferenceL0"), v = p.array(&item, 1);
            std::vector<uint8_t> pb(1024); uint32_t pn = p.write(p.dict(&k, &v, 1), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // Duplicate ShortTermRefPicSetIdx inside RPSInfo -> -12902
        {
            Plist p;
            int sk[2] = {p.string("ShortTermRefPicSetIdx"), p.string("ShortTermRefPicSetIdx")};
            int sv[2] = {p.integer(0), p.integer(1)};
            int ik = p.string("RPSInfo"), iv = p.dict(sk, sv, 2);
            std::vector<uint8_t> pb(1024); uint32_t pn = p.write(p.dict(&ik, &iv, 1), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // Corrupted vRef in ,fpr dictionary -> MUST reject -12902 (not silently skip!)
        {
            Plist p;
            int k = p.string("SliceQP"), v = p.integer(30);
            std::vector<uint8_t> pb(256); uint32_t pn = p.write(p.dict(&k, &v, 1), pb.data(), uint32_t(pb.size()));
            pb.resize(pn);
            const uint8_t *tr = pb.data() + pb.size() - 32;
            const uint8_t offSize = tr[6], refSize = tr[7];
            uint64_t tblOff = 0, topIdx = 0;
            for (int i = 0; i < 8; ++i) { topIdx = (topIdx << 8) | tr[16 + i]; tblOff = (tblOff << 8) | tr[24 + i]; }
            uint64_t topOff = 0;
            for (uint8_t i = 0; i < offSize; ++i) topOff = (topOff << 8) | pb[tblOff + topIdx * offSize + i];
            CHECK((pb[topOff] & 0xf0) == 0xd0 && (pb[topOff] & 0x0f) == 1);
            for (uint8_t i = 0; i < refSize; ++i) pb[topOff + 1 + refSize + i] = 0x7f;
            sendRawFprExpect(pb, -12902);
        }
        // Apple CoreFoundation 0x14 16-byte negative integer (signed 128-bit -1 -> SliceQP < 0 -> -12902)
        {
            // Minimal valid bplist00: dict{"SliceQP": (0x14 int128 -1)}
            static const uint8_t kNeg128[] = {
                'b','p','l','i','s','t','0','0',
                0xd1, 0x01, 0x02,                                     // obj 0 @ 8: dict(1) k=1, v=2
                0x57, 'S','l','i','c','e','Q','P',                    // obj 1 @ 11: ascii "SliceQP"
                0x14, 0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,        // obj 2 @ 19: 16-byte int (-1)
                      0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
                8, 11, 19,                                            // offset table @ 36 (offSize=1, refSize=1)
                0,0,0,0,0,0, 1, 1,                                    // trailer: unused[6], offSize=1, refSize=1
                0,0,0,0,0,0,0,3,                                      // numObjects=3
                0,0,0,0,0,0,0,0,                                      // topObject=0
                0,0,0,0,0,0,0,36                                      // offsetTableOffset=36
            };
            std::vector<uint8_t> pb(kNeg128, kNeg128 + sizeof(kNeg128));
            sendRawFprExpect(pb, -12902);
        }
        // Duplicate scalar key SliceQP -> -12902
        {
            Plist p;
            int ks[2] = {p.string("SliceQP"), p.string("SliceQP")};
            int vs[2] = {p.integer(28), p.integer(32)};
            std::vector<uint8_t> pb(256); uint32_t pn = p.write(p.dict(ks, vs, 2), pb.data(), uint32_t(pb.size()));
            pb.resize(pn); sendRawFprExpect(pb, -12902);
        }
        // Fractional float UserFrameType=0.5 -> MUST reject -12902 (no silent truncation to 0/IDR!)
        {
            static const uint8_t kFracFloat[] = {
                'b','p','l','i','s','t','0','0',
                0xd1, 0x01, 0x02,
                0x5d, 'U','s','e','r','F','r','a','m','e','T','y','p','e',
                0x22, 0x3f, 0x00, 0x00, 0x00,                         // float32 0.5f
                8, 11, 25,
                0,0,0,0,0,0, 1, 1,
                0,0,0,0,0,0,0,3,
                0,0,0,0,0,0,0,0,
                0,0,0,0,0,0,0,30
            };
            std::vector<uint8_t> pb(kFracFloat, kFracFloat + sizeof(kFracFloat));
            sendRawFprExpect(pb, -12902);
        }
        // Tiny/subnormal/sub-2^-16 IEEE-754 floats -> MUST reject -12902 (no Q16.16 truncation to integer!)
        {
            // float32(2^-17 = 0x37000000), float32(1.0 + 2^-20 = 0x3f800008), subnormal float32(2^-149 = 0x00000001)
            const uint8_t f32Cases[3][4] = {
                {0x37, 0x00, 0x00, 0x00},
                {0x3f, 0x80, 0x00, 0x08},
                {0x00, 0x00, 0x00, 0x01},
            };
            for (const auto &fb : f32Cases) {
                uint8_t raw[] = {
                    'b','p','l','i','s','t','0','0',
                    0xd1, 0x01, 0x02,
                    0x5d, 'U','s','e','r','F','r','a','m','e','T','y','p','e',
                    0x22, fb[0], fb[1], fb[2], fb[3],
                    8, 11, 25,
                    0,0,0,0,0,0, 1, 1,
                    0,0,0,0,0,0,0,3,
                    0,0,0,0,0,0,0,0,
                    0,0,0,0,0,0,0,30
                };
                std::vector<uint8_t> pb(raw, raw + sizeof(raw));
                sendRawFprExpect(pb, -12902);
            }
            // float64(1.0 + 2^-20 = 0x3ff0000000100000)
            static const uint8_t kF64Frac[] = {
                'b','p','l','i','s','t','0','0',
                0xd1, 0x01, 0x02,
                0x5d, 'U','s','e','r','F','r','a','m','e','T','y','p','e',
                0x23, 0x3f, 0xf0, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00,
                8, 11, 25,
                0,0,0,0,0,0, 1, 1,
                0,0,0,0,0,0,0,3,
                0,0,0,0,0,0,0,0,
                0,0,0,0,0,0,0,34
            };
            std::vector<uint8_t> pb64(kF64Frac, kF64Frac + sizeof(kF64Frac));
            sendRawFprExpect(pb64, -12902);
        }
    }

    /* Verify firmware received EXACTLY ONE HFI_PROP_QP_PACKED per frame (zero stale intermediate packets!),
     * LTR_MARK (0, 1), LTR_USE (1 then cleared to 0), and no bogus per-frame LAYER_COUNT changes */
    {
        IOLockLock(&gDeviceLock);
        const FwSession &fw = gFwSessions.begin()->second;
        uint32_t cQp20 = 0, cQp31 = 0, cQp40 = 0, cQp1 = 0;
        for (uint32_t v : fw.sawQpPacked) {
            if (v == 0x07141414u) ++cQp20;
            else if (v == 0x071f1f1fu) ++cQp31;
            else if (v == 0x07282828u) ++cQp40;
            else if (v == 0x07010101u) ++cQp1;
            else CHECK(false); // no intermediate stale P/B QP packets allowed!
        }
        /* STREAMON apply_caps flushes initial default QP=20 for I/P/B caps (cQp20 >= 1),
         * while each dynamic per-frame SliceQP update must emit EXACTLY ONE uniform HFI_PROP_QP_PACKED packet. */
        CHECK(cQp20 >= 1 && cQp31 == 1 && cQp40 == 1 && cQp1 == 1);
        bool sawMark0 = false, sawMark1 = false;
        for (uint32_t v : fw.sawLtrMarks) { if (v == 0u) sawMark0 = true; if (v == 1u) sawMark1 = true; }
        CHECK(sawMark0 && sawMark1);
        CHECK(fw.sawLtrUses.size() >= 2 && fw.sawLtrUses[fw.sawLtrUses.size() - 2] == 1u && fw.sawLtrUses.back() == 0u);
        IOLockUnlock(&gDeviceLock);
    }

    if (!isHevc) {
        /* Teardown with in-flight frame + pending ecfr: einv must drop with -12903 and reply -12903 without hanging. */
        const uint32_t eemtBeforeDrop = g.eemtCount;
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = true;
            IOLockUnlock(&gDeviceLock);
        }
        sendLlFrame(4, 1, 35, false, 0, 0, 0);
        g.waitCondition([&] {
            IOLockLock(&gDeviceLock);
            const bool queued = !gFwSessions.empty() && !gFwSessions.begin()->second.pendingInputs.empty();
            IOLockUnlock(&gDeviceLock);
            return queued;
        });
        const uint64_t rFinDrop = g.sendSimple(cc("ecfr"), uuid);
        const uint64_t rInvDrop = g.sendSimple(cc("einv"), uuid);
        GuestMsg repInv = g.waitReply(cc("einv"), rInvDrop);
        GuestMsg repFin = g.waitReply(cc("ecfr"), rFinDrop);
        int32_t invErr = -1, finErr = 0;
        CHECK(paramS32(repInv.raw.data(), uint32_t(repInv.raw.size()), cc(",err"), invErr) && invErr == 0);
        CHECK(paramS32(repFin.raw.data(), uint32_t(repFin.raw.size()), cc(",err"), finErr) && finErr == -12903);
        CHECK(g.eemtCount == eemtBeforeDrop + 1 && g.lastEemtErr == -12903);
        CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == llDropBefore + 1);
    } else {
        uint64_t rFin = g.sendSimple(cc("ecfr"), uuid); g.waitReply(cc("ecfr"), rFin);
        uint64_t rInv = g.sendSimple(cc("einv"), uuid); g.waitReply(cc("einv"), rInv);
        CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == llDropBefore);
    }
    CHECK(__atomic_load_n(&vt_host_enc_frames_in, __ATOMIC_RELAXED) == llInBefore + (isHevc ? 3u : 4u));
    CHECK(__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) == llOutBefore + 3u);
    CHECK(__atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED) == llLowBefore + 3u);
    // stale ref + 5-entry RefL0 + bad RPSData + dup RefL0 + dup DeltaPOC + dup RefNum + dup SpsIdx + bad vRef + neg128 + dup SliceQP + 5 frac floats (+ 1 emitEncodedDrop on !isHevc)
    CHECK(__atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED) == llErrBefore + (isHevc ? 15u : 16u));
    g.sendSimple(cc("-enc"), uuid);
    destroyAllSurfaces();
}

/* Regression tests for cancelEncodeSession() >64 frames, client-RC pre-streaming eset lock &
 * ring-full -12911 tracker non-mutation, and tile session isolation & >64-tile cancel. */
static void testVtCancelAndTileIsolation(GuestHarness &g) {
    // 1. Client-RC session cancel past frame 64 (proves % Session::FrameRing, not % 64),
    //    pre-streaming eset toggle rejection (-12902), and ring-full -12911 non-mutation!
    {
        g.resetStats();
        uint8_t uuid[16] = {0x66, 0x01};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);

            // Enable low-latency client RC before esta/efrm
            Plist pk, pv;
            uint8_t sbuf[256]; req = g.nextReq++;
            Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid, req);
            swr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime"));
            swr.plist(cc(",val"), pv, pv.boolean(true));
            CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
            GuestMsg srep = g.waitReply(cc("eset"), req);
            int32_t serr = -1; CHECK(paramS32(srep.raw.data(), uint32_t(srep.raw.size()), cc(",err"), serr) && serr == 0);

            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);
        }
        createSurface(901, cc("420v"), 320, 240, false);
        auto sendSimpleFrm = [&](int64_t fid, int32_t expectErr) {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, uint64_t(fid));
            uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 901;
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expectErr);
        };
        // Queue frame 1, then IMMEDIATELY attempt to toggle EnableUserRefForFacetime=false
        // (even before worker completes startEncoderQueues): encRcLocked MUST reject with -12902!
        sendSimpleFrm(1, 0);
        {
            Plist pk, pv;
            uint8_t sbuf[256]; uint64_t req = g.nextReq++;
            Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid, req);
            swr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime"));
            swr.plist(cc(",val"), pv, pv.boolean(false));
            CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
            GuestMsg srep = g.waitReply(cc("eset"), req);
            int32_t serr = 0; CHECK(paramS32(srep.raw.data(), uint32_t(srep.raw.size()), cc(",err"), serr) && serr == -12902);
        }
        // Encode remaining 64 frames so frameTail reaches 65 (past index 64!)
        for (int64_t i = 2; i <= 65; ++i) {
            sendSimpleFrm(i, 0);
            if ((i % 16) == 0 || i == 65) g.waitCondition([&] { return g.eemtCount >= uint32_t(i); });
        }
        // Now stall encoder, queue 64 frames (indices 65..128), then 65th must fail -12911!
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = true;
            IOLockUnlock(&gDeviceLock);
        }
        for (int64_t i = 66; i <= 129; ++i) sendSimpleFrm(i, 0);
        // 65th frame while ring is full MUST reject -12911 BEFORE mutating tracker (send real ,fpr!).
        const uint32_t errsBeforeFull = vt_host_errors;
        {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, 130);
            uint8_t pts[24] = {}; put64(pts, 130000); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, 130); uint32_t sid = 901;
            Plist fpr;
            int fk[2] = {fpr.string("UserFrameType"), fpr.string("MarkCurrentFrameAsLTR")};
            int fv[2] = {fpr.integer(3), fpr.boolean(true)};
            uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(fk, fv, 2), pb, sizeof pb);
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = 0; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == -12911);
        }
        CHECK(vt_host_errors == errsBeforeFull + 1);
        vt_host_errors = errsBeforeFull; // restore expected negative-control error
        // Prove tracker was NOT mutated by rejected frame 130 (which carried UserFrameType=3 + MarkCurrentFrameAsLTR=true):
        // un-stall briefly, drain 64 frames, then queue frame 131 with AttachDPB=true -> frame number MUST be 129 (NOT 0/1 from IDR reset!).
        {
            const uint32_t eemtBeforeDrain = g.eemtCount;
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = false;
            fwProcessPending(findCoreSession(gFwSessions.begin()->first), gFwSessions.begin()->second);
            IOLockUnlock(&gDeviceLock);
            g.waitCondition([&] { return g.eemtCount >= eemtBeforeDrain + 64u; });
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, 131);
            uint8_t pts[24] = {}; put64(pts, 131000); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, 131); uint32_t sid = 901;
            Plist fpr;
            int fk[2] = {fpr.string("UserFrameType"), fpr.string("AttachDPB")};
            int fv[2] = {fpr.integer(1), fpr.boolean(true)};
            uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(fk, fv, 2), pb, sizeof pb);
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
            const uint32_t before131 = g.eemtCount;
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
            g.waitCondition([&] { return g.eemtCount >= before131 + 1u; });
            const ParsedDpb dpb = parseDpbFromSbuf(g.lastEemtSbuf);
            CHECK(dpb.found && !dpb.frameNums.empty() && dpb.frameNums[0] == 129);
            // Re-stall and queue 64 frames (132..195) to test >64-frame cancel path cleanly!
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = true;
            IOLockUnlock(&gDeviceLock);
            for (int64_t i = 132; i <= 195; ++i) sendSimpleFrm(i, 0);
        }
        // Cancel must drop ALL 64 in-flight frames (IDs 132..195), NOT stale 0..63!
        const uint32_t eemtBeforeCancel = g.eemtCount;
        const size_t histBeforeCancel = g.eemtHistory.size();
        const uint32_t dropBeforeCancel = __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED);
        uint64_t rInv = g.sendSimple(cc("einv"), uuid);
        g.waitReply(cc("einv"), rInv);
        CHECK(g.eemtCount == eemtBeforeCancel + 64u);
        CHECK(g.lastEemtErr == -12903);
        CHECK(g.eemtHistory.size() == histBeforeCancel + 64u);
        for (size_t k = 0; k < 64u; ++k) {
            CHECK(g.eemtHistory[histBeforeCancel + k].frm == int64_t(132 + k));
            CHECK(g.eemtHistory[histBeforeCancel + k].err == -12903);
        }
        CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == dropBeforeCancel + 64u);
        g.sendSimple(cc("-enc"), uuid);
        destroyAllSurfaces();
    }

    // 1b. Injected HFI control failures:
    //     (a) applyEncoderControls HFI_PROP_LTR_COUNT failure -> startEncoderQueues fails -> failEncoder (-12912)
    //     (b) feedFrame HFI_PROP_LTR_USE failure AFTER QP sent -> drop (-12911) + failEncoder rejecting next efrm (-12912)
    {
        g.resetStats();
        const uint32_t errsBefore = vt_host_errors;
        uint8_t uuid[16] = {0x66, 0x03};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            auto setBool = [&](const char *k) {
                Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
                Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid, r);
                swr.plist(cc(",key"), pk, pk.string(k)); swr.plist(cc(",val"), pv, pv.boolean(true));
                CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
                g.waitReply(cc("eset"), r);
            };
            setBool("EnableUserRefForFacetime");
            setBool("UseLongTermReference");
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);
        }
        createSurface(903, cc("420v"), 320, 240, false);
        gFailSendPacketType.store(HFI_PROP_LTR_COUNT, std::memory_order_release);
        {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, 1); uint8_t pts[24] = {}; put64(pts, 1000); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {1}; uint32_t sid = 903;
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            g.waitReply(cc("efrm"), req);
            g.waitCondition([&] { return g.eemtCount >= 1; });
            CHECK(g.lastEemtErr == -12912);
            req = g.nextReq++; put64(msg.data() + 32, req);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep2 = g.waitReply(cc("efrm"), req);
            int32_t err2 = 0; CHECK(paramS32(rep2.raw.data(), uint32_t(rep2.raw.size()), cc(",err"), err2) && err2 == -12912);
        }
        gFailSendPacketType.store(0, std::memory_order_release);
        g.sendSimple(cc("-enc"), uuid);

        g.resetStats();
        uint8_t uuid2[16] = {0x66, 0x04};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid2, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            auto setBool = [&](const char *k) {
                Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
                Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid2, r);
                swr.plist(cc(",key"), pk, pk.string(k)); swr.plist(cc(",val"), pv, pv.boolean(true));
                CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
                g.waitReply(cc("eset"), r);
            };
            setBool("EnableUserRefForFacetime");
            setBool("UseLongTermReference");
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid2, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);
        }
        auto sendFpr = [&](int64_t fid, int ft, int qp, bool markLtr, int64_t refL0, int32_t expErr) {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid2, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, uint64_t(fid));
            uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
            Plist fpr; int fk[4], fv[4]; unsigned fc = 0;
            fk[fc] = fpr.string("UserFrameType"); fv[fc++] = fpr.integer(ft);
            fk[fc] = fpr.string("SliceQP"); fv[fc++] = fpr.integer(qp);
            if (markLtr) { fk[fc] = fpr.string("MarkCurrentFrameAsLTR"); fv[fc++] = fpr.boolean(true); }
            if (refL0 >= 0) {
                int rk = fpr.string("ReferenceFrameNumDriver"), rv = fpr.integer(refL0);
                int itm = fpr.dict(&rk, &rv, 1);
                fk[fc] = fpr.string("ReferenceL0"); fv[fc++] = fpr.array(&itm, 1);
            }
            uint8_t pb[512]; uint32_t pn = fpr.write(fpr.dict(fk, fv, fc), pb, sizeof pb);
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expErr);
        };
        sendFpr(1, 3, 28, true, -1, 0);
        g.waitCondition([&] { return g.eemtCount >= 1; });
        CHECK(g.lastEemtErr == 0);
        gFailSendPacketType.store(HFI_PROP_LTR_USE, std::memory_order_release);
        sendFpr(2, 1, 34, false, 0, 0);
        g.waitCondition([&] { return g.eemtCount >= 2; });
        CHECK(g.lastEemtErr == -12911);
        sendFpr(3, 1, 34, false, 0, -12912);
        gFailSendPacketType.store(0, std::memory_order_release);
        g.sendSimple(cc("-enc"), uuid2);
        // (c) TRUE pipelined !sentCtrl drop (s->frameHead != s->frameTail branch):
        //     Prime frame 1, then stall encoder on frame 2 (blocking output buffer) OR queue frames 3 (P, !forceKey, !markLtr)
        //     and 4 (P referencing 3) back-to-back while stalled; fail HFI_PROP_QP_PACKED on frame 3 (!sentCtrl, !forceKey,
        //     markLtrSlot < 0) -> MUST trigger failEncoder() via s->frameHead != s->frameTail so frame 4 drops -12912!
        g.resetStats();
        uint8_t uuid3[16] = {0x66, 0x05};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid3, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            auto setBool3 = [&](const char *k) {
                Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
                Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid3, r);
                swr.plist(cc(",key"), pk, pk.string(k)); swr.plist(cc(",val"), pv, pv.boolean(true));
                CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
                g.waitReply(cc("eset"), r);
            };
            setBool3("EnableUserRefForFacetime");
            setBool3("UseLongTermReference");
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid3, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);
        }
        auto sendFpr3 = [&](int64_t fid, int ft, int qp, bool markLtr, int64_t refL0, int32_t expErr) {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid3, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, uint64_t(fid));
            uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
            Plist fpr; int fk[4], fv[4]; unsigned fc = 0;
            fk[fc] = fpr.string("UserFrameType"); fv[fc++] = fpr.integer(ft);
            fk[fc] = fpr.string("SliceQP"); fv[fc++] = fpr.integer(qp);
            if (markLtr) { fk[fc] = fpr.string("MarkCurrentFrameAsLTR"); fv[fc++] = fpr.boolean(true); }
            if (refL0 >= 0) {
                int rk = fpr.string("ReferenceFrameNumDriver"), rv = fpr.integer(refL0);
                int itm = fpr.dict(&rk, &rv, 1);
                fk[fc] = fpr.string("ReferenceL0"); fv[fc++] = fpr.array(&itm, 1);
            }
            uint8_t pb[512]; uint32_t pn = fpr.write(fpr.dict(fk, fv, fc), pb, sizeof pb);
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expErr);
        };
        // Prime queues with frame 1 (IDR+LTR slot 0), then stall encoder and saturate all 4 output buffers so
        // frames 6 (!forceKey, !markLtr, qp=33) and 7 (P referencing LTR 0) BOTH sit queued in s->frames before feedFrame!
        sendFpr3(1, 3, 28, true, -1, 0);
        g.waitCondition([&] { return g.eemtCount >= 1; });
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = true;
            IOLockUnlock(&gDeviceLock);
        }
        for (int fid = 2; fid <= 5; ++fid) sendFpr3(fid, 1, 28, false, -1, 0);
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            bool full = false;
            while (std::chrono::steady_clock::now() < deadline) {
                IOLockLock(&gDeviceLock);
                full = !gFwSessions.empty() && gFwSessions.begin()->second.pendingInputs.size() == 4;
                IOLockUnlock(&gDeviceLock);
                if (full) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            CHECK(full);
        }
        // Now all 4 output buffers are occupied in firmware; enqueue frame 6 (qp=33, !forceKey, !markLtr) + pipelined frame 7!
        sendFpr3(6, 1, 33, false, -1, 0);
        sendFpr3(7, 1, 33, false, 0, 0);
        // Fail HFI_PROP_QP_PACKED on frame 6 (!sentCtrl, !forceKey, markLtrSlot < 0) and unstall firmware!
        gFailSendPacketType.store(HFI_PROP_QP_PACKED, std::memory_order_release);
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = false;
            struct qcom_iris_session *cs = findCoreSession(gFwSessions.begin()->first);
            if (cs) fwProcessPending(cs, gFwSessions.begin()->second);
            IOLockUnlock(&gDeviceLock);
        }
        // Frame 1 succeeded before stall; when firmware unstalls, Frame 6 fails QP_PACKED (-12911) and triggers
        // failEncoder() which drops pipelined Frame 7 (and any still-in-flight Frames 2..5) with -12912.
        g.waitCondition([&] { return g.eemtCount >= 7; });
        CHECK(g.eemtHistory.size() == 7u);
        CHECK(g.eemtHistory[0].frm == 1 && g.eemtHistory[0].err == 0);
        {
            uint32_t seenMask = 0;
            int32_t errByFrm[8] = {};
            for (const auto &rec : g.eemtHistory) {
                CHECK(rec.frm >= 1 && rec.frm <= 7);
                const uint32_t bit = 1u << unsigned(rec.frm);
                CHECK((seenMask & bit) == 0u);
                seenMask |= bit;
                errByFrm[rec.frm] = rec.err;
            }
            CHECK(seenMask == 0xfeu);
            for (int fid = 2; fid <= 5; ++fid) CHECK(errByFrm[fid] == 0 || errByFrm[fid] == -12912);
            CHECK(errByFrm[6] == -12911);
            CHECK(errByFrm[7] == -12912);
        }
        sendFpr3(8, 1, 30, false, 0, -12912);
        gFailSendPacketType.store(0, std::memory_order_release);
        g.sendSimple(cc("-enc"), uuid3);

        // (d) True pipelined BufFlagError drop: saturate 4 output buffers so frame 6 (IDR+LTR, returns 0-byte BufFlagError)
        //     and pipelined frame 7 (referencing LTR 0) are queued back-to-back -> encoderWorkerMain MUST call failEncoder()
        //     so pipelined frame 7 drops -12912 and subsequent frame 8 is rejected -12912!
        g.resetStats();
        uint8_t uuid4[16] = {0x66, 0x06};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid4, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            auto setBool4 = [&](const char *k) {
                Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
                Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid4, r);
                swr.plist(cc(",key"), pk, pk.string(k)); swr.plist(cc(",val"), pv, pv.boolean(true));
                CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
                g.waitReply(cc("eset"), r);
            };
            setBool4("EnableUserRefForFacetime");
            setBool4("UseLongTermReference");
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid4, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);
        }
        auto sendFpr4 = [&](int64_t fid, int ft, bool markLtr, int64_t refL0, int32_t expErr) {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid4, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, uint64_t(fid));
            uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
            Plist fpr; int fk[4], fv[4]; unsigned fc = 0;
            fk[fc] = fpr.string("UserFrameType"); fv[fc++] = fpr.integer(ft);
            fk[fc] = fpr.string("SliceQP"); fv[fc++] = fpr.integer(28);
            if (markLtr) { fk[fc] = fpr.string("MarkCurrentFrameAsLTR"); fv[fc++] = fpr.boolean(true); }
            if (refL0 >= 0) {
                int rk = fpr.string("ReferenceFrameNumDriver"), rv = fpr.integer(refL0);
                int itm = fpr.dict(&rk, &rv, 1);
                fk[fc] = fpr.string("ReferenceL0"); fv[fc++] = fpr.array(&itm, 1);
            }
            uint8_t pb[512]; uint32_t pn = fpr.write(fpr.dict(fk, fv, fc), pb, sizeof pb);
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == expErr);
        };
        sendFpr4(1, 3, true, -1, 0);
        g.waitCondition([&] { return g.eemtCount >= 1; });
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = true;
            IOLockUnlock(&gDeviceLock);
        }
        // Queue frame 2 (IDR+LTR, plannedFrameNum=1, will return BufFlagError) + pipelined frames 3..6
        // so frame 6 (referencing LTR plannedFrameNum=1) sits queued when frame 2 errors!
        for (int fid = 2; fid <= 6; ++fid) sendFpr4(fid, fid == 2 ? 3 : 1, fid == 2, fid == 6 ? 1 : -1, 0);
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            bool full = false;
            while (std::chrono::steady_clock::now() < deadline) {
                IOLockLock(&gDeviceLock);
                full = !gFwSessions.empty() && gFwSessions.begin()->second.pendingInputs.size() == 4;
                IOLockUnlock(&gDeviceLock);
                if (full) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            CHECK(full);
        }
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.emitBufErrorNext = true;
            gFwSessions.begin()->second.stallEncoder = false;
            struct qcom_iris_session *cs = findCoreSession(gFwSessions.begin()->first);
            if (cs) fwProcessPending(cs, gFwSessions.begin()->second);
            IOLockUnlock(&gDeviceLock);
        }
        g.waitCondition([&] { return g.eemtCount >= 6; });
        CHECK(g.eemtHistory.size() == 6u);
        CHECK(g.eemtHistory[0].err == 0);
        for (size_t k = 1; k < 6u; ++k) {
            CHECK(g.eemtHistory[k].frm == int64_t(k + 1) && g.eemtHistory[k].err == -12912);
        }
        sendFpr4(7, 1, false, 1, -12912);
        g.sendSimple(cc("-enc"), uuid4);

        // (e) Mid-stream needRangeChange ('420v' -> '420f') after MarkCurrentFrameAsLTR=true MUST NOT replay stale
        //     HFI_PROP_LTR_MARK via apply_caps() on Frame 2 (MarkCurrentFrameAsLTR=false)!
        createSurface(904, cc("420f"), 320, 240, false);
        g.resetStats();
        uint8_t uuid5[16] = {0x66, 0x07};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid5, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            auto setBool5 = [&](const char *k) {
                Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
                Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid5, r);
                swr.plist(cc(",key"), pk, pk.string(k)); swr.plist(cc(",val"), pv, pv.boolean(true));
                CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
                g.waitReply(cc("eset"), r);
            };
            setBool5("EnableUserRefForFacetime");
            setBool5("UseLongTermReference");
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid5, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);
        }
        auto sendFpr5 = [&](int64_t fid, uint32_t sid, int ft, bool markLtr) {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid5, 16); put64(msg.data() + 32, req);
            uint8_t fb[8]; put64(fb, uint64_t(fid));
            uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, uint64_t(fid));
            Plist fpr; int fk[3], fv[3]; unsigned fc = 0;
            fk[fc] = fpr.string("UserFrameType"); fv[fc++] = fpr.integer(ft);
            fk[fc] = fpr.string("SliceQP"); fv[fc++] = fpr.integer(28);
            if (markLtr) { fk[fc] = fpr.string("MarkCurrentFrameAsLTR"); fv[fc++] = fpr.boolean(true); }
            uint8_t pb[512]; uint32_t pn = fpr.write(fpr.dict(fk, fv, fc), pb, sizeof pb);
            appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pb, pn);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("efrm"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        };
        sendFpr5(1, 903, 3, true);  // '420v', MarkCurrentFrameAsLTR=true -> 1 HFI_PROP_LTR_MARK
        g.waitCondition([&] { return g.eemtCount >= 1; });
        uint32_t rcCountBefore = 0;
        {
            IOLockLock(&gDeviceLock);
            rcCountBefore = gFwSessions.begin()->second.rateControlCount;
            IOLockUnlock(&gDeviceLock);
        }
        sendFpr5(2, 904, 1, false); // '420f' -> needRangeChange STREAMOFF/SFMT/STREAMON -> MUST NOT replay LTR/Sync/OUT caps!
        g.waitCondition([&] { return g.eemtCount >= 2; });
        CHECK(g.eemtHistory[0].err == 0 && g.eemtHistory[1].err == 0);
        CHECK(containsBytes(g.lastEemtSbuf, reinterpret_cast<const uint8_t *>("NotSync"), 7));
        {
            IOLockLock(&gDeviceLock);
            const FwSession &fw5 = gFwSessions.begin()->second;
            CHECK(fw5.sawLtrMarks.size() == 1u);
            CHECK(fw5.syncFrameRequests == 1u); // ONLY Frame 1 IDR, ZERO spurious sync request on range change!
            CHECK(fw5.rateControlCount == rcCountBefore); // ZERO replayed static OUT-port caps while output streams!
            IOLockUnlock(&gDeviceLock);
        }
        g.sendSimple(cc("-enc"), uuid5);

        // (f) Non-LLRC normal session receiving ,fpr with invalid LLRC types/values must remain lenient (no -12902 regression)
        //     and eset() on LLRC properties must reject fractional floats (0.5 / 1.9) with -12902.
        g.resetStats();
        uint8_t uuid6[16] = {0x66, 0x08};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid6, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);

            // Reject fractional float (1.9) on eset("NumberOfTemporalLayers") and (0.5) on eset("EnableUserRefForFacetime")
            auto sendRawRealEset = [&](const char *k, double dval, int32_t expErr) {
                Plist pk;
                uint64_t bits = 0; memcpy(&bits, &dval, 8);
                uint8_t bp[50] = {'b','p','l','i','s','t','0','0', 0x23};
                for (int i = 0; i < 8; ++i) bp[9 + i] = uint8_t(bits >> (56 - 8 * i));
                bp[17] = 8;
                bp[18 + 6] = 1; bp[18 + 7] = 1;
                bp[18 + 15] = 1; // numObjects = 1
                bp[18 + 31] = 17; // offsetTableOffset = 17
                uint8_t kbuf[128]; uint32_t klen = pk.write(pk.string(k), kbuf, sizeof kbuf);
                std::vector<uint8_t> sm(48, 0); uint64_t r = g.nextReq++;
                put32(sm.data(), 48); put32(sm.data() + 4, cc("vtpv"));
                put32(sm.data() + 8, cc("eset")); put32(sm.data() + 12, FlagRequest);
                memcpy(sm.data() + 16, uuid6, 16); put64(sm.data() + 32, r);
                appendRawPara(sm, cc(",key"), cc("=pls"), kbuf, klen);
                appendRawPara(sm, cc(",val"), cc("=pls"), bp, sizeof bp);
                CHECK(vt_host_message(g.host, sm.data(), uint32_t(sm.size()), nullptr, 0) == 0);
                GuestMsg srep = g.waitReply(cc("eset"), r);
                int32_t serr = 0; CHECK(paramS32(srep.raw.data(), uint32_t(srep.raw.size()), cc(",err"), serr) && serr == expErr);
            };
            sendRawRealEset("EnableUserRefForFacetime", 0.5, -12902);
            sendRawRealEset("NumberOfTemporalLayers", 1.9, -12902);

            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid6, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);

            // Send ,fpr with invalid LLRC values (FrameNumForLTRToReplace=-2, SliceQP="bad") on non-LLRC session -> MUST succeed!
            std::vector<uint8_t> em(48, 0); req = g.nextReq++;
            put32(em.data(), 48); put32(em.data() + 4, cc("vtpv"));
            put32(em.data() + 8, cc("efrm")); put32(em.data() + 12, FlagRequest);
            memcpy(em.data() + 16, uuid6, 16); put64(em.data() + 32, req);
            uint8_t fb[8]; put64(fb, 1);
            uint8_t pts[24] = {}; put64(pts, 1000); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {}; put64(fu, 1); uint32_t sid = 903;
            Plist fpr; int fk[2], fv[2];
            fk[0] = fpr.string("FrameNumForLTRToReplace"); fv[0] = fpr.integer(-2);
            fk[1] = fpr.string("SliceQP"); fv[1] = fpr.string("bad");
            uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(fk, fv, 2), pb, sizeof pb);
            appendRawPara(em, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(em, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(em, cc(",uui"), cc("=uui"), fu, 16);
            appendRawPara(em, cc(",fpr"), cc("=pls"), pb, pn);
            CHECK(vt_host_message(g.host, em.data(), uint32_t(em.size()), &sid, 1) == 0);
            GuestMsg erep = g.waitReply(cc("efrm"), req);
            int32_t eerr = -1; CHECK(paramS32(erep.raw.data(), uint32_t(erep.raw.size()), cc(",err"), eerr) && eerr == 0);
            g.waitCondition([&] { return g.eemtCount >= 1; });
            CHECK(g.eemtHistory[0].err == 0);
            g.sendSimple(cc("-enc"), uuid6);
        }

        // (g) writersLeft() error/timeout on LLRC session MUST drop -12912, latch encFailed, and reject subsequent efrm -12912!
        g.resetStats();
        uint8_t uuid7[16] = {0x66, 0x09};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid7, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
            Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid7, r);
            swr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime")); swr.plist(cc(",val"), pv, pv.boolean(true));
            CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
            g.waitReply(cc("eset"), r);
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid7, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);

            auto sendFpr7 = [&](int64_t fid, int32_t expErr) {
                std::vector<uint8_t> em(48, 0); uint64_t er = g.nextReq++;
                put32(em.data(), 48); put32(em.data() + 4, cc("vtpv"));
                put32(em.data() + 8, cc("efrm")); put32(em.data() + 12, FlagRequest);
                memcpy(em.data() + 16, uuid7, 16); put64(em.data() + 32, er);
                uint8_t fb[8]; put64(fb, uint64_t(fid));
                uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
                uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
                Plist fpr; int fk = fpr.string("UserFrameType"), fv = fpr.integer(fid == 1 ? 3 : 1);
                uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(&fk, &fv, 1), pb, sizeof pb);
                appendRawPara(em, cc(",frm"), cc("=s64"), fb, 8);
                appendRawPara(em, cc(",pts"), cc("=dat"), pts, 24);
                appendRawPara(em, cc(",uui"), cc("=uui"), fu, 16);
                appendRawPara(em, cc(",fpr"), cc("=pls"), pb, pn);
                CHECK(vt_host_message(g.host, em.data(), uint32_t(em.size()), &sid, 1) == 0);
                GuestMsg erep = g.waitReply(cc("efrm"), er);
                int32_t eerr = -1; CHECK(paramS32(erep.raw.data(), uint32_t(erep.raw.size()), cc(",err"), eerr) && eerr == expErr);
            };
            gSurfaceWriterResult.store(kIOReturnTimeout, std::memory_order_release);
            sendFpr7(1, 0);
            g.waitCondition([&] { return g.eemtCount >= 1; });
            CHECK(g.eemtHistory[0].frm == 1 && g.eemtHistory[0].err == -12912);
            gSurfaceWriterResult.store(kIOReturnSuccess, std::memory_order_release);
            sendFpr7(2, -12912);
            g.sendSimple(cc("-enc"), uuid7);
        }

        // (h) Positive RPSData (NumNegativePics=2, DeltaPOCS0Minus1=[0,1] -> cumulative deltas {1,3})
        //     AND 2-layer temporal gap (ShortTermRefPicSetIdx=0 without RPSData MUST NOT prune live Frame 0 at POC=0!).
        g.resetStats();
        uint8_t uuid8[16] = {0x66, 0x0a};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid8, req);
            wr.s32(cc(",cod"), int32_t(cc("hvc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            auto setProp8 = [&](const char *k, int64_t iv, bool isBool) {
                Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
                Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuid8, r);
                swr.plist(cc(",key"), pk, pk.string(k));
                swr.plist(cc(",val"), pv, isBool ? pv.boolean(iv != 0) : pv.integer(iv));
                CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
                g.waitReply(cc("eset"), r);
            };
            setProp8("EnableUserRefForFacetime", 1, true);
            setProp8("NumberOfTemporalLayers", 2, false);
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid8, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);

            auto sendHevcRps = [&](int64_t fid, int ft, int poc, bool nonRef, int64_t refL0,
                                   bool useSpsOnly, bool useRpsData2, int32_t expErr) {
                std::vector<uint8_t> em(48, 0); uint64_t er = g.nextReq++;
                put32(em.data(), 48); put32(em.data() + 4, cc("vtpv"));
                put32(em.data() + 8, cc("efrm")); put32(em.data() + 12, FlagRequest);
                memcpy(em.data() + 16, uuid8, 16); put64(em.data() + 32, er);
                uint8_t fb[8]; put64(fb, uint64_t(fid));
                uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
                uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
                Plist fpr; int fk[7], fv[7]; unsigned fc = 0;
                fk[fc] = fpr.string("UserFrameType"); fv[fc++] = fpr.integer(ft);
                fk[fc] = fpr.string("POCLsb"); fv[fc++] = fpr.integer(poc);
                fk[fc] = fpr.string("AttachDPB"); fv[fc++] = fpr.boolean(true);
                if (nonRef) { fk[fc] = fpr.string("RequestNonReferenceFrame"); fv[fc++] = fpr.boolean(true); }
                if (refL0 >= 0) {
                    int rk = fpr.string("ReferenceFrameNumDriver"), rv = fpr.integer(refL0);
                    int itm = fpr.dict(&rk, &rv, 1);
                    fk[fc] = fpr.string("ReferenceL0"); fv[fc++] = fpr.array(&itm, 1);
                }
                if (useSpsOnly) {
                    int sk = fpr.string("ShortTermRefPicSetIdx"), sv = fpr.integer(0);
                    fk[fc] = fpr.string("RPSInfo"); fv[fc++] = fpr.dict(&sk, &sv, 1);
                } else if (useRpsData2) {
                    // NumNegativePics=2, DeltaPOCS0Minus1=[0, 1] => cumulative deltas {1, 3}
                    int d0 = fpr.integer(0), d1 = fpr.integer(1);
                    int dArr[2] = {d0, d1};
                    int dk[2] = {fpr.string("NumNegativePics"), fpr.string("DeltaPOCS0Minus1")};
                    int dv[2] = {fpr.integer(2), fpr.array(dArr, 2)};
                    int rdk = fpr.string("RPSData"), rdv = fpr.dict(dk, dv, 2);
                    fk[fc] = fpr.string("RPSInfo"); fv[fc++] = fpr.dict(&rdk, &rdv, 1);
                }
                uint8_t pb[1024]; uint32_t pn = fpr.write(fpr.dict(fk, fv, fc), pb, sizeof pb);
                appendRawPara(em, cc(",frm"), cc("=s64"), fb, 8);
                appendRawPara(em, cc(",pts"), cc("=dat"), pts, 24);
                appendRawPara(em, cc(",uui"), cc("=uui"), fu, 16);
                appendRawPara(em, cc(",fpr"), cc("=pls"), pb, pn);
                CHECK(vt_host_message(g.host, em.data(), uint32_t(em.size()), &sid, 1) == 0);
                GuestMsg erep = g.waitReply(cc("efrm"), er);
                int32_t eerr = -1; CHECK(paramS32(erep.raw.data(), uint32_t(erep.raw.size()), cc(",err"), eerr) && eerr == expErr);
            };
            // Frame 1 (frameNum=0, POC=0 IDR ref)
            sendHevcRps(1, 3, 0, false, -1, false, false, 0);
            // Frame 2 (frameNum=1, POC=1 nonRef)
            sendHevcRps(2, 1, 1, true, 0, false, false, 0);
            // Frame 3 (frameNum=2, POC=2, ShortTermRefPicSetIdx=0 without RPSData) -> MUST NOT prune Frame 0!
            sendHevcRps(3, 1, 2, false, 0, true, false, 0);
            // Frame 4 (frameNum=3, POC=3, explicit RPSData deltas {1, 3} keeps POC=2 & POC=0!)
            sendHevcRps(4, 1, 3, false, 2, false, true, 0);
            g.waitCondition([&] { return g.eemtCount >= 4; });
            for (size_t k = 0; k < 4u; ++k) CHECK(g.eemtHistory[k].err == 0);
            // Verify Frame 4 DPB kept Frame 3 (cur=3), Frame 2 (POC=2, delta=1), and Frame 0 (POC=0, delta=3)!
            const ParsedDpb dpb4 = parseDpbFromSbuf(g.lastEemtSbuf);
            CHECK(dpb4.found && dpb4.frameNums.size() == 3u &&
                  dpb4.frameNums[0] == 3 && dpb4.frameNums[1] == 2 && dpb4.frameNums[2] == 0);
            g.sendSimple(cc("-enc"), uuid8);
        }

        // (i) handleCoded() !avcc OOM (mode 1), emitEncoded() !sbuf OOM (mode 2), and emitEncoded() !message OOM (mode 3)
        //     on LLRC frame sessions MUST latch encFailed BEFORE sending stack-only Eemt(-12912), increment enc_errors/enc_dropped
        //     and vt_host_replies once (not twice), and reject a concurrent efrm racing inside emitEncodedDrop()!
        for (int oomMode = 1; oomMode <= 3; ++oomMode) {
            g.resetStats();
            uint8_t uu[16] = {0x66, uint8_t(0x10 + oomMode)};
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uu, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
            Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uu, r);
            swr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime")); swr.plist(cc(",val"), pv, pv.boolean(true));
            CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
            g.waitReply(cc("eset"), r);
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uu, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);

            auto sendOomFrame = [&](int64_t fid, int32_t expErr) {
                std::vector<uint8_t> em(48, 0); uint64_t er = g.nextReq++;
                put32(em.data(), 48); put32(em.data() + 4, cc("vtpv"));
                put32(em.data() + 8, cc("efrm")); put32(em.data() + 12, FlagRequest);
                memcpy(em.data() + 16, uu, 16); put64(em.data() + 32, er);
                uint8_t fb[8]; put64(fb, uint64_t(fid));
                uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
                uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
                Plist fpr; int fk = fpr.string("UserFrameType"), fv = fpr.integer(fid == 1 ? 3 : 1);
                uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(&fk, &fv, 1), pb, sizeof pb);
                appendRawPara(em, cc(",frm"), cc("=s64"), fb, 8);
                appendRawPara(em, cc(",pts"), cc("=dat"), pts, 24);
                appendRawPara(em, cc(",uui"), cc("=uui"), fu, 16);
                appendRawPara(em, cc(",fpr"), cc("=pls"), pb, pn);
                CHECK(vt_host_message(g.host, em.data(), uint32_t(em.size()), &sid, 1) == 0);
                GuestMsg erep = g.waitReply(cc("efrm"), er);
                int32_t eerr = -1; CHECK(paramS32(erep.raw.data(), uint32_t(erep.raw.size()), cc(",err"), eerr) && eerr == expErr);
            };
            // Frame 1 primes startEncoderQueues & describeToGuest (so Frame 2 hits handleCoded -> avcc -> emitEncoded sbuf/message directly!)
            const uint32_t encOutStart = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
            sendOomFrame(1, 0);
            g.waitCondition([&] { return g.eemtCount >= 1; });
            {
                const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while (__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) < encOutStart + 1u &&
                       std::chrono::steady_clock::now() < dl) usleep(1000);
            }
            CHECK(g.eemtHistory[0].err == 0);
            const uint32_t encOutBefore = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
            const uint32_t encErrBefore = __atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED);
            const uint32_t encDropBefore = __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED);
            const uint32_t repBefore = vt_host_replies;
            // Hold worker inside emitEncodedDrop()'s onHostSend for 20ms after notifying main thread so
            // Frame 3 races while emitEncoded() has NOT yet returned to handleCoded()!
            { std::lock_guard<std::mutex> lk(g.mu); g.delayDropOnce = true; }
            // oomMode==1: !avcc; oomMode==2: !sbuf; oomMode==3: !message
            gFailIoMallocCountdown.store(oomMode, std::memory_order_release);
            sendOomFrame(2, 0);
            g.waitCondition([&] { return g.eemtCount >= 2; });
            gFailIoMallocCountdown.store(0, std::memory_order_release);
            CHECK(g.eemtHistory[1].frm == 2 && g.eemtHistory[1].err == -12912);
            sendOomFrame(3, -12912); // encFailed MUST ALREADY be latched BEFORE emitEncodedDrop() sent Eemt(-12912)!
            CHECK(__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) == encOutBefore);
            CHECK(__atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED) == encErrBefore + 1u);
            CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == encDropBefore + 1u);
            // 1 reply for efrm(2) + 1 host request for Eemt(-12912) drop + 1 reply for efrm(3) == 3 (proves emitEncodedDrop no double-count!)
            CHECK(vt_host_replies == repBefore + 3u);
            g.sendSimple(cc("-enc"), uu);
        }

        // (j) emitEncoded() guest replyErr != 0 on LLRC frame session MUST latch encFailed before unlocking,
        //     NOT increment vt_host_frames_out / vt_host_enc_frames_out / vt_host_enc_lowlat_frames,
        //     and MUST increment vt_host_enc_errors and vt_host_enc_dropped!
        {
            g.resetStats();
            uint8_t uur[16] = {0x66, 0x15};
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uur, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
            Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uur, r);
            swr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime")); swr.plist(cc(",val"), pv, pv.boolean(true));
            CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
            g.waitReply(cc("eset"), r);
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uur, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);

            auto sendReplyErrFrame = [&](int64_t fid, int32_t expErr) {
                std::vector<uint8_t> em(48, 0); uint64_t er = g.nextReq++;
                put32(em.data(), 48); put32(em.data() + 4, cc("vtpv"));
                put32(em.data() + 8, cc("efrm")); put32(em.data() + 12, FlagRequest);
                memcpy(em.data() + 16, uur, 16); put64(em.data() + 32, er);
                uint8_t fb[8]; put64(fb, uint64_t(fid));
                uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
                uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
                Plist fpr; int fk = fpr.string("UserFrameType"), fv = fpr.integer(fid == 1 ? 3 : 1);
                uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(&fk, &fv, 1), pb, sizeof pb);
                appendRawPara(em, cc(",frm"), cc("=s64"), fb, 8);
                appendRawPara(em, cc(",pts"), cc("=dat"), pts, 24);
                appendRawPara(em, cc(",uui"), cc("=uui"), fu, 16);
                appendRawPara(em, cc(",fpr"), cc("=pls"), pb, pn);
                CHECK(vt_host_message(g.host, em.data(), uint32_t(em.size()), &sid, 1) == 0);
                GuestMsg erep = g.waitReply(cc("efrm"), er);
                int32_t eerr = -1; CHECK(paramS32(erep.raw.data(), uint32_t(erep.raw.size()), cc(",err"), eerr) && eerr == expErr);
            };
            const uint32_t encOutStart = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
            const uint32_t encLowStart = __atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED);
            sendReplyErrFrame(1, 0);
            g.waitCondition([&] { return g.eemtCount >= 1; });
            {
                const auto dl = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while ((__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) < encOutStart + 1u ||
                        __atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED) < encLowStart + 1u) &&
                       std::chrono::steady_clock::now() < dl) usleep(1000);
            }
            const uint32_t framesOutBefore = vt_host_frames_out;
            const uint32_t encOutBefore = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
            const uint32_t encLowBefore = __atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED);
            const uint32_t encErrBefore = __atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED);
            const uint32_t encDropBefore = __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED);
            { std::lock_guard<std::mutex> lk(g.mu); g.nextEemtReplyErr = -12912; }
            sendReplyErrFrame(2, 0);
            g.waitCondition([&] { return g.eemtCount >= 2; });
            // Wait until handleCoded/emitEncoded has processed the reply and incremented BOTH enc_errors and enc_dropped
            {
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while ((__atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED) == encErrBefore ||
                        __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == encDropBefore) &&
                       std::chrono::steady_clock::now() < deadline) usleep(1000);
            }
            CHECK(vt_host_frames_out == framesOutBefore);
            CHECK(__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) == encOutBefore);
            CHECK(__atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED) == encLowBefore);
            CHECK(__atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED) == encErrBefore + 1u);
            CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == encDropBefore + 1u);
            sendReplyErrFrame(3, -12912); // encFailed latched!
            g.sendSimple(cc("-enc"), uur);
        }

        // (k) Standalone non-VCL SPS/PPS CAPTURE buffer hitting handleCoded() !avcc OOM MUST NOT retire
        //     or fail-close the live frame carrying the same timestamp; AND pre-lock rcSlots IOMallocZero OOM
        //     MUST return -12911 cleanly without mutating encRcLocked or leaking the surface!
        {
            g.resetStats();
            uint8_t uuk[16] = {0x66, 0x16};
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuk, req);
            wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            Plist pk, pv; uint8_t sbuf[256]; uint64_t r = g.nextReq++;
            Writer swr(sbuf, sizeof sbuf); swr.header(cc("eset"), FlagRequest, uuk, r);
            swr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime")); swr.plist(cc(",val"), pv, pv.boolean(true));
            CHECK(vt_host_message(g.host, sbuf, swr.size(), nullptr, 0) == 0);
            g.waitReply(cc("eset"), r);
            uint8_t vdi[8]; put32(vdi, 320); put32(vdi + 4, 240);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuk, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            g.waitReply(cc("esta"), req);

            auto sendKFrame = [&](int64_t fid, int32_t expErr) {
                std::vector<uint8_t> em(48, 0); uint64_t er = g.nextReq++;
                put32(em.data(), 48); put32(em.data() + 4, cc("vtpv"));
                put32(em.data() + 8, cc("efrm")); put32(em.data() + 12, FlagRequest);
                memcpy(em.data() + 16, uuk, 16); put64(em.data() + 32, er);
                uint8_t fb[8]; put64(fb, uint64_t(fid));
                uint8_t pts[24] = {}; put64(pts, uint64_t(fid * 1000)); put32(pts + 8, 60000); put32(pts + 12, 1);
                uint8_t fu[16] = {}; put64(fu, uint64_t(fid)); uint32_t sid = 903;
                Plist fpr; int fk = fpr.string("UserFrameType"), fv = fpr.integer(fid == 1 ? 3 : 1);
                uint8_t pb[256]; uint32_t pn = fpr.write(fpr.dict(&fk, &fv, 1), pb, sizeof pb);
                appendRawPara(em, cc(",frm"), cc("=s64"), fb, 8);
                appendRawPara(em, cc(",pts"), cc("=dat"), pts, 24);
                appendRawPara(em, cc(",uui"), cc("=uui"), fu, 16);
                appendRawPara(em, cc(",fpr"), cc("=pls"), pb, pn);
                CHECK(vt_host_message(g.host, em.data(), uint32_t(em.size()), &sid, 1) == 0);
                GuestMsg erep = g.waitReply(cc("efrm"), er);
                int32_t eerr = -1; CHECK(paramS32(erep.raw.data(), uint32_t(erep.raw.size()), cc(",err"), eerr) && eerr == expErr);
            };
            // Pre-lock rcSlots IOMallocZero OOM on Frame 1 (1st IOMallocZero is lookupSurface LockResultBytes;
            // 2nd IOMallocZero is allocRcSlots) -> MUST fail -12911 cleanly without locking RC!
            const uint32_t errsBeforeRcOom = vt_host_errors;
            gFailIoMallocCountdown.store(2, std::memory_order_release);
            sendKFrame(1, -12911);
            CHECK(gFailIoMallocCountdown.load(std::memory_order_acquire) == 0);
            CHECK(vt_host_errors == errsBeforeRcOom + 1u);
            vt_host_errors = errsBeforeRcOom;
            {
                Plist pk2, pv2; uint8_t sbuf2[256]; uint64_t r2 = g.nextReq++;
                Writer swr2(sbuf2, sizeof sbuf2); swr2.header(cc("eset"), FlagRequest, uuk, r2);
                swr2.plist(cc(",key"), pk2, pk2.string("EnableUserRefForFacetime")); swr2.plist(cc(",val"), pv2, pv2.boolean(true));
                CHECK(vt_host_message(g.host, sbuf2, swr2.size(), nullptr, 0) == 0);
                GuestMsg srep2 = g.waitReply(cc("eset"), r2);
                int32_t serr2 = -1; CHECK(paramS32(srep2.raw.data(), uint32_t(srep2.raw.size()), cc(",err"), serr2) && serr2 == 0);
            }

            // Now retry Frame 1 normally -> MUST succeed!
            sendKFrame(1, 0);
            g.waitCondition([&] { return g.eemtCount >= 1; });
            CHECK(g.eemtHistory[0].err == 0);

            // Inject standalone non-VCL SPS+PPS buffer before Frame 2 AND fail its IOMalloc(avccCap) (countdown=1):
            // handleCoded() MUST ignore the non-VCL OOM, then encode Frame 2's real VCL picture with err==0!
            {
                IOLockLock(&gDeviceLock);
                gFwSessions.begin()->second.emitParamSetOnlyBeforeNext = true;
                IOLockUnlock(&gDeviceLock);
            }
            gFailIoMallocCountdown.store(1, std::memory_order_release);
            sendKFrame(2, 0);
            g.waitCondition([&] { return g.eemtCount >= 2; });
            gFailIoMallocCountdown.store(0, std::memory_order_release);
            CHECK(g.eemtHistory[1].frm == 2 && g.eemtHistory[1].err == 0);
            // Frame 3 MUST still succeed (session was NOT killed by non-VCL OOM)!
            sendKFrame(3, 0);
            g.waitCondition([&] { return g.eemtCount >= 3; });
            CHECK(g.eemtHistory[2].frm == 3 && g.eemtHistory[2].err == 0);
            g.sendSimple(cc("-enc"), uuk);
        }

        // Tile session handleCoded() !avcc OOM: MUST NOT send Eemt and ecti MUST reply -12912!
        {
            g.resetStats();
            uint8_t uut[16] = {0x66, 0x13};
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uut, req);
            wr.s32(cc(",cod"), int32_t(cc("hvc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            uint8_t twh[8]; put32(twh, 320); put32(twh + 4, 240);
            std::vector<uint8_t> sm(48, 0); req = g.nextReq++;
            put32(sm.data(), 48); put32(sm.data() + 4, cc("vtpv"));
            put32(sm.data() + 8, cc("ests")); put32(sm.data() + 12, FlagRequest);
            memcpy(sm.data() + 16, uut, 16); put64(sm.data() + 32, req);
            appendRawPara(sm, cc(",twh"), cc("=dat"), twh, 8);
            CHECK(vt_host_message(g.host, sm.data(), uint32_t(sm.size()), nullptr, 0) == 0);
            g.waitReply(cc("ests"), req);

            auto sendTileOom = [&](int64_t tid) {
                std::vector<uint8_t> tm(48, 0); uint64_t tr = g.nextReq++;
                put32(tm.data(), 48); put32(tm.data() + 4, cc("vtpv"));
                put32(tm.data() + 8, cc("etil")); put32(tm.data() + 12, FlagRequest);
                memcpy(tm.data() + 16, uut, 16); put64(tm.data() + 32, tr);
                uint8_t tb[8]; put64(tb, uint64_t(tid));
                uint8_t tio[8] = {}, tia[8]; put32(tia, 320); put32(tia + 4, 240);
                uint8_t fu[16] = {}; put64(fu, uint64_t(tid)); uint32_t sid = 903;
                appendRawPara(tm, cc(",til"), cc("=s64"), tb, 8);
                appendRawPara(tm, cc(",tio"), cc("=dat"), tio, 8);
                appendRawPara(tm, cc(",tia"), cc("=dat"), tia, 8);
                appendRawPara(tm, cc(",uui"), cc("=uui"), fu, 16);
                CHECK(vt_host_message(g.host, tm.data(), uint32_t(tm.size()), &sid, 1) == 0);
                GuestMsg trep = g.waitReply(cc("etil"), tr);
                int32_t terr = -1; CHECK(paramS32(trep.raw.data(), uint32_t(trep.raw.size()), cc(",err"), terr) && terr == 0);
            };
            // Tile 1 primes queues + TEcd; Tile 2 hits handleCoded() !avcc OOM -> s->tileLost = true -> ecti replies -12912!
            sendTileOom(1);
            uint64_t rc1 = g.sendSimple(cc("ecti"), uut);
            GuestMsg c1 = g.waitReply(cc("ecti"), rc1);
            int32_t ce1 = -1; CHECK(paramS32(c1.raw.data(), uint32_t(c1.raw.size()), cc(",err"), ce1) && ce1 == 0);
            gFailIoMallocCountdown.store(1, std::memory_order_release);
            sendTileOom(2);
            uint64_t rc2 = g.sendSimple(cc("ecti"), uut);
            GuestMsg c2 = g.waitReply(cc("ecti"), rc2);
            gFailIoMallocCountdown.store(0, std::memory_order_release);
            int32_t ce2 = 0; CHECK(paramS32(c2.raw.data(), uint32_t(c2.raw.size()), cc(",err"), ce2) && ce2 == -12912);
            CHECK(g.eemtCount == 0); // Tile sessions NEVER send Eemt!
            g.sendSimple(cc("-enc"), uut);
        }

        // Exact expected internal failed() count across 1b(a)+(b)+(c)+(g):
        // 1(LTR_COUNT) + 1(LTR_USE) + 1(QP_PACKED) + 1(writersLeft) = 4
        CHECK(vt_host_errors == errsBefore + 4u);
        vt_host_errors = errsBefore;
        destroyAllSurfaces();
    }

    // 2. Tile session (ests): low-latency keys rejected (-12900), >64 tiles cancelled without sending Eemt!
    {
        g.resetStats();
        uint8_t uuid[16] = {0x66, 0x02};
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, uuid, req);
            wr.s32(cc(",cod"), int32_t(cc("hvc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);

            uint8_t twh[8]; put32(twh, 512); put32(twh + 4, 512);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("ests")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",twh"), cc("=dat"), twh, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            GuestMsg rep = g.waitReply(cc("ests"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        }
        // esup must NOT advertise low-latency keys for tile session; eset must return -12900
        {
            uint64_t req = g.sendSimple(cc("esup"), uuid);
            GuestMsg rep = g.waitReply(cc("esup"), req);
            Param sup; CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",sup"), sup));
            std::vector<uint8_t> raw(sup.value, sup.value + sup.size);
            CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("EnableUserRefForFacetime"), 24));
            CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("UseLongTermReference"), 20));
            CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("NumberOfTemporalLayers"), 22));

            Plist pk, pv; uint8_t buf[384]; req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("eset"), FlagRequest, uuid, req);
            wr.plist(cc(",key"), pk, pk.string("EnableUserRefForFacetime"));
            wr.plist(cc(",val"), pv, pv.boolean(true));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            GuestMsg srep = g.waitReply(cc("eset"), req);
            int32_t serr = 0; CHECK(paramS32(srep.raw.data(), uint32_t(srep.raw.size()), cc(",err"), serr) && serr == -12900);
        }
        createSurface(902, cc("420v"), 1024, 1024, false);
        {
            IOLockLock(&gDeviceLock);
            gFwSessions.begin()->second.stallEncoder = true;
            IOLockUnlock(&gDeviceLock);
        }
        for (int64_t t = 1; t <= 70; ++t) {
            std::vector<uint8_t> msg(48, 0); uint64_t req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("etil")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
            uint8_t tb[8]; put64(tb, uint64_t(t));
            uint8_t tio[8] = {}, tia[8]; put32(tia, 512); put32(tia + 4, 512);
            uint8_t fu[16] = {}; put64(fu, uint64_t(t)); uint32_t sid = 902;
            appendRawPara(msg, cc(",til"), cc("=s64"), tb, 8);
            appendRawPara(msg, cc(",tio"), cc("=dat"), tio, 8);
            appendRawPara(msg, cc(",tia"), cc("=dat"), tia, 8);
            appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
            GuestMsg rep = g.waitReply(cc("etil"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        }
        const uint32_t dropBeforeTileCancel = __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED);
        uint64_t rInv = g.sendSimple(cc("einv"), uuid);
        g.waitReply(cc("einv"), rInv);
        CHECK(g.eemtCount == 0); // MUST NOT send Eemt for tile sessions!
        CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == dropBeforeTileCancel + 70u);
        g.sendSimple(cc("-enc"), uuid);
        destroyAllSurfaces();
    }
    printf("vthost: cancelEncodeSession (>64 frames & 70-tile isolation) + ring-full -12911: ok\n");
}

/* 720p60 120/120-frame monotonic PTS, strict frame-order, UsingHardwareAcceleratedVideoEncoder,
 * and dedicated vt_host_enc_* counter cross-check (normal & low-latency x H.264 & HEVC). */
static void testVtEncode120Monotonic(GuestHarness &g, uint32_t codec, bool lowLatency) {
    g.resetStats();
    gNextLargeEnc = false;
    const bool isHevc = (codec == cc("hvc1"));
    const uint32_t w = 1280, h = 720;
    const uint32_t totalFrames = 120;
    uint8_t uuid[16] = {0x99, uint8_t(isHevc ? 2 : 1), uint8_t(lowLatency ? 1 : 0)};

    const uint32_t sessBefore = __atomic_load_n(&vt_host_enc_sessions, __ATOMIC_RELAXED);
    const uint32_t inBefore = __atomic_load_n(&vt_host_enc_frames_in, __ATOMIC_RELAXED);
    const uint32_t outBefore = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
    const uint32_t llBefore = __atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED);
    const uint32_t errBefore = __atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED);
    const uint32_t dropBefore = __atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED);

    /* +enc */
    {
        uint8_t buf[128];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("+enc"), FlagRequest, uuid, req);
        wr.s32(cc(",cod"), int32_t(codec));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("+enc"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }

    /* Verify ecop("UsingHardwareAcceleratedVideoEncoder") == true */
    {
        Plist p;
        uint8_t buf[256];
        const uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("ecop"), FlagRequest, uuid, req);
        wr.plist(cc(",key"), p, p.string("UsingHardwareAcceleratedVideoEncoder"));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("ecop"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        Param val; CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",val"), val) && val.size >= 41 && !memcmp(val.value, "bplist00", 8));
        const uint8_t *tr = val.value + val.size - 32;
        const uint8_t offSize = tr[6];
        uint64_t topIdx = 0, tblOff = 0;
        for (int k = 0; k < 8; ++k) {
            topIdx = (topIdx << 8) | tr[16 + k];
            tblOff = (tblOff << 8) | tr[24 + k];
        }
        CHECK(offSize >= 1 && offSize <= 8 && tblOff + (topIdx + 1) * offSize <= val.size - 32);
        uint64_t topOff = 0;
        for (uint8_t k = 0; k < offSize; ++k) topOff = (topOff << 8) | val.value[tblOff + topIdx * offSize + k];
        CHECK(topOff >= 8 && topOff < tblOff && val.value[topOff] == 0x09);
    }

    if (lowLatency) {
        auto sendBool = [&](const char *k, bool v) {
            Plist pk, pv;
            uint8_t buf[384];
            const uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf);
            wr.header(cc("eset"), FlagRequest, uuid, req);
            wr.plist(cc(",key"), pk, pk.string(k));
            wr.plist(cc(",val"), pv, pv.boolean(v));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            GuestMsg rep = g.waitReply(cc("eset"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        };
        sendBool("EnableUserRefForFacetime", true);
        sendBool("UseLongTermReference", true);
        sendBool("RealTime", true);
    }

    /* esta 1280x720 */
    {
        uint8_t vdi[8]; put32(vdi, w); put32(vdi + 4, h);
        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("esta"), req);
        int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
    }

    for (uint32_t k = 0; k < 4; ++k) {
        FakeSurface *s = createSurface(800 + k, cc("420v"), w, h, false);
        for (uint32_t y = 0; y < h; ++y)
            memset(s->mem + s->plane0Off + y * s->stride, uint8_t(0x20 + k * 16), w);
    }

    for (uint32_t i = 0; i < totalFrames; ++i) {
        const uint32_t sid = 800 + (i % 4);
        const int64_t frmId = int64_t(i + 1);
        const int64_t ptsVal = int64_t(i) * 1001;
        uint8_t fb[8]; put64(fb, uint64_t(frmId));
        uint8_t pts[24] = {}; put64(pts, uint64_t(ptsVal)); put32(pts + 8, 60000); put32(pts + 12, 1);
        uint8_t dur[24] = {}; put64(dur, 1001); put32(dur + 8, 60000); put32(dur + 12, 1);
        uint8_t fu[16] = {}; put32(fu, i + 1);

        std::vector<uint8_t> msg(48, 0);
        const uint64_t req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("efrm")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",frm"), cc("=s64"), fb, 8);
        appendRawPara(msg, cc(",pts"), cc("=dat"), pts, 24);
        appendRawPara(msg, cc(",dur"), cc("=dat"), dur, 24);
        appendRawPara(msg, cc(",uui"), cc("=uui"), fu, 16);
        if (lowLatency) {
            Plist p;
            int keys[4], vals[4];
            keys[0] = p.string("UserFrameType"); vals[0] = p.integer(i == 0 ? 0 : 1);
            keys[1] = p.string("SliceQP"); vals[1] = p.integer(28 + int(i % 8));
            keys[2] = p.string("MarkCurrentFrameAsLTR"); vals[2] = p.boolean(i == 0);
            keys[3] = p.string("AttachDPB"); vals[3] = p.boolean(true);
            const int dict = p.dict(keys, vals, 4);
            std::vector<uint8_t> pl(512);
            const uint32_t plen = p.write(dict, pl.data(), uint32_t(pl.size()));
            CHECK(plen > 0);
            appendRawPara(msg, cc(",fpr"), cc("=pls"), pl.data(), plen);
        }
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), &sid, 1) == 0);
        if (((i + 1) % 16) == 0 || i + 1 == totalFrames) {
            const uint32_t target = i + 1;
            g.waitCondition([&] { return g.eemtCount >= target; });
        }
    }

    uint64_t rFin = g.sendSimple(cc("ecfr"), uuid);
    GuestMsg repFin = g.waitReply(cc("ecfr"), rFin);
    int32_t finErr = -1; CHECK(paramS32(repFin.raw.data(), uint32_t(repFin.raw.size()), cc(",err"), finErr) && finErr == 0);
    uint64_t rInv = g.sendSimple(cc("einv"), uuid);
    GuestMsg repInv = g.waitReply(cc("einv"), rInv);
    int32_t invErr = -1; CHECK(paramS32(repInv.raw.data(), uint32_t(repInv.raw.size()), cc(",err"), invErr) && invErr == 0);
    g.sendSimple(cc("-enc"), uuid);

    CHECK(g.eemtCount == totalFrames);
    CHECK(g.eemtHistory.size() == totalFrames);
    for (uint32_t i = 0; i < totalFrames; ++i) {
        const EemtRecord &r = g.eemtHistory[i];
        CHECK(r.err == 0);
        CHECK(r.frm == int64_t(i + 1));
        CHECK(r.hasPts && r.ptsScale == 60000 && r.ptsVal == int64_t(i) * 1001);
        if (i > 0) CHECK(r.ptsVal > g.eemtHistory[i - 1].ptsVal);
    }
    CHECK(__atomic_load_n(&vt_host_enc_sessions, __ATOMIC_RELAXED) == sessBefore + 1);
    CHECK(__atomic_load_n(&vt_host_enc_frames_in, __ATOMIC_RELAXED) == inBefore + totalFrames);
    CHECK(__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) == outBefore + totalFrames);
    CHECK(__atomic_load_n(&vt_host_enc_lowlat_frames, __ATOMIC_RELAXED) == llBefore + (lowLatency ? totalFrames : 0));
    CHECK(__atomic_load_n(&vt_host_enc_errors, __ATOMIC_RELAXED) == errBefore);
    CHECK(__atomic_load_n(&vt_host_enc_dropped, __ATOMIC_RELAXED) == dropBefore);

    destroyAllSurfaces();
    CHECK(gIovaMap.empty());
}
#else
/* Negative-control test against disabled encoder baseline (matches release pins 99942ebc / d037ff98). */
static void testVtDisabledEncoderNegativeControl(GuestHarness &g) {
    CHECK(iris_media_devices() == 1);
    uint8_t uuid[16] = {0xDE, 0xAD};
    {
        const uint64_t req = g.sendSimple(cc("encs"), uuid);
        GuestMsg rep = g.waitReply(cc("encs"), req);
        Param enc;
        CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",enc"), enc));
        std::vector<uint8_t> raw(enc.value, enc.value + enc.size);
        CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("videoencoder"), 12));
    }
    {
        uint8_t buf[128];
        uint64_t req = g.nextReq++;
        Writer wr(buf, sizeof buf);
        wr.header(cc("+enc"), FlagRequest, uuid, req);
        wr.s32(cc(",cod"), int32_t(cc("avc1")));
        CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
        g.waitReply(cc("+enc"), req);

        uint8_t vdi[8]; put32(vdi, 1280); put32(vdi + 4, 720);
        std::vector<uint8_t> msg(48, 0);
        req = g.nextReq++;
        put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
        put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
        memcpy(msg.data() + 16, uuid, 16); put64(msg.data() + 32, req);
        appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
        CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
        GuestMsg rep = g.waitReply(cc("esta"), req);
        int32_t err = 0; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == -12906);

        uint64_t rfrm = g.sendSimple(cc("efrm"), uuid);
        GuestMsg repF = g.waitReply(cc("efrm"), rfrm);
        int32_t ferr = 0; CHECK(paramS32(repF.raw.data(), uint32_t(repF.raw.size()), cc(",err"), ferr) && ferr == -12903);

        uint64_t rset = g.sendSimple(cc("eset"), uuid);
        GuestMsg repS = g.waitReply(cc("eset"), rset);
        int32_t serr = -1; CHECK(paramS32(repS.raw.data(), uint32_t(repS.raw.size()), cc(",err"), serr) && serr == 0);

        uint64_t rmul = g.sendSimple(cc("emul"), uuid);
        GuestMsg repM = g.waitReply(cc("emul"), rmul);
        int32_t merr = -1; CHECK(paramS32(repM.raw.data(), uint32_t(repM.raw.size()), cc(",err"), merr) && merr == 0);

        /* Default-OFF must not advertise or return EnableUserRefForFacetime / low-latency RC properties */
        {
            uint64_t rsup = g.sendSimple(cc("esup"), uuid);
            GuestMsg repSup = g.waitReply(cc("esup"), rsup);
            Param sp;
            CHECK(param(repSup.raw.data(), uint32_t(repSup.raw.size()), cc(",sup"), sp));
            std::vector<uint8_t> raw(sp.value, sp.value + sp.size);
            CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("EnableUserRefForFacetime"), 24));
            CHECK(!containsBytes(raw, reinterpret_cast<const uint8_t *>("UseLongTermReference"), 20));
            Plist pk;
            const int nk = pk.string("EnableUserRefForFacetime");
            uint8_t cbuf[256];
            uint64_t rcop = g.nextReq++;
            Writer cwr(cbuf, sizeof cbuf);
            cwr.header(cc("ecop"), FlagRequest, uuid, rcop);
            cwr.plist(cc(",key"), pk, nk);
            CHECK(vt_host_message(g.host, cbuf, cwr.size(), nullptr, 0) == 0);
            GuestMsg repCop = g.waitReply(cc("ecop"), rcop);
            int32_t cerr = 0; CHECK(paramS32(repCop.raw.data(), uint32_t(repCop.raw.size()), cc(",err"), cerr) && cerr == -12900);
        }

        uint64_t rinv = g.sendSimple(cc("einv"), uuid);
        GuestMsg repI = g.waitReply(cc("einv"), rinv);
        int32_t ierr = -1; CHECK(paramS32(repI.raw.data(), uint32_t(repI.raw.size()), cc(",err"), ierr) && ierr == 0);
        g.sendSimple(cc("-enc"), uuid);
    }
    printf("vthost_neg_host: disabled-encoder negative control (devices=1, encs empty, esta=-12906, efrm=-12903, eset/emul=0, ecop(LL)=-12900, einv=0): ok\n");
}
#endif

int main(void) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    /* 1. Direct IrisMedia iris-encoder verification */
    testDirectIrisEncoder();
#endif

    /* 2. Full VtHost + IrisMedia + IrisSession + IrisBuffers + HFI Gen2 roundtrip */
    CHECK(vt_host_available());
    GuestHarness g;
    g.host = vt_host_client_open(&g, GuestHarness::onHostSend, current_task(), proc_selfpid());
    CHECK(g.host != nullptr);

    /* Verify decs advertises all 4 codecs (avc1, hvc1, vp09, av01) */
    {
        uint8_t zero[16] = {};
        const uint64_t req = g.sendSimple(cc("decs"), zero);
        GuestMsg rep = g.waitReply(cc("decs"), req);
        Param dec;
        CHECK(param(rep.raw.data(), uint32_t(rep.raw.size()), cc(",dec"), dec));
        std::vector<uint8_t> raw(dec.value, dec.value + dec.size);
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("com.unixnu.videodecoder.iris.avc"), 32));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("com.unixnu.videodecoder.iris.hevc"), 33));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("com.unixnu.videodecoder.iris.vp9"), 32));
        CHECK(containsBytes(raw, reinterpret_cast<const uint8_t *>("com.unixnu.videodecoder.iris.av1"), 32));
    }

    /* 2a. AV1 Decode: 8-bit NV12 (with av1C configOBUs + NOSHOW recycle) + 10-bit P010 (with dup OBU_SEQ_HDR dedup) */
    {
        /* av1C: marker=1/ver=1 (0x81), seq_profile=0/level=8 (0x08), tier=0/high_bd=0/12b=0/mono=0/subx=1/suby=1 (0x0c), rsv=0 + OBU_SEQUENCE_HEADER */
        const std::vector<uint8_t> av1c8 = {0x81, 0x08, 0x0c, 0x00, 0x0a, 0x04, 0x00, 0x00, 0x00, 0x00};
        const std::vector<uint8_t> av1FrameNoSeq = {0x32, 0x04, 0x11, 0x22, 0x33, 0x44}; /* OBU_FRAME */
        testVtDecode(g, cc("av01"), 1920, 1080, false, cc("av1C"), av1c8, av1FrameNoSeq, av1FrameNoSeq, true, false);

        /* 10-bit av1C: high_bitdepth=1 -> byte[2] = 0x4c */
        const std::vector<uint8_t> av1c10 = {0x81, 0x08, 0x4c, 0x00, 0x0a, 0x04, 0x00, 0x00, 0x00, 0x00};
        const std::vector<uint8_t> av1FrameWithSeq = {0x0a, 0x02, 0x00, 0x00, 0x32, 0x02, 0xaa, 0xbb};
        testVtDecode(g, cc("av01"), 1920, 1080, true, cc("av1C"), av1c10, av1FrameWithSeq, av1FrameNoSeq, true, true);
        printf("vthost: AV1 decode (8-bit NV12 + 10-bit P010, av1C configOBUs dedup, OPSC, NOSHOW recycle): ok\n");
    }

    /* 2b. VP9 Decode: 8-bit NV12 & 10-bit P010 + NOSHOW recycle */
    {
        /* vpcC: version=1, flags=0 (4 bytes), profile=0 (8-bit) or 2 (10-bit), level=41, bitDepth<<4 */
        const std::vector<uint8_t> vpcc8 = {1, 0, 0, 0, 0, 41, 0x80, 1, 1, 1, 0, 0};
        const std::vector<uint8_t> vpcc10 = {1, 0, 0, 0, 2, 41, 0xa0, 1, 1, 1, 0, 0};
        const std::vector<uint8_t> vp9Key = {0x82, 0x49, 0x83, 0x42, 0x00, 0x01, 0x02, 0x03};
        const std::vector<uint8_t> vp9Inter = {0x86, 0x01, 0x02, 0x03, 0x04};
        testVtDecode(g, cc("vp09"), 1280, 720, false, cc("vpcC"), vpcc8, vp9Key, vp9Inter, true);
        testVtDecode(g, cc("vp09"), 1280, 720, true, cc("vpcC"), vpcc10, vp9Key, vp9Inter, true);
        printf("vthost: VP9 decode (8-bit NV12 + 10-bit P010, vpcC, NOSHOW recycle): ok\n");
    }

    /* 2c. H.264 Decode (avc1 / avcC) */
    {
        std::vector<uint8_t> avcc = {1, 0x64, 0x00, 0x28, 0xff, 0xe1, 0, uint8_t(sizeof kH264Sps)};
        avcc.insert(avcc.end(), kH264Sps, kH264Sps + sizeof kH264Sps);
        avcc.push_back(1); avcc.push_back(0); avcc.push_back(uint8_t(sizeof kH264Pps));
        avcc.insert(avcc.end(), kH264Pps, kH264Pps + sizeof kH264Pps);
        std::vector<uint8_t> idr(4 + sizeof kH264Idr);
        put32(idr.data(), sizeof kH264Idr); memcpy(idr.data() + 4, kH264Idr, sizeof kH264Idr);
        std::vector<uint8_t> nonIdr(4 + sizeof kH264NonIdr);
        put32(nonIdr.data(), sizeof kH264NonIdr); memcpy(nonIdr.data() + 4, kH264NonIdr, sizeof kH264NonIdr);
        testVtDecode(g, cc("avc1"), 1920, 1080, false, cc("avcC"), avcc, idr, nonIdr, false);
        printf("vthost: H.264 decode (avc1/avcC, NV12, drain/resume): ok\n");
    }

    /* 2d. HEVC Decode (hvc1 / hvcC, 8-bit NV12 & 10-bit P010) */
    {
        auto makeHvcc = [](bool tenBit) {
            std::vector<uint8_t> h(23, 0);
            h[0] = 1; h[1] = tenBit ? 2 : 1; h[12] = 120;
            h[16] = 0xfd; /* chroma=1 (4:2:0) */
            h[17] = tenBit ? 0xfa : 0xf8; /* lumaDepthMinus8 = 2 or 0 */
            h[18] = tenBit ? 0xfa : 0xf8;
            h[21] = 0x0f; /* 4-byte NAL length */
            h[22] = 3;
            auto addArr = [&](uint8_t type, const uint8_t *nal, size_t n) {
                h.push_back(uint8_t(0x80 | type)); h.push_back(0); h.push_back(1);
                h.push_back(uint8_t(n >> 8)); h.push_back(uint8_t(n));
                h.insert(h.end(), nal, nal + n);
            };
            addArr(32, kHevcVps, sizeof kHevcVps);
            addArr(33, kHevcSpsEpb, sizeof kHevcSpsEpb);
            addArr(34, kHevcPps, sizeof kHevcPps);
            return h;
        };
        std::vector<uint8_t> idr(4 + sizeof kHevcIdr);
        put32(idr.data(), sizeof kHevcIdr); memcpy(idr.data() + 4, kHevcIdr, sizeof kHevcIdr);
        std::vector<uint8_t> trail(4 + sizeof kHevcTrail);
        put32(trail.data(), sizeof kHevcTrail); memcpy(trail.data() + 4, kHevcTrail, sizeof kHevcTrail);
        testVtDecode(g, cc("hvc1"), 1920, 1080, false, cc("hvcC"), makeHvcc(false), idr, trail, false);
        testVtDecode(g, cc("hvc1"), 1920, 1080, true, cc("hvcC"), makeHvcc(true), idr, trail, false);
        printf("vthost: HEVC decode (8-bit NV12 + 10-bit P010, hvcC, HFI_PROP_TIER preserved): ok\n");
    }

#ifdef QCOM_IRIS_ENABLE_ENCODER
    /* 3a. H.264 Encode roundtrip (1920x1080, scanline=1088, ForceKeyFrame, multi-chunk Eemt, efin, LRU SurfaceRelease) */
    testVtEncode(g, cc("avc1"), 1920, 1080, cc("efin"));
    printf("vthost: H.264 encode (encs/+enc/esup/ecop/eset/esta/efrm/ForceKeyFrame/avcC/multi-chunk Eemt/efin/LRU/einv/-enc): ok\n");

    /* 3b. HEVC Encode roundtrip (1280x720, scanline=736, EPB-stripped hvcC general_level_idc, ecfr) */
    testVtEncode(g, cc("hvc1"), 1280, 720, cc("ecfr"));
    printf("vthost: HEVC encode (encs/+enc/esup/ecop/eset/esta/efrm/EPB hvcC/Eemt/ecfr/einv/-enc): ok\n");

    /* 3b-ll. Low-Latency Software Rate Control (unit + H.264 1024x724 Skydive + HEVC 1280x720 + cancel/tile isolation) */
    testLowLatencyRefTrackerUnit();
    testVtLowLatencyRateControl(g, cc("avc1"), 1024, 724);
    testVtLowLatencyRateControl(g, cc("hvc1"), 1280, 720);
    testVtCancelAndTileIsolation(g);
    printf("vthost: low-latency RC (unit + H.264 1024x724 + HEVC 1280x720 + cancel >64/tiles + ring-full): ok\n");

    /* 3b-120. 720p60 120/120 monotonic PTS, order & dedicated encoder telemetry (normal & low-latency x H.264 & HEVC) */
    testVtEncode120Monotonic(g, cc("avc1"), false);
    testVtEncode120Monotonic(g, cc("hvc1"), false);
    testVtEncode120Monotonic(g, cc("avc1"), true);
    testVtEncode120Monotonic(g, cc("hvc1"), true);
    printf("vthost: 720p60 4x120/120 monotonic PTS + order + vt_host_enc_* counter cross-check (normal & low-lat H.264/HEVC): ok\n");

    /* 3c. Concurrent decoder + encoder on separate device sinks (device 0 + device 1), no cross-talk or eviction */
    {
        const uint32_t allOutBefore = vt_host_frames_out;
        const uint32_t encOutBefore = __atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED);
        g.resetStats();
        g.poolFormat = 875704438;
        g.poolWidth = 640; g.poolHeight = 480;
        gNextDecBitDepth = (8u << 16) | 8u;
        gNextEmitNoshowOnce = false;
        uint8_t decUuid[16] = {0xD1}, encUuid[16] = {0xE1};

        /* Open & start encoder */
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+enc"), FlagRequest, encUuid, req); wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+enc"), req);
            uint8_t vdi[8]; put32(vdi, 640); put32(vdi + 4, 480);
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("esta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, encUuid, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",vdi"), cc("=dat"), vdi, 8);
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            GuestMsg rep = g.waitReply(cc("esta"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        }
        /* Open & start H.264 decoder concurrently */
        {
            uint8_t buf[128]; uint64_t req = g.nextReq++;
            Writer wr(buf, sizeof buf); wr.header(cc("+dec"), FlagRequest, decUuid, req); wr.s32(cc(",cod"), int32_t(cc("avc1")));
            CHECK(vt_host_message(g.host, buf, wr.size(), nullptr, 0) == 0);
            g.waitReply(cc("+dec"), req);
            std::vector<uint8_t> avcc = {1, 0x64, 0x00, 0x28, 0xff, 0xe1, 0, uint8_t(sizeof kH264Sps)};
            avcc.insert(avcc.end(), kH264Sps, kH264Sps + sizeof kH264Sps);
            avcc.push_back(1); avcc.push_back(0); avcc.push_back(uint8_t(sizeof kH264Pps));
            avcc.insert(avcc.end(), kH264Pps, kH264Pps + sizeof kH264Pps);
            auto fds = makeImageDesc(cc("avc1"), 640, 480, cc("avcC"), avcc.data(), uint32_t(avcc.size()));
            std::vector<uint8_t> msg(48, 0); req = g.nextReq++;
            put32(msg.data(), 48); put32(msg.data() + 4, cc("vtpv"));
            put32(msg.data() + 8, cc("dsta")); put32(msg.data() + 12, FlagRequest);
            memcpy(msg.data() + 16, decUuid, 16); put64(msg.data() + 32, req);
            appendRawPara(msg, cc(",fds"), cc("=fds"), fds.data(), uint32_t(fds.size()));
            CHECK(vt_host_message(g.host, msg.data(), uint32_t(msg.size()), nullptr, 0) == 0);
            GuestMsg rep = g.waitReply(cc("dsta"), req);
            int32_t err = -1; CHECK(paramS32(rep.raw.data(), uint32_t(rep.raw.size()), cc(",err"), err) && err == 0);
        }
        /* Submit 1 decode frame AND 1 encode frame concurrently */
        {
            std::vector<uint8_t> idr(4 + sizeof kH264Idr);
            put32(idr.data(), sizeof kH264Idr); memcpy(idr.data() + 4, kH264Idr, sizeof kH264Idr);
            auto sbuf = makeSampleBuf(idr.data(), uint32_t(idr.size()));
            std::vector<uint8_t> dmsg(48, 0); uint64_t dreq = g.nextReq++;
            put32(dmsg.data(), 48); put32(dmsg.data() + 4, cc("vtpv"));
            put32(dmsg.data() + 8, cc("dfrm")); put32(dmsg.data() + 12, FlagRequest);
            memcpy(dmsg.data() + 16, decUuid, 16); put64(dmsg.data() + 32, dreq);
            uint8_t fb[8]; put64(fb, 1); uint8_t fl[4]; put32(fl, 1);
            appendRawPara(dmsg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(dmsg, cc(",dfl"), cc("=s32"), fl, 4);
            appendRawPara(dmsg, cc(",sbf"), cc("=sbf"), sbuf.data(), uint32_t(sbuf.size()));
            CHECK(vt_host_message(g.host, dmsg.data(), uint32_t(dmsg.size()), nullptr, 0) == 0);

            createSurface(777, 875704438, 640, 480, false);
            std::vector<uint8_t> emsg(48, 0); uint64_t ereq = g.nextReq++;
            put32(emsg.data(), 48); put32(emsg.data() + 4, cc("vtpv"));
            put32(emsg.data() + 8, cc("efrm")); put32(emsg.data() + 12, FlagRequest);
            memcpy(emsg.data() + 16, encUuid, 16); put64(emsg.data() + 32, ereq);
            uint8_t pts[24] = {}; put64(pts, 1000); put32(pts + 8, 60000); put32(pts + 12, 1);
            uint8_t fu[16] = {1}; uint32_t sid = 777;
            appendRawPara(emsg, cc(",frm"), cc("=s64"), fb, 8);
            appendRawPara(emsg, cc(",pts"), cc("=dat"), pts, 24);
            appendRawPara(emsg, cc(",uui"), cc("=uui"), fu, 16);
            CHECK(vt_host_message(g.host, emsg.data(), uint32_t(emsg.size()), &sid, 1) == 0);

            g.waitCondition([&] { return g.demtCount >= 1 && g.eemtCount >= 1; });
        }
        uint64_t r1 = g.sendSimple(cc("dinv"), decUuid); g.waitReply(cc("dinv"), r1); g.sendSimple(cc("-dec"), decUuid);
        uint64_t r2 = g.sendSimple(cc("einv"), encUuid); g.waitReply(cc("einv"), r2); g.sendSimple(cc("-enc"), encUuid);
        destroyAllSurfaces();
        CHECK(gIovaMap.empty());
        CHECK(vt_host_frames_out == allOutBefore + 2);
        CHECK(__atomic_load_n(&vt_host_enc_frames_out, __ATOMIC_RELAXED) == encOutBefore + 1);
        printf("vthost: concurrent decode + encode dual-sink isolation, counter separation & zero-leak teardown: ok\n");
    }
#else
    testVtDisabledEncoderNegativeControl(g);
#endif

    vt_host_client_close(g.host);
    stopFwThread();
    CHECK(vt_host_errors == 0);
#ifdef QCOM_IRIS_ENABLE_ENCODER
    printf("vthost_host: ALL 4 DECODE + 2 ENCODE + 4x120 MONOTONIC + CONCURRENT PASS (errors=%u, enc_out=%u, lowlat=%u)\n",
           vt_host_errors, vt_host_enc_frames_out, vt_host_enc_lowlat_frames);
#else
    printf("vthost_neg_host: DISABLED-ENCODER NEGATIVE CONTROL + 4 DECODE PASS (errors=%u)\n", vt_host_errors);
#endif
    return 0;
}
