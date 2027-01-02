/* SPDX-License-Identifier: GPL-2.0-only */
/* The iris decoder as a stateful V4L2 decoder device (IrisMedia.h). One table of sessions under the device's lock
 * (QcomIrisDeviceLock, the core's), which every session call needs. The firmware's callbacks arrive with that lock held, so they
 * only note what happened in a ring; the event thread hands the ring's entries to the sink with no lock held, which lets the sink
 * take the client's own locks and the client call back in. */
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <string.h>
#include "QcomIrisDevice.h"
#include "IrisMedia.h"
extern "C" {
#include "QcomIrisBuffers.h"
#include "QcomIrisSession.h"
#if defined(__APPLE__)
#define IRIS_WEAK __attribute__((weak_import))
#else
#define IRIS_WEAK __attribute__((weak))
#endif
#ifdef KERNEL
extern kern_return_t kernel_thread_start_priority(thread_continue_t continuation, void *parameter,
                                                  integer_t priority, thread_t *new_thread) IRIS_WEAK;
#endif
}
extern bool QcomIrisDeviceCoherent(void) IRIS_WEAK;
extern "C" {
bool qcom_iris_session_addr_readonly(const struct qcom_iris_session *, uint64_t) IRIS_WEAK;
int qcom_iris_decoder_set_capture_format(struct qcom_iris_session *, bool, uint32_t, uint32_t) IRIS_WEAK;
void qcom_iris_ubwc_layout(uint32_t, uint32_t, bool, struct qcom_iris_ubwc_layout *) IRIS_WEAK;
int qcom_iris_session_set_priority(struct qcom_iris_session *, uint32_t) IRIS_WEAK;
}

/* For the boot log: [0] sessions opened, [1] closed, [2] source changes, [3] streams the session cannot give, [4] sessions the
 * firmware failed, [5] its last error, [6] notes dropped at a full ring, [7] the last stream's bit depth word, [8] its coded
 * width << 16 | height, [9] bitstream buffers queued, [10] picture buffers queued, [11] pictures returned with data, [12] buffers
 * returned with the error flag, [13] the last ioctl that failed (code << 16 | errno). */
extern "C" { extern volatile uint32_t iris_media_stats[14]; }
volatile uint32_t iris_media_stats[14];

namespace {
enum : uint32_t {
    IocGFmt = 4, IocSFmt = 5, IocReqbufs = 8, IocQuerybuf = 9, IocQbuf = 15, IocStreamon = 18, IocStreamoff = 19, IocGCtrl = 27,
    IocSCtrl = 28, IocEnumFramesizes = 74, IocSubscribeEvent = 90, IocGSelection = 94, IocDecoderCmd = 96,
    SelTgtCompose = 0x0100, SelTgtComposeDefault = 0x0101,
    QuantizationDefault = 0, QuantizationFullRange = 1, QuantizationLimRange = 2,
    CidSessionPriority = 0x00990f06,
#ifdef QCOM_IRIS_ENABLE_ENCODER
    IocSParm = 22, IocEncoderCmd = 77, EncCmdStart = 0, EncCmdStop = 1,
    CidMinBuffersForOutput = 0x00980928,
    CidBFrames = 0x009909ca, CidGopSize = 0x009909cb, CidBitrateMode = 0x009909ce, CidBitrate = 0x009909cf,
    CidBitratePeak = 0x009909d0, CidFrameRcEnable = 0x009909d7, CidHeaderMode = 0x009909d8, CidForceKeyFrame = 0x009909e5,
    CidH264IFrameQp = 0x00990a5e, CidH264PFrameQp = 0x00990a5f, CidH264BFrameQp = 0x00990a60,
    CidH264MinQp = 0x00990a61, CidH264MaxQp = 0x00990a62, CidH264EntropyMode = 0x00990a65,
    CidH264Level = 0x00990a67, CidH264Profile = 0x00990a6b,
    CidH264HierCoding = 0x00990a7b, CidH264HierCodingType = 0x00990a7c, CidH264HierCodingLayer = 0x00990a7d,
    CidPrependSpsPpsAlias = 0x00990a98,
    CidHevcMinQp = 0x00990b58, CidHevcMaxQp = 0x00990b59, CidHevcIFrameQp = 0x00990b5a, CidHevcPFrameQp = 0x00990b5b,
    CidHevcBFrameQp = 0x00990b5c, CidHevcHierCodingType = 0x00990b5e, CidHevcHierCodingLayer = 0x00990b5f,
    CidHevcProfile = 0x00990b67, CidHevcLevel = 0x00990b68, CidHevcProfileAlias = 0x00990b6d, CidHevcTier = 0x00990b6f,
    CidPrependSpsPpsToIdr = 0x00990b84, CidFrameSkipMode = 0x00990b86,
    CidEncFrameRate = 0x00990f01, CidEncRealTime = 0x00990f02, CidEncFrameRateQ16 = 0x00990f03,
    CidEncQuality = 0x00990f04, CidEncColorInfo = 0x00990f05,
#endif
    TypeCaptureMplane = 9, TypeOutputMplane = 10, MemoryUserPtr = 2,
    EventEos = 2, EventSourceChange = 5,
    BufFlagKeyframe = 0x8, BufFlagError = 0x40, BufFlagLast = 0x00100000,
    CidMinBuffersForCapture = 0x00980927, CidDisplayDelay = 0x00990b8d, CidDisplayDelayEnable = 0x00990b8e,
    DecCmdStart = 0, DecCmdStop = 1,
    EvtError = 0, EvtDqbuf = 1, EvtEvent = 2,
    FourccH264 = 0x34363248, FourccHevc = 0x43564548, FourccVp9 = 0x30395056, FourccAv1 = 0x31305641,
    FourccNv12 = 0x3231564e, FourccP010 = 0x30313050, FourccQc08c = 0x43383051, FourccQc10c = 0x43303151,
    FrmsizeStepwise = 3,
};
/* Linux errno values, as the ioctls return them. */
enum : int { Enoent = 2, Eio = 5, Enomem = 12, Ebusy = 16, Enodev = 19, Einval = 22, Enotty = 25 };

struct V4l2Buffer {   /* struct v4l2_buffer, then one struct v4l2_plane */
    uint32_t index, type, bytesused, flags, field, pad0;
    int64_t sec, usec;
    uint8_t timecode[16];
    uint32_t sequence, memory;
    uint64_t m;
    uint32_t length, reserved2, request_fd, pad1;
    struct { uint32_t bytesused, length; uint64_t m; uint32_t data_offset, reserved[11]; } plane;
};
static_assert(sizeof(V4l2Buffer) == 88 + 64, "v4l2_buffer + v4l2_plane");
struct V4l2Format {   /* struct v4l2_format with v4l2_pix_format_mplane */
    uint32_t type, pad;
    uint32_t width, height, pixelformat, field, colorspace;
    struct { uint32_t sizeimage, bytesperline; uint16_t reserved[6]; } planes[8];
    uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7];
    uint8_t rest[200 - 192];
};
static_assert(sizeof(V4l2Format) == 208, "v4l2_format");

constexpr unsigned MaxSessions = 16, MaxInputs = 16, MaxCaptures = 32, RingSize = 512;
constexpr unsigned MaxInCache = 16, MaxOutCache = 36;
constexpr uint32_t MinWidth = 96, MinHeight = 96, MaxWidth = 8192, MaxHeight = 4352;   /* platform_inst_cap_sm8550 */

struct CachedMap {
    QcomIrisBuffer map;          /* the VPU's mapping of the client's memory (retains map.memory) */
    IOMemoryDescriptor *memory;
    uint32_t length;
    uint32_t lru;
    bool used;
};
struct Slot {
    int cacheIdx;                /* index into inCache/outCache, or -1 */
    uint64_t user;               /* the client's plane address, echoed when the buffer comes back */
    uint32_t length;
    bool queued;
};
struct Media {
    bool used, added, opened, failed, delayEnabled;
    uint32_t delay;
    uint32_t id;
    struct qcom_iris_session iris;
    struct qcom_iris_session_ops ops;
    enum qcom_iris_codec codec;
    bool codecSet;
    uint32_t width, height, inSize;
    bool decUbwc;
    uint32_t decStrideBytes, decScanline;
    bool inputOn, outputOn, haveInfo, draining, sourceChange, eos;
    struct qcom_iris_stream_info info;
    uint32_t inCount, outCount, mapLru;
    Slot in[MaxInputs], out[MaxCaptures];
    CachedMap inCache[MaxInCache], outCache[MaxOutCache];
#ifdef QCOM_IRIS_ENABLE_ENCODER
    bool encoder, fmtInSet, encTenBit, encUbwc;
    uint32_t encStride, encScanline, outSize, frameRate;
    uint8_t encQuantization;
#endif
};
struct Note {   /* what the event thread hands to the sink */
    uint32_t kind, session;
    V4l2Buffer buffer;
    uint32_t event;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    uint32_t device;
#endif
};

#ifdef QCOM_IRIS_HEAP_TABLES
Media *gTable;
uint32_t gNextId = 1;
Note *gRing;
#else
Media gTable[MaxSessions];
uint32_t gNextId = 1;
Note gRing[RingSize];
#endif
uint32_t gHead, gTail;          /* under the device's lock */
bool gThreadStarted;
#ifdef QCOM_IRIS_ENABLE_ENCODER
void (*gSink[IrisMediaDevices])(void *, const uint8_t *, uint32_t);
void *gSinkContext[IrisMediaDevices];
#else
void (*gSink)(void *, const uint8_t *, uint32_t);
void *gSinkContext;
#endif

IOLock *lock() { return QcomIrisDeviceLock(); }
#ifdef QCOM_IRIS_HEAP_TABLES
bool ensureTables() {
    if (gTable && gRing) return true;
    IOLockUnlock(lock());
    Media *t = static_cast<Media *>(IOMallocZero(sizeof(Media) * MaxSessions));
    Note *r = static_cast<Note *>(IOMallocZero(sizeof(Note) * RingSize));
    IOLockLock(lock());
    if (!gTable && t) { gTable = t; t = nullptr; }
    if (!gRing && r) { gRing = r; r = nullptr; }
    const bool ok = gTable && gRing;
    IOLockUnlock(lock());
    if (t) IOFree(t, sizeof(Media) * MaxSessions);
    if (r) IOFree(r, sizeof(Note) * RingSize);
    IOLockLock(lock());
    return ok;
}
Media *find(uint32_t id) {
    if (!gTable) return nullptr;
    for (unsigned i = 0; i < MaxSessions; ++i) if (gTable[i].used && gTable[i].id == id) return &gTable[i];
    return nullptr;
}
#else
Media *find(uint32_t id) {
    for (Media &m : gTable) if (m.used && m.id == id) return &m;
    return nullptr;
}
#endif
#ifdef QCOM_IRIS_ENABLE_ENCODER
Media *findForDevice(unsigned device, uint32_t id) {
    Media *m = find(id);
    return (m && m->encoder == (device == IrisMediaEncoder)) ? m : nullptr;
}
#endif
Media *ofIris(struct qcom_iris_session *is) {
    return reinterpret_cast<Media *>(reinterpret_cast<char *>(is) - __builtin_offsetof(Media, iris));
}
uint32_t alignUp(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }

/* The VPU reads and writes memory past the CPU's caches: the lines over the first `length` bytes of a buffer are written back and
 * dropped before the VPU reads a bitstream the CPU wrote, and when memory is first given for pictures (so nothing of the CPU's is
 * written back over them later). A client that reads a picture drops its own lines over it first. Through the memory descriptor,
 * whose pages need not be mapped in the kernel (a client's surface). */
void cacheSync(IOMemoryDescriptor *memory, uint64_t length) {
    if (QcomIrisDeviceCoherent && QcomIrisDeviceCoherent()) return;
    if (memory && length) memory->performOperation(kIOMemoryIncoherentIOFlush, 0, length);
}

/* The lock held: a note for the event thread. A full ring drops the note and fails the session, which the client then closes. */
void note(const Note &n) {
#ifdef QCOM_IRIS_HEAP_TABLES
    if (!gRing) return;
#endif
    if (gHead - gTail >= RingSize) {
        Media *m = find(n.session);
        if (m) m->failed = true;
        iris_media_stats[6] = iris_media_stats[6] + 1;
        return;
    }
    const bool wasEmpty = (gHead == gTail);
    gRing[gHead++ % RingSize] = n;
    if (wasEmpty) IOLockWakeup(lock(), &gRing, true);
}
void noteEvent(Media *m, uint32_t kind, uint32_t event) {
    Note n = {};
    n.kind = kind; n.session = m->id; n.event = event;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    n.device = m->encoder ? IrisMediaEncoder : IrisMediaDecoder;
#endif
    note(n);
}
void noteBuffer(Media *m, uint32_t type, uint32_t index, const Slot &slot, uint32_t bytesused, uint32_t flags, uint64_t timestamp) {
    Note n = {};
    n.kind = EvtDqbuf; n.session = m->id;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    n.device = m->encoder ? IrisMediaEncoder : IrisMediaDecoder;
#endif
    V4l2Buffer &b = n.buffer;
    b.index = index; b.type = type; b.flags = flags; b.memory = MemoryUserPtr; b.length = 1;
    b.sec = int64_t(timestamp);
    b.plane.bytesused = bytesused; b.plane.length = slot.length; b.plane.m = slot.user;
    note(n);
}

void eventThread(void *, wait_result_t) {
    constexpr unsigned BatchMax = 8;
    Note batch[BatchMax];
    void (*sinks[BatchMax])(void *, const uint8_t *, uint32_t);
    void *ctxs[BatchMax];
    IOLock *l = lock();
    IOLockLock(l);
    for (;;) {
#ifdef QCOM_IRIS_HEAP_TABLES
        while (gHead == gTail || !gRing) IOLockSleep(l, &gRing, THREAD_UNINT);
#else
        while (gHead == gTail) IOLockSleep(l, &gRing, THREAD_UNINT);
#endif
        unsigned nBatch = 0;
        while (gHead != gTail && nBatch < BatchMax) {
            const Note &n = gRing[gTail++ % RingSize];
            batch[nBatch] = n;
#ifdef QCOM_IRIS_ENABLE_ENCODER
            const unsigned dev = n.device < IrisMediaDevices ? n.device : IrisMediaDecoder;
            sinks[nBatch] = gSink[dev];
            ctxs[nBatch] = gSinkContext[dev];
#else
            sinks[nBatch] = gSink;
            ctxs[nBatch] = gSinkContext;
#endif
            ++nBatch;
        }
        IOLockUnlock(l);
        for (unsigned i = 0; i < nBatch; ++i) {
            const Note &n = batch[i];
            if (!sinks[i] || !n.session) continue;
            uint8_t bytes[8 + sizeof(V4l2Buffer)];
            memcpy(bytes, &n.kind, 4);
            memcpy(bytes + 4, &n.session, 4);
            uint32_t size = 8;
            if (n.kind == EvtDqbuf) {
                memcpy(bytes + 8, &n.buffer, sizeof n.buffer);
                size += sizeof n.buffer;
            } else if (n.kind == EvtEvent) {
                memcpy(bytes + 8, &n.event, 4);
                size += 4;
            }
            sinks[i](ctxs[i], bytes, size);
        }
        IOLockLock(l);
    }
}

/* ---- the firmware's callbacks (the lock held, the interrupt thread) ---- */
void inputDone(void *, struct qcom_iris_session *is, const struct qcom_iris_frame *f) {
    Media *m = ofIris(is);
    if (f->index >= m->inCount) return;
    Slot &slot = m->in[f->index];
    slot.queued = false;
    noteBuffer(m, TypeOutputMplane, f->index, slot, 0, f->error ? uint32_t(BufFlagError) : 0, f->timestamp);
}
void outputDone(void *, struct qcom_iris_session *is, const struct qcom_iris_frame *f) {
    Media *m = ofIris(is);
    if (f->index >= m->outCount) return;
    Slot &slot = m->out[f->index];
    slot.queued = false;
    uint32_t flags = 0;
    const bool noshowOnly = f->noshow && !f->error;
    const uint32_t dataSize = noshowOnly ? 0 : f->data_size;
    if (f->error) flags |= BufFlagError;
    if (f->keyframe) flags |= BufFlagKeyframe;
    if (f->last) flags |= BufFlagLast;
    if (dataSize) iris_media_stats[11] = iris_media_stats[11] + 1;
    if (f->error) iris_media_stats[12] = iris_media_stats[12] + 1;
    if (f->last && m->draining) {
        m->draining = false;
        m->eos = true;
    }
    noteBuffer(m, TypeCaptureMplane, f->index, slot, dataSize, flags, f->timestamp);
    if (f->last && m->eos) { m->eos = false; noteEvent(m, EvtEvent, EventEos); }
}
void settingsChange(void *, struct qcom_iris_session *is, const struct qcom_iris_stream_info *info) {
    Media *m = ofIris(is);
    m->info = *info;
    m->decStrideBytes = 0;
    m->decScanline = 0;
    iris_media_stats[2] = iris_media_stats[2] + 1;
    iris_media_stats[7] = info->bit_depth;
    iris_media_stats[8] = info->coded_width << 16 | (info->coded_height & 0xffff);
    if (!info->supported) {
        iris_media_stats[3] = iris_media_stats[3] + 1;   /* not 8 or 10 bits progressive: the client decodes this stream another way */
        m->failed = true;
        noteEvent(m, EvtError, 0);
        return;
    }
    m->haveInfo = true;
    noteEvent(m, EvtEvent, EventSourceChange);
}
void sessionFailed(void *, struct qcom_iris_session *is, uint32_t error) {
    Media *m = ofIris(is);
    iris_media_stats[4] = iris_media_stats[4] + 1;
    iris_media_stats[5] = error;
    m->failed = true;
    noteEvent(m, EvtError, 0);
}

/* ---- the session ops' plumbing ---- */
int opSend(void *, const void *message, uint32_t size) { return QcomIrisDeviceSend(message, size); }
int opAllocate(void *, uint32_t bytes, uint64_t *address, void **handle) { return QcomIrisDeviceAllocateInternal(bytes, address, handle); }
void opRelease(void *, void *handle) { QcomIrisDeviceReleaseInternal(handle); }
bool opWait(void *, struct qcom_iris_session *is, unsigned ms) { return QcomIrisDeviceWait(is, ms) || is->responded; }
void opSignal(void *, struct qcom_iris_session *is) { QcomIrisDeviceSignal(is); }

void unmapQueue(Media *m, bool input) {
    CachedMap *cache = input ? m->inCache : m->outCache;
    const unsigned cacheN = input ? MaxInCache : MaxOutCache;
    for (unsigned i = 0; i < cacheN; ++i) {
        if (cache[i].used) QcomIrisDeviceRelease(&cache[i].map);
        cache[i] = CachedMap();
    }
    Slot *slots = input ? m->in : m->out;
    const unsigned count = input ? MaxInputs : MaxCaptures;
    for (unsigned i = 0; i < count; ++i) {
        slots[i] = Slot();
        slots[i].cacheIdx = -1;
    }
}
CachedMap *slotMap(Media *m, bool input, const Slot &slot) {
    if (slot.cacheIdx < 0) return nullptr;
    const unsigned cacheN = input ? MaxInCache : MaxOutCache;
    if (unsigned(slot.cacheIdx) >= cacheN) return nullptr;
    CachedMap &c = (input ? m->inCache : m->outCache)[slot.cacheIdx];
    return c.used ? &c : nullptr;
}
int mapOrReuse(Media *m, bool input, IOMemoryDescriptor *memory, uint32_t need, bool preFlushed, int *outIdx) {
    CachedMap *cache = input ? m->inCache : m->outCache;
    const unsigned cacheN = input ? MaxInCache : MaxOutCache;
    Slot *slots = input ? m->in : m->out;
    const unsigned slotN = input ? m->inCount : m->outCount;
    for (unsigned i = 0; i < cacheN; ++i) {
        if (cache[i].used && cache[i].memory == memory && cache[i].length >= need) {
            cache[i].lru = ++m->mapLru;
            *outIdx = int(i);
            return 0;
        }
    }
    int victim = -1;
    uint32_t oldest = ~0u;
    for (unsigned i = 0; i < cacheN; ++i) {
        if (!cache[i].used) { if (victim < 0) victim = int(i); continue; }
        bool busy = false;
        for (unsigned s = 0; s < slotN; ++s) {
            if (slots[s].queued && slots[s].cacheIdx == int(i)) { busy = true; break; }
        }
        if (busy) continue;
        if (!input
#ifdef QCOM_IRIS_ENABLE_ENCODER
            && !m->encoder
#endif
            && qcom_iris_session_addr_readonly) {
            const uint64_t addr = cache[i].map.iova + (cache[i].map.offset & 4095);
            if (qcom_iris_session_addr_readonly(&m->iris, addr)) continue;
        }
        if (cache[i].memory == memory) { victim = int(i); break; }
        if (victim < 0 || (cache[victim].used && cache[i].lru < oldest)) { oldest = cache[i].lru; victim = int(i); }
    }
    if (victim < 0) return Ebusy;
    if (cache[victim].used) {
        QcomIrisDeviceRelease(&cache[victim].map);
        for (unsigned s = 0; s < (input ? MaxInputs : MaxCaptures); ++s) {
            if (slots[s].cacheIdx == victim) slots[s].cacheIdx = -1;
        }
        cache[victim] = CachedMap();
    }
    if (QcomIrisDeviceMap(memory, 0, need, &cache[victim].map)) return Enomem;
    cache[victim].used = true;
    cache[victim].memory = memory;
    cache[victim].length = need;
    cache[victim].lru = ++m->mapLru;
    /* newly given memory: nothing of the CPU's may be written back over what the VPU writes later */
    if (!input && !preFlushed) cacheSync(memory, need);
    *outIdx = victim;
    return 0;
}

/* iris_open: the core initialized (powered for it, then left to autosuspend), then the session opened for the codec. */
int openIris(Media *m) {
    struct qcom_iris_core *core = QcomIrisDeviceCore();
    if (!core) return Enodev;
    int r = qcom_iris_core_get(core);
    if (r) return Eio;
    if (core->state != QcomIrisCoreInit) r = qcom_iris_core_init(core);
    qcom_iris_core_put(core);
    if (r) return Eio;
    m->ops.context = m;
    m->ops.send = opSend; m->ops.allocate = opAllocate; m->ops.release = opRelease; m->ops.wait = opWait; m->ops.signal = opSignal;
    m->ops.input_done = inputDone; m->ops.output_done = outputDone; m->ops.settings_change = settingsChange; m->ops.failed = sessionFailed;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    qcom_iris_session_init(&m->iris, &m->ops, &core->header_id, &core->packet_id, qcom_iris_core_session_id(core), m->encoder, m->codec,
                           core->num_vpp_pipe);
#else
    qcom_iris_session_init(&m->iris, &m->ops, &core->header_id, &core->packet_id, qcom_iris_core_session_id(core), false, m->codec,
                           core->num_vpp_pipe);
#endif
    if (qcom_iris_core_add_session(core, &m->iris)) return Ebusy;
    m->added = true;
    if (qcom_iris_session_open(&m->iris)) return Eio;
    m->opened = true;
    return 0;
}
void closeIris(Media *m) {
    struct qcom_iris_core *core = QcomIrisDeviceCore();
    if (m->opened) {
        if (m->iris.state == QcomIrisStreaming || m->iris.state == QcomIrisOutputStreaming) qcom_iris_session_stop(&m->iris, false);
        if (m->iris.state == QcomIrisStreaming || m->iris.state == QcomIrisInputStreaming) qcom_iris_session_stop(&m->iris, true);
        qcom_iris_session_close(&m->iris);
        m->opened = false;
    }
    if (m->added && core) { qcom_iris_core_remove_session(core, &m->iris); m->added = false; }
}

/* The firmware's bit depth word: luma << 16 | chroma. */
bool tenBit(const Media *m) { return (m->info.bit_depth & 0xffff) == 10; }

uint32_t outputBytes(const Media *m) {
    if (m->decUbwc && qcom_iris_ubwc_layout) {
        struct qcom_iris_ubwc_layout l;
        qcom_iris_ubwc_layout(m->info.coded_width, m->info.coded_height, tenBit(m), &l);
        return l.total_size;
    }
    const struct qcom_iris_buffer_query q = {
        .encoder = false, .codec = m->codec,
        .src_width = m->info.coded_width, .src_height = m->info.coded_height,
        .dst_width = m->info.output_width, .dst_height = m->info.output_height,
        .num_vpp_pipe = m->iris.num_vpp_pipe, .ten_bit = tenBit(m),
        .ubwc = false, .linear_stride = m->decStrideBytes, .linear_scanline = m->decScanline,
        .vpu_gen = m->iris.vpu_gen,
    };
    const uint32_t bytes = qcom_iris_buffer_size(&q, QcomIrisBufOutput);
    return (m->decStrideBytes || m->decScanline) ? bytes : (bytes > m->info.output_size ? bytes : m->info.output_size);
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
void encUpdateSizes(Media *m) {
    const uint32_t align = m->codec == QcomIrisCodecH264 ? 16u : 32u;
    const struct qcom_iris_buffer_query q = {
        .encoder = true, .codec = m->codec,
        .src_width = m->encUbwc ? alignUp(m->width, 128u) : m->encStride,
        .src_height = m->encUbwc ? alignUp(m->height, 32u) : m->encScanline,
        .dst_width = alignUp(m->width, align), .dst_height = alignUp(m->height, align),
        .crop_width = m->width, .crop_height = m->height,
        .num_vpp_pipe = m->iris.num_vpp_pipe,
        .ten_bit = m->encTenBit,
        .bitrate_mode = uint32_t(m->iris.caps[QcomIrisCapBitrateMode].value),
        .frame_rc = uint32_t(m->iris.caps[QcomIrisCapFrameRcEnable].value),
        .ubwc = m->encUbwc,
        .linear_stride = m->encUbwc ? 0u : m->encStride,
        .linear_scanline = m->encUbwc ? 0u : m->encScanline,
        .vpu_gen = m->iris.vpu_gen,
    };
    const uint32_t inBytes = qcom_iris_buffer_size(&q, QcomIrisBufInput);
    const uint32_t minIn = m->encUbwc ? inBytes : (m->encStride * m->encScanline * 3u / 2u);
    m->inSize = alignUp(inBytes > minIn ? inBytes : minIn, 4096);
    m->outSize = alignUp(qcom_iris_buffer_size(&q, QcomIrisBufOutput), 4096);
}
int encSetFormat(Media *m, V4l2Format *f) {
    if (f->width < MinWidth || f->height < MinHeight || f->width > MaxWidth || f->height > MaxHeight) return Einval;
    if ((f->width & 1) || (f->height & 1)) return Einval;
    if (f->type == TypeCaptureMplane) {
        if (m->outputOn || m->inputOn) return Ebusy;
        enum qcom_iris_codec codec;
        if (f->pixelformat == FourccH264) codec = QcomIrisCodecH264;
        else if (f->pixelformat == FourccHevc) codec = QcomIrisCodecHevc;
        else return Einval;
        if (m->opened && m->codec != codec) return Ebusy;
        const uint32_t minStride = alignUp(f->width, 128);
        const uint32_t scanline = alignUp(f->height, 32);
        const bool keepStride = m->fmtInSet && m->width == f->width && m->height == f->height && m->encStride >= minStride;
        m->codec = codec;
        m->codecSet = true;
        m->width = f->width;
        m->height = f->height;
        if (!keepStride) {
            m->encTenBit = false;
            m->encUbwc = false;
            m->encStride = minStride;
            m->encScanline = scanline;
        }
        if (!m->frameRate) m->frameRate = 30;
        int r = m->opened ? 0 : openIris(m);
        if (!r && m->encTenBit && qcom_iris_encoder_set_bit_depth(&m->iris, true)) r = Einval;
        if (!r && m->encUbwc && qcom_iris_encoder_set_ubwc(&m->iris, true)) r = Einval;
        if (!r && qcom_iris_encoder_set_format(&m->iris, m->width, m->height, m->encStride, m->encScanline, m->frameRate)) r = Einval;
        if (!r && m->encQuantization && qcom_iris_encoder_set_color_range(&m->iris, m->encQuantization == QuantizationFullRange)) r = Einval;
        if (r) { closeIris(m); m->codecSet = false; return r; }
        encUpdateSizes(m);
        f->num_planes = 1;
        f->quantization = m->encQuantization;
        f->planes[0].sizeimage = m->outSize;
        f->planes[0].bytesperline = 0;
        return 0;
    }
    if (f->type == TypeOutputMplane) {
        if (m->inputOn) return Ebusy;
        const bool ubwc = (f->pixelformat == FourccQc08c || f->pixelformat == FourccQc10c);
        const bool ten = (f->pixelformat == FourccP010 || f->pixelformat == FourccQc10c);
        if (!ubwc && !ten && f->pixelformat != FourccNv12) return Einval;
        if (ten && m->opened && m->codec != QcomIrisCodecHevc) return Einval;
        uint32_t stride = 0, scanline = 0;
        if (ubwc) {
            if (!qcom_iris_ubwc_layout) return Einval;
            struct qcom_iris_ubwc_layout l;
            qcom_iris_ubwc_layout(f->width, f->height, ten, &l);
            stride = l.y_stride;
            scanline = l.y_scanline;
        } else {
            const uint32_t align = ten ? 256u : 128u;
            const uint32_t minStride = ten ? alignUp(f->width * 2u, 256u) : alignUp(f->width, 128u);
            stride = f->planes[0].bytesperline > minStride ? alignUp(f->planes[0].bytesperline, align) : minStride;
            scanline = alignUp(f->height, 32u);
        }
        const uint8_t quant = (f->quantization == QuantizationFullRange || f->quantization == QuantizationLimRange)
                              ? f->quantization : uint8_t(QuantizationDefault);
        m->width = f->width;
        m->height = f->height;
        m->encTenBit = ten;
        m->encUbwc = ubwc;
        m->encStride = stride;
        m->encScanline = scanline;
        m->encQuantization = quant;
        m->fmtInSet = true;
        if (!m->frameRate) m->frameRate = 30;
        if (m->opened) {
            if (qcom_iris_encoder_set_bit_depth(&m->iris, ten)) return Einval;
            if (qcom_iris_encoder_set_ubwc(&m->iris, ubwc)) return Einval;
            if (ten && m->codec == QcomIrisCodecHevc && !(m->iris.caps[QcomIrisCapProfileHevc].flags & QcomIrisCapClientSet))
                m->iris.caps[QcomIrisCapProfileHevc].value = QcomIrisHevcProfileMain10;
            if (qcom_iris_encoder_set_format(&m->iris, m->width, m->height, m->encStride, m->encScanline, m->iris.enc_fps_q16 ? 0u : m->frameRate))
                return Einval;
            if (quant == QuantizationDefault) {
                m->iris.color_range_set = false;
                m->iris.full_range = 0;
            } else if (qcom_iris_encoder_set_color_range(&m->iris, quant == QuantizationFullRange)) {
                return Einval;
            }
            encUpdateSizes(m);
        } else if (ubwc && qcom_iris_ubwc_layout) {
            struct qcom_iris_ubwc_layout l;
            qcom_iris_ubwc_layout(f->width, f->height, ten, &l);
            m->inSize = alignUp(l.total_size, 4096);
        } else {
            m->inSize = alignUp(stride * scanline + stride * (scanline / 2), 4096);
        }
        f->width = ubwc ? m->width : m->encStride;
        f->height = m->encScanline;
        f->num_planes = 1;
        f->quantization = m->encQuantization;
        f->planes[0].bytesperline = m->encStride;
        f->planes[0].sizeimage = m->inSize;
        return 0;
    }
    return Einval;
}
int encGetFormat(Media *m, V4l2Format *f) {
    const uint32_t type = f->type;
    memset(f, 0, sizeof *f);
    f->type = type;
    f->num_planes = 1;
    if (type == TypeOutputMplane) {
        if (!m->fmtInSet && !m->codecSet) return Einval;
        f->width = m->encUbwc ? m->width : m->encStride;
        f->height = m->encScanline;
        f->pixelformat = m->encUbwc ? (m->encTenBit ? FourccQc10c : FourccQc08c)
                                    : (m->encTenBit ? FourccP010 : FourccNv12);
        f->quantization = m->encQuantization;
        f->planes[0].bytesperline = m->encStride;
        f->planes[0].sizeimage = m->inSize;
        return 0;
    }
    if (type != TypeCaptureMplane || !m->codecSet) return Einval;
    f->width = m->width;
    f->height = m->height;
    f->pixelformat = m->codec == QcomIrisCodecH264 ? FourccH264 : FourccHevc;
    f->quantization = m->encQuantization;
    f->planes[0].sizeimage = m->outSize;
    return 0;
}
int encRequestBuffers(Media *m, uint32_t *request) {
    const bool input = request[1] == TypeOutputMplane;
    if (!input && request[1] != TypeCaptureMplane) return Einval;
    if (request[2] != MemoryUserPtr) return Einval;
    if (input ? m->inputOn : m->outputOn) return Ebusy;
    unmapQueue(m, input);
    uint32_t count = request[0];
    if (input) {
        if (count && !m->inSize) return Einval;
        if (count > MaxInputs) count = MaxInputs;
        m->inCount = count;
    } else {
        if (count && (!m->codecSet || !m->outSize)) return Einval;
        if (count > MaxCaptures) count = MaxCaptures;
        m->outCount = count;
    }
    request[0] = count;
    return 0;
}
int encQueryBuffer(Media *m, V4l2Buffer *b) {
    const bool input = b->type == TypeOutputMplane;
    if (!input && b->type != TypeCaptureMplane) return Einval;
    if (b->index >= (input ? m->inCount : m->outCount)) return Einval;
    b->memory = MemoryUserPtr;
    b->length = 1;
    b->plane.length = input ? m->inSize : m->outSize;
    return 0;
}
int encStreamOn(Media *m, uint32_t type) {
    if (!m->opened) return Einval;
    if (type == TypeOutputMplane) {
        if (m->inputOn) return 0;
        if (const int e = qcom_iris_encoder_start_input(&m->iris)) return e < 0 ? -e : Eio;
        m->inputOn = true;
        return 0;
    }
    if (type != TypeCaptureMplane) return Einval;
    if (m->outputOn) return 0;
    if (const int e = qcom_iris_encoder_start_output(&m->iris)) return e < 0 ? -e : Eio;
    m->outputOn = true;
    for (unsigned i = 0; i < m->outCount; ++i) {
        Slot &slot = m->out[i];
        CachedMap *cm = slotMap(m, false, slot);
        if (!cm || !slot.queued) continue;
        cacheSync(cm->memory, slot.length);
        if (qcom_iris_session_queue_output(&m->iris, i, cm->map.iova + (cm->map.offset & 4095), slot.length)) { slot.queued = false; return Eio; }
    }
    return 0;
}
int encoderCommand(Media *m, const uint32_t *cmd) {
    if (!m->encoder || !m->opened) return Einval;
    if (cmd[0] == EncCmdStop) {
        if (!m->inputOn || !m->outputOn) return Einval;
        if (m->draining) return 0;
        m->draining = true;
        if (qcom_iris_encoder_drain(&m->iris)) { m->draining = false; return Eio; }
        return 0;
    }
    if (cmd[0] == EncCmdStart) {
        if (qcom_iris_encoder_resume(&m->iris)) return Eio;
        for (unsigned i = 0; i < m->outCount; ++i) {
            Slot &slot = m->out[i];
            CachedMap *cm = slotMap(m, false, slot);
            if (cm && slot.queued) {
                cacheSync(cm->memory, slot.length);
                qcom_iris_session_queue_output(&m->iris, i, cm->map.iova + (cm->map.offset & 4095), slot.length);
            }
        }
        return 0;
    }
    return Einval;
}
bool encControlCap(const Media *m, uint32_t cid, enum qcom_iris_cap *cap) {
    switch (cid) {
    case CidBitrate: *cap = QcomIrisCapBitrate; return true;
    case CidBitratePeak: *cap = QcomIrisCapBitratePeak; return true;
    case CidBitrateMode: *cap = QcomIrisCapBitrateMode; return true;
    case CidFrameRcEnable: *cap = QcomIrisCapFrameRcEnable; return true;
    case CidFrameSkipMode: *cap = QcomIrisCapFrameSkipMode; return true;
    case CidGopSize: *cap = QcomIrisCapGopSize; return true;
    case CidBFrames: *cap = QcomIrisCapBFrame; return true;
    case CidHeaderMode: *cap = QcomIrisCapHeaderMode; return true;
    case CidPrependSpsPpsToIdr:
    case CidPrependSpsPpsAlias: *cap = QcomIrisCapPrependSpsPpsToIdr; return true;
    case CidH264Profile: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapProfileH264; return true;
    case CidH264Level: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapLevelH264; return true;
    case CidH264EntropyMode: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapEntropyMode; return true;
    case CidH264IFrameQp: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapIFrameQpH264; return true;
    case CidH264PFrameQp: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapPFrameQpH264; return true;
    case CidH264BFrameQp: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapBFrameQpH264; return true;
    case CidH264MinQp: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapMinFrameQpH264; return true;
    case CidH264MaxQp: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapMaxFrameQpH264; return true;
    case CidH264HierCoding: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapLayerEnable; return true;
    case CidH264HierCodingType: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapLayerTypeH264; return true;
    case CidH264HierCodingLayer: if (m->codec != QcomIrisCodecH264) return false; *cap = QcomIrisCapLayerCountH264; return true;
    case CidHevcProfile:
    case CidHevcProfileAlias: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapProfileHevc; return true;
    case CidHevcLevel: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapLevelHevc; return true;
    case CidHevcTier: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapTier; return true;
    case CidHevcIFrameQp: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapIFrameQpHevc; return true;
    case CidHevcPFrameQp: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapPFrameQpHevc; return true;
    case CidHevcBFrameQp: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapBFrameQpHevc; return true;
    case CidHevcMinQp: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapMinFrameQpHevc; return true;
    case CidHevcMaxQp: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapMaxFrameQpHevc; return true;
    case CidHevcHierCodingType: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapLayerTypeHevc; return true;
    case CidHevcHierCodingLayer: if (m->codec != QcomIrisCodecHevc) return false; *cap = QcomIrisCapLayerCountHevc; return true;
    default: return false;
    }
}
int encGetControl(Media *m, uint32_t *control) {
    if (!m->opened) return Einval;
    if (control[0] == CidMinBuffersForOutput) { control[1] = 4; return 0; }
    if (control[0] == CidMinBuffersForCapture) { control[1] = 4; return 0; }
    enum qcom_iris_cap cap;
    if (!encControlCap(m, control[0], &cap) || !m->iris.caps[cap].valid) return Einval;
    control[1] = uint32_t(m->iris.caps[cap].value);
    return 0;
}
int encSetControl(Media *m, uint32_t *control) {
    if (!m->opened) return Einval;
    if (control[0] == CidSessionPriority)
        return qcom_iris_session_set_priority && !qcom_iris_session_set_priority(&m->iris, control[1] ? 1u : 0u) ? 0 : Einval;
    if (control[0] == CidForceKeyFrame) return qcom_iris_encoder_request_sync_frame(&m->iris) ? Eio : 0;
    if (control[0] == CidEncFrameRate) {
        if (m->inputOn) return 0;
        uint32_t fps = control[1] ? control[1] : 30u;
        if (fps > 240u) fps = 240u;
        m->frameRate = fps;
        return qcom_iris_encoder_set_format(&m->iris, m->width, m->height, m->encStride, m->encScanline, fps) ? Einval : 0;
    }
    if (control[0] == CidEncFrameRateQ16) {
        if (m->inputOn || !control[1]) return m->inputOn ? 0 : Einval;
        const int r = qcom_iris_encoder_set_fps_q16(&m->iris, control[1]);
        if (!r) m->frameRate = m->iris.frame_rate;
        return r ? Einval : 0;
    }
    if (control[0] == CidEncRealTime) {
        if (m->inputOn) return 0;
        const bool rt = control[1] != 0;
        (void)qcom_iris_session_set_cap(&m->iris, QcomIrisCapStage, 2);
        (void)qcom_iris_session_set_cap(&m->iris, QcomIrisCapTimeDeltaBasedRc, 0);
        (void)qcom_iris_session_set_cap(&m->iris, QcomIrisCapQualityMode, rt ? 2 : 1);
        return 0;
    }
    if (control[0] == CidEncQuality) {
        if (m->inputOn) return 0;
        uint32_t pct = control[1] > 100u ? 100u : control[1];
        const int64_t qp = 46 - int64_t(pct * 30u / 100u);
        const enum qcom_iris_cap iCap = m->codec == QcomIrisCodecHevc ? QcomIrisCapIFrameQpHevc : QcomIrisCapIFrameQpH264;
        const enum qcom_iris_cap pCap = m->codec == QcomIrisCodecHevc ? QcomIrisCapPFrameQpHevc : QcomIrisCapPFrameQpH264;
        (void)qcom_iris_session_set_cap(&m->iris, QcomIrisCapBitrateMode, QcomIrisBitrateModeCq);
        (void)qcom_iris_session_set_cap(&m->iris, iCap, qp > 12 ? qp - 2 : qp);
        (void)qcom_iris_session_set_cap(&m->iris, pCap, qp);
        return 0;
    }
    if (control[0] == CidEncColorInfo) {
        if (m->inputOn) return 0;
        const uint32_t v = control[1];
        qcom_iris_encoder_set_color(&m->iris, (v >> 16) & 0xffu, (v >> 8) & 0xffu, v & 0xffu, ((v >> 24) & 1u) != 0);
        return 0;
    }
    enum qcom_iris_cap cap;
    if (!encControlCap(m, control[0], &cap)) return Einval;
    if ((m->inputOn || m->outputOn) && !(m->iris.caps[cap].flags & QcomIrisCapDynamic)) return Ebusy;
    if (qcom_iris_session_set_cap(&m->iris, cap, int32_t(control[1]))) return Einval;
    if ((control[0] == CidBitrateMode || control[0] == CidFrameRcEnable) && m->codecSet && !m->outputOn) encUpdateSizes(m);
    return 0;
}
int encSetParm(Media *m, uint32_t *parm) {   /* struct v4l2_streamparm: type, cap, mode, timeperframe{num, den} */
    if (!m->encoder) return Einval;
    if (parm[0] != TypeOutputMplane && parm[0] != TypeCaptureMplane) return Einval;
    const uint32_t num = parm[3], den = parm[4];
    if (!num || !den) return Einval;
    uint32_t fps = (den + num / 2) / num;
    if (!fps) fps = 1;
    if (fps > 240) fps = 240;
    m->frameRate = fps;
    if (m->opened && !m->outputOn) m->iris.frame_rate = fps;
    parm[3] = 1;
    parm[4] = fps;
    return 0;
}
int encEnumFramesizes(uint32_t *sizes) {
    if (sizes[0]) return Einval;
    if (sizes[1] != FourccH264 && sizes[1] != FourccHevc && sizes[1] != FourccNv12) return Einval;
    sizes[2] = FrmsizeStepwise;
    sizes[3] = MinWidth; sizes[4] = MaxWidth; sizes[5] = 2;
    sizes[6] = MinHeight; sizes[7] = MaxHeight; sizes[8] = 2;
    return 0;
}
#endif

/* ---- the ioctls (the lock held) ---- */
int setFormat(Media *m, V4l2Format *f) {
    if (f->type == TypeCaptureMplane) {
        if (!m->haveInfo || m->outputOn) return m->outputOn ? Ebusy : Einval;
        if (!qcom_iris_decoder_set_capture_format) return Einval;
        const bool wantUbwc = (f->pixelformat == FourccQc08c || f->pixelformat == FourccQc10c);
        const bool wantTen = (f->pixelformat == FourccP010 || f->pixelformat == FourccQc10c);
        const bool validFmt = wantUbwc || f->pixelformat == FourccNv12 || f->pixelformat == FourccP010;
        if (!validFmt || wantTen != tenBit(m)) return Einval;
        if (wantUbwc) {
            if (!qcom_iris_ubwc_layout) return Einval;
            const int sr = qcom_iris_decoder_set_capture_format(&m->iris, true, 0, 0);
            if (sr) return sr == -16 ? Ebusy : Einval;
            m->decUbwc = true;
            m->decStrideBytes = 0;
            m->decScanline = 0;
            struct qcom_iris_ubwc_layout l;
            qcom_iris_ubwc_layout(m->info.coded_width, m->info.coded_height, wantTen, &l);
            m->info.output_width = m->iris.dst_width;
            m->info.output_height = m->iris.dst_height;
            m->info.output_size = l.total_size;
            m->info.output_min_count = m->iris.output_min_count;
            f->num_planes = 1;
            f->width = m->info.output_width;
            f->height = m->info.output_height;
            f->planes[0].bytesperline = l.y_stride;
            f->planes[0].sizeimage = l.total_size;
        } else {
            const uint32_t align = wantTen ? 256u : 128u;
            const uint32_t minBpl = wantTen ? alignUp(m->info.coded_width * 2u, 256u) : alignUp(m->info.coded_width, 128u);
            uint32_t bpl = f->planes[0].bytesperline ? alignUp(f->planes[0].bytesperline, align) : minBpl;
            if (bpl < minBpl) bpl = minBpl;
            if (bpl > (wantTen ? MaxWidth * 4u : MaxWidth * 2u)) return Einval;
            const uint32_t minScan = alignUp(m->info.coded_height, 32u);
            uint32_t scan = f->height ? alignUp(f->height, 32u) : minScan;
            if (scan < minScan) scan = minScan;
            if (scan > MaxHeight * 2u) return Einval;
            const int sr = qcom_iris_decoder_set_capture_format(&m->iris, false, bpl, scan);
            if (sr) return sr == -16 ? Ebusy : Einval;
            m->decUbwc = false;
            m->decStrideBytes = bpl;
            m->decScanline = scan;
            m->info.output_width = m->iris.dst_width;
            m->info.output_height = m->iris.dst_height;
            m->info.output_size = outputBytes(m);
            m->info.output_min_count = m->iris.output_min_count;
            f->num_planes = 1;
            f->width = m->info.output_width;
            f->height = m->info.output_height;
            f->planes[0].bytesperline = bpl;
            f->planes[0].sizeimage = m->info.output_size;
        }
        if (m->info.color_info & 0x20000000u)
            f->quantization = (m->info.color_info & 0x02000000u) ? QuantizationFullRange : QuantizationLimRange;
        else
            f->quantization = QuantizationDefault;
        return 0;
    }
    if (f->type != TypeOutputMplane) return Einval;
    if (m->inputOn || m->opened) return Ebusy;
    if (f->pixelformat == FourccH264) m->codec = QcomIrisCodecH264;
    else if (f->pixelformat == FourccHevc) m->codec = QcomIrisCodecHevc;
    else if (f->pixelformat == FourccVp9) m->codec = QcomIrisCodecVp9;
    else if (f->pixelformat == FourccAv1) m->codec = QcomIrisCodecAv1;
    else return Einval;
    if (f->width < MinWidth || f->height < MinHeight || f->width > MaxWidth || f->height > MaxHeight) return Einval;
    m->codecSet = true;
    m->width = f->width;
    m->height = f->height;
    m->decUbwc = false;
    m->decStrideBytes = 0;
    m->decScanline = 0;
    int r = openIris(m);
    if (!r && qcom_iris_decoder_set_format(&m->iris, m->width, m->height)) r = Einval;
    if (r) { closeIris(m); m->codecSet = false; return r; }
    const struct qcom_iris_buffer_query q = {.encoder = false, .codec = m->codec, .src_width = m->width, .src_height = m->height,
                                             .dst_width = alignUp(m->width, 128), .dst_height = alignUp(m->height, 32),
                                             .num_vpp_pipe = m->iris.num_vpp_pipe, .vpu_gen = m->iris.vpu_gen};
    m->inSize = alignUp(qcom_iris_buffer_size(&q, QcomIrisBufInput), 4096);
    f->num_planes = 1;
    f->planes[0].sizeimage = m->inSize;
    f->planes[0].bytesperline = 0;
    return 0;
}
int getFormat(Media *m, V4l2Format *f) {
    const uint32_t type = f->type;
    memset(f, 0, sizeof *f);
    f->type = type;
    f->num_planes = 1;
    if (type == TypeOutputMplane) {
        if (!m->codecSet) return Einval;
        f->width = m->width; f->height = m->height;
        f->pixelformat = m->codec == QcomIrisCodecH264 ? FourccH264 : m->codec == QcomIrisCodecHevc ? FourccHevc :
                         m->codec == QcomIrisCodecVp9 ? FourccVp9 : FourccAv1;
        f->planes[0].sizeimage = m->inSize;
        return 0;
    }
    if (type != TypeCaptureMplane || !m->haveInfo) return Einval;
    f->width = m->info.output_width;      /* the stride: the width aligned to 128 */
    f->height = m->info.output_height;    /* the scanlines: the height aligned to 32, the chroma plane after them */
    f->pixelformat = m->decUbwc ? (tenBit(m) ? FourccQc10c : FourccQc08c)
                                : (tenBit(m) ? FourccP010 : FourccNv12);
    if (m->info.color_info & 0x20000000u)
        f->quantization = (m->info.color_info & 0x02000000u) ? QuantizationFullRange : QuantizationLimRange;
    else
        f->quantization = QuantizationDefault;
    if (m->decUbwc && qcom_iris_ubwc_layout) {
        struct qcom_iris_ubwc_layout l;
        qcom_iris_ubwc_layout(m->info.coded_width, m->info.coded_height, tenBit(m), &l);
        f->planes[0].bytesperline = l.y_stride;
        f->planes[0].sizeimage = l.total_size;
    } else {
        f->planes[0].bytesperline = m->decStrideBytes ? m->decStrideBytes
                                  : (tenBit(m) ? alignUp(m->info.output_width * 2, 256) : m->info.output_width);
        f->planes[0].sizeimage = outputBytes(m);
    }
    return 0;
}
int getSelection(Media *m, uint32_t *sel) {   /* struct v4l2_selection: type, target, flags, rect(left, top, width, height) */
    if (sel[0] != TypeCaptureMplane || !m->haveInfo) return Einval;
    if (sel[1] != SelTgtCompose && sel[1] != SelTgtComposeDefault) return Einval;
    sel[3] = m->info.crop_left;
    sel[4] = m->info.crop_top;
    sel[5] = m->info.crop_width ? m->info.crop_width : m->info.coded_width;
    sel[6] = m->info.crop_height ? m->info.crop_height : m->info.coded_height;
    return 0;
}
int requestBuffers(Media *m, uint32_t *request) {   /* struct v4l2_requestbuffers: count, type, memory, capabilities, flags */
    const bool input = request[1] == TypeOutputMplane;
    if (!input && request[1] != TypeCaptureMplane) return Einval;
    if (request[2] != MemoryUserPtr) return Einval;
    if (input ? m->inputOn : m->outputOn) return Ebusy;
    unmapQueue(m, input);
    uint32_t count = request[0];
    if (input) {
        if (count > MaxInputs) count = MaxInputs;
        m->inCount = count;
    } else {
        if (count && !m->haveInfo) return Einval;
        if (count && count < m->info.output_min_count) count = m->info.output_min_count;
        if (count > MaxCaptures) count = MaxCaptures;
        m->outCount = count;
    }
    request[0] = count;
    return 0;
}
int queryBuffer(Media *m, V4l2Buffer *b) {
    const bool input = b->type == TypeOutputMplane;
    if (!input && b->type != TypeCaptureMplane) return Einval;
    if (b->index >= (input ? m->inCount : m->outCount)) return Einval;
    b->memory = MemoryUserPtr;
    b->length = 1;
    b->plane.length = input ? m->inSize : outputBytes(m);
    return 0;
}
int streamOn(Media *m, uint32_t type) {
    if (type == TypeOutputMplane) {
        if (!m->opened) return Einval;
        if (m->inputOn) return 0;
        if (const int e = qcom_iris_decoder_start_input(&m->iris)) return e < 0 ? -e : Eio;   /* the session's reason, for the stats row */
        m->inputOn = true;
        return 0;
    }
    if (type != TypeCaptureMplane || !m->haveInfo) return Einval;
    if (m->outputOn) return 0;
    if (const int e = qcom_iris_decoder_start_output(&m->iris, m->info.output_width, m->info.output_height)) return e < 0 ? -e : Eio;
    m->outputOn = true;
    /* iris_vb2_start_streaming: the buffers queued before the port streamed go to the firmware now. */
    for (unsigned i = 0; i < m->outCount; ++i) {
        Slot &slot = m->out[i];
        CachedMap *cm = slotMap(m, false, slot);
        if (!cm || !slot.queued) continue;
        if (qcom_iris_session_queue_output(&m->iris, i, cm->map.iova + (cm->map.offset & 4095), slot.length)) { slot.queued = false; return Eio; }
    }
    return 0;
}
int streamOff(Media *m, uint32_t type) {
    const bool input = type == TypeOutputMplane;
    if (!input && type != TypeCaptureMplane) return Einval;
    bool &on = input ? m->inputOn : m->outputOn;
    if (on && m->opened && qcom_iris_session_stop(&m->iris, input)) m->failed = true;
    on = false;
    Slot *slots = input ? m->in : m->out;
    const unsigned count = input ? m->inCount : m->outCount;
    for (unsigned i = 0; i < count; ++i) slots[i].queued = false;   /* the firmware gave every buffer of the port back */
    if (!input) m->draining = false;
    /* Drop any pending DQBUF notes for this stopped queue in gRing so they cannot alias newly queued slots after DRC. */
#ifdef QCOM_IRIS_HEAP_TABLES
    if (gRing)
#endif
    for (uint32_t p = gTail; p != gHead; ++p) {
        Note &n = gRing[p % RingSize];
        if (n.session == m->id && n.kind == EvtDqbuf && n.buffer.type == type) n.session = 0;
    }
    return 0;
}
int decoderCommand(Media *m, const uint32_t *cmd) {
    if (!m->opened) return Einval;
    if (cmd[0] == DecCmdStop) {
        if (!m->inputOn || !m->outputOn) return Einval;   /* nothing decoded yet: the client ends the drain itself */
        if (m->draining) return 0;
        if (qcom_iris_decoder_drain(&m->iris)) return Eio;
        m->draining = true;
        return 0;
    }
    if (cmd[0] == DecCmdStart) {
        if (qcom_iris_decoder_resume(&m->iris)) return Eio;
        /* iris_vdec_start_cmd: the output buffers the client holds queued go back to the firmware. */
        for (unsigned i = 0; i < m->outCount; ++i) {
            Slot &slot = m->out[i];
            CachedMap *cm = slotMap(m, false, slot);
            if (cm && slot.queued) qcom_iris_session_queue_output(&m->iris, i, cm->map.iova + (cm->map.offset & 4095), slot.length);
        }
        return 0;
    }
    return Einval;
}
int getControl(Media *m, uint32_t *control) {   /* struct v4l2_control: id, value */
    if (control[0] != CidMinBuffersForCapture || !m->haveInfo) return Einval;
    control[1] = m->info.output_min_count;
    return 0;
}
/* V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE with a delay of 0: the pictures in decode order, each as soon as it is decoded
 * (before the input streams). Any other delay is the firmware's own: display order. */
int setControl(Media *m, uint32_t *control) {   /* struct v4l2_control: id, value */
    if (!m->opened) return Einval;
    if (control[0] == CidSessionPriority)
        return qcom_iris_session_set_priority && !qcom_iris_session_set_priority(&m->iris, control[1] ? 1u : 0u) ? 0 : Einval;
    if (m->inputOn ||
        (m->codec != QcomIrisCodecH264 && m->codec != QcomIrisCodecHevc &&
         m->codec != QcomIrisCodecVp9 && m->codec != QcomIrisCodecAv1)) return Einval;
    if (control[0] == CidDisplayDelayEnable) m->delayEnabled = control[1] != 0;
    else if (control[0] == CidDisplayDelay) m->delay = control[1];
    else return Einval;
    return qcom_iris_session_set_cap(&m->iris, QcomIrisCapOutputOrder, m->delayEnabled && !m->delay) ? Einval : 0;
}
int enumFramesizes(uint32_t *sizes) {   /* struct v4l2_frmsizeenum: index, pixel_format, type, stepwise (6), reserved */
    if (sizes[0]) return Einval;
    if (sizes[1] != FourccH264 && sizes[1] != FourccHevc && sizes[1] != FourccVp9 && sizes[1] != FourccAv1) return Einval;
    sizes[2] = FrmsizeStepwise;
    sizes[3] = MinWidth; sizes[4] = MaxWidth; sizes[5] = 1;
    sizes[6] = MinHeight; sizes[7] = MaxHeight; sizes[8] = 1;
    return 0;
}
}   // namespace

unsigned iris_media_devices(void) { return IrisMediaDevices; }
#ifdef QCOM_IRIS_ENABLE_ENCODER
bool iris_media_is_up(unsigned device) { return device < IrisMediaDevices && QcomIrisDeviceReady(); }
const char *iris_media_card(unsigned device) {
    return device == IrisMediaDecoder ? "iris decoder" : device == IrisMediaEncoder ? "iris encoder" : "";
}
#else
bool iris_media_is_up(unsigned device) { return device == IrisMediaDecoder && QcomIrisDeviceReady(); }
const char *iris_media_card(unsigned device) { return device == IrisMediaDecoder ? "iris decoder" : ""; }
#endif

void iris_media_set_sink(unsigned device, void (*sink)(void *, const uint8_t *, uint32_t), void *context) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (device >= IrisMediaDevices || !QcomIrisDeviceReady()) return;
#else
    if (device != IrisMediaDecoder || !QcomIrisDeviceReady()) return;
#endif
    IOLockLock(lock());
#ifdef QCOM_IRIS_HEAP_TABLES
    ensureTables();
#endif
#ifdef QCOM_IRIS_ENABLE_ENCODER
    gSink[device] = sink;
    gSinkContext[device] = context;
#else
    gSink = sink;
    gSinkContext = context;
#endif
    const bool start = !gThreadStarted;
    gThreadStarted = true;
    IOLockUnlock(lock());
    if (start) {
        thread_t thread;
#ifdef KERNEL
        const kern_return_t kr = kernel_thread_start_priority
                                 ? kernel_thread_start_priority(eventThread, nullptr, 86, &thread)
                                 : kernel_thread_start(eventThread, nullptr, &thread);
        if (kr == KERN_SUCCESS) thread_deallocate(thread);
#else
        if (kernel_thread_start(eventThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
#endif
    }
}

int iris_media_open(unsigned device, uint32_t *session) {
    if (!iris_media_is_up(device) || !session) return Enodev;
    IOLockLock(lock());
#ifdef QCOM_IRIS_HEAP_TABLES
    if (!ensureTables()) { IOLockUnlock(lock()); return Enomem; }
    Media *m = nullptr;
    for (unsigned i = 0; i < MaxSessions; ++i) if (!gTable[i].used) { m = &gTable[i]; break; }
#else
    Media *m = nullptr;
    for (Media &candidate : gTable) if (!candidate.used) { m = &candidate; break; }
#endif
    if (m) {
        memset(m, 0, sizeof *m);
        m->used = true;
#ifdef QCOM_IRIS_ENABLE_ENCODER
        m->encoder = device == IrisMediaEncoder;
        m->frameRate = 30;
#endif
        m->id = gNextId++;
        if (!gNextId) gNextId = 1;
        for (unsigned s = 0; s < MaxInputs; ++s) m->in[s].cacheIdx = -1;
        for (unsigned s = 0; s < MaxCaptures; ++s) m->out[s].cacheIdx = -1;
        *session = m->id;
        iris_media_stats[0] = iris_media_stats[0] + 1;
    }
    IOLockUnlock(lock());
    return m ? 0 : Ebusy;
}

int iris_media_close(unsigned device, uint32_t session) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (device >= IrisMediaDevices) return Enodev;
#else
    if (device != IrisMediaDecoder) return Enodev;
#endif
    IOLockLock(lock());
#ifdef QCOM_IRIS_ENABLE_ENCODER
    Media *m = findForDevice(device, session);
#else
    Media *m = find(session);
#endif
    if (m) {
        closeIris(m);
        unmapQueue(m, true);
        unmapQueue(m, false);
        m->used = false;
        iris_media_stats[1] = iris_media_stats[1] + 1;
    }
    IOLockUnlock(lock());
    return m ? 0 : Enoent;
}

int iris_media_ioctl(unsigned device, uint32_t session, uint32_t code, void *payload, uint32_t out, uint32_t in) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (device >= IrisMediaDevices || !payload) return Enodev;
#else
    if (device != IrisMediaDecoder || !payload) return Enodev;
#endif
    const uint32_t size = out > in ? out : in;
    IOLockLock(lock());
#ifdef QCOM_IRIS_ENABLE_ENCODER
    Media *m = findForDevice(device, session);
#else
    Media *m = find(session);
#endif
    int r = Enotty;
    if (!m) r = Enoent;
    else if (m->failed && code != IocStreamoff) r = Eio;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    else if (m->encoder) switch (code) {
    case IocSFmt: r = size >= sizeof(V4l2Format) ? encSetFormat(m, static_cast<V4l2Format *>(payload)) : Einval; break;
    case IocGFmt: r = size >= sizeof(V4l2Format) ? encGetFormat(m, static_cast<V4l2Format *>(payload)) : Einval; break;
    case IocReqbufs: r = size >= 20 ? encRequestBuffers(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocQuerybuf: r = size >= sizeof(V4l2Buffer) ? encQueryBuffer(m, static_cast<V4l2Buffer *>(payload)) : Einval; break;
    case IocStreamon: r = size >= 4 ? encStreamOn(m, *static_cast<uint32_t *>(payload)) : Einval; break;
    case IocStreamoff: r = size >= 4 ? streamOff(m, *static_cast<uint32_t *>(payload)) : Einval; break;
    case IocGCtrl: r = size >= 8 ? encGetControl(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSCtrl: r = size >= 8 ? encSetControl(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSParm: r = size >= 20 ? encSetParm(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocEnumFramesizes: r = size >= 44 ? encEnumFramesizes(static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSubscribeEvent: r = 0; break;
    case IocEncoderCmd: r = size >= 4 ? encoderCommand(m, static_cast<uint32_t *>(payload)) : Einval; break;
    default: break;
    }
#endif
    else switch (code) {
    case IocSFmt: r = size >= sizeof(V4l2Format) ? setFormat(m, static_cast<V4l2Format *>(payload)) : Einval; break;
    case IocGFmt: r = size >= sizeof(V4l2Format) ? getFormat(m, static_cast<V4l2Format *>(payload)) : Einval; break;
    case IocReqbufs: r = size >= 20 ? requestBuffers(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocQuerybuf: r = size >= sizeof(V4l2Buffer) ? queryBuffer(m, static_cast<V4l2Buffer *>(payload)) : Einval; break;
    case IocStreamon: r = size >= 4 ? streamOn(m, *static_cast<uint32_t *>(payload)) : Einval; break;
    case IocStreamoff: r = size >= 4 ? streamOff(m, *static_cast<uint32_t *>(payload)) : Einval; break;
    case IocGCtrl: r = size >= 8 ? getControl(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSCtrl: r = size >= 8 ? setControl(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocEnumFramesizes: r = size >= 44 ? enumFramesizes(static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSubscribeEvent: r = 0; break;   /* source changes and the end of a drain are always reported */
    case IocGSelection: r = size >= 28 ? getSelection(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocDecoderCmd: r = size >= 4 ? decoderCommand(m, static_cast<uint32_t *>(payload)) : Einval; break;
    default: break;
    }
    if (r) iris_media_stats[13] = code << 16 | uint32_t(r);
    IOLockUnlock(lock());
    return r;
}

int iris_media_qbuf(unsigned device, uint32_t session, void *v4l2_buffer, IOMemoryDescriptor *memory) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (device >= IrisMediaDevices || !v4l2_buffer || !memory) return Enodev;
#else
    if (device != IrisMediaDecoder || !v4l2_buffer || !memory) return Enodev;
#endif
    V4l2Buffer *b = static_cast<V4l2Buffer *>(v4l2_buffer);
    /* Perform potentially expensive 4K cache maintenance BEFORE taking QcomIrisDeviceLock so
     * VPU IRQ completion threads and concurrent decode/encode sessions are never stalled. */
    const uint64_t memLen = memory->getLength();
    bool preFlushed = false;
    if (b->type == TypeOutputMplane) {
        if (b->plane.bytesused && b->plane.bytesused <= memLen) {
            cacheSync(memory, b->plane.bytesused);
            preFlushed = true;
        }
    }
#ifdef QCOM_IRIS_ENABLE_ENCODER
    else if (b->type == TypeCaptureMplane && device == IrisMediaEncoder) {
        const uint64_t fl = (b->plane.length && b->plane.length <= memLen) ? b->plane.length : memLen;
        if (fl) {
            cacheSync(memory, fl);
            preFlushed = true;
        }
    }
#endif
    IOLockLock(lock());
#ifdef QCOM_IRIS_ENABLE_ENCODER
    Media *m = findForDevice(device, session);
#else
    Media *m = find(session);
#endif
    int r = 0;
    if (!m) r = Enoent;
    else if (m->failed) r = Eio;
    else {
        const bool input = b->type == TypeOutputMplane;
        const unsigned count = input ? m->inCount : b->type == TypeCaptureMplane ? m->outCount : 0;
#ifdef QCOM_IRIS_ENABLE_ENCODER
        const uint32_t need = input ? m->inSize : m->encoder ? m->outSize : m->haveInfo ? outputBytes(m) : 0;
#else
        const uint32_t need = input ? m->inSize : m->haveInfo ? outputBytes(m) : 0;
#endif
        if (b->index >= count || !need || b->plane.length < need || memLen < need) r = Einval;
        else {
            Slot &slot = (input ? m->in : m->out)[b->index];
            if (slot.queued) r = Ebusy;
            else {
                int cidx = -1;
                r = mapOrReuse(m, input, memory, need, preFlushed, &cidx);
                if (!r) {
                    slot.cacheIdx = cidx;
                    slot.user = b->plane.m;
                    slot.length = need;
                    const CachedMap &cm = (input ? m->inCache : m->outCache)[cidx];
                    const uint64_t address = cm.map.iova + (cm.map.offset & 4095);
                    if (input) {
                        if (!m->inputOn || b->plane.bytesused > need) r = Einval;
                        else {
                            if (!preFlushed) cacheSync(memory, b->plane.bytesused);
                            if (qcom_iris_session_queue_input(&m->iris, b->index, address, need, 0, b->plane.bytesused, uint64_t(b->sec), 0)) r = Eio;
                            else { slot.queued = true; iris_media_stats[9] = iris_media_stats[9] + 1; }
                        }
                    } else if (!m->outputOn || (m->iris.sub_state & QcomIrisSubOutputPause)) {
                        slot.queued = true;   /* held until the port streams or the decoder resumes */
                    } else {
#ifdef QCOM_IRIS_ENABLE_ENCODER
                        if (m->encoder && !preFlushed) cacheSync(memory, need);
#endif
                        if (qcom_iris_session_queue_output(&m->iris, b->index, address, need)) r = Eio;
                        else { slot.queued = true; iris_media_stats[10] = iris_media_stats[10] + 1; }
                    }
                }
            }
        }
    }
    IOLockUnlock(lock());
    return r;
}
