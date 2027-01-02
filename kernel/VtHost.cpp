// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// The host half of VideoToolbox's paravirtualized decoder and encoder, in the guest's own kernel: what a Mac running an Apple
// virtual machine answers, played over the board's stateful V4L2 decoder device (IrisMedia.cpp, the iris VPU). The encoder's half is described where it begins ("The encoder").
// VtParavirt.cpp is the transport (Apple's AppleVideoToolboxParavirtualizationDriver user client) and hands every message
// here. The messages and their parameters are those a loopback of VideoToolbox's own guest and host halves exchanges on macOS 27
// (VtWire.h for the format):
//   decs   the decoder list: one entry per coded format the iris media decoder offers that VideoToolbox can describe (H.264,
//          HEVC). The guest registers each as "paravirtualized:<CMClassImplementationID>" (rating 400, above its software ones).
//   +dec   a decoder instance (,cod the codec type, ,cid the ID): answered with ,err ,ver ,hin.
//   dset dcop dsup   properties: taken; the supported list (dsup) names UsingHardwareAcceleratedVideoDecoder alone, which dcop
//          answers true (esup/ecop: the encoder's, UsingHardwareAcceleratedVideoEncoder).
//   dsta   the session's format (,fds an ImageDescription with avcC or hvcC): a iris media session is opened, its OUTPUT queue set
//          up and streaming; the guest is told the pixel buffers it should allocate (Dpba, 420v of the coded size) before the
//          answer. What the device cannot decode (outside its frame sizes, not 4:2:0) is refused here, and VideoToolbox takes its
//          software decoder instead: refused later, frame by frame, it would not.
//   dfrm   a frame (,frm its ID, ,sbf the sample buffer): its NAL units, from length-prefixed to Annex B (the parameter sets
//          before the first), kept for the worker, which puts it in a free OUTPUT buffer with the frame ID as its timestamp;
//          answered at once, asynchronous (,inf 1).
//   dfin   answered by the worker once the frames given so far are handed over (at most two seconds later). In display order a
//          codec keeps frames back (it holds even a lone IDR), so the decoder is drained (V4L2_DEC_CMD_STOP, until a LAST buffer
//          or EOS) and started again (V4L2_DEC_CMD_START); in decode order every frame comes out by itself, and the references
//          stay for a player that gives a dfin after each frame (QQ's); dinv tears the V4L2 session down; -dec forgets the instance.
//   jcap jenc jdec   the JPEG session, over the camera subsystem's encoder (see "The JPEG session").
// Nothing here waits, on the guest's thread, for anything the guest must answer first: VideoToolboxParavirtualizationSupport
// holds its lock across the whole send (selector 3), so a wait there for a Dbuf reply the guest cannot send would hang both.
// The session's worker thread takes the device's events: SOURCE_CHANGE sets the CAPTURE queue up (G_FMT, REQBUFS MMAP, every
// buffer queued, STREAMON); each decoded CAPTURE buffer asks the guest for a pixel buffer (Dbuf, the host's request; the guest's
// reply carries the pixel buffer's UUID and its IOSurface), copies the NV12 into that IOSurface, hands it over (Demt) and queues
// the CAPTURE buffer again.
//
// The IOSurface arrives as an ID. An IOSurfaceRootUserClient the kernel opens for the guest process looks it up (the process's
// own refuses surfaces it already holds; an IOUserClient2022's 2022 externalMethod; selector 4, IOSurface.framework's
// IOSurfaceClientLookup: a 0xc68-byte lock result whose fields IOSurfaceClientGet* read, at the client object's offsets less
// 0x70), which maps it into that process and reports where and how its planes lie; the copy goes through that mapping. The
// client is the session's: a lookup of a surface it already holds is refused, and the guest's pool hands the same few surfaces
// out again and again, so what each lookup found is kept by surface ID (the client's reference keeps the surface, and so its
// ID, alive), and closing the client at the session's end gives every reference and mapping back. A frame to encode is the app's
// surface, handed to the codec process over XPC: IOSurfaceRoot lets a client look a surface up only when the client's task made
// it, it is global, or the client knows it already, so it goes as IOSurfaceLookupFromMachPort does, through a send right made by
// the process's own client (which knows it; found by its IOUserClientCreator) and looked up by the kernel's (selectors 0x23,
// 0x22); the right is dropped from the process's space at once.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSString.h>
#include <kern/thread.h>
#include <stdarg.h>
#include "VtWire.h"
#include "IrisMedia.h"
#ifdef QCOM_IRIS_ENABLE_ENCODER
#include "VtLowLatencyRc.h"
#endif
#include <pexpert/pexpert.h>

using namespace vtwire;

extern "C" {

extern volatile uint32_t iris_media_stats[14];   // IrisMedia.cpp
int proc_selfpid(void);
// Adreno740: returns once the submissions made so far that may write the surface whose first page this is have finished.
IOReturn native_adreno_service_wait_writers(uint64_t first_pa, uint32_t timeout_ms) __attribute__((weak_import));
// IOSurface's own, where the board binds them: the surface `id` as `task` knows it (retained), and the calls a driver makes
// before and after its device writes one. The second advances the surface's seed (IOSurfaceGetSeed) unless `options` has bit 0.
OSObject *native_legacy_surface_lookup(OSObject *root, uint32_t id, task_t task) __attribute__((weak_import));
IOReturn native_legacy_surface_device_lock(OSObject *surface, uint32_t options) __attribute__((weak_import));
IOReturn native_legacy_surface_device_unlock(OSObject *surface, uint32_t options) __attribute__((weak_import));
IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *surface) __attribute__((weak_import));
uint32_t native_legacy_surface_format(OSObject *surface) __attribute__((weak_import));
uint32_t native_legacy_surface_planes(OSObject *surface) __attribute__((weak_import));
uint64_t fuxi_surface_plane_offset(OSObject *surface, uint32_t plane) __attribute__((weak_import));
uint64_t fuxi_surface_plane_stride(OSObject *surface, uint32_t plane) __attribute__((weak_import));
uint64_t fuxi_surface_plane_width(OSObject *surface, uint32_t plane) __attribute__((weak_import));
uint64_t fuxi_surface_plane_height(OSObject *surface, uint32_t plane) __attribute__((weak_import));
// FuxiCamera: the JPEG encoder of the camera subsystem (QcomCameraDarwin.h).
int qcom_camera_jpeg_available(void) __attribute__((weak_import));
int qcom_camera_jpeg_encode(IOMemoryDescriptor *src, uint32_t width, uint32_t height, uint32_t stride, uint64_t luma, uint64_t chroma,
                            const uint16_t quant[128], IOMemoryDescriptor *dst, uint32_t *bytes) __attribute__((weak_import));
void proc_selfname(char *name, int size);
// Adreno740: kIOReturnBusy while a submission made before the first call (state zero) may still write the surface whose first page this is.
IOReturn native_adreno_service_surface_writers(uint64_t first_pa, uint32_t state[3]) __attribute__((weak_import));
ipc_space_t get_task_ipcspace(task_t task);
kern_return_t mach_port_deallocate(ipc_space_t space, mach_port_name_t name);

// For the boot log: sessions made, frames given, frames emitted, errors; the last error's stage and value.
volatile uint32_t vt_host_sessions, vt_host_frames_in, vt_host_frames_out, vt_host_errors;
volatile uint32_t vt_host_frames_dropped;   // handed over as dropped (frame thinning), no pixels
volatile uint32_t vt_host_frames_skipped;   // of those, never given to the device (a temporal layer above the kept ones)
volatile uint32_t vt_host_error_stage;
volatile int32_t vt_host_error_value;
volatile uint32_t vt_host_writer_waits[12];   // noteWriterWait
volatile uint32_t vt_host_copies[3];           // a recording's frames copied for the encoder, the time in us, the longest
volatile uint32_t vt_host_replies, vt_host_unknown, vt_host_last_unknown;
#ifdef QCOM_IRIS_ENABLE_ENCODER
// Dedicated hardware-encoder telemetry kept separate from decoder counters so hardware verification can
// cross-check UsingHardwareAcceleratedVideoEncoder against actual Iris encoder events.
volatile uint32_t vt_host_enc_sessions, vt_host_enc_frames_in, vt_host_enc_frames_out;
volatile uint32_t vt_host_enc_lowlat_frames, vt_host_enc_errors, vt_host_enc_dropped;
#endif
// The host's last diagnostic lines, a ring of 64 (the kernel's message buffer turns over too fast to keep them).
#ifdef QCOM_IRIS_HEAP_TABLES
char vt_host_trace[8][112];
#else
char vt_host_trace[64][112];
#endif
volatile uint32_t vt_host_trace_count;
}

namespace {

void trace(const char *format, ...) __attribute__((format(printf, 1, 2)));
void trace(const char *format, ...) {
    const uint32_t n = __atomic_fetch_add(&vt_host_trace_count, 1, __ATOMIC_RELAXED);
    va_list arguments;
    va_start(arguments, format);
#ifdef QCOM_IRIS_HEAP_TABLES
    vsnprintf(vt_host_trace[n % 8], sizeof vt_host_trace[0], format, arguments);
#else
    vsnprintf(vt_host_trace[n % 64], sizeof vt_host_trace[0], format, arguments);
#endif
    va_end(arguments);
}

// Every line the host writes to the kernel's message buffer is kept in the ring too: the buffer is gone at a reset, and the
// system log does not hold kernel messages of this kind.
#define IOLog(...) (trace(__VA_ARGS__), IOLog(__VA_ARGS__))

void failed(uint32_t stage, int32_t value) {
    vt_host_errors = vt_host_errors + 1;
    vt_host_error_stage = stage;
    vt_host_error_value = value;
    if (vt_host_errors < 40) IOLog("vt: stage %u failed: %d\n", stage, value);
}

// The board offers no encoder device (IrisMedia.h has the decoder alone): the encoder's half is compiled out, which keeps its code
// and strings out of the kernel's text, and an encoder session is refused as when no device answers.
#ifdef QCOM_IRIS_ENABLE_ENCODER
constexpr bool VtEncoder = true;
#else
constexpr bool VtEncoder = false;
#endif

// --- V4L2 over iris media (64-bit Linux layouts) ----------------------------------------------------------------------------
enum : uint32_t {
    IocGFmt = 4, IocSFmt = 5, IocReqbufs = 8, IocQuerybuf = 9, IocQbuf = 15, IocStreamon = 18, IocStreamoff = 19, IocGCtrl = 27,
    IocSCtrl = 28,
    IocSubscribeEvent = 90, IocDecoderCmd = 96, IocEnumFramesizes = 74,
    TypeCaptureMplane = 9, TypeOutputMplane = 10, MemoryMmap = 1, MemoryUserPtr = 2,
    EventEos = 2, EventSourceChange = 5,
    QuantizationDefault = 0, QuantizationFullRange = 1, QuantizationLimRange = 2,
    BufFlagLast = 0x00100000, BufFlagError = 0x40,
    CidMinBuffersForCapture = 0x00980927,
    CidDecDisplayDelay = 0x00990b8d, CidDecDisplayDelayEnable = 0x00990b8e,   // V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY(_ENABLE)
    DecCmdStart = 0, DecCmdStop = 1,
    MediaEvtError = 0, MediaEvtDqbuf = 1, MediaEvtEvent = 2,
};
struct V4l2Buffer {   // struct v4l2_buffer, then one struct v4l2_plane
    uint32_t index, type, bytesused, flags, field, pad0;
    int64_t sec, usec;
    uint8_t timecode[16];
    uint32_t sequence, memory;
    uint64_t m;
    uint32_t length, reserved2, request_fd, pad1;
    struct { uint32_t bytesused, length; uint64_t m; uint32_t data_offset, reserved[11]; } plane;
};
static_assert(sizeof(V4l2Buffer) == 88 + 64, "v4l2_buffer + v4l2_plane");
struct V4l2Format {   // struct v4l2_format with v4l2_pix_format_mplane
    uint32_t type, pad;
    uint32_t width, height, pixelformat, field, colorspace;
    struct { uint32_t sizeimage, bytesperline; uint16_t reserved[6]; } planes[8];
    uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7];
    uint8_t rest[200 - 192];
};
static_assert(sizeof(V4l2Format) == 208, "v4l2_format");

constexpr unsigned OutputBuffers = 4, MaxCaptureBuffers = 32, MaxInputs = 4096;
// CAPTURE buffers queued at once. the reference decoder asks for 12 (MIN_BUFFERS_FOR_CAPTURE) and is given 14, but decodes the aerials with
// 6 queued (5 with layers 0-1; none with 4). Direct, each held a 4K P010 pool surface
// (26.7 MB) of the player's: four sessions' 14 were the aerials' 1.49 GB, killed at its memory limit (11-04 on the reference device).
constexpr unsigned CaptureInFlight = 6;
// Synchronous dfrms waiting for their frame (the guest sends the next only once one is answered: one at a time per thread).
constexpr unsigned MaxSyncReplies = 8;
// Asynchronous frames given and not handed over before a dfrm's reply waits (Apple's host: at most 3 in flight).
constexpr unsigned AsyncInFlight = 3;
constexpr uint32_t AsyncDemtMs = 2000;
constexpr uint32_t IdleCloseMs = 1000;   // workerMain: the lock screen's player opens a new session every 3 s or so
constexpr uint32_t FinishMs = 2000;   // a dfin with no frame coming out for this long drops what is left (answerFinish)
// Device sessions held at once (makeRoom). The lock screen's player starts a session for every clip and lets the old ones go
// only much later; each held a 4K decoder on the host (one of the reference decoder's eight) and, copying, 14 CAPTURE buffers of 26.7 MB in
// the guest -- five of them left VideoToolbox no memory for pixel buffers, its Dbuf answers stopped, no session's frames came
// out and none went quiet enough to be closed. A new session closes the least recently fed other
// one with every frame handed over once SoftDeviceSessions are open and that one has had no frame for EvictIdleMs, or whatever
// its age once HardDeviceSessions are (makeRoom); a session closed so starts again at its next sync sample, or from the frames
// since its last (MaxReplay).
constexpr unsigned SoftDeviceSessions = 2, HardDeviceSessions = 3;
// Light 8-bit sessions (e.g. AirPlay Screen Mirroring's 4 concurrent horizontal tiles, ~3.2-6.2 Mpx combined)
// stay below the 4K aerial memory budget and can safely occupy up to 6 of IrisMedia's 8 hardware slots without
// evicting one another on every frame.
constexpr unsigned SoftLightDeviceSessions = 5, HardLightDeviceSessions = 6;
constexpr uint64_t LightSessionPixelBudget = 12ULL * 1000 * 1000;

void sessionLimits(uint64_t activePixels, bool anyTenBit, unsigned &softCap, unsigned &hardCap) {
    const bool light = !anyTenBit && activePixels <= LightSessionPixelBudget;
    softCap = light ? SoftLightDeviceSessions : SoftDeviceSessions;
    hardCap = light ? HardLightDeviceSessions : HardDeviceSessions;
}
constexpr uint32_t EvictIdleMs = 500;
// A session let go is drained first (its last frames, which the codec keeps for reordering till the stream ends, handed over with
// pixels): for at most EvictDrainMs, and only one with at most EvictFrames still to hand over. The player gives no dfin till much
// later, and these frames kept every session from counting as done: eight open, the aerials' pool surfaces 1.22 GB (11-04).
constexpr uint32_t EvictDrainMs = 500;
// A session given nothing for IdleDrainMs with frames still inside the codec is drained (workerMain): the codec keeps the last
// few back for reordering till more come, and the lock screen's player reads a clip in at once and lets the session go once it
// has what it waited for -- a frame handed over after that ended the session inside the Demt, under the decoder's lock, and its
// VTDecompressionSessionInvalidate took that lock again: os_unfair_lock_recursive_abort (11-04 on the reference device, v6). After the
// drain the device goes on (DEC_CMD_START) from the next frame, a few frames flagged ERROR (handed over dropped).
// IdleDrainMs, EvictDrainMs and MaxBacklog are for display order only (a device without the display delay control: the codec,
// a device without the control): in decode order every frame comes out as soon as decoded and a synchronous player waits for each (dfrm).
constexpr uint32_t IdleDrainMs = 200;
constexpr unsigned EvictFrames = 16;
// Frames waiting for an OUTPUT buffer (queueFrame): past MaxBacklog the session is behind (its worker waiting on the guest, the
// device slower than the stream) and sheds one more temporal layer (keptLayer), at most every ShedMs -- never a frame another
// refers to: the aerials' clips have one sync sample, their first frame, and a stretch dropped up to the next one was the rest
// of the clip black (11-04 on the reference device).
constexpr unsigned MaxBacklog = 32;
// The frames since the last sync sample kept to start a session let go again from (queueFrame): the next clip's session, opened
// ahead with its first frame, then let go for a third -- the clip's one sync sample gone with it, the clip was black (11-04).
constexpr unsigned MaxReplay = 16;
constexpr uint32_t MaxReplayBytes = 16 << 20;
constexpr uint32_t ShedMs = 500;
constexpr uint32_t DbufPauseMs = 500;
// vt-max-fps=N selects an explicit delivery limit. Sessions otherwise deliver
// decoded frames at the stream's rate. Reference pictures remain in the decoder.
constexpr unsigned FrameTimes = 256;   // frames given to the device and not yet out: OUTPUT + the codec's delay + CAPTURE   // Qualcomm's AVC decoder asks 21 output slots at 720p
constexpr uint32_t OutputBytes = 2u << 20;

// --- IOSurface, through the guest process's own IOSurfaceRootUserClient ----------------------------------------------------
struct SurfaceView {
    uint64_t base = 0, size = 0;
    uint32_t id = 0, format = 0, planes = 0;
    struct { uint64_t width, height, offset, bytesPerRow; } plane[2] = {};
};
constexpr uint32_t LockResultBytes = 0xc68;

IOService *surfaceRoot() {
    static IOService *root;
    if (!root) {
        // by class: iPadOS names the service IOCoreSurfaceRoot, macOS leaves it the class's name
        OSDictionary *matching = IOService::serviceMatching("IOSurfaceRoot");
        IOService *found = matching ? IOService::waitForMatchingService(matching, 1000000000ULL) : nullptr;
        OSSafeReleaseNULL(matching);
        if (found && !OSCompareAndSwapPtr(nullptr, found, &root)) found->release();
    }
    return root;
}

// An IOSurfaceRootUserClient of the kernel's own for the guest process `task`, as IOSurface.framework opens one (type 0): the
// process's own client already holds the surfaces it made, and answers a lookup of one with kIOReturnBadArgument (the framework
// asks the kernel only for surfaces it does not know), while a second client of the same task looks any of them up.
IOUserClient *openSurfaceClient(task_t task) {
    IOService *root = surfaceRoot();
    if (!root) return nullptr;
    IOUserClient *client = nullptr;
    const IOReturn r = root->newUserClient(task, task, 0, nullptr, &client);
    trace("surface client: %#x %s", r, client ? client->getMetaClass()->getClassName() : "none");
    if (r != kIOReturnSuccess) { OSSafeReleaseNULL(client); return nullptr; }
    return client;
}

// IOSurface.framework's selectors & traps (IOSurfaceRootUserClient, iPadOS 27 / macOS 27).
enum : uint32_t { SurfaceRelease = 1, SurfaceLookup = 4, SurfaceLookupFromPort = 0x22, SurfaceCreatePort = 0x23,
                  SurfaceTrapRelease = 4, SurfaceTrapDestroyMap = 5 };

IOReturn surfaceMethod(IOUserClient *client, uint32_t selector, const uint64_t *input, uint32_t inputCount, uint64_t *output,
                       uint32_t outputCount, void *structure, uint32_t structureSize) {
    IOExternalMethodArguments arguments = {};
    arguments.version = kIOExternalMethodArgumentsCurrentVersion;
    arguments.selector = selector;
    arguments.scalarInput = input;
    arguments.scalarInputCount = inputCount;
    arguments.scalarOutput = output;
    arguments.scalarOutputCount = outputCount;
    arguments.structureOutput = structure;
    arguments.structureOutputSize = structureSize;
    // IOSurfaceRootUserClient is an IOUserClient2022, whose legacy externalMethod panics; a client the kernel opened itself has
    // not been through is_io_service_open_extended, which tells callExternalMethod so, hence the 2022 method, directly.
    IOUserClient2022 *client2022 = OSDynamicCast(IOUserClient2022, client);
    return client2022 ? client2022->externalMethod(selector, reinterpret_cast<IOExternalMethodArgumentsOpaque *>(&arguments))
                      : client->callExternalMethod(selector, &arguments);
}

// The IOSurfaceRootUserClient the process `pid` opened itself (IOSurface.framework's), retained: the one that holds the surfaces
// the process was given by another (a frame to encode comes from the app, through XPC), which IOSurfaceRoot lets a client look
// up only when the client knows the surface already, it is global, or the client's task made it.
IOUserClient *processSurfaceClient(int pid) {
    IOService *root = surfaceRoot();
    OSIterator *clients = root ? root->getClientIterator() : nullptr;
    if (!clients) return nullptr;
    char prefix[24];
    snprintf(prefix, sizeof prefix, "pid %d,", pid);
    IOUserClient *found = nullptr;
    while (OSObject *object = clients->getNextObject()) {
        IOUserClient *client = OSDynamicCast(IOUserClient, object);
        OSString *creator = client ? OSDynamicCast(OSString, client->getProperty(kIOUserClientCreatorKey)) : nullptr;
        if (creator && !strncmp(creator->getCStringNoCopy(), prefix, strlen(prefix))) {
            found = client;
            found->retain();
            break;
        }
    }
    clients->release();
    return found;
}

#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
IOReturn surfaceTrap(IOUserClient *client, uint32_t index, uint32_t id) {
    IOService *target = nullptr;
    IOExternalTrap *trap = client ? client->getTargetAndTrapForIndex(&target, index) : nullptr;
    if (!trap || !target || !trap->func) return kIOReturnUnsupported;
    IOTrap func = trap->func;
    return (target->*func)(reinterpret_cast<void *>(uintptr_t(id)), nullptr, nullptr, nullptr, nullptr, nullptr);
}
#endif

void releaseSurface(IOUserClient *client, uint32_t id) {
    if (client && id) {
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
        // Matches macOS 27 IOSurfaceClientRelease: IOConnectTrap1(4, id) then IOConnectTrap1(5, id).
        IOReturn r = surfaceTrap(client, SurfaceTrapRelease, id);
        if (r == kIOReturnSuccess) r = surfaceTrap(client, SurfaceTrapDestroyMap, id);
#else
        const uint64_t input = id;
        const IOReturn r = surfaceMethod(client, SurfaceRelease, &input, 1, nullptr, 0, nullptr, 0);
#endif
        if (r != kIOReturnSuccess) failed(43, r);
    }
}

// The answers of a lookup by ID of a surface this client may not look up: iOS 27.0.1 gives kIOReturnBadArgument
// (0xfffffe000a34beb4), also for a surface the client already knows.
bool lookupRefused(IOReturn status) { return status == kIOReturnNotPermitted || status == kIOReturnBadArgument; }

// The device is about to write the surface, or has. Users keep copies of a surface by its seed (Metal's RGB texture of a
// 420v one), so a frame decoded into it without the second call is taken for the surface's previous one. AppleAVD brackets
// each picture so (24A446, 0xfffffe00086e4de4 and 0xfffffe00086e5c3c).
void surfaceWrite(task_t task, uint32_t id, bool done) {
    if (!native_legacy_surface_lookup || !native_legacy_surface_device_lock || !native_legacy_surface_device_unlock) return;
    IOService *root = surfaceRoot();
    OSObject *surface = root && id ? native_legacy_surface_lookup(root, id, task) : nullptr;
    if (!surface) { failed(84, int32_t(id)); return; }
    if (done) native_legacy_surface_device_unlock(surface, 0);
    else native_legacy_surface_device_lock(surface, 0);
    surface->release();
}

bool lookupSurface(IOUserClient *client, uint32_t id, SurfaceView &view, IOUserClient *holder = nullptr,
                   IOReturn *outStatus = nullptr) {
    uint8_t *result = static_cast<uint8_t *>(IOMallocZero(LockResultBytes));
    if (!result) { if (outStatus) *outStatus = kIOReturnNoMemory; return false; }
    IOReturn status;
    if (holder) {
        // A surface this process was given: a send right to it made by the client that holds it, in the process (whose thread
        // this is), and looked up through that, as IOSurfaceLookupFromMachPort does; the right is the process's to drop.
        const uint64_t create[2] = {id, 0};
        uint64_t port = 0;
        status = surfaceMethod(holder, SurfaceCreatePort, create, 2, &port, 1, nullptr, 0);
        if (status == kIOReturnSuccess) {
            status = surfaceMethod(client, SurfaceLookupFromPort, &port, 1, nullptr, 0, result, LockResultBytes);
            mach_port_deallocate(get_task_ipcspace(current_task()), mach_port_name_t(port));
        } else {
            failed(42, status);
        }
    } else {
        const uint64_t input = id;
        status = surfaceMethod(client, SurfaceLookup, &input, 1, nullptr, 0, result, LockResultBytes);
    }
    if (outStatus) *outStatus = status;
    bool good = status == kIOReturnSuccess;
    if (good) {
        auto u64 = [&](uint32_t at) { uint64_t v; memcpy(&v, result + at, 8); return v; };
        auto u32 = [&](uint32_t at) { uint32_t v; memcpy(&v, result + at, 4); return v; };
        view.base = u64(0x00);
        view.id = u32(0x18);
        view.size = u64(0x20);
        view.format = u32(0x48);
        view.planes = u32(0x58);
        for (uint32_t p = 0; p < 2 && p < view.planes; ++p) {
            const uint32_t at = 0x88 + p * 0x98;
            view.plane[p] = {u64(at), u64(at + 0x08), u64(at + 0x18), u64(at + 0x20)};
        }
        good = view.id == id && view.base && view.size && view.planes == 2;
        if (!good) {
            failed(40, int32_t(view.planes));
            releaseSurface(client, id);
        }
    } else if (holder || !lookupRefused(status)) {
        failed(41, status);
    }
    trace("lookup %u: %#x planes %u base %#llx size %#llx", id, status, view.planes, view.base, view.size);
    IOFree(result, LockResultBytes);
    return good;
}


// --- Sessions ---------------------------------------------------------------------------------------------------------------
struct Client;

// A buffer of a queue: guest memory of ours the device reads or writes in place (USERPTR), given to it by the scatter list of its
// pages at every QBUF. Not MMAP: a host buffer comes out of the media_host pool, which a virtual device shares once at boot and two 4K
// decoders (a lock screen's video and its still) outgrew; ours come from the guest's memory, as many as the codec asks.
struct Mapped {
    uint64_t length = 0;
    IOBufferMemoryDescriptor *buffer = nullptr, *sg = nullptr;   // the bytes; their {start, length} list (physically contiguous)
    uint64_t sgAddress = 0;
    uint32_t sgBytes = 0, sgCapacity = 0;   // sgCapacity: what m.sg holds (a direct slot keeps its list from surface to surface)
    bool sharedSg = false;                  // m.sg is one of gSgLists', given back, not freed
    uint8_t *bytes = nullptr;
    bool queued = false;
    // A CAPTURE buffer that is one of the guest's pool surfaces (Session::direct): its pages in the guest process, wired; the
    // pixel buffer's UUID, which the frame decoded into it is handed over (Demt) with.
    IOMemoryDescriptor *memory = nullptr;
    uint32_t surfaceId = 0;
    uint8_t uuid[16] = {};
};

struct Event {
    uint32_t kind, type, index, bytesused, flags;
    int64_t sec;
};

enum : uint8_t { SourceSteady, SourceChanges, SourceChangeStops };
struct Session {
    Session *next = nullptr;
    Client *client = nullptr;
    uint8_t uuid[16] = {};
    uint32_t codec = 0, width = 0, height = 0;
    bool encoder = false;
    uint32_t nalLength = 4;
    bool tenBit = false;   // hvcC's bitDepthLumaMinus8 above 0: the pixel buffers asked for are x420
    // Temporal layers (hvcC's numTemporalLayers; 0 unknown, 1 none). The lock screen's aerials are five: TID 0-1 are 30 of the
    // 240 frames a second, and no frame of a lower layer refers to a higher one (any sub-layer cut is a stream), so the layers
    // above the ones that make about 30 a second are never given to the device: neither decoded nor copied (Z0).
    uint8_t temporalLayers = 0;
    int64_t lastInputUs = INT64_MIN, minStepUs = INT64_MAX;   // the frame period, the least step between two inputs' times
    unsigned steps = 0;
    bool skipLogged = false;
    uint8_t *parameterSets = nullptr;
    uint32_t parameterSetsSize = 0, parameterSetsCapacity = 0;
    ~Session() {
        if (parameterSets) IOFree(parameterSets, parameterSetsCapacity);
    }
    bool parametersSent = false;

    unsigned device = ~0u;
    uint32_t v4l2 = 0;
    bool open = false, outputStreaming = false, captureStreaming = false, fast = false;
    Mapped output[OutputBuffers];
    Mapped capture[MaxCaptureBuffers];
    unsigned captureCount = 0;
    uint32_t captureWidth = 0, captureHeight = 0, captureStride = 0;
    bool captureP010 = false;   // CAPTURE is P010 (16 bits a sample, the value in the top 10), not NV12: a 10-bit stream on the reference decoder
    // P3: the CAPTURE buffers are the guest's own pool surfaces, taken ahead with Dbuf (which the guest answers from the pool,
    // whatever the frame), the device decoding into them in place: a decoded frame goes over with its buffer's UUID, no copy,
    // and the slot takes another surface; a frame thinned out keeps its surface. Unused ones go back with Dfub. Only where the
    // surface's planes lie as the device's single-plane layout has them (the luma rows the device pads to, the chroma right
    // after): Dpba asks for ExtendedPixelsBottom up to the padded height.
    bool direct = false;
    uint32_t extendBottom = 0;   // the ExtendedPixelsBottom the last Dpba asked for
    uint8_t sourceChange = 0;    // one met while CAPTURE streams: SourceChanges till its last buffer, then SourceChangeStops till the queue is off
    bool fullRange = false;      // the stream's samples are full range: 420f/xf20 asked for (the firmware tells, setUpCapture)

    IOLock *lock = nullptr;
    // Frames given (dfrm) and not yet in an OUTPUT buffer: Annex B, IOMalloc'd.
    // The frames sent and not yet given to the device. MaxInputs, not 128: the lock screen's video player sends 100-200 frames at
    // once when a session starts; refused at 128 (-12911), VideoToolbox opened another session without invalidating the first, every
    // few seconds, and each kept a 4K hardware decoder and its buffers on the host (500 MB apiece) until the host ran out of memory.
    struct Input { int64_t frame; uint8_t *bytes; uint32_t size, capacity; int64_t ptsUs; uint8_t tid; } inputs[MaxInputs];
    // The presentation times (microseconds, -1 unknown) of the frames given to the device, by frame % FrameTimes; and that of the
    // last frame handed over with pixels (INT64_MIN: none yet).
    struct FrameTime { int64_t frame = -1, ptsUs = -1; } frameTimes[FrameTimes];
    int64_t lastShownUs = INT64_MIN;
    uint32_t deliveryLimitFps = 0;
    unsigned inputHead = 0, inputTail = 0;
    // An outstanding dfin: its request, answered when pendingFrames is 0 or at finishDeadline.
    bool finishWanted = false, draining = false;
    uint64_t finishRequest = 0;
    uint64_t finishDeadline = 0;
    uint32_t pendingAtDeadline = 0;   // pendingFrames when finishDeadline was last set: fewer since, the deadline moves on
    Event events[64];
    unsigned eventHead = 0, eventTail = 0;
    bool stopping = false, workerRunning = false;
    // The device session let go while VideoToolbox's lives on (workerMain): the dsta that started it, to start it again with.
    bool idleClosed = false, finished = false;
    // A frame that needs earlier ones came after a dfin: the stream goes on past each (workerMain keeps the device session).
    bool goesOn = false;
    // evict: makeRoom (or a device error) asks the worker to let the device session go as when idle; resync: frames are
    // dropped until a sync sample, which (re)starts the device session if it was let go.
    bool evict = false, resync = false;
    uint64_t evictDrainUntil = 0;   // evicted with frames inside the codec: drained first, till then (evictNow)
    bool idleDrained = false;   // drained for having been given nothing for IdleDrainMs, since the last frame given
    // Decode order (the device's display delay 0, set at startSession): a frame out for every one given, as soon as it is
    // decoded -- what Apple's host does. Only then is a synchronous dfrm answered after its frame's Demt (syncReplies); in
    // display order the device keeps frames back till later ones come, and a player waiting on each would wait for ever.
    bool decodeOrder = false;
    // demt: its Demt's request, sent from the guest's message thread (not waited for there): the dfrm answered when the Demt is.
    // async: an asynchronous dfrm's, held while AsyncInFlight frames are out (releaseAsync), not tied to its frame.
    struct SyncReply { int64_t frame; uint64_t request, demt; bool async; } syncReplies[MaxSyncReplies];
    unsigned syncReplyCount = 0;
    // Demts of asynchronous frames sent and not yet answered by the guest (request, when sent): out still, as VideoToolbox sees
    // it (its queue behind). One unanswered for AsyncDemtMs no longer counts (an answer lost must not hold the player for ever).
    struct SentDemt { uint64_t request, at; } sentDemts[32];
    unsigned sentDemtCount = 0;
    bool dflLogged = false;
    // For the life log at its end (logEnd): frames given to the device, handed over with pixels, handed over dropped; when the
    // last went out with pixels.
    uint32_t statIn = 0, statOut = 0, statDropped = 0;
    uint64_t lastOutAt = 0;
    uint8_t shed = 0;          // temporal layers given up below keptLayer's own choice because the session fell behind
    uint64_t shedAfter = 0;    // the next shedding not before this (mach_absolute_time)
    uint64_t resumeAfter = 0;   // a start again the device refused: the next try not before this (mach_absolute_time)
    uint64_t dbufPauseUntil = 0;   // emitFrame: no Dbuf before this, after one went unanswered
    uint8_t *startMessage = nullptr;
    uint32_t startSize = 0;
    // The frames given to the device since the last sync sample (Annex B, no parameter sets), while MaxReplay and MaxReplayBytes
    // hold them all (replayable): a session let go with these behind it starts again from them, at any frame (queueFrame).
    struct Saved { int64_t frame; uint8_t *bytes; uint32_t size; int64_t ptsUs; uint8_t tid; } replay[MaxReplay];
    unsigned replayCount = 0;
    uint32_t replaySize = 0;
    bool replayable = false;
    uint64_t lastInputAt = 0;   // mach_absolute_time of the last dfrm queued
    thread_t worker = nullptr;
    uint32_t pendingFrames = 0;
    // The frames given and not yet handed over, by ID: at dfin's deadline each gets a Demt with an error, or VideoToolbox would
    // wait for it forever.
    int64_t outstanding[MaxInputs];
    unsigned outstandingCount = 0;

    // The session's IOSurfaceRootUserClient (opened at its first pixel buffer) and the surfaces it looked up, by ID.
    IOUserClient *surfaces = nullptr;
    IOUserClient *holder = nullptr;   // the process's own client (an encoder's frames are the app's)
    IOLock *surfaceLock = nullptr;
    struct { uint32_t id; SurfaceView view; } known[48];
    unsigned knownCount = 0;

    // An encoder's frames (efrm), in the order given: the frame ID, its pixel buffer's UUID, its times, its IOSurface; fed once
    // copied into an OUTPUT buffer, forgotten once handed over (Eemt).
#ifdef QCOM_IRIS_ENABLE_ENCODER
    static constexpr unsigned FrameRing = 256;   // the tiles of a picture (epti ... ecti): 192 of 512x512 at 8064x6048
#else
    static constexpr unsigned FrameRing = 64;
#endif
    struct Frame {
        int64_t frame;
        uint8_t uuid[16];
        uint8_t pts[24], duration[24];   // CMTime, as the 'para' carried it (big endian)
        SurfaceView view;
        bool fed;
#ifdef QCOM_IRIS_ENABLE_ENCODER
        bool forceKey;
        bool releaseAfterFeed;
        int64_t stamp;   // the presentation time in nanoseconds, as the device's rate control reads it; each above the last
        uint32_t x, y, w, h;   // a tile's part of the surface (etil); w 0: a frame, the whole surface
        // Its GPU writers (writersLeft): none are left; one was seen; since when; the surface's first page and the GPU driver's state.
        bool ready, waited;
        uint32_t waitUs;
        uint64_t waitSince, firstPage;
        uint32_t writers[3];
        bool lowlat, hasDpb;
#endif
    } frames[FrameRing];
    unsigned frameHead = 0, frameTail = 0;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    struct RcSlot {
        qcomiris_vt_ll::FrameHfiPlan hfiPlan;
        qcomiris_vt_ll::DpbReport dpbReport;
    };
    RcSlot *rcSlots = nullptr;   // heap-allocated on demand only for !tiles && clientRateControl()
    uint32_t encLastUseLtrMask = 0;
    bool encRcLocked = false;    // latched on first accepted efrm or startEncoderQueues() snapshot
    bool tileSession() const { return tiles; }
#else
    bool tileSession() const { return false; }
#endif
    // The stream's parameter sets (Annex B NAL units, without start codes) and whether the guest has the description made of them.
    uint8_t sps[256] = {}, pps[256] = {}, vps[256] = {};
    uint32_t spsSize = 0, ppsSize = 0, vpsSize = 0;
    bool describedToGuest = false;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    uint32_t encStride = 0, encScanline = 0;
    uint32_t encFinishType = cc("ecfr");
    int64_t encLastStamp = -1;
    bool encTenBit = false;   // the raw input is P010 and the stream HEVC Main 10: by the first frame's pixel format
    int32_t encFullRange = -1;
    // The properties the client set (EncoderProperties, a bit and a value with 16 fraction bits each) and its profile and level.
    static constexpr unsigned EncoderPropertyMax = 64;
    uint64_t encSet = 0;
    int64_t encValue[EncoderPropertyMax] = {};
    int32_t encProfile = 0, encLevel = -1;
    char encProfileName[40] = "";
    bool encFailed = false;   // the device refused to start or failed: no frame of the session will be coded
    bool tiles = false;       // a tile session (ests): each frame a tile of a picture, coded on its own
    bool tileLost = false;    // a tile given since the last ecti was not coded, which ecti's answer tells
    uint32_t readySurface = 0;   // the picture's surface, which no GPU work writes any more (writersLeft); epti clears it
    bool writersPending = false;   // the next frame waits for its GPU writers: the worker asks again soon
    qcomiris_vt_ll::SessionRcConfig encRcCfg;
    qcomiris_vt_ll::LowLatencyRefTracker encRefTracker;
#endif

    // The host's own requests to the guest (Dbuf, Demt) and the guest's replies to them.
    uint64_t nextHostRequest = 100;
    uint64_t awaitedRequest = 0;
    bool replied = false;
    int32_t replyError = 0;
    bool replyHasUuid = false;
    uint8_t replyUuid[16] = {};
    bool replyHasSurface = false;
    SurfaceView replySurface;
};

struct Client {
    void *transport;
    bool (*send)(void *transport, const uint8_t *bytes, uint32_t size);
    task_t task;
    int pid;
    IOLock *lock;
    // The sessions list, against the guest's replies (vt_host_message), which come on another guest thread than its
    // requests and take no `lock` (a dinv holds that while its worker waits): a -dec freed the session a reply had found.
    IOLock *listLock;
    Session *sessions;
};

// Every session the device's events may name, by V4L2 session ID.
IOLock *gTableLock;
Session *gTable[32];

void registerSession(Session *s) {
    IOLockLock(gTableLock);
    for (Session *&slot : gTable) if (!slot) { slot = s; break; }
    IOLockUnlock(gTableLock);
}
void unregisterSession(Session *s) {
    IOLockLock(gTableLock);
    for (Session *&slot : gTable) if (slot == s) slot = nullptr;
    IOLockUnlock(gTableLock);
}

// The device's events (with its lock held): copied into their session's ring.
void mediaSink(void *context, const uint8_t *event, uint32_t size) {
    const unsigned device = unsigned(uintptr_t(context));
    if (size < 8) return;
    uint32_t kind, session;
    memcpy(&kind, event, 4);
    memcpy(&session, event + 4, 4);
    Event e = {kind, 0, 0, 0, 0, 0};
    if (kind == MediaEvtDqbuf && size >= 8 + sizeof(V4l2Buffer)) {
        V4l2Buffer b;
        memcpy(&b, event + 8, 88);
        memcpy(&b.plane, event + 8 + 88, sizeof b.plane);
        e.type = b.type; e.index = b.index; e.bytesused = b.plane.bytesused; e.flags = b.flags; e.sec = b.sec;
    } else if (kind == MediaEvtEvent && size >= 12) {
        memcpy(&e.type, event + 8, 4);
    }
    IOLockLock(gTableLock);
    for (Session *s : gTable) {
        if (!s || !s->open || s->device != device || s->v4l2 != session) continue;
        IOLockLock(s->lock);
        if (s->eventHead - s->eventTail < 64) s->events[s->eventHead++ % 64] = e;
        IOLockUnlock(s->lock);
        IOLockWakeup(s->lock, &s->events, false);
    }
    IOLockUnlock(gTableLock);
}

unsigned decoderDevice() {
    static unsigned device = ~0u;
    if (device != ~0u) return device;
    for (unsigned d = 0; d < iris_media_devices(); ++d) {
        if (!iris_media_is_up(d) || !strnstr(iris_media_card(d), "decoder", 33)) continue;
        iris_media_set_sink(d, mediaSink, reinterpret_cast<void *>(uintptr_t(d)));
        device = d;
        break;
    }
    return device;
}

unsigned encoderDevice() {
    static unsigned device = ~0u;
    if (device != ~0u) return device;
    for (unsigned d = 0; d < iris_media_devices(); ++d) {
        if (!iris_media_is_up(d) || !strnstr(iris_media_card(d), "encoder", 33)) continue;
        iris_media_set_sink(d, mediaSink, reinterpret_cast<void *>(uintptr_t(d)));
        device = d;
        break;
    }
    return device;
}

int ioctl(Session *s, uint32_t code, void *payload, uint32_t out, uint32_t in) {
    return iris_media_ioctl(s->device, s->v4l2, code, payload, out, in);
}

struct SgEntry { uint64_t start; uint32_t length, padding; };   // one run of a buffer's pages

// The lists of direct slots: physically contiguous (the device reads each from one descriptor), about 100 KB for a 4K P010
// frame whose pages are all apart, and a guest that has been up a while has no such run free; made once and kept for every
// session after (MaxSgLists of them, any session's slots).
constexpr unsigned MaxSgLists = 64;
constexpr uint32_t SgListBytes = 128u << 10;   // 8192 entries: 32 MiB of pages
IOLock *gSgLock;
IOBufferMemoryDescriptor *gSgLists[MaxSgLists];
bool gSgBusy[MaxSgLists];

IOBufferMemoryDescriptor *takeSgList() {
    IOLockLock(gSgLock);
    IOBufferMemoryDescriptor *list = nullptr;
    for (unsigned i = 0; i < MaxSgLists && !list; ++i) {
        if (gSgBusy[i]) continue;
        if (!gSgLists[i])
            gSgLists[i] = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, IOOptionBits(kIODirectionOut) |
                                                                           IOOptionBits(kIOMemoryPhysicallyContiguous), SgListBytes,
                                                                           0x0000fffffffff000ULL);
        if (gSgLists[i]) { gSgBusy[i] = true; list = gSgLists[i]; }
        else break;
    }
    IOLockUnlock(gSgLock);
    return list;
}

void giveSgList(IOBufferMemoryDescriptor *list) {
    IOLockLock(gSgLock);
    for (unsigned i = 0; i < MaxSgLists; ++i) if (gSgLists[i] == list) gSgBusy[i] = false;
    IOLockUnlock(gSgLock);
}

void unmapBuffer(Session *s, Mapped &m) {
    if (m.buffer) { m.buffer->complete(); m.buffer->release(); }
    if (m.memory) { m.memory->complete(); m.memory->release(); }
    if (m.sharedSg && m.sg) { giveSgList(m.sg); m.sg = nullptr; }
    OSSafeReleaseNULL(m.sg);
    __atomic_store_n(&m.surfaceId, 0u, __ATOMIC_RELEASE);
    m = Mapped();
}

// Buffer `index` of the queue (after REQBUFS with USERPTR): as long as the device says (QUERYBUF's plane length, the queue's
// sizeimage, which a USERPTR buffer must give exactly), wired, and the list of its pages, adjacent ones merged.
// Pageable kernel memory that prepare() wires: the wiring waits for the pageout daemon to reclaim and compress pages where few are
// free. A wired allocation (inTaskWithOptions without kIOMemoryPageable) does not: at the lock screen, with 20-50 MB free, every
// 4K buffer (13 MB capture, 6.6 MB bitstream) came back null, and VideoToolbox fell back to software decoding.
bool scatter(Mapped &m, IOMemoryDescriptor *memory);
bool mapBuffer(Session *s, uint32_t type, uint32_t index, Mapped &m) {
    V4l2Buffer b = {};
    b.index = index; b.type = type; b.memory = MemoryUserPtr; b.length = 1;
    int r = ioctl(s, IocQuerybuf, &b, sizeof b, sizeof b);
    if (r || !b.plane.length) { failed(10, r ? r : -1); return false; }
    m.length = b.plane.length;
    m.buffer = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPageable),
                                                           m.length, 16384);
    if (!m.buffer || m.buffer->prepare() != kIOReturnSuccess) { OSSafeReleaseNULL(m.buffer); failed(11, int32_t(m.length)); return false; }
    m.bytes = static_cast<uint8_t *>(m.buffer->getBytesNoCopy());
    if (!scatter(m, m.buffer)) { unmapBuffer(s, m); return false; }
    return true;
}

// The list of the pages of `memory` (prepared), adjacent ones merged, for the device: m.sg, m.sgAddress, m.sgBytes.
bool scatter(Mapped &m, IOMemoryDescriptor *memory) {
    // The device maps a queued buffer from its memory descriptor (iris_media_qbuf): no list of pages is made here.
    return memory != nullptr && m.length != 0;
}

// QBUF of a buffer of ours: the v4l2_buffer names it by its kernel address (the device only echoes it) and its pages follow.
int queueBuffer(Session *s, V4l2Buffer &b, const Mapped &m) {
    b.memory = MemoryUserPtr;
    b.length = 1;
    b.plane.m = uint64_t(uintptr_t(m.bytes));
    b.plane.length = uint32_t(m.length);
    return iris_media_qbuf(s->device, s->v4l2, &b, m.buffer ? static_cast<IOMemoryDescriptor *>(m.buffer) : m.memory);
}

// The parameter sets of an avcC or hvcC, as Annex B, and the NAL length size.
bool parameterSets(Session *s, const ImageDescription &d) {
    s->tenBit = false;
    s->temporalLayers = 0;
    Atom ext;
    const uint8_t start[4] = {0, 0, 0, 1};
    s->parameterSetsSize = 0;
    auto add = [&](const uint8_t *nal, uint32_t n) {
        if (s->parameterSetsSize > OutputBytes - 4 || n > OutputBytes - 4 - s->parameterSetsSize) return false;
        const uint32_t required = s->parameterSetsSize + 4 + n;
        if (required > s->parameterSetsCapacity) {
            uint32_t capacity = s->parameterSetsCapacity ? s->parameterSetsCapacity : 512;
            while (capacity < required) capacity = capacity > OutputBytes / 2 ? OutputBytes : capacity * 2;
            uint8_t *bytes = static_cast<uint8_t *>(IOMalloc(capacity));
            if (!bytes) return false;
            if (s->parameterSetsSize) memcpy(bytes, s->parameterSets, s->parameterSetsSize);
            if (s->parameterSets) IOFree(s->parameterSets, s->parameterSetsCapacity);
            s->parameterSets = bytes;
            s->parameterSetsCapacity = capacity;
        }
        memcpy(s->parameterSets + s->parameterSetsSize, start, 4);
        memcpy(s->parameterSets + s->parameterSetsSize + 4, nal, n);
        s->parameterSetsSize += 4 + n;
        return true;
    };
    if (find(d.extensions, d.extensionsSize, cc("avcC"), ext)) {
        const uint8_t *p = ext.body, *end = ext.body + ext.size;
        if (ext.size < 7) return false;
        s->nalLength = (p[4] & 3) + 1;
        unsigned count = p[5] & 0x1f;
        p += 6;
        for (int set = 0; set < 2; ++set) {
            for (unsigned i = 0; i < count; ++i) {
                if (end - p < 2) return false;
                const uint32_t n = be16(p);
                if (uint32_t(end - p) < 2 + n || !add(p + 2, n)) return false;
                p += 2 + n;
            }
            if (set == 0) { if (p >= end) return false; count = *p++; }
        }
        return true;
    }
    if (find(d.extensions, d.extensionsSize, cc("hvcC"), ext)) {
        const uint8_t *p = ext.body, *end = ext.body + ext.size;
        if (ext.size < 23) return false;
        s->nalLength = (p[21] & 3) + 1;
        s->tenBit = (p[17] & 7) != 0;
        s->temporalLayers = (p[21] >> 3) & 7;
        const unsigned arrays = p[22];
        p += 23;
        for (unsigned a = 0; a < arrays; ++a) {
            if (end - p < 3) return false;
            const unsigned count = be16(p + 1);
            p += 3;
            for (unsigned i = 0; i < count; ++i) {
                if (end - p < 2) return false;
                const uint32_t n = be16(p);
                if (uint32_t(end - p) < 2 + n || !add(p + 2, n)) return false;
                p += 2 + n;
            }
        }
        return true;
    }
    if (find(d.extensions, d.extensionsSize, cc("vpcC"), ext)) {
        if (ext.size < 12 || ext.body[0] != 1) return false;
        s->nalLength = 0;   // raw VP9 frame or superframe passthrough (no Annex-B start codes)
        s->parameterSetsSize = 0;
        s->tenBit = ((ext.body[6] >> 4) & 0x0f) == 10;
        return true;
    }
    if (find(d.extensions, d.extensionsSize, cc("av1C"), ext)) {
        if (ext.size < 4 || (ext.body[0] & 0x80) == 0) return false;
        s->nalLength = 0;   // raw AV1 OBU passthrough (no Annex-B start codes)
        s->tenBit = ((ext.body[2] >> 6) & 1) != 0;
        const uint32_t obuLen = ext.size - 4;
        if (obuLen) {
            if (obuLen > OutputBytes) return false;
            if (obuLen > s->parameterSetsCapacity) {
                uint8_t *bytes = static_cast<uint8_t *>(IOMalloc(obuLen));
                if (!bytes) return false;
                if (s->parameterSets) IOFree(s->parameterSets, s->parameterSetsCapacity);
                s->parameterSets = bytes;
                s->parameterSetsCapacity = obuLen;
            }
            memcpy(s->parameterSets, ext.body + 4, obuLen);
            s->parameterSetsSize = obuLen;
        }
        return true;
    }
    return false;
}

// --- Messages to the guest -----------------------------------------------------------------------------------------------
bool sendToGuest(Client *c, const Writer &w, const uint8_t *buffer) {
    if (!w.ok()) { failed(20, int32_t(w.size())); return false; }
    vt_host_replies = vt_host_replies + 1;
    return c->send(c->transport, buffer, w.size());
}

void replyStatus(Client *c, const Header &h, int32_t error) {
    uint8_t buffer[128];
    Writer w(buffer, sizeof buffer);
    w.header(h.type, FlagReply, h.uuid, h.request);
    w.s32(cc(",err"), error);
    sendToGuest(c, w, buffer);
}

// A request of the host's (Dbuf, Demt) and the guest's reply to it (up to two seconds).
bool hostRequest(Session *s, Writer &w, const uint8_t *buffer, uint64_t request) {
    IOLockLock(s->lock);
    s->awaitedRequest = request;
    s->replied = false;
    s->replyHasUuid = false;
    s->replyHasSurface = false;
    IOLockUnlock(s->lock);
    if (!sendToGuest(s->client, w, buffer)) return false;
    IOLockLock(s->lock);
    AbsoluteTime deadline;
    clock_interval_to_deadline(2000, kMillisecondScale, &deadline);
    while (!s->replied && !s->stopping && !s->evict)
        if (IOLockSleepDeadline(s->lock, &s->replied, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) break;
    const bool replied = s->replied;
    s->awaitedRequest = 0;
    IOLockUnlock(s->lock);
    if (!replied) failed(30, int32_t(request));
    return replied;
}

// --- P3: the guest's pool surfaces as CAPTURE buffers --------------------------------------------------------------------
void pixelBufferAttributes(Session *s);

// vt-direct=0: never (the pixel buffers as before P3 too, copied into); =2: P3's pixel buffers, copied into.
int directMode() {
    static int mode = -1;
    if (mode < 0) {
        int value = 1;
        PE_parse_boot_argn("vt-direct", &value, sizeof value);
        mode = value;
    }
    return mode;
}
bool directAllowed() { return directMode() == 1; }
bool directLayout() { return directMode() != 0; }

// Whether a pool surface lies as the device's CAPTURE layout does: one plane of `length` bytes from the luma's first byte, the
// chroma at captureStride rows times captureHeight after it, both planes captureStride a row, page aligned.
bool surfaceFits(const Session *s, const SurfaceView &v, uint64_t length) {
    const bool format = s->captureP010 ? v.format == cc("x420") || v.format == cc("xf20")
                                       : v.format == 875704438 || v.format == 875704422;   // 420v, 420f
    return format && v.planes == 2 && v.plane[0].bytesPerRow == s->captureStride && v.plane[1].bytesPerRow == s->captureStride &&
           v.plane[1].offset == v.plane[0].offset + uint64_t(s->captureStride) * s->captureHeight &&
           v.plane[0].offset + length <= v.size && !((v.base + v.plane[0].offset) & 4095) && !(length & 4095);
}

// Dfub: the guest's pending pixel buffers `uuids` (taken with Dbuf, never handed over) back to its pool.
void forgetSurfaces(Session *s, const uint8_t (*uuids)[16], unsigned count) {
    if (!count) return;
    uint8_t message[64 + 16 * MaxCaptureBuffers];
    Writer w(message, sizeof message);
    w.header(cc("Dfub"), FlagHostRequest, s->uuid, __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED));
    w.uuids(cc(",uu+"), uuids[0], count);
    sendToGuest(s->client, w, message);
}

// A pool surface for CAPTURE slot `index` (its length already the device's): Dbuf, the layout checked, its pages wired and
// listed. False, the surface given back, when it does not fit or anything fails.
bool takeSurface(Session *s, unsigned index) {
    Mapped &m = s->capture[index];
    uint8_t message[128];
    const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
    Writer w(message, sizeof message);
    w.header(cc("Dbuf"), FlagHostRequest, s->uuid, request);
    w.s64(cc(",frm"), 0);   // the guest answers from the pool whatever the frame (VTDecoderSessionCreatePixelBufferWithOptions)
    const bool replied = hostRequest(s, w, message, request);
    if (!replied || s->replyError || !s->replyHasSurface) {
        if (replied && !s->replyError && s->replyHasUuid) forgetSurfaces(s, &s->replyUuid, 1);
        failed(80, s->replyError);
        return false;
    }
    const SurfaceView view = s->replySurface;
    uint8_t uuid[16];
    memcpy(uuid, s->replyUuid, 16);
    if (!surfaceFits(s, view, m.length)) {
        static uint32_t told;
        if (told++ < 4)
            IOLog("vt %u surf %c%c%c%c %u %llu/%llu %llu/%llu %llu %#llx !fit %ux%u %u %llu\n", s->v4l2, char(view.format >> 24), char(view.format >> 16),
                  char(view.format >> 8), char(view.format), view.planes, view.plane[0].offset, view.plane[1].offset,
                  view.plane[0].bytesPerRow, view.plane[1].bytesPerRow, view.size, view.base, s->captureWidth, s->captureHeight,
                  s->captureStride, m.length);
        forgetSurfaces(s, &uuid, 1);
        return false;
    }
    IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(view.base + view.plane[0].offset, m.length,
                                                                       kIODirectionInOut, s->client->task);
    __atomic_store_n(&m.surfaceId, view.id, __ATOMIC_RELEASE);
    if (!memory || memory->prepare() != kIOReturnSuccess) {
        __atomic_store_n(&m.surfaceId, 0u, __ATOMIC_RELEASE);
        OSSafeReleaseNULL(memory);
        failed(81, 0);
        forgetSurfaces(s, &uuid, 1);
        return false;
    }
    m.memory = memory;
    if (!scatter(m, memory)) {
        m.memory = nullptr;
        memory->complete();
        memory->release();
        __atomic_store_n(&m.surfaceId, 0u, __ATOMIC_RELEASE);
        forgetSurfaces(s, &uuid, 1);
        return false;
    }
    // The device writes the pages by DMA, past the guest's caches: whatever lines of them the guest holds dirty (the pool's own
    // clearing, an earlier frame's reader) go to memory now, before the device's frame would be overwritten by their eviction.
    surfaceWrite(s->client->task, view.id, false);
    memory->performOperation(kIOMemoryIncoherentIOFlush, 0, m.length);
    m.bytes = reinterpret_cast<uint8_t *>(uintptr_t(view.base + view.plane[0].offset));   // echoed by the device, never read here
    memcpy(m.uuid, uuid, 16);
    return true;
}

// Slot `index` without its surface (handed over, or going back): unwired; its list's memory and the device's length kept, a
// physically contiguous allocation per frame being what a fragmented guest fails first.
void dropSurface(Mapped &m) {
    if (m.memory) { m.memory->complete(); m.memory->release(); m.memory = nullptr; }
    __atomic_store_n(&m.surfaceId, 0u, __ATOMIC_RELEASE);
    m.bytes = nullptr;
}

// Every surface the slots still hold, back to the guest's pool (the session's end).
void giveSurfacesBack(Session *s) {
    uint8_t uuids[MaxCaptureBuffers][16];
    unsigned count = 0;
    for (unsigned i = 0; i < s->captureCount; ++i)
        if (s->capture[i].memory) memcpy(uuids[count++], s->capture[i].uuid, 16);
    forgetSurfaces(s, uuids, count);
}

// The CAPTURE slots in direct mode: each with a pool surface, queued. Slot 0 decides: a surface that does not fit (or none)
// leaves the session copying into buffers of its own.
bool setUpDirect(Session *s) {
    // The device's P010 into a 10-bit stream's x420 surfaces, its NV12 into an 8-bit stream's 420v ones.
    if (s->captureP010 != s->tenBit || !directAllowed()) return false;
    const uint32_t extend = s->captureHeight > s->height ? s->captureHeight - s->height : 0;
    if (extend != s->extendBottom) {
        IOLog("vt %u pixel buffers again: bottom %u, not %u\n", s->v4l2, extend, s->extendBottom);
        s->extendBottom = extend;
        pixelBufferAttributes(s);
    }
    for (unsigned i = 0; i < s->captureCount; ++i) {
        V4l2Buffer b = {};
        b.index = i; b.type = TypeCaptureMplane; b.memory = MemoryUserPtr; b.length = 1;
        const int r = ioctl(s, IocQuerybuf, &b, sizeof b, sizeof b);
        if (r || !b.plane.length) { failed(10, r ? r : -1); return false; }
        Mapped &m = s->capture[i];
        m.length = b.plane.length;
        // A list for any surface of this length (every page apart), kept across sessions.
        if (!m.sg && m.length / 4096 + 2 <= SgListBytes / sizeof(SgEntry)) {
            m.sg = takeSgList();
            m.sharedSg = m.sg != nullptr;
            m.sgCapacity = m.sg ? SgListBytes : 0;
            if (!m.sg) failed(83, int32_t(i));
        }
        if (!takeSurface(s, i)) {
            if (i == 0) return false;
            giveSurfacesBack(s);
            for (unsigned j = 0; j < i; ++j) dropSurface(s->capture[j]);
            return false;
        }
    }
    s->direct = true;
    IOLog("vt %u direct, %u surfaces\n", s->v4l2, s->captureCount);
    return true;
}

// --- The worker: the device's events ---------------------------------------------------------------------------------------
bool setUpCapture(Session *s) {
    V4l2Format f = {};
    f.type = TypeCaptureMplane;
    int r = ioctl(s, IocGFmt, &f, sizeof f, sizeof f);
    if (r) { failed(50, r); return false; }
    s->captureWidth = f.width;
    s->captureHeight = f.height;
    s->captureStride = f.planes[0].bytesperline ? f.planes[0].bytesperline : f.width;
    s->captureP010 = f.pixelformat == cc("010P");   // V4L2_PIX_FMT_P010
    const bool fullRange = f.quantization == QuantizationFullRange;
    if (fullRange != s->fullRange) {
        s->fullRange = fullRange;
        pixelBufferAttributes(s);
    }
    uint32_t control[2] = {CidMinBuffersForCapture, 0};
    unsigned count = ioctl(s, IocGCtrl, control, sizeof control, sizeof control) ? 8 : control[1] + 2;
    if (count > MaxCaptureBuffers) count = MaxCaptureBuffers;
    uint32_t request[5] = {count, TypeCaptureMplane, MemoryUserPtr, 0, 0};
    r = ioctl(s, IocReqbufs, request, sizeof request, sizeof request);
    if (r || !request[0]) { failed(51, r); return false; }
    // Only CaptureInFlight of them used: the rest never queued, never given memory.
    s->captureCount = request[0] < CaptureInFlight ? request[0] : CaptureInFlight;
    const bool direct = setUpDirect(s);
    for (unsigned i = 0; i < s->captureCount; ++i) {
        if (!direct && !mapBuffer(s, TypeCaptureMplane, i, s->capture[i])) return false;
        V4l2Buffer b = {};
        b.index = i; b.type = TypeCaptureMplane;
        r = queueBuffer(s, b, s->capture[i]);
        if (r) { failed(52, r); return false; }
        s->capture[i].queued = true;
    }
    uint32_t type = TypeCaptureMplane;
    r = ioctl(s, IocStreamon, &type, 4, 0);
    if (r) { failed(53, r); return false; }
    s->captureStreaming = true;
    IOLog("vt: capture %ux%u stride %u, %u buffers%s\n", s->captureWidth, s->captureHeight, s->captureStride, s->captureCount,
          s->captureP010 ? ", P010" : "");
    return true;
}

void copyFrame(Session *s, const Mapped &from, const SurfaceView &to) {
    // Wired and mapped for this frame only: the pool frees a surface it no longer needs, and one the kernel still wired (kept
    // from frame to frame) took the player down when it did.
    IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(to.base, to.size, kIODirectionInOut, s->client->task);
    if (!memory || memory->prepare() != kIOReturnSuccess) { OSSafeReleaseNULL(memory); failed(60, 0); return; }
    IOMemoryMap *map = memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere);
    uint8_t *surface = map ? reinterpret_cast<uint8_t *>(map->getVirtualAddress()) : nullptr;
    if (!surface) failed(61, 0);
    if (surface) {
        const uint32_t width = s->captureWidth < to.plane[0].width ? s->captureWidth : uint32_t(to.plane[0].width);
        const uint32_t height = s->captureHeight < to.plane[0].height ? s->captureHeight : uint32_t(to.plane[0].height);
        const uint8_t *luma = from.bytes, *chroma = from.bytes + uint64_t(s->captureStride) * s->captureHeight;
        // A 10-bit stream's player asks for x420/xf20 pixel buffers (16 bits a sample, the value in the top 10): the 8 bits the
        // device gives widened, not copied as they are -- 8-bit samples in the low byte of each word read as black.
        const bool wide = to.format == cc("x420") || to.format == cc("xf20");
        // P010 from the device is x420's layout already, row for row; into a 420v buffer its top bytes.
        const bool p010 = s->captureP010;
        auto row = [&](uint8_t *out, const uint8_t *in, uint32_t samples, uint64_t room) {
            if (p010 && wide) { memcpy(out, in, uint64_t(samples) * 2 < room ? samples * 2 : uint32_t(room)); return; }
            if (p010) {
                const uint16_t *words = reinterpret_cast<const uint16_t *>(in);
                const uint32_t n = samples < room ? samples : uint32_t(room);
                for (uint32_t x = 0; x < n; ++x) out[x] = uint8_t(words[x] >> 8);
                return;
            }
            if (!wide) { memcpy(out, in, samples < room ? samples : uint32_t(room)); return; }
            uint16_t *words = reinterpret_cast<uint16_t *>(out);
            const uint32_t n = samples < room / 2 ? samples : uint32_t(room / 2);
            for (uint32_t x = 0; x < n; ++x) words[x] = uint16_t(in[x] << 8);
        };
        const uint32_t chromaRows = (height + 1) / 2 < to.plane[1].height ? (height + 1) / 2 : uint32_t(to.plane[1].height);
        if (p010 && wide && to.plane[0].bytesPerRow == s->captureStride && to.plane[1].bytesPerRow == s->captureStride) {
            // The same rows the same distance apart: each plane one copy.
            memcpy(surface + to.plane[0].offset, luma, uint64_t(s->captureStride) * height);
            memcpy(surface + to.plane[1].offset, chroma, uint64_t(s->captureStride) * chromaRows);
        } else {
            for (uint32_t y = 0; y < height; ++y)
                row(surface + to.plane[0].offset + y * to.plane[0].bytesPerRow, luma + uint64_t(y) * s->captureStride, width,
                    to.plane[0].bytesPerRow);
            for (uint32_t y = 0; y < chromaRows; ++y)
                row(surface + to.plane[1].offset + y * to.plane[1].bytesPerRow, chroma + uint64_t(y) * s->captureStride, width,
                    to.plane[1].bytesPerRow);
        }
    }
    OSSafeReleaseNULL(map);
    memory->complete();
    memory->release();
}

void handOverDropped(Session *s, int64_t frame, bool wait = true);
bool syncFrame(Session *s, int64_t frame);
bool sendDemt(Session *s, Writer &e, const uint8_t *message, uint64_t request, int64_t frame, bool sync, bool wait = true);

// Returns whether the slot's pool surface went with the frame (direct): the slot then needs another.
bool emitFrame(Session *s, unsigned index, int64_t frame, uint32_t bytesused) {
    Mapped &buffer = s->capture[index];
    uint8_t message[256];
    const Session::FrameTime &time = s->frameTimes[uint64_t(frame) % FrameTimes];
    const int64_t pts = time.frame == frame ? time.ptsUs : -1;
    if (s->deliveryLimitFps && bytesused && pts >= 0) {
        const int64_t intervalUs = 1000000 / s->deliveryLimitFps;
        if (s->lastShownUs != INT64_MIN && pts >= s->lastShownUs && pts - s->lastShownUs < intervalUs) {
            handOverDropped(s, frame);
            return false;
        }
        s->lastShownUs = pts;
    }
    if (s->direct) {
        // Decoded in place: the surface goes as it is, once no line the guest's caches hold of it (prefetched while the device
        // wrote) can stand in for what the device put there.
        if (buffer.memory) buffer.memory->performOperation(kIOMemoryIncoherentIOFlush, 0, buffer.length);
        surfaceWrite(s->client->task, __atomic_load_n(&buffer.surfaceId, __ATOMIC_ACQUIRE), true);
        const bool sync = syncFrame(s, frame);
        const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
        Writer e(message, sizeof message);
        e.header(cc("Demt"), FlagHostRequest, s->uuid, request);
        e.s64(cc(",frm"), frame);
        e.s32(cc(",err"), 0);
        e.u32(cc(",inf"), sync ? 0 : 1);
        e.uuid(cc(",uui"), buffer.uuid);
        if (sendDemt(s, e, message, request, frame, sync)) vt_host_frames_out = vt_host_frames_out + 1;
        ++s->statOut;
        s->lastOutAt = mach_absolute_time();
        return true;
    }
    // Dbuf: a pixel buffer for the frame -- not while the guest is not answering (DbufPauseMs after one went unanswered: each
    // more would wait its two seconds behind the last in the guest's queue), the frame handed over dropped then.
    if (mach_absolute_time() < s->dbufPauseUntil) {
        handOverDropped(s, frame);
        return false;
    }
    const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
    Writer w(message, sizeof message);
    w.header(cc("Dbuf"), FlagHostRequest, s->uuid, request);
    w.s64(cc(",frm"), frame);
    const bool replied = hostRequest(s, w, message, request);
    if (!replied || s->replyError || !s->replyHasSurface) {
        if (replied && !s->replyError && s->replyHasUuid) forgetSurfaces(s, &s->replyUuid, 1);
        failed(31, s->replyError);
        if (!replied) {
            uint64_t pause;
            nanoseconds_to_absolutetime(uint64_t(DbufPauseMs) * 1000000, &pause);
            s->dbufPauseUntil = mach_absolute_time() + pause;
        }
        handOverDropped(s, frame);   // VideoToolbox waits for every frame given: one never handed over, it waited for forever
        return false;
    }
    uint8_t pixelBuffer[16];
    memcpy(pixelBuffer, s->replyUuid, 16);
    const SurfaceView surface = s->replySurface;
    if (bytesused) {
        // The VPU wrote the picture past this CPU's caches: the lines an earlier frame's copy left over the buffer are dropped
        // before it is read.
        if (buffer.buffer) buffer.buffer->performOperation(kIOMemoryIncoherentIOFlush, 0, bytesused);
        surfaceWrite(s->client->task, surface.id, false);
        copyFrame(s, buffer, surface);
        surfaceWrite(s->client->task, surface.id, true);
    }
    // Demt: the frame, decoded into that pixel buffer.
    const bool sync = syncFrame(s, frame);
    const uint64_t emit = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
    Writer e(message, sizeof message);
    e.header(cc("Demt"), FlagHostRequest, s->uuid, emit);
    e.s64(cc(",frm"), frame);
    e.s32(cc(",err"), bytesused ? 0 : -12911);
    e.u32(cc(",inf"), sync ? 0 : 1);
    e.uuid(cc(",uui"), pixelBuffer);
    // An asynchronous frame's not waited for: the guest's answer to a Demt carries nothing this side uses (an answer no one
    // awaits is let go, see vt_host_message), and waiting for it was a round trip to the player's process for every
    // frame -- 40 ms a frame for the lock screen's (a background process), when it gave thousands of frames a second.
    if (sendDemt(s, e, message, emit, frame, sync)) vt_host_frames_out = vt_host_frames_out + 1;
    ++s->statOut;
    s->lastOutAt = mach_absolute_time();
    return false;
}

void forgetFrame(Session *s, int64_t frame) {
    IOLockLock(s->lock);
    for (unsigned i = 0; i < s->outstandingCount; ++i)
        if (s->outstanding[i] == frame) { s->outstanding[i] = s->outstanding[--s->outstandingCount]; break; }
    IOLockUnlock(s->lock);
}

// Whether VideoToolbox still waits for `frame`: a frame handed over already (failed at a dfin's deadline, dropped when the
// session fell behind or let its device session go) may still come out of the device, and must not be handed over twice.
bool isOutstanding(Session *s, int64_t frame) {
    IOLockLock(s->lock);
    bool found = false;
    for (unsigned i = 0; i < s->outstandingCount && !found; ++i) found = s->outstanding[i] == frame;
    IOLockUnlock(s->lock);
    return found;
}

// --- Synchronous dfrm --------------------------------------------------------------------------------------------------------
// Apple's host answers a dfrm without ,dfl's asynchronous bit only once the frame is handed over: Dbuf, its answer, Demt, its
// answer, then the dfrm's reply (,err 0, ,inf 0). The guest's VTDecompressionSessionDecodeFrame waits for that reply before it
// gives the next frame: the player's pace. Answered at once instead, the lock screen's player gave 4000-5000 frames a second,
// and every session-lifecycle problem of 11-03/04 followed from it.

// Frames out as an asynchronous player sees them (the lock held): not handed over, and handed over in a Demt not yet answered.
unsigned asyncOut(Session *s) {
    uint64_t limit;
    nanoseconds_to_absolutetime(uint64_t(AsyncDemtMs) * 1000000, &limit);
    const uint64_t now = mach_absolute_time();
    unsigned n = s->outstandingCount;
    for (unsigned i = 0; i < s->sentDemtCount;)
        if (now - s->sentDemts[i].at >= limit) s->sentDemts[i] = s->sentDemts[--s->sentDemtCount];
        else { ++n; ++i; }
    return n;
}

// A dfrm's reply: ,inf 0 synchronous, 1 asynchronous, as Apple's.
void answerRequest(Session *s, uint64_t request, int32_t error, bool async) {
    uint8_t buffer[128];
    Writer w(buffer, sizeof buffer);
    w.header(cc("dfrm"), FlagReply, s->uuid, request);
    w.s32(cc(",err"), error);
    w.u32(cc(",inf"), async ? 1 : 0);
    sendToGuest(s->client, w, buffer);
}

void releaseAsync(Session *s, int32_t error = 0, bool all = false);

// Whether `frame` is a synchronous dfrm's, still unanswered.
bool syncFrame(Session *s, int64_t frame) {
    IOLockLock(s->lock);
    bool found = false;
    for (unsigned i = 0; i < s->syncReplyCount && !found; ++i) found = !s->syncReplies[i].async && s->syncReplies[i].frame == frame;
    IOLockUnlock(s->lock);
    return found;
}

// The dfrm's reply for `frame`, if it is a synchronous one still unanswered (,inf 0, as Apple's); with `demt`, the one whose
// Demt that is (its answer come).
void answerFrame(Session *s, int64_t frame, int32_t error, uint64_t demt = 0) {
    uint64_t request = 0;
    bool found = false;
    IOLockLock(s->lock);
    for (unsigned i = 0; i < s->syncReplyCount && !found; ++i)
        if (!s->syncReplies[i].async && (demt ? s->syncReplies[i].demt == demt : s->syncReplies[i].frame == frame)) {
            request = s->syncReplies[i].request;
            s->syncReplies[i] = s->syncReplies[--s->syncReplyCount];
            found = true;
        }
    IOLockUnlock(s->lock);
    if (found) answerRequest(s, request, error, false);
}

// The asynchronous dfrms held (the oldest first) answered while fewer than AsyncInFlight frames are out; `all`: every one.
void releaseAsync(Session *s, int32_t error, bool all) {
    for (;;) {
        uint64_t request = 0;
        bool found = false;
        IOLockLock(s->lock);
        if (all || asyncOut(s) <= AsyncInFlight) {
            unsigned oldest = s->syncReplyCount;
            for (unsigned i = 0; i < s->syncReplyCount; ++i)
                if (s->syncReplies[i].async && (oldest == s->syncReplyCount || s->syncReplies[i].request < s->syncReplies[oldest].request))
                    oldest = i;
            if (oldest < s->syncReplyCount) {
                request = s->syncReplies[oldest].request;
                s->syncReplies[oldest] = s->syncReplies[--s->syncReplyCount];
                found = true;
            }
        }
        IOLockUnlock(s->lock);
        if (!found) return;
        answerRequest(s, request, error, true);
    }
}

// Every synchronous dfrm still unanswered, answered (the session's device session ends: nothing more will come of them).
void answerAllFrames(Session *s, int32_t error) {
    releaseAsync(s, error, true);
    for (;;) {
        IOLockLock(s->lock);
        const bool any = s->syncReplyCount;
        const int64_t frame = any ? s->syncReplies[0].frame : 0;
        IOLockUnlock(s->lock);
        if (!any) return;
        answerFrame(s, frame, error);
    }
}

// An asynchronous frame's Demt answered (or never sent): out no more.
void forgetDemt(Session *s, uint64_t request) {
    IOLockLock(s->lock);
    for (unsigned i = 0; i < s->sentDemtCount; ++i)
        if (s->sentDemts[i].request == request) { s->sentDemts[i] = s->sentDemts[--s->sentDemtCount]; break; }
    IOLockUnlock(s->lock);
}

// A Demt: for a synchronous frame waited for (as Apple's host does: the dfrm's reply after the Demt's), then the dfrm answered;
// otherwise sent and not waited for (see emitFrame). Whether it went. `wait` false on the thread that takes the guest's
// messages (the dfrm's own): the Demt's answer comes on it, waiting there only ever times out -- sent, then the dfrm answered.
bool sendDemt(Session *s, Writer &e, const uint8_t *message, uint64_t request, int64_t frame, bool sync, bool wait) {
    if (!sync) {
        IOLockLock(s->lock);
        if (s->decodeOrder && s->sentDemtCount < 32) s->sentDemts[s->sentDemtCount++] = {request, mach_absolute_time()};
        IOLockUnlock(s->lock);
        const bool sent = sendToGuest(s->client, e, message);
        if (!sent) forgetDemt(s, request);
        releaseAsync(s);   // one frame fewer out (or none, till its Demt is answered)
        return sent;
    }
    // Answered when the Demt's answer comes (vt_host_message) if not here: a wait cut short (evict, stopping) too.
    IOLockLock(s->lock);
    for (unsigned i = 0; i < s->syncReplyCount; ++i)
        if (s->syncReplies[i].frame == frame) s->syncReplies[i].demt = request;
    IOLockUnlock(s->lock);
    const bool sent = wait ? hostRequest(s, e, message, request) : sendToGuest(s->client, e, message);
    if (sent == wait) answerFrame(s, frame, 0);   // waited and answered; or never went (sent without waiting: its answer will)
    return sent;
}

// A frame handed over as dropped, no pixels (a frame the session skipped: a temporal layer above the kept ones, a frame of a
// stretch the session fell behind on).
void handOverDropped(Session *s, int64_t frame, bool wait) {
    ++s->statDropped;
    const bool sync = syncFrame(s, frame);
    uint8_t message[160];
    const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
    Writer e(message, sizeof message);
    e.header(cc("Demt"), FlagHostRequest, s->uuid, request);
    e.s64(cc(",frm"), frame);
    e.s32(cc(",err"), 0);
    e.u32(cc(",inf"), (sync ? 0 : 1) | 2);   // kVTDecodeInfo_Asynchronous (an asynchronous frame's) | kVTDecodeInfo_FrameDropped
    if (sendDemt(s, e, message, request, frame, sync, wait)) vt_host_frames_dropped = vt_host_frames_dropped + 1;
}

// The frames that never came out (a codec that dropped them, a decoder too small for the stream, a device session let go): each
// handed over as dropped -- not failed: a failed frame kills the lock screen's player (11-04, an evicted session's). Not waited for, as emitFrame's Demt is not: each was a round trip to the player's process (40 ms for the lock screen's), and
// the guest's answers cannot come while its thread is in a send to this side (selector 3) waiting for the worker.
void dropOutstanding(Session *s) {
    for (;;) {
        IOLockLock(s->lock);
        if (!s->outstandingCount) { IOLockUnlock(s->lock); return; }
        const int64_t frame = s->outstanding[--s->outstandingCount];
        IOLockUnlock(s->lock);
        const bool sync = syncFrame(s, frame);
        uint8_t message[160];
        const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
        Writer e(message, sizeof message);
        e.header(cc("Demt"), FlagHostRequest, s->uuid, request);
        e.s64(cc(",frm"), frame);
        e.s32(cc(",err"), 0);
        e.u32(cc(",inf"), (sync ? 0 : 1) | 2);   // kVTDecodeInfo_Asynchronous | kVTDecodeInfo_FrameDropped
        if (sendDemt(s, e, message, request, frame, sync)) vt_host_frames_dropped = vt_host_frames_dropped + 1;
        ++s->statDropped;
    }
}

// The frames waiting for an OUTPUT buffer, freed (the lock held); their IDs stay outstanding, for dropOutstanding or the caller.
unsigned discardInputs(Session *s, int64_t *frames, unsigned room) {
    unsigned n = 0;
    while (s->inputTail != s->inputHead) {
        const Session::Input &input = s->inputs[s->inputTail++ % MaxInputs];
        if (frames && n < room) frames[n] = input.frame;
        ++n;
        IOFree(input.bytes, input.capacity);
        if (s->pendingFrames) --s->pendingFrames;
    }
    return n;
}

void requeueCapture(Session *s, unsigned index) {
    V4l2Buffer b = {};
    b.index = index; b.type = TypeCaptureMplane;
    const int r = queueBuffer(s, b, s->capture[index]);
    if (r) failed(54, r);
    else s->capture[index].queued = true;
}

// Select temporal layers from the requested delivery limit and measured period.
bool hevcSession(const Session *s);
unsigned keptLayer(const Session *s) {
    if (!hevcSession(s) || s->temporalLayers < 2) return 7;
    unsigned kept = s->temporalLayers - 1;
    if (s->deliveryLimitFps && s->steps >= 16 && s->minStepUs > 0 && s->minStepUs != INT64_MAX) {
        const int64_t rate = 1000000 / s->minStepUs;
        unsigned drop = 0;
        while (drop + 1 < s->temporalLayers && (rate >> (drop + 1)) >= s->deliveryLimitFps) ++drop;
        kept = s->temporalLayers - 1 - drop;
    }
    return kept > s->shed ? kept - s->shed : 0;
}

// The oldest kept frame into a free OUTPUT buffer, if both exist (the lock held, and released while the buffer is filled).
bool feedInput(Session *s) {
    if (s->inputHead == s->inputTail || s->draining) return false;   // after a drain's LAST (endDrain)
    // A frame to skip needs no OUTPUT buffer: one waiting for one would hold the 7 in 8 behind it that never go to the device.
    if (s->inputs[s->inputTail % MaxInputs].tid > keptLayer(s)) {
        const Session::Input input = s->inputs[s->inputTail++ % MaxInputs];
        // Z0: a frame of a temporal layer no kept frame refers to, handed over as dropped without the device seeing it -- if
        // VideoToolbox waits for it (not one replayed to start the session again, handed over long ago).
        bool given = false;
        for (unsigned i = 0; i < s->outstandingCount; ++i)
            if (s->outstanding[i] == input.frame) { s->outstanding[i] = s->outstanding[--s->outstandingCount]; given = true; break; }
        if (!given) {
            IOLockUnlock(s->lock);
            IOFree(input.bytes, input.capacity);
            IOLockLock(s->lock);
            return true;
        }
        if (s->pendingFrames) --s->pendingFrames;
        const bool first = !s->skipLogged;
        s->skipLogged = true;
        IOLockUnlock(s->lock);
        IOFree(input.bytes, input.capacity);
        if (first)
            IOLog("vt %u keeps layers 0-%u of %u (%lld us)\n", s->v4l2, keptLayer(s),
                  s->temporalLayers, s->minStepUs);
        uint8_t message[160];
        const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
        Writer e(message, sizeof message);
        e.header(cc("Demt"), FlagHostRequest, s->uuid, request);
        e.s64(cc(",frm"), input.frame);
        e.s32(cc(",err"), 0);
        e.u32(cc(",inf"), 1 | 2);   // kVTDecodeInfo_Asynchronous | kVTDecodeInfo_FrameDropped
        if (sendToGuest(s->client, e, message)) {
            vt_host_frames_dropped = vt_host_frames_dropped + 1;
            vt_host_frames_skipped = vt_host_frames_skipped + 1;
        }
        IOLockLock(s->lock);
        return true;
    }
    unsigned index = OutputBuffers;
    for (unsigned i = 0; i < OutputBuffers; ++i) if (!s->output[i].queued) { index = i; break; }
    if (index == OutputBuffers) return false;
    const Session::Input input = s->inputs[s->inputTail++ % MaxInputs];
    s->frameTimes[uint64_t(input.frame) % FrameTimes] = {input.frame, input.ptsUs};
    s->output[index].queued = true;
    IOLockUnlock(s->lock);
    Mapped &out = s->output[index];
    const uint32_t size = input.size < out.length ? input.size : uint32_t(out.length);
    memcpy(out.bytes, input.bytes, size);
    IOFree(input.bytes, input.capacity);
    V4l2Buffer b = {};
    b.index = index; b.type = TypeOutputMplane;
    b.sec = input.frame;
    b.plane.bytesused = size;
    const int r = queueBuffer(s, b, out);
    IOLockLock(s->lock);
    if (r) {
        failed(8, r);
        out.queued = false;
        if (s->pendingFrames) --s->pendingFrames;
    }
    return true;
}

// dfin's answer, once nothing given is still on its way (or at its deadline). The lock held.
int decoderCommand(Session *s, uint32_t command) {
    uint32_t cmd[18] = {command};
    return ioctl(s, IocDecoderCmd, cmd, sizeof cmd, sizeof cmd);
}

void answerFinish(Session *s) {
    if (!s->finishWanted) return;
    // Every given frame fed and some still inside the codec: drain it (once per dfin). In decode order they are on their way out.
    if (!s->decodeOrder && s->pendingFrames && !s->draining && s->inputHead == s->inputTail && mach_absolute_time() < s->finishDeadline) {
        s->draining = true;
        IOLockUnlock(s->lock);
        const int r = decoderCommand(s, DecCmdStop);
        IOLockLock(s->lock);
        if (r) { failed(55, r); s->draining = false; }
        return;
    }
    if (s->pendingFrames && mach_absolute_time() < s->finishDeadline) return;
    // The deadline is for a stuck device or guest, not a slow one: frames still coming out, another FinishMs. The player reads a
    // clip in at once and its dfin waits for the whole clip; the rest of it dropped at two seconds was the clip on screen cut.
    if (s->pendingFrames && s->pendingFrames < s->pendingAtDeadline) {
        s->pendingAtDeadline = s->pendingFrames;
        clock_interval_to_deadline(FinishMs, kMillisecondScale, &s->finishDeadline);
        return;
    }
    if (s->outstandingCount) {
        // Handed over failed, these frames are VideoToolbox's no more: those still waiting go too (isOutstanding keeps the
        // device's late ones from being handed over again).
        discardInputs(s, nullptr, 0);
        IOLockUnlock(s->lock);
        dropOutstanding(s);
        IOLockLock(s->lock);
        s->pendingFrames = 0;
    }
    Header h;
    h.type = cc("dfin");
    memcpy(h.uuid, s->uuid, 16);
    h.request = s->finishRequest;
    s->finishWanted = false;
    s->finished = true;
    IOLockUnlock(s->lock);
    replyStatus(s->client, h, 0);
    IOLockLock(s->lock);
}

// A drain's end (its LAST buffer, or EOS): the decoder takes frames again.
void endDrain(Session *s) {
    IOLockLock(s->lock);
    const bool draining = s->draining;
    s->draining = false;
    // What the drain did not bring out never will: handed over dropped now (not left for VideoToolbox to wait on); the frames
    // given since, still waiting to be fed, are what is pending.
    int64_t gone[64];
    unsigned goneCount = 0;
    if (draining) {
        for (unsigned i = 0; i < s->outstandingCount;) {
            bool waiting = false;
            for (unsigned at = s->inputTail; at != s->inputHead && !waiting; ++at)
                waiting = s->inputs[at % MaxInputs].frame == s->outstanding[i];
            if (waiting || goneCount == 64) { ++i; continue; }
            gone[goneCount++] = s->outstanding[i];
            s->outstanding[i] = s->outstanding[--s->outstandingCount];
        }
        s->pendingFrames = s->inputHead - s->inputTail;
    }
    IOLockUnlock(s->lock);
    for (unsigned i = 0; i < goneCount; ++i) handOverDropped(s, gone[i]);
    if (draining) {
        const int r = decoderCommand(s, DecCmdStart);
        if (r) failed(56, r);
    }
}

// Whether the session has nothing to do: no frame waiting to be fed, no dfin, no event. Frames may still be inside the codec,
// which keeps the last few of a stream until it is drained.
bool sessionQuiet(const Session *s) {
    return s->inputHead == s->inputTail && !s->finishWanted && !s->draining && s->eventHead == s->eventTail;
}

void closeDevice(Session *s);
void forgetStartMessage(Session *s);

// The life log's line for a session's end (dinv, -dec, let go): what was still VideoToolbox's then.
void logEnd(Session *s, const char *why) {
    const uint64_t now = mach_absolute_time();
    uint64_t ms;
    nanoseconds_to_absolutetime(1000000, &ms);
    IOLockLock(s->lock);
    const unsigned outstanding = s->outstandingCount, pending = s->pendingFrames, waiting = s->inputHead - s->inputTail;
    const uint64_t sinceIn = s->lastInputAt ? (now - s->lastInputAt) / ms : 0, sinceOut = s->lastOutAt ? (now - s->lastOutAt) / ms : 0;
    IOLockUnlock(s->lock);
    IOLog("vt %u %s: in %u out %u drop %u, %u left (%u pend, %u wait), in %llu out %llu ms ago\n", s->v4l2, why, s->statIn, s->statOut, s->statDropped, outstanding, pending, waiting, sinceIn, sinceOut);
}

// Whether an evicted session lets its device session go now (the lock held): not while a drain started for it brings its last
// frames out, for EvictDrainMs at most. In decode order (decodeOrder) nothing is kept back: at once.
bool evictNow(Session *s) {
    if (!s->evict) return false;
    if (s->decodeOrder) return true;
    if (!s->pendingFrames || s->inputHead != s->inputTail || !s->captureStreaming) return true;
    if (!s->evictDrainUntil) {
        uint64_t wait;
        nanoseconds_to_absolutetime(uint64_t(EvictDrainMs) * 1000000, &wait);
        s->evictDrainUntil = mach_absolute_time() + wait;
        if (!s->draining) {
            s->draining = true;
            IOLockUnlock(s->lock);
            const int r = decoderCommand(s, DecCmdStop);
            IOLockLock(s->lock);
            if (r) { failed(57, r); s->draining = false; return true; }
        }
    }
    return mach_absolute_time() >= s->evictDrainUntil;
}

// The device session closed as when evicted, a new one at the next sync sample.
void letGo(Session *s) {
    IOLockLock(s->lock);
    s->evict = true;
    IOLockUnlock(s->lock);
}

// CAPTURE set up again for the stream after a source change: the queue off, every buffer event of the old one taken.
bool restartCapture(Session *s) {
    s->sourceChange = SourceSteady;
    s->captureStreaming = false;
    uint32_t request[5] = {0, TypeCaptureMplane, MemoryUserPtr, 0, 0};
    const int r = ioctl(s, IocReqbufs, request, sizeof request, sizeof request);
    if (r) { failed(51, r); return false; }
    if (s->direct) giveSurfacesBack(s);
    for (Mapped &m : s->capture) unmapBuffer(s, m);
    s->direct = false;
    s->captureCount = 0;
    IOLog("vt %u source change\n", s->v4l2);
    return setUpCapture(s);
}

void workerMain(void *argument, wait_result_t) {
    Session *s = static_cast<Session *>(argument);
    bool idle = false;
    for (;;) {
        IOLockLock(s->lock);
        for (;;) {
            if (s->stopping || evictNow(s) || s->eventHead != s->eventTail) break;
            if (feedInput(s)) continue;
            answerFinish(s);
            if (s->stopping || evictNow(s) || s->eventHead != s->eventTail) break;
            // The lock screen's player reads each clip to its end with a new session and lets the old one go only much later
            // (its -dec): each held its device session, some 300 MB of the host's memory and one of the reference decoder's eight, until
            // the host ran out (and the reference decoder refused the ninth). A session with every frame handed over after a dfin and
            // given none for IdleCloseMs lets its device session go. One given none without a dfin stays: the player opens the next
            // clip's session ahead, gives it its first frame (the clip's one sync sample) and nothing more for seconds -- closed
            // then, it had nothing to start again from (11-04). One whose stream goes on past a dfin stays as well: paused, it
            // would start again only at its next sync sample. Sessions left open are makeRoom's.
            AbsoluteTime deadline;
            clock_interval_to_deadline(IdleCloseMs, kMillisecondScale, &deadline);
            if (sessionQuiet(s) && s->finished && !s->goesOn && !s->pendingFrames) {
                uint64_t idleFor;
                nanoseconds_to_absolutetime(uint64_t(IdleCloseMs) * 1000000, &idleFor);
                if (mach_absolute_time() - s->lastInputAt >= idleFor) {
                    idle = true;
                    break;
                }
                if (s->lastInputAt + idleFor < deadline) deadline = s->lastInputAt + idleFor;
            }
            if (!s->decodeOrder && sessionQuiet(s) && s->pendingFrames && s->captureStreaming && !s->idleDrained) {
                uint64_t idleFor;
                nanoseconds_to_absolutetime(uint64_t(IdleDrainMs) * 1000000, &idleFor);
                if (mach_absolute_time() - s->lastInputAt >= idleFor) {
                    s->idleDrained = s->draining = true;
                    const unsigned pending = s->pendingFrames, outstanding = s->outstandingCount;
                    IOLockUnlock(s->lock);
                    IOLog("vt %u idle drain (%u pending, %u outstanding)\n", s->v4l2, pending, outstanding);
                    const int r = decoderCommand(s, DecCmdStop);
                    IOLockLock(s->lock);
                    if (r) { failed(58, r); s->draining = false; }
                    continue;
                }
                if (s->lastInputAt + idleFor < deadline) deadline = s->lastInputAt + idleFor;
            }
            if (s->finishWanted && s->finishDeadline < deadline) deadline = s->finishDeadline;
            if (s->evictDrainUntil && s->evictDrainUntil < deadline) deadline = s->evictDrainUntil;
            IOLockSleepDeadline(s->lock, &s->events, deadline, THREAD_UNINT);
        }
        if (idle || (s->evict && !s->stopping && evictNow(s))) {
            // Let go: what still waits and what is inside the codec handed over (dropped), the device session closed. The next
            // frame that is a sync sample starts a new one (queueFrame); those before it are dropped.
            const bool evicted = !idle;
            discardInputs(s, nullptr, 0);
            if (s->outstandingCount) {
                IOLockUnlock(s->lock);
                dropOutstanding(s);
                IOLockLock(s->lock);
            }
            s->pendingFrames = 0;
            s->idleClosed = true;
            s->resync = true;
            s->evict = false;
            s->evictDrainUntil = 0;
            // A dfin still waiting: every frame is handed over now.
            const bool finish = s->finishWanted;
            Header h;
            h.type = cc("dfin");
            memcpy(h.uuid, s->uuid, 16);
            h.request = s->finishRequest;
            s->finishWanted = s->draining = false;
            IOLockUnlock(s->lock);
            if (finish) replyStatus(s->client, h, 0);
            if (evicted) logEnd(s, "let go");
            closeDevice(s);
            IOLockLock(s->lock);
            break;
        }
        if (s->stopping) break;
        const Event e = s->events[s->eventTail++ % 64];
        IOLockUnlock(s->lock);
        if (e.kind == MediaEvtEvent && e.type == EventSourceChange) {
            // While it streams, the sequence changed its size, bit depth or picture buffers: what is decoded comes out up to the
            // buffer with BufFlagLast, then the queue is set up anew (V4L2's dynamic resolution change).
            if (!s->captureStreaming) setUpCapture(s);
            else s->sourceChange = SourceChanges;
        } else if (e.kind == MediaEvtEvent && e.type == IrisEventCaptureOff) {
            if (s->sourceChange == SourceChangeStops && !restartCapture(s)) letGo(s);
        } else if (e.kind == MediaEvtDqbuf && e.type == TypeOutputMplane && e.index < OutputBuffers) {
            IOLockLock(s->lock);
            s->output[e.index].queued = false;
            IOLockUnlock(s->lock);
        } else if (e.kind == MediaEvtDqbuf && e.type == TypeCaptureMplane && e.index < s->captureCount) {
            s->capture[e.index].queued = false;
            bool handedOver = false;
            if (s->sourceChange == SourceChangeStops) {
                // Given back by the queue's stop, nothing decoded in it.
            } else if (e.bytesused && !(e.flags & BufFlagError) && isOutstanding(s, e.sec)) {
                handedOver = emitFrame(s, e.index, e.sec, e.bytesused);
                forgetFrame(s, e.sec);
                IOLockLock(s->lock);
                if (s->pendingFrames) --s->pendingFrames;
                IOLockUnlock(s->lock);
            } else if ((e.flags & BufFlagError) && isOutstanding(s, e.sec)) {
                // The device could not decode it (after a drain: the references it let go): dropped, now.
                forgetFrame(s, e.sec);
                handOverDropped(s, e.sec);
                IOLockLock(s->lock);
                if (s->pendingFrames) --s->pendingFrames;
                IOLockUnlock(s->lock);
            }
            const bool changes = s->sourceChange == SourceChanges && (e.flags & BufFlagLast);
            if ((e.flags & BufFlagLast) && !changes) endDrain(s);
            if (handedOver) dropSurface(s->capture[e.index]);
            if (changes) {
                s->sourceChange = SourceChangeStops;
                uint32_t type = TypeCaptureMplane;
                const int r = ioctl(s, IocStreamoff, &type, 4, 0);
                if (r) { failed(59, r); letGo(s); }
            }
            if (s->sourceChange == SourceChangeStops) {
                // The queue is off: a buffer it gave back stays here.
            } else if (!s->direct) {
                requeueCapture(s, e.index);
            } else {
                // Every slot without a surface (this one, or one an earlier Dbuf failed for) takes one and goes back.
                for (unsigned i = 0; i < s->captureCount; ++i) {
                    if (s->capture[i].queued) continue;
                    if (!s->capture[i].memory && !takeSurface(s, i)) { failed(82, int32_t(i)); continue; }
                    requeueCapture(s, i);
                }
            }
        } else if (e.kind == MediaEvtEvent && e.type == EventEos) {
            endDrain(s);
        } else if (e.kind == MediaEvtError) {
            // The device session is gone (the firmware failed it): let it go as when evicted, a new one at the next sync.
            failed(70, 0);
            letGo(s);
        }
    }
    s->workerRunning = false;
    IOLockUnlock(s->lock);
    IOLockWakeup(s->lock, &s->workerRunning, false);
    thread_terminate(current_thread());
}

// --- The encoder ----------------------------------------------------------------------------------------------------------
// The exchange VideoToolbox's ParavirtualizedVideoEncoder has with a host (recorded by replaying a guest's messages through
// macOS's host session): +enc, eset/emul, esta (,vdi the size; the host sends Epba, the pixel buffers it
// takes), esup, epfr, efrm (,frm ,pts ,dur ,uui and the frame's IOSurface; answered at once, asynchronous), then for each coded
// frame Efds when the stream's parameter sets are new (,cod ,wdt ,hgt ,ext with the avcC/hvcC: the guest makes the description
// and answers with it) and Eemt (,frm ,err ,efl ,uui and ,sbf the sample buffer: atoms sbuf{opts stia sdat nsmp ssiz fdsc{mdia
// vdim codc extn{dict}} sary{aray{dict}}}, little endian inside, keys as strings or indices; a message to the guest is at most
// 16 KiB, so a larger one goes in pieces flagged 0x10, the last with the request), ecfr (answered once every frame given is
// handed over), einv, -enc.
// A tile session (VTTileCompressionSession, a HEIF picture's grid; ParavirtualizedVideoEncoder_*Tile* and their host halves in
// VideoToolbox of iOS 27.0.1): ests (,twh the tile's size, two =32s; TEsa and TEsr come before the answer: TEsa ,twh ,pba the pixel
// buffers taken, TEsr ,ter the encoder's requirements), eset/emul, epti (,ept), etil (,til the tile's ID, ,uui and the surface its
// picture, ,tio the tile's offset in it =32p, ,tia the size of the part to code =32s, ,tip properties; answered with ,err ,efl), then
// TEcd (as Efds) and TEem (,til ,err ,efl ,uui ,sbf, in pieces as Eemt), ecti once the tiles are given: answered with ,err when all are
// handed over. The guest takes a TEem only with a sample buffer, so a tile that was not coded is told by ecti's answer.
// Over iris media's stateful encoder: OUTPUT tightly packed NV12, CAPTURE the bitstream (Annex B,
// the parameter sets alone in a buffer of their own or before a key frame), V4L2_ENC_CMD_STOP to drain.
void teardown(Session *s);

enum : uint32_t { IocEncoderCmd = 77, EncCmdStart = 0, EncCmdStop = 1, BufFlagKeyframe = 0x8 };
#ifdef QCOM_IRIS_ENABLE_ENCODER
enum : uint32_t {
    IocSParm = 22,
    CidBFrames = 0x009909ca, CidGopSize = 0x009909cb, CidBitrateMode = 0x009909ce, CidBitrate = 0x009909cf,
    CidBitratePeak = 0x009909d0, CidHeaderMode = 0x009909d8, CidForceKeyFrame = 0x009909e5,
    CidLtrCount = 0x009909e8, CidMarkLtr = 0x009909e9, CidUseLtr = 0x009909ea,
    CidH264IFrameQp = 0x00990a5e, CidH264PFrameQp = 0x00990a5f, CidH264BFrameQp = 0x00990a60,
    CidH264MinQp = 0x00990a61, CidH264MaxQp = 0x00990a62, CidH264EntropyMode = 0x00990a65,
    CidH264Level = 0x00990a67, CidH264Profile = 0x00990a6b,
    CidH264HierCoding = 0x00990a7b, CidH264HierCodingType = 0x00990a7c, CidH264HierCodingLayer = 0x00990a7d,
    CidHevcMinQp = 0x00990b58, CidHevcMaxQp = 0x00990b59,
    CidHevcPFrameQp = 0x00990b5b, CidHevcBFrameQp = 0x00990b5c,
    CidHevcHierCodingType = 0x00990b5e, CidHevcHierCodingLayer = 0x00990b5f,
    CidHevcProfile = 0x00990b67, CidHevcLevel = 0x00990b68,
    CidPrependSpsPpsToIdr = 0x00990b84,
    CidFrameRcEnable = 0x009909d7, CidHevcIFrameQp = 0x00990b5a, CidConstantQuality = 0x00990b85,
};

bool hevcSession(const Session *s);

uint64_t plistReadBE(const uint8_t *p, uint32_t bytes) {
    uint64_t v = 0;
    for (uint32_t i = 0; i < bytes; ++i) v = (v << 8) | p[i];
    return v;
}

bool plistMeta(const uint8_t *p, uint32_t n, uint32_t &offsetSize, uint32_t &refSize, uint64_t &objects, uint64_t &top, uint64_t &table) {
    if (n < 40 || memcmp(p, "bplist00", 8)) return false;
    const uint8_t *trailer = p + n - 32;
    offsetSize = trailer[6]; refSize = trailer[7];
    objects = be64(trailer + 8); top = be64(trailer + 16); table = be64(trailer + 24);
    return offsetSize >= 1 && offsetSize <= 8 && refSize >= 1 && refSize <= 8 && objects > 0 && top < objects &&
           objects <= (n - 32) / offsetSize && table <= n - 32 - objects * offsetSize;
}

bool plistObjOffset(const uint8_t *p, uint32_t n, uint32_t offsetSize, uint64_t objects, uint64_t table, uint64_t idx, uint64_t &off) {
    if (idx >= objects) return false;
    off = plistReadBE(p + table + idx * offsetSize, offsetSize);
    return off < table && off < n - 32;
}

bool plistLength(const uint8_t *p, uint32_t n, uint64_t &at, uint8_t marker, uint64_t &length) {
    length = marker & 0x0f;
    if (length != 0x0f) return true;
    if (at >= n - 32 || (p[at] & 0xf0) != 0x10) return false;
    const uint32_t bytes = 1u << (p[at] & 0x0f);
    if (bytes > 8 || at + 1 + bytes > n - 32) return false;
    length = plistReadBE(p + at + 1, bytes);
    at += 1 + bytes;
    return true;
}

// A number (or bool) with 16 fraction bits: CFNumbers come as integers or as 4- or 8-byte reals (a frame rate is a float).
bool plistNodeFixed(const uint8_t *p, uint32_t n, uint64_t off, int64_t &out) {
    const uint8_t m = p[off];
    if (m == 0x08 || m == 0x09) { out = m == 0x09 ? 1 << 16 : 0; return true; }
    const uint32_t bytes = 1u << (m & 0x0f);
    if (((m & 0xf0) != 0x10 && (m & 0xf0) != 0x20) || (m & 0x0f) > 3 || off + 1 + bytes > n - 32) return false;
    const uint64_t bits = plistReadBE(p + off + 1, bytes);
    if ((m & 0xf0) == 0x10) {
        const int64_t v = int64_t(bits);   // shorter ones are unsigned, 8-byte ones signed (CFBinaryPList)
        if (v > (1LL << 46) || v < -(1LL << 46)) return false;
        out = v * (1 << 16);
        return true;
    }
    if (bytes != 4 && bytes != 8) return false;
    const int fraction = bytes == 8 ? 52 : 23, width = bytes == 8 ? 11 : 8;
    const int exponent = int((bits >> fraction) & ((1u << width) - 1)) - ((1 << (width - 1)) - 1);
    if (exponent > 45) return false;
    const uint64_t mantissa = (bits & ((1ULL << fraction) - 1)) | 1ULL << fraction;
    const int shift = exponent - fraction + 16;
    const uint64_t magnitude = shift >= 0 ? mantissa << shift : shift > -64 ? mantissa >> -shift : 0;
    out = bits >> (bytes * 8 - 1) ? -int64_t(magnitude) : int64_t(magnitude);
    return true;
}

bool plistNodeInt(const uint8_t *p, uint32_t n, uint64_t off, int64_t &out) {
    const uint8_t m = p[off];
    if (m == 0x08 || m == 0x09) { out = m == 0x09 ? 1 : 0; return true; }
    if ((m & 0xf0) == 0x10 && (m & 0x0f) <= 3) {
        const uint32_t bytes = 1u << (m & 0x0f);
        if (off + 1 + bytes > n - 32) return false;
        out = int64_t(plistReadBE(p + off + 1, bytes));
        return true;
    }
    if (m == 0x14) {
        // CoreFoundation CFBinaryPList encodes negative signed integers as 16-byte big-endian two's complement.
        if (off + 17 > n - 32) return false;
        const uint64_t hi = plistReadBE(p + off + 1, 8);
        const uint64_t lo = plistReadBE(p + off + 9, 8);
        if (hi == 0 && (lo >> 63) == 0) { out = int64_t(lo); return true; }
        if (hi == UINT64_MAX && (lo >> 63) != 0) { out = int64_t(lo); return true; }
        return false;
    }
    if (m == 0x22 || m == 0x23) {
        // Exact IEEE-754 integer check (pure integer, -mgeneral-regs-only safe): rejects subnormals,
        // NaN/Inf, out-of-int64 values, and any non-zero fractional bit (including |x| < 2^-16).
        const uint32_t bytes = m == 0x22 ? 4u : 8u;
        if (off + 1u + bytes > n - 32u) return false;
        const uint64_t raw = plistReadBE(p + off + 1u, bytes);
        const bool neg = m == 0x22 ? ((raw >> 31) != 0) : ((raw >> 63) != 0);
        const uint32_t expBits = m == 0x22 ? 8u : 11u;
        const uint32_t fracBits = m == 0x22 ? 23u : 52u;
        const int32_t bias = m == 0x22 ? 127 : 1023;
        const uint32_t rawExp = uint32_t((raw >> fracBits) & ((1ULL << expBits) - 1ULL));
        const uint64_t mant = raw & ((1ULL << fracBits) - 1ULL);
        if (rawExp == 0u) {
            if (mant != 0ULL) return false;   // reject subnormals
            out = 0;
            return true;
        }
        if (rawExp == ((1u << expBits) - 1u)) return false;   // reject Inf/NaN
        const int32_t e = int32_t(rawExp) - bias;
        if (e < 0) return false;   // 0 < |x| < 1 is fractional
        if (e > 63) return false;
        if (e == 63) {
            if (neg && mant == 0ULL) { out = INT64_MIN; return true; }
            return false;
        }
        const uint64_t sig = (1ULL << fracBits) | mant;
        uint64_t mag = 0;
        if (uint32_t(e) < fracBits) {
            const uint32_t drop = fracBits - uint32_t(e);
            if ((sig & ((1ULL << drop) - 1ULL)) != 0ULL) return false;   // non-zero fractional bits
            mag = sig >> drop;
        } else {
            mag = sig << (uint32_t(e) - fracBits);
        }
        out = neg ? -int64_t(mag) : int64_t(mag);
        return true;
    }
    return false;
}

bool plistNodeString(const uint8_t *p, uint32_t n, uint64_t off, char *out, uint32_t outSize) {
    if ((p[off] & 0xf0) != 0x50) return false;
    uint64_t at = off + 1, length = 0;
    if (!plistLength(p, n, at, p[off], length) || at + length > n - 32 || length >= outSize) return false;
    memcpy(out, p + at, length);
    out[length] = 0;
    return true;
}

// Each entry of a property list whose top object is a dictionary: visit(name, offset of the value).
template <typename Visit> bool plistEachEntry(const uint8_t *p, uint32_t n, Visit visit) {
    uint32_t offsetSize, refSize; uint64_t objects, top, table, off;
    if (!plistMeta(p, n, offsetSize, refSize, objects, top, table)) return false;
    if (!plistObjOffset(p, n, offsetSize, objects, table, top, off)) return false;
    if ((p[off] & 0xf0) != 0xd0) return false;
    uint64_t at = off + 1, count = 0;
    if (!plistLength(p, n, at, p[off], count)) return false;
    if (count > (n - 32 - at) / (2 * refSize)) return false;
    for (uint64_t i = 0; i < count; ++i) {
        const uint64_t kRef = plistReadBE(p + at + i * refSize, refSize);
        const uint64_t vRef = plistReadBE(p + at + (count + i) * refSize, refSize);
        uint64_t kOff, vOff;
        char name[64];
        if (plistObjOffset(p, n, offsetSize, objects, table, kRef, kOff) && plistObjOffset(p, n, offsetSize, objects, table, vRef, vOff) &&
            plistNodeString(p, n, kOff, name, sizeof name))
            visit(static_cast<const char *>(name), vOff);
    }
    return true;
}

bool plistTop(const uint8_t *p, uint32_t n, uint64_t &off) {
    uint32_t offsetSize, refSize; uint64_t objects, top, table;
    return plistMeta(p, n, offsetSize, refSize, objects, top, table) && plistObjOffset(p, n, offsetSize, objects, table, top, off);
}

// The encoder's properties. VTCompressionSessionSetProperty(ies) answers kVTPropertyNotSupportedErr itself for one the encoder's
// dictionary (esup) does not have, and never sends it; the camera's recorder (BWVideoCompressorNode) gives up its session on that
// answer, and AVAssetWriter refuses the settings. So the dictionary has every property the two set that VideoToolbox does not take
// itself (kVTCompressionPropertyKey_RealTime and the like), typed as Apple's hardware encoder types them.
constexpr struct { const char *name; char type; } EncoderProperties[] = {   // 'n' a number, 'b' a boolean, 'e' an enumeration
    {"AverageBitRate", 'n'}, {"ConstantBitRate", 'n'}, {"ExpectedFrameRate", 'n'}, {"MaxKeyFrameInterval", 'n'},
    {"MaxKeyFrameIntervalDuration", 'n'}, {"AllowFrameReordering", 'b'}, {"AllowOpenGOP", 'b'}, {"AllowTemporalCompression", 'b'},
    {"MinAllowedFrameQP", 'n'}, {"MaxAllowedFrameQP", 'n'}, {"PrioritizeEncodingSpeedOverQuality", 'b'}, {"ProfileLevel", 'e'},
    {"H264EntropyMode", 'e'}, {"ColorPrimaries", 'e'}, {"TransferFunction", 'e'}, {"YCbCrMatrix", 'e'},
    // Taken, and without effect on the stream: the encoder has the one pace and memory, and codes one temporal layer.
    {"Priority", 'n'}, {"InputPixelFormat", 'n'}, {"MaximumRealTimeFrameRate", 'n'}, {"RelaxAverageBitRateTarget", 'b'},
    {"MinimizeMemoryUsage", 'b'}, {"SourceFrameCount", 'n'}, {"QuantizationScalingMatrixPreset", 'n'}, {"BaseLayerFrameRate", 'n'},
    {"TemporalNoiseReduction", 'b'}, {"TemporalNoiseReductionLatencyMode", 'n'},
    // RealTime is shared with tile sessions; low-latency client RC properties below are frame-session only (rejected on tiles).
    {"RealTime", 'b'}, {"EnableUserRefForFacetime", 'b'}, {"UseLongTermReference", 'b'}, {"NumberOfTemporalLayers", 'n'},
    // A tile session's own, as CMPhoto sets them (its VideoToolbox plug-in and CMPhotoVideoQualityController). InputQueueMaxCount,
    // AllowPixelTransfer and SpatialAdaptiveQPLevel are without effect: every tile of a picture is taken at once, a pixel
    // format the encoder does not take is refused, and the quantizer follows InitialQPI or Quality alone.
    {"Quality", 'n'}, {"InitialQPI", 'n'}, {"InputQueueMaxCount", 'n'}, {"AllowPixelTransfer", 'b'},
    {"SpatialAdaptiveQPLevel", 'n'},
};
enum : unsigned {
    PropAverageBitRate, PropConstantBitRate, PropExpectedFrameRate, PropMaxKeyFrameInterval, PropMaxKeyFrameIntervalDuration,
    PropAllowFrameReordering, PropAllowOpenGOP, PropAllowTemporalCompression, PropMinAllowedFrameQP, PropMaxAllowedFrameQP,
    PropSpeedOverQuality, PropProfileLevel, PropH264EntropyMode, PropColorPrimaries, PropTransferFunction, PropYCbCrMatrix,
    PropCount = sizeof EncoderProperties / sizeof EncoderProperties[0],
    PropQuality = PropCount - 5, PropInitialQpI,
    PropFrameCount = PropQuality,   // the properties of a session that codes frames
    PropEnableUserRef = PropQuality - 3,
    PropUseLongTermRef = PropQuality - 2,
    PropNumberOfTemporalLayers = PropQuality - 1,
};
static_assert(PropCount <= Session::EncoderPropertyMax);
constexpr uint32_t DefaultBitRate = 20000000, DefaultGop = 2 * 30 - 1;   // the capability tables' (BITRATE_DEFAULT, 2 * DEFAULT_FPS - 1)

bool isLowLatencyRcProperty(unsigned property) {
    return property >= PropEnableUserRef && property <= PropNumberOfTemporalLayers;
}

bool encoderAveId() {
    static int cached = -1;
    int v = __atomic_load_n(&cached, __ATOMIC_ACQUIRE);
    if (v < 0) {
        uint32_t value = 1;
        PE_parse_boot_argn("vt-enc-ave-id", &value, sizeof value);
        v = value != 0 ? 1 : 0;
        __atomic_store_n(&cached, v, __ATOMIC_RELEASE);
    }
    return v != 0;
}

unsigned propertyCount(const Session *s) { return s->tiles ? PropCount : PropFrameCount; }

// The colors by CoreVideo's names and their H.273 codes (CVColorPrimariesGetIntegerCodePointForString and its like), which are
// HFI_PROP_SIGNAL_COLOR_INFO's too (enum msm_vidc_color_primaries, _transfer_characteristics, _matrix_coefficients).
constexpr struct { unsigned property; uint8_t code; const char *name; } EncoderColors[] = {
    {PropColorPrimaries, 1, "ITU_R_709_2"}, {PropColorPrimaries, 5, "EBU_3213"}, {PropColorPrimaries, 6, "SMPTE_C"},
    {PropColorPrimaries, 9, "ITU_R_2020"}, {PropColorPrimaries, 11, "DCI_P3"}, {PropColorPrimaries, 12, "P3_D65"},
    {PropTransferFunction, 1, "ITU_R_709_2"}, {PropTransferFunction, 7, "SMPTE_240M_1995"}, {PropTransferFunction, 8, "Linear"},
    {PropTransferFunction, 13, "IEC_sRGB"}, {PropTransferFunction, 14, "ITU_R_2020"}, {PropTransferFunction, 16, "SMPTE_ST_2084_PQ"},
    {PropTransferFunction, 17, "SMPTE_ST_428_1"}, {PropTransferFunction, 18, "ITU_R_2100_HLG"},
    {PropYCbCrMatrix, 1, "ITU_R_709_2"}, {PropYCbCrMatrix, 6, "ITU_R_601_4"}, {PropYCbCrMatrix, 7, "SMPTE_240M_1995"},
    {PropYCbCrMatrix, 9, "ITU_R_2020"},
};
constexpr uint8_t ColorUnspecified = 2;

template <typename F>
bool plistWalkDictAt(const uint8_t *p, uint32_t n, uint32_t offsetSize, uint32_t refSize, uint64_t objects, uint64_t table,
                     uint64_t dictOff, F &&fn) {
    if (dictOff >= n - 32 || (p[dictOff] & 0xf0) != 0xd0) return false;
    uint64_t at = dictOff + 1, count = 0;
    if (!plistLength(p, n, at, p[dictOff], count)) return false;
    if (count > (n - 32 - at) / (2 * refSize)) return false;
    char keyBuf[64];
    for (uint64_t i = 0; i < count; ++i) {
        const uint64_t kRef = plistReadBE(p + at + i * refSize, refSize);
        const uint64_t vRef = plistReadBE(p + at + (count + i) * refSize, refSize);
        uint64_t kOff, vOff;
        if (!plistObjOffset(p, n, offsetSize, objects, table, kRef, kOff) ||
            !plistObjOffset(p, n, offsetSize, objects, table, vRef, vOff) ||
            kOff >= n - 32 || vOff >= n - 32 || (p[kOff] & 0xf0) != 0x50) return false;
        if (!plistNodeString(p, n, kOff, keyBuf, sizeof keyBuf)) {
            uint64_t kAt = kOff + 1, kLen = 0;
            if (!plistLength(p, n, kAt, p[kOff], kLen) || kLen > n - 32 - kAt) return false;
            continue;
        }
        fn(keyBuf, vOff);
    }
    return true;
}

int parseFrameRcOptions(const uint8_t *p, uint32_t n, qcomiris_vt_ll::FrameRcInput &out) {
    out = qcomiris_vt_ll::FrameRcInput{};
    uint32_t offsetSize, refSize; uint64_t objects, top, table, off;
    if (!plistMeta(p, n, offsetSize, refSize, objects, top, table)) return -12902;
    if (!plistObjOffset(p, n, offsetSize, objects, table, top, off)) return -12902;
    int parseErr = 0;
    bool sawRefL0 = false, sawRpsInfo = false;
    bool sawForceKey = false, sawUserFrameType = false, sawAttachDpb = false, sawNonRef = false;
    bool sawMarkLtr = false, sawLtrReplace = false, sawSliceQp = false, sawPocLsb = false, sawMaxPoc = false;
    if (!plistWalkDictAt(p, n, offsetSize, refSize, objects, table, off, [&](const char *k, uint64_t vOff) {
        if (parseErr) return;
        int64_t iv = 0;
        if (!strcmp(k, "ForceKeyFrame") || !strcmp(k, "EncoderForceKeyframe")) {
            if (sawForceKey || !plistNodeInt(p, n, vOff, iv)) { parseErr = -12902; return; }
            sawForceKey = true;
            if (iv != 0) out.forceKey = true;
        } else if (!strcmp(k, "UserFrameType")) {
            if (sawUserFrameType || !plistNodeInt(p, n, vOff, iv)) { parseErr = -12902; return; }
            sawUserFrameType = true;
            if (iv == 0 || iv == 3) out.forceKey = true;
        } else if (!strcmp(k, "AttachDPB")) {
            if (sawAttachDpb || !plistNodeInt(p, n, vOff, iv)) { parseErr = -12902; return; }
            sawAttachDpb = true;
            out.attachDpb = iv != 0;
        } else if (!strcmp(k, "RequestNonReferenceFrame")) {
            if (sawNonRef || !plistNodeInt(p, n, vOff, iv)) { parseErr = -12902; return; }
            sawNonRef = true;
            out.nonReference = iv != 0;
        } else if (!strcmp(k, "MarkCurrentFrameAsLTR")) {
            if (sawMarkLtr || !plistNodeInt(p, n, vOff, iv)) { parseErr = -12902; return; }
            sawMarkLtr = true;
            out.markLtr = iv != 0;
        } else if (!strcmp(k, "FrameNumForLTRToReplace")) {
            if (sawLtrReplace || !plistNodeInt(p, n, vOff, iv) || iv < -1) { parseErr = -12902; return; }
            sawLtrReplace = true;
            out.ltrReplaceFrame = iv;
        } else if (!strcmp(k, "SliceQP")) {
            if (sawSliceQp || !plistNodeInt(p, n, vOff, iv) || iv < 0 || iv > 63) { parseErr = -12902; return; }
            sawSliceQp = true;
            out.hasSliceQp = true;
            out.sliceQp = uint32_t(iv);
        } else if (!strcmp(k, "POCLsb")) {
            if (sawPocLsb || !plistNodeInt(p, n, vOff, iv) || iv < 0 || iv > 0xffffffffLL) { parseErr = -12902; return; }
            sawPocLsb = true;
            out.hasPocLsb = true;
            out.pocLsb = uint32_t(iv);
        } else if (!strcmp(k, "MaxPicOrderCntLsb")) {
            if (sawMaxPoc || !plistNodeInt(p, n, vOff, iv) || iv < 16 || iv > 65536 || (uint32_t(iv) & (uint32_t(iv) - 1u)) != 0) {
                parseErr = -12902; return;
            }
            sawMaxPoc = true;
            out.pocMask = uint32_t(iv) - 1u;
        } else if (!strcmp(k, "ReferenceL0")) {
            if (sawRefL0 || (p[vOff] & 0xf0) != 0xa0) { parseErr = -12902; return; }
            sawRefL0 = true;
            uint64_t aAt = vOff + 1, aCount = 0;
            if (!plistLength(p, n, aAt, p[vOff], aCount) || aCount > (n - 32 - aAt) / refSize ||
                aCount > 4u - out.refL0Count) {
                parseErr = -12902; return;
            }
            for (uint64_t ai = 0; ai < aCount; ++ai) {
                if (out.refL0Count >= 4u) { parseErr = -12902; return; }
                const uint64_t itemRef = plistReadBE(p + aAt + ai * refSize, refSize);
                uint64_t itemOff;
                if (!plistObjOffset(p, n, offsetSize, objects, table, itemRef, itemOff)) { parseErr = -12902; return; }
                bool gotDriverNum = false;
                if (!plistWalkDictAt(p, n, offsetSize, refSize, objects, table, itemOff, [&](const char *rk, uint64_t rvOff) {
                    if (parseErr) return;
                    int64_t rv = 0;
                    if (!strcmp(rk, "ReferenceFrameNumDriver")) {
                        if (gotDriverNum || !plistNodeInt(p, n, rvOff, rv) || rv < 0) { parseErr = -12902; return; }
                        out.refL0[out.refL0Count] = rv;
                        gotDriverNum = true;
                    }
                }) || parseErr || !gotDriverNum) { parseErr = -12902; return; }
                ++out.refL0Count;
            }
        } else if (!strcmp(k, "RPSInfo")) {
            if (sawRpsInfo || (p[vOff] & 0xf0) != 0xd0) { parseErr = -12902; return; }
            sawRpsInfo = true;
            bool hasSpsIdx = false, hasRpsData = false, sawNumNeg = false, sawDeltas = false;
            int64_t spsIdx = -1, rpsDataCount = -1;
            uint32_t parsedDeltas = 0;
            uint32_t rpsDataDeltas[qcomiris_vt_ll::FrameRcInput::kMaxRps] = {};
            if (!plistWalkDictAt(p, n, offsetSize, refSize, objects, table, vOff, [&](const char *rk, uint64_t rvOff) {
                if (parseErr) return;
                int64_t rv = 0;
                if (!strcmp(rk, "ShortTermRefPicSetIdx")) {
                    if (hasSpsIdx || !plistNodeInt(p, n, rvOff, rv) || rv < 0 || rv >= int64_t(qcomiris_vt_ll::FrameRcInput::kMaxRps)) {
                        parseErr = -12902; return;
                    }
                    hasSpsIdx = true;
                    spsIdx = rv;
                } else if (!strcmp(rk, "RPSData")) {
                    if (hasRpsData || (p[rvOff] & 0xf0) != 0xd0) { parseErr = -12902; return; }
                    hasRpsData = true;
                    if (!plistWalkDictAt(p, n, offsetSize, refSize, objects, table, rvOff, [&](const char *dk, uint64_t dvOff) {
                        if (parseErr) return;
                        int64_t dv = 0;
                        if (!strcmp(dk, "NumNegativePics")) {
                            if (sawNumNeg || !plistNodeInt(p, n, dvOff, dv) || dv < 0 ||
                                dv > int64_t(qcomiris_vt_ll::FrameRcInput::kMaxRps)) {
                                parseErr = -12902; return;
                            }
                            sawNumNeg = true;
                            rpsDataCount = dv;
                        } else if (!strcmp(dk, "DeltaPOCS0Minus1")) {
                            if (sawDeltas || (p[dvOff] & 0xf0) != 0xa0) { parseErr = -12902; return; }
                            sawDeltas = true;
                            uint64_t dAt = dvOff + 1, dCount = 0;
                            if (!plistLength(p, n, dAt, p[dvOff], dCount) || dCount > (n - 32 - dAt) / refSize ||
                                dCount > qcomiris_vt_ll::FrameRcInput::kMaxRps - parsedDeltas) {
                                parseErr = -12902; return;
                            }
                            uint64_t acc = 0;
                            for (uint64_t di = 0; di < dCount; ++di) {
                                if (parsedDeltas >= qcomiris_vt_ll::FrameRcInput::kMaxRps) { parseErr = -12902; return; }
                                const uint64_t dRef = plistReadBE(p + dAt + di * refSize, refSize);
                                uint64_t dOff;
                                if (!plistObjOffset(p, n, offsetSize, objects, table, dRef, dOff) ||
                                    !plistNodeInt(p, n, dOff, dv) || dv < 0 || dv > 0x7fffffffLL) {
                                    parseErr = -12902; return;
                                }
                                acc += uint64_t(dv) + 1u;
                                if (acc > 0xffffffffULL) { parseErr = -12902; return; }
                                rpsDataDeltas[parsedDeltas++] = uint32_t(acc);
                            }
                        }
                    })) { parseErr = -12902; return; }
                }
            })) { parseErr = -12902; return; }
            if (parseErr) return;
            if (hasRpsData) {
                if (rpsDataCount < 0 || uint32_t(rpsDataCount) != parsedDeltas) { parseErr = -12902; return; }
                out.hasRps = true;
                out.rpsCount = uint32_t(rpsDataCount);
                for (uint32_t di = 0; di < out.rpsCount; ++di) out.rpsDeltaBack[di] = rpsDataDeltas[di];
            } else if (hasSpsIdx) {
                // Without explicit RPSData (DeltaPOCS0Minus1), do not fabricate guessed unit-step
                // deltas that would falsely prune non-unit temporal-layer references; preserve live
                // history (bounded by DpbReport::kMaxEntries LRU eviction) until real RPSData is given.
                (void)spsIdx;
            }
        }
    })) return -12902;
    return parseErr;
}

int setEncoderCtrl(Session *s, uint32_t cid, uint32_t val) {
    uint32_t control[2] = {cid, val};
    const int r = ioctl(s, IocSCtrl, control, sizeof control, sizeof control);
    if (r) trace("encoder ctrl %#x=%u failed: %d", cid, val, r);
    return r;
}

struct EncPropSnapshot {
    uint64_t setMask;
    int64_t values[PropCount];
    int32_t profile;
    int32_t level;
    char profileName[sizeof Session::encProfileName];
    bool clientRc;
};

EncPropSnapshot snapshotEncoderProps(Session *s) {
    EncPropSnapshot snap = {};
    IOLockLock(s->lock);
    snap.setMask = s->encSet;
    memcpy(snap.values, s->encValue, sizeof snap.values);
    snap.profile = s->encProfile;
    snap.level = s->encLevel;
    memcpy(snap.profileName, s->encProfileName, sizeof snap.profileName);
    snap.clientRc = !s->tiles && s->encRcCfg.clientRateControl();
    IOLockUnlock(s->lock);
    return snap;
}

bool encSetIn(const EncPropSnapshot &snap, unsigned property) { return (snap.setMask >> property) & 1u; }
uint8_t encoderColorFrom(const EncPropSnapshot &snap, unsigned property) {
    return encSetIn(snap, property) ? uint8_t(snap.values[property] >> 16) : ColorUnspecified;
}
const char *encoderColorNameFrom(const EncPropSnapshot &snap, unsigned property) {
    for (const auto &c : EncoderColors) if (c.property == property && c.code == encoderColorFrom(snap, property)) return c.name;
    return nullptr;
}

// The frames between two key frames (HFI_PROP_MAX_GOP_FRAMES counts those after the key frame: the tables' 59 is a period of 60 at
// 30 a second), where MaxKeyFrameInterval is the period, 1 every frame a key frame; the shorter of it and the duration's.
uint32_t encoderGopFrom(const Session *s, const EncPropSnapshot &snap) {
    if (s->tiles) return 0;
    if (encSetIn(snap, PropAllowTemporalCompression) && !snap.values[PropAllowTemporalCompression]) return 0;
    int64_t period = encSetIn(snap, PropMaxKeyFrameInterval) ? snap.values[PropMaxKeyFrameInterval] >> 16 : 0;
    if (encSetIn(snap, PropMaxKeyFrameIntervalDuration) && snap.values[PropMaxKeyFrameIntervalDuration] > 0) {
        int64_t duration = snap.values[PropMaxKeyFrameIntervalDuration];
        if (duration > 3600LL << 16) duration = 3600LL << 16;
        const int64_t rate = encSetIn(snap, PropExpectedFrameRate) ? snap.values[PropExpectedFrameRate] : 30 << 16;
        const int64_t frames = (rate * duration + (1LL << 31)) >> 32;
        if (!period || frames < period) period = frames ? frames : 1;
    }
    if (period <= 0) return DefaultGop;
    return period > 0x7fffffff ? 0x7fffffffu : uint32_t(period - 1);
}

int setEncoderUniformQp(Session *s, uint32_t qp) {
    if (qp < qcomiris_vt_ll::kMinQpSm8550) qp = qcomiris_vt_ll::kMinQpSm8550;
    if (qp > qcomiris_vt_ll::kMaxQpSm8550) qp = qcomiris_vt_ll::kMaxQpSm8550;
    return setEncoderCtrl(s, IrisCidUniformFrameQp, qp);
}

// One property to the device: at once for those it takes while it streams, before the queues start for the others.
void pushEncoderProperty(Session *s, unsigned property, const EncPropSnapshot &snap) {
    const bool hevc = hevcSession(s);
    const int64_t value = snap.values[property];
    switch (property) {
    case PropConstantBitRate:
        if (snap.clientRc) break;
        setEncoderCtrl(s, CidBitrateMode, value > 0 ? 1 : 0);   // V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, _VBR
        [[fallthrough]];
    case PropAverageBitRate:
        if (snap.clientRc) break;
        if (value > 0) setEncoderCtrl(s, CidBitrate, value >> 16 > 245000000 ? 245000000u : uint32_t(value >> 16));
        break;
    case PropExpectedFrameRate: {
        uint32_t parm[51] = {};
        parm[0] = TypeOutputMplane;
        parm[3] = 1;
        parm[4] = uint32_t((value + (1 << 15)) >> 16);
        if (parm[4]) (void)ioctl(s, IocSParm, parm, sizeof parm, sizeof parm);
        [[fallthrough]];
    }
    case PropMaxKeyFrameInterval: case PropMaxKeyFrameIntervalDuration: case PropAllowTemporalCompression:
        if (!snap.clientRc) setEncoderCtrl(s, CidGopSize, encoderGopFrom(s, snap));
        break;
    case PropMinAllowedFrameQP: case PropMaxAllowedFrameQP: {
        const int64_t qp = value >> 16 < 1 ? 1 : value >> 16 > 51 ? 51 : value >> 16;
        setEncoderCtrl(s, property == PropMinAllowedFrameQP ? (hevc ? CidHevcMinQp : CidH264MinQp) : hevc ? CidHevcMaxQp : CidH264MaxQp, uint32_t(qp));
        break;
    }
    case PropSpeedOverQuality: setEncoderCtrl(s, IrisCidSpeedOverQuality, value != 0); break;
    case PropProfileLevel:
        setEncoderCtrl(s, hevc ? CidHevcProfile : CidH264Profile, uint32_t(snap.profile));
        if (snap.level >= 0) setEncoderCtrl(s, hevc ? CidHevcLevel : CidH264Level, uint32_t(snap.level));
        break;
    case PropH264EntropyMode: if (!hevc) setEncoderCtrl(s, CidH264EntropyMode, value != 0); break;   // CAVLC 0, CABAC 1
    // kVTCompressionPropertyKey_Quality, 0.0 (lowest) to 1.0, on V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY's scale, 1 (lowest) to 100.
    case PropQuality: {
        const int64_t quality = (value * 100 + (1 << 15)) >> 16;
        setEncoderCtrl(s, CidBitrateMode, 2);   // V4L2_MPEG_VIDEO_BITRATE_MODE_CQ
        setEncoderCtrl(s, CidConstantQuality, uint32_t(quality < 1 ? 1 : quality > 100 ? 100 : quality));
        break;
    }
    // The quantizer of every picture, within the device's range (msm_vidc_kalama.c, I_FRAME_QP: 1 to 51).
    case PropInitialQpI:
        setEncoderCtrl(s, CidFrameRcEnable, 0);
        setEncoderCtrl(s, CidHevcIFrameQp, uint32_t(value >> 16 < 1 ? 1 : value >> 16 > 51 ? 51 : value >> 16));
        break;
    case PropColorPrimaries: case PropTransferFunction: case PropYCbCrMatrix:
        setEncoderCtrl(s, IrisCidColorDescription, uint32_t(encoderColorFrom(snap, PropColorPrimaries)) << 16 |
                       uint32_t(encoderColorFrom(snap, PropTransferFunction)) << 8 | encoderColorFrom(snap, PropYCbCrMatrix));
        break;
    default: break;
    }
}

int applyEncoderControls(Session *s, const qcomiris_vt_ll::SessionRcConfig &rcCfg, const EncPropSnapshot &snap) {
    setEncoderCtrl(s, CidBFrames, 0);   // emitEncoded() emits invalid DTS (no frame reordering)
    if (s->tiles) {
        setEncoderCtrl(s, CidGopSize, encoderGopFrom(s, snap));
        setEncoderCtrl(s, CidBitrateMode, 2);   // V4L2_MPEG_VIDEO_BITRATE_MODE_CQ: no picture has a rate to keep
    }
    for (unsigned i = 0; i < PropCount; ++i) if (snap.setMask & (1ull << i)) pushEncoderProperty(s, i, snap);
    if (snap.clientRc) {
        int r = setEncoderCtrl(s, CidFrameRcEnable, 0);   // HFI_RC_OFF: macOS VCPRateControlSession owns per-frame QP
        if (r) return r;
        const uint32_t ltr = rcCfg.ltrSlotCount();
        if (ltr) {
            r = setEncoderCtrl(s, CidLtrCount, ltr);
            if (r) return r;
        }
        r = setEncoderUniformQp(s, qcomiris_vt_ll::kDefaultQpSm8550);
        if (r) return r;
        if (rcCfg.hfiLayerCount() >= 2u) {
            if (hevcSession(s)) {
                r = setEncoderCtrl(s, CidHevcHierCodingType, 1);
                if (r) return r;
                r = setEncoderCtrl(s, CidHevcHierCodingLayer, 1);   // IrisSession adds +1 -> 2 HFI layers
                if (r) return r;
            } else {
                r = setEncoderCtrl(s, CidH264HierCoding, 1);
                if (r) return r;
                r = setEncoderCtrl(s, CidH264HierCodingType, 1);
                if (r) return r;
                r = setEncoderCtrl(s, CidH264HierCodingLayer, 1);   // IrisSession adds +1 -> 2 HFI layers
                if (r) return r;
            }
        }
    } else if (!s->tiles && rcCfg.useLongTermRef) {
        const uint32_t ltr = rcCfg.ltrSlotCount();
        if (ltr) {
            const int r = setEncoderCtrl(s, CidLtrCount, ltr);
            if (r) return r;
        }
    }
    return 0;
}

// A profile and level by name ("H264_High_4_1", "HEVC_Main_AutoLevel") as V4L2's values; no level (-1): the firmware's choice.
bool profileLevel(const Session *s, const char *name, int32_t &profile, int32_t &level) {
    static const struct { const char *name; bool hevc; int32_t profile; } profiles[] = {
        {"H264_ConstrainedBaseline_", false, 1}, {"H264_Baseline_", false, 0}, {"H264_Main_", false, 2}, {"H264_ConstrainedHigh_", false, 17},
        {"H264_High_", false, 4}, {"HEVC_Main_", true, 0},
        {"HEVC_Main10_", true, 0},   // the raw input's bit depth decides (msm_vidc_adjust_profile)
        {"HEVC_MainStill_", true, 0},   // a tile session's; the device codes 8-bit HEVC as Main, as its driver does (same)
    };
    static const char *const h264Levels[] = {"1_0", "1B", "1_1", "1_2", "1_3", "2_0", "2_1", "2_2", "3_0", "3_1", "3_2", "4_0", "4_1",
                                             "4_2", "5_0", "5_1", "5_2", "6_0"};
    static const char *const hevcLevels[] = {"1_0", "2_0", "2_1", "3_0", "3_1", "4_0", "4_1", "5_0", "5_1", "5_2", "6_0", "6_1", "6_2"};
    for (const auto &p : profiles) {
        const size_t length = strlen(p.name);
        if (p.hevc != hevcSession(s) || strncmp(name, p.name, length)) continue;
        profile = p.profile;
        level = -1;
        if (!strcmp(name + length, "AutoLevel")) return true;
        if (!p.hevc) {
            for (unsigned i = 0; i < sizeof h264Levels / sizeof h264Levels[0]; ++i)
                if (!strcmp(name + length, h264Levels[i])) { level = int32_t(i); return true; }
        } else {
            for (unsigned i = 0; i < sizeof hevcLevels / sizeof hevcLevels[0]; ++i)
                if (!strcmp(name + length, hevcLevels[i])) { level = int32_t(i); return true; }
        }
        return false;
    }
    return false;
}

// A property's value from the plist node at `off` of (p, n).
int setEncoderProperty(Session *s, const char *name, const uint8_t *p, uint32_t n, uint64_t off) {
    unsigned property = 0;
    while (property < PropCount && strcmp(EncoderProperties[property].name, name)) ++property;
    if (property >= propertyCount(s) || (s->tiles && isLowLatencyRcProperty(property))) return -12900;   // kVTPropertyNotSupportedErr
    char text[sizeof s->encProfileName];
    int64_t value = 0;
    int32_t profile = 0, level = -1;
    bool setProfile = false;
    if (isLowLatencyRcProperty(property)) {
        int64_t iv = 0;
        if (!plistNodeInt(p, n, off, iv) || iv < 0 || iv > (INT64_MAX >> 16)) return -12902;
        value = iv << 16;
    } else if (property == PropProfileLevel) {
        if (!plistNodeString(p, n, off, text, sizeof text) || !profileLevel(s, text, profile, level)) return -12902;
        setProfile = true;
    } else if (property == PropH264EntropyMode) {
        if (!plistNodeString(p, n, off, text, sizeof text)) return -12902;
        value = strcmp(text, "CAVLC") ? 1 << 16 : 0;
    } else if (property >= PropColorPrimaries && property <= PropYCbCrMatrix) {
        if (!plistNodeString(p, n, off, text, sizeof text)) return -12902;
        for (const auto &c : EncoderColors) if (c.property == property && !strcmp(c.name, text)) value = int64_t(c.code) << 16;
        if (!value) value = ColorUnspecified << 16;   // one the stream has no code for
    } else if (!plistNodeFixed(p, n, off, value) || value < 0) {
        // One of those without effect may be of any type.
        if (property <= PropYCbCrMatrix || property == PropQuality || property == PropInitialQpI) return -12902;
        value = 0;
    }
    EncPropSnapshot snap = {};
    IOLockLock(s->lock);
    if (isLowLatencyRcProperty(property)) {
        if (s->outputStreaming || s->encRcLocked) { IOLockUnlock(s->lock); return -12902; }
        (void)s->encRcCfg.applyProperty(name, value != 0, value >> 16);
        if (property == PropNumberOfTemporalLayers) value = int64_t(s->encRcCfg.temporalLayers) << 16;
    } else if (setProfile) {
        s->encProfile = profile;
        s->encLevel = level;
        strlcpy(s->encProfileName, text, sizeof s->encProfileName);
    }
    s->encValue[property] = value;
    s->encSet |= 1ull << property;
    const bool isOpen = s->open;
    snap.setMask = s->encSet;
    memcpy(snap.values, s->encValue, sizeof snap.values);
    snap.profile = s->encProfile;
    snap.level = s->encLevel;
    memcpy(snap.profileName, s->encProfileName, sizeof snap.profileName);
    snap.clientRc = !s->tiles && s->encRcCfg.clientRateControl();
    IOLockUnlock(s->lock);
    if (isOpen) pushEncoderProperty(s, property, snap);
    return 0;
}

// eset: one property by ,key and ,val; a value left out gives the property's default back.
int setEncoderProperty(Session *s, const uint8_t *m, uint32_t n) {
    Param key, val;
    char name[64] = "";
    uint64_t off;
    if (!param(m, n, cc(",key"), key) || !plistString(key.value, key.size, name, sizeof name)) return -12902;
    if (!param(m, n, cc(",val"), val)) {
        unsigned property = 0;
        while (property < PropCount && strcmp(EncoderProperties[property].name, name)) ++property;
        if (property < PropCount) {
            if (isLowLatencyRcProperty(property) && s->tiles) return -12900;
            IOLockLock(s->lock);
            if (isLowLatencyRcProperty(property)) {
                if (s->outputStreaming || s->encRcLocked) { IOLockUnlock(s->lock); return -12902; }
                (void)s->encRcCfg.applyProperty(name, false, 0);
            }
            s->encSet &= ~(1ull << property);
            IOLockUnlock(s->lock);
        }
        return 0;
    }
    return plistTop(val.value, val.size, off) ? setEncoderProperty(s, name, val.value, val.size, off) : -12902;
}

// emul: a dictionary of them (,pro or legacy ,prp/,val), the first error answered.
int setEncoderProperties(Session *s, const uint8_t *m, uint32_t n) {
    Param pro;
    int error = 0;
    if (!param(m, n, cc(",pro"), pro) && !param(m, n, cc(",prp"), pro) && !param(m, n, cc(",val"), pro)) return -12902;
    if (!plistEachEntry(pro.value, pro.size, [&](const char *name, uint64_t off) {
        const int e = setEncoderProperty(s, name, pro.value, pro.size, off);
        if (e) trace("encoder property %s: %d", name, e);
        if (!error) error = e;
    })) return -12902;
    return error;
}

// ecop: a property's value, the device's own where the client set none; -1: none to give.
int encoderProperty(Session *s, const char *name, Plist &p) {
    unsigned property = 0;
    while (property < PropCount && strcmp(EncoderProperties[property].name, name)) ++property;
    if (property >= propertyCount(s) || (s->tiles && isLowLatencyRcProperty(property))) return -1;
    const EncPropSnapshot snap = snapshotEncoderProps(s);
    if (!encSetIn(snap, property)) switch (property) {
    case PropAverageBitRate: return p.integer(DefaultBitRate);
    case PropExpectedFrameRate: return p.integer(30);
    case PropMaxKeyFrameInterval: return p.integer(DefaultGop + 1);
    case PropAllowFrameReordering: case PropAllowOpenGOP: case PropSpeedOverQuality: return p.boolean(false);
    case PropAllowTemporalCompression: return p.boolean(true);
    case PropEnableUserRef: case PropUseLongTermRef: return p.boolean(false);
    case PropNumberOfTemporalLayers: return p.integer(0);
    case PropProfileLevel: return p.string(hevcSession(s) ? "HEVC_Main_AutoLevel" : "H264_High_AutoLevel");
    case PropH264EntropyMode: return hevcSession(s) ? -1 : p.string("CABAC");
    default: return -1;
    }
    if (property == PropProfileLevel) return p.string(snap.profileName);
    if (property == PropH264EntropyMode) return p.string(snap.values[property] ? "CABAC" : "CAVLC");
    if (property >= PropColorPrimaries && property <= PropYCbCrMatrix) {
        const char *color = encoderColorNameFrom(snap, property);
        return color ? p.string(color) : -1;
    }
    return EncoderProperties[property].type == 'b' ? p.boolean(snap.values[property] != 0) : p.fixed16(uint64_t(snap.values[property]));
}
#endif
constexpr uint32_t MaxGuestMessage = 16384;

// Atoms written as FigAtomWriter does: 32-bit big-endian size, type, body.
class AtomOut {
public:
    AtomOut(uint8_t *buffer, uint32_t capacity) : out(buffer), cap(capacity) {}
    uint32_t begin(uint32_t type) { const uint32_t at = len; uint8_t h[8] = {}; put32(h + 4, type); bytes(h, 8); return at; }
    void end(uint32_t at) { if (good) put32(out + at, len - at); }
    void leaf(uint32_t type, const void *data, uint32_t n) { const uint32_t at = begin(type); bytes(data, n); end(at); }
    void bytes(const void *data, uint32_t n) {
        if (!good || len + n > cap) { good = false; return; }
        memcpy(out + len, data, n);
        len += n;
    }
    bool ok() const { return good; }
    uint32_t size() const { return len; }
private:
    uint8_t *out;
    uint32_t cap, len = 0;
    bool good = true;
};

// A property list of one object (a bool, integer, ASCII string or data), as the atom leaves carry them.
uint32_t tinyPlist(uint8_t *out, uint32_t capacity, char kind, const void *data, uint32_t n) {
    uint32_t at = 0;
    auto put = [&](const void *src, uint32_t count) { if (at + count <= capacity) memcpy(out + at, src, count); at += count; };
    auto byte = [&](uint8_t b) { put(&b, 1); };
    put("bplist00", 8);
    if (kind == 'b') byte(n ? 0x09 : 0x08);
#ifdef QCOM_IRIS_ENABLE_ENCODER
    else if (kind == 'i') {
        byte(0x13);
        uint8_t be[8];
        int64_t val = 0;
        if (data && n >= 8) memcpy(&val, data, 8);
        put64(be, uint64_t(val));
        put(be, 8);
    }
#endif
    else {
        const uint8_t high = kind == 's' ? 0x50 : 0x40;
        if (n < 15) byte(uint8_t(high | n));
        else if (n < 256) { byte(uint8_t(high | 0x0f)); byte(0x10); byte(uint8_t(n)); }
        else { byte(uint8_t(high | 0x0f)); byte(0x11); byte(uint8_t(n >> 8)); byte(uint8_t(n)); }
        put(data, n);
    }
    const uint32_t table = at;
    byte(8);   // the one object's offset
    uint8_t trailer[32] = {};
    trailer[6] = 1;
    trailer[7] = 1;
    put64(trailer + 8, 1);
    put64(trailer + 24, table);
    put(trailer, 32);
    return at <= capacity ? at : 0;
}

void plistLeaf(AtomOut &a, uint32_t type, char kind, const void *data, uint32_t n) {
    uint8_t buffer[512];
    const uint32_t size = tinyPlist(buffer, sizeof buffer, kind, data, n);
    if (size) a.leaf(type, buffer, size);
    else a.leaf(type, nullptr, 0);
}
void stringKey(AtomOut &a, const char *key) { plistLeaf(a, cc("strk"), 's', key, uint32_t(strlen(key))); }

// A CMTime of a 'para' (value, timescale, flags, epoch; big endian) as CMTime's own memory (little endian).
void cmTimeLittle(const uint8_t *big, uint8_t *little) {
    const uint64_t value = be64(big), epoch = be64(big + 16);
    const uint32_t scale = be32(big + 8), flags = be32(big + 12);
    memcpy(little, &value, 8);
    memcpy(little + 8, &scale, 4);
    memcpy(little + 12, &flags, 4);
    memcpy(little + 16, &epoch, 8);
}

bool hevcSession(const Session *s) { return s->codec == cc("hvc1") || s->codec == cc("hev1"); }

// The avcC or hvcC of the session's parameter sets.
uint32_t configurationRecord(const Session *s, uint8_t *out, uint32_t capacity) {
    if (!hevcSession(s)) {
        if (s->spsSize < 4 || !s->ppsSize || 11 + s->spsSize + s->ppsSize > capacity) return 0;
        uint32_t at = 0;
        out[at++] = 1; out[at++] = s->sps[1]; out[at++] = s->sps[2]; out[at++] = s->sps[3];
        out[at++] = 0xff;   // 4-byte NAL lengths
        out[at++] = 0xe1;   // one SPS
        out[at++] = uint8_t(s->spsSize >> 8); out[at++] = uint8_t(s->spsSize);
        memcpy(out + at, s->sps, s->spsSize); at += s->spsSize;
        out[at++] = 1;
        out[at++] = uint8_t(s->ppsSize >> 8); out[at++] = uint8_t(s->ppsSize);
        memcpy(out + at, s->pps, s->ppsSize); at += s->ppsSize;
        return at;
    }
    // hvcC: the general profile, tier, level and their flags straight from the SPS's profile_tier_level (bytes 3-14 after the
    // two-byte NAL header and the byte of IDs), 4:2:0 8-bit, 4-byte NAL lengths, then the VPS, SPS and PPS arrays.
    if (s->spsSize < 15 || !s->vpsSize || !s->ppsSize || 23 + 15 + s->vpsSize + s->spsSize + s->ppsSize > capacity) return 0;
    uint32_t at = 0;
    out[at++] = 1;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    // Strip Annex-B emulation prevention bytes (00 00 03 -> 00 00) from SPS RBSP bytes 0..12 before copying general PTL.
    uint8_t rbsp[13] = {};
    uint32_t rbspLen = 0, zeros = 0;
    for (uint32_t i = 2; i < s->spsSize && rbspLen < sizeof rbsp; ++i) {
        const uint8_t b = s->sps[i];
        if (zeros == 2 && b == 3) { zeros = 0; continue; }
        rbsp[rbspLen++] = b;
        zeros = b == 0 ? zeros + 1 : 0;
    }
    if (rbspLen < sizeof rbsp) return 0;
    memcpy(out + at, rbsp + 1, 12); at += 12;
#else
    memcpy(out + at, s->sps + 3, 12); at += 12;   // profile space/tier/idc, compatibility flags, constraint flags, level
#endif
    out[at++] = 0xf0; out[at++] = 0x00;            // min_spatial_segmentation_idc 0
    out[at++] = 0xfc;                              // parallelismType 0
    out[at++] = 0xfd;                              // chroma_format_idc 1
#ifdef QCOM_IRIS_ENABLE_ENCODER
    const uint8_t depth = s->encTenBit ? 0xfa : 0xf8;
#else
    const uint8_t depth = 0xf8;
#endif
    out[at++] = depth;                             // bit_depth_luma_minus8
    out[at++] = depth;                             // bit_depth_chroma_minus8
    out[at++] = 0; out[at++] = 0;                  // avgFrameRate 0
    out[at++] = 0x0f;                              // constantFrameRate 0, numTemporalLayers 1, temporalIdNested 1, length 4
    out[at++] = 3;
    const struct { uint8_t type; const uint8_t *nal; uint32_t size; } arrays[3] = {
        {32, s->vps, s->vpsSize}, {33, s->sps, s->spsSize}, {34, s->pps, s->ppsSize}};
    for (const auto &a : arrays) {
        out[at++] = uint8_t(0x80 | a.type);
        out[at++] = 0; out[at++] = 1;
        out[at++] = uint8_t(a.size >> 8); out[at++] = uint8_t(a.size);
        memcpy(out + at, a.nal, a.size); at += a.size;
    }
    return at;
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
// The colors in the format description, as Apple's encoder puts them there beside the stream's own (kCMFormatDescriptionExtension_).
constexpr struct { unsigned property; const char *key; } ColorExtensions[] = {
    {PropColorPrimaries, "CVImageBufferColorPrimaries"}, {PropTransferFunction, "CVImageBufferTransferFunction"},
    {PropYCbCrMatrix, "CVImageBufferYCbCrMatrix"},
};
#endif

// Efds: the guest makes the stream's format description (and answers with it, which this host does not need).
bool describeToGuest(Session *s) {
    uint8_t record[1024];
    const uint32_t recordSize = configurationRecord(s, record, sizeof record);
    if (!recordSize) { failed(80, int32_t(s->spsSize)); return false; }
    Plist *p = new Plist();
    uint8_t *message = static_cast<uint8_t *>(IOMallocZero(4096));
    bool sent = false;
    if (p && message) {
        const int atomKeys[1] = {p->string(hevcSession(s) ? "hvcC" : "avcC")};
        const int atomValues[1] = {p->data(record, recordSize)};
        int keys[8] = {p->string("FormatName"), p->string("SampleDescriptionExtensionAtoms")};
        int values[8] = {p->string(hevcSession(s) ? "HEVC" : "H.264"), p->dict(atomKeys, atomValues, 1)};
        uint32_t count = 2;
#ifdef QCOM_IRIS_ENABLE_ENCODER
        const EncPropSnapshot snap = snapshotEncoderProps(s);
        for (const auto &c : ColorExtensions)
            if (const char *name = encoderColorNameFrom(snap, c.property)) { keys[count] = p->string(c.key); values[count++] = p->string(name); }
        keys[count] = p->string("FullRangeVideo"); values[count++] = p->boolean(s->encFullRange > 0);
#endif
        const int extensions = p->dict(keys, values, count);
        const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
        Writer w(message, 4096);
        w.header(s->tileSession() ? cc("TEcd") : cc("Efds"), FlagHostRequest, s->uuid, request);
        w.s32(cc(",cod"), int32_t(s->codec));
        w.s32(cc(",wdt"), int32_t(s->width));
        w.s32(cc(",hgt"), int32_t(s->height));
        w.plist(cc(",ext"), *p, extensions);
        sent = hostRequest(s, w, message, request) && !s->replyError;
        if (!sent) failed(81, s->replyError);
    }
    delete p;
    if (message) IOFree(message, 4096);
    return sent;
}

// Eemt: one coded frame (length-prefixed NAL units), or a frame dropped (data null).
#ifdef QCOM_IRIS_ENABLE_ENCODER
void emitEncodedDrop(Session *s, const Session::Frame &f, int32_t error);

bool emitEncoded(Session *s, const Session::Frame &f, const uint8_t *data, uint32_t size, bool key, int32_t error,
                 const qcomiris_vt_ll::DpbReport *dpb = nullptr) {
    if (s->tiles && !data) {   // the guest takes no tile without a sample buffer: ecti's answer tells
        s->tileLost = true;
        __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
        if (error) __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
        failed(99, error);
        return false;
    }
    const uint32_t overhead = (dpb && dpb->count) ? 24576u : 4096u;
    const bool capOk = size <= UINT32_MAX - overhead;
    const uint32_t capacity = capOk ? (size + overhead) : 0u;
    uint8_t *sbuf = capOk ? static_cast<uint8_t *>(IOMalloc(capacity)) : nullptr;
#else
void emitEncoded(Session *s, const Session::Frame &f, const uint8_t *data, uint32_t size, bool key, int32_t error) {
    const uint32_t capacity = size + 4096;
    uint8_t *sbuf = static_cast<uint8_t *>(IOMalloc(capacity));
#endif
    uint8_t *message = static_cast<uint8_t *>(IOMalloc(MaxGuestMessage));
    if (!sbuf || !message) {
        if (sbuf) IOFree(sbuf, capacity);
        if (message) IOFree(message, MaxGuestMessage);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (s->tiles) {
            s->tileLost = true;
            __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
            __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
        } else {
            if (f.lowlat) {
                IOLockLock(s->lock);
                s->encFailed = true;
                IOLockUnlock(s->lock);
            }
            // Stack-only drop notification so the guest callback never hangs under OOM.
            emitEncodedDrop(s, f, -12912);
        }
        return false;
#else
        return;
#endif
    }
    uint32_t sbufSize = 0;
    if (data) {
        AtomOut a(sbuf, capacity);
        const uint32_t top = a.begin(cc("sbuf"));
        uint8_t pts[24], duration[24], timing[72] = {};
        cmTimeLittle(f.pts, pts);
        cmTimeLittle(f.duration, duration);
        a.leaf(cc("opts"), pts, 24);
        memcpy(timing, duration, 24);
        memcpy(timing + 24, pts, 24);   // decode time: invalid (no reordering)
        a.leaf(cc("stia"), timing, 72);
        a.leaf(cc("sdat"), data, size);
        const uint32_t one = 1;
        a.leaf(cc("nsmp"), &one, 4);
        a.leaf(cc("ssiz"), &size, 4);
        const uint32_t fdsc = a.begin(cc("fdsc"));
        const uint32_t media = cc("vide"), codec = s->codec;
        const int32_t dimensions[2] = {int32_t(s->width), int32_t(s->height)};
        a.leaf(cc("mdia"), &media, 4);   // little endian, as CoreMedia keeps a FourCC
        a.leaf(cc("vdim"), dimensions, 8);
        a.leaf(cc("codc"), &codec, 4);
        uint8_t record[1024];
        const uint32_t recordSize = configurationRecord(s, record, sizeof record);
        const uint32_t extn = a.begin(cc("extn"));
        const uint32_t dict = a.begin(cc("dict"));
        const uint32_t entry = a.begin(cc("keyv"));
        stringKey(a, "SampleDescriptionExtensionAtoms");
        const uint32_t atoms = a.begin(cc("dict"));
        const uint32_t atomEntry = a.begin(cc("keyv"));
        stringKey(a, hevcSession(s) ? "hvcC" : "avcC");
        plistLeaf(a, cc("datv"), 'd', record, recordSize);
        a.end(atomEntry);
        a.end(atoms);
        a.end(entry);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        const EncPropSnapshot snap = snapshotEncoderProps(s);
        for (const auto &c : ColorExtensions) {
            const char *name = encoderColorNameFrom(snap, c.property);
            if (!name) continue;
            const uint32_t color = a.begin(cc("keyv"));
            stringKey(a, c.key);
            plistLeaf(a, cc("strk"), 's', name, uint32_t(strlen(name)));   // a string value's leaf is a string key's
            a.end(color);
        }
        const uint32_t range = a.begin(cc("keyv"));
        stringKey(a, "FullRangeVideo");
        plistLeaf(a, cc("bulv"), 'b', nullptr, s->encFullRange > 0);
        a.end(range);
#endif
        a.end(dict);
        a.end(extn);
        a.end(fdsc);
        const uint32_t sary = a.begin(cc("sary"));
        const uint32_t array = a.begin(cc("aray"));
        // A sync sample has no NotSync at all (WebRTC and others test for the key, not its value).
        const uint32_t attachments = a.begin(cc("dict"));
        if (!key) {
            const uint32_t notSync = a.begin(cc("keyv"));
            stringKey(a, "NotSync");
            plistLeaf(a, cc("bulv"), 'b', nullptr, 1);
            a.end(notSync);
        }
        const uint32_t depends = a.begin(cc("keyv"));
        stringKey(a, "DependsOnOthers");
        plistLeaf(a, cc("bulv"), 'b', nullptr, key ? 0 : 1);
        a.end(depends);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (dpb && dpb->count > 0) {
            auto putIntEntry = [&](const char *k, int64_t val) {
                const uint32_t kv = a.begin(cc("keyv"));
                stringKey(a, k);
                plistLeaf(a, cc("nmbv"), 'i', &val, 8);
                a.end(kv);
            };
            // Minimal non-empty placeholder sub-dicts matching VCPRateControlSession key presence checks;
            // exact field-level consumption on macOS guest remains pending physical hardware validation.
            auto putNonEmptySubDict = [&](const char *k) {
                const uint32_t kv = a.begin(cc("keyv"));
                stringKey(a, k);
                const uint32_t sd = a.begin(cc("dict"));
                const uint32_t skv = a.begin(cc("keyv"));
                stringKey(a, "v");
                int64_t zero = 0;
                plistLeaf(a, cc("nmbv"), 'i', &zero, 8);
                a.end(skv);
                a.end(sd);
                a.end(kv);
            };
            const uint32_t dpbKv = a.begin(cc("keyv"));
            stringKey(a, "DecodedPictureBuffer");
            const uint32_t dpbDict = a.begin(cc("dict"));
            putIntEntry("NumberOfReferenceFrames", int64_t(dpb->wireNumberOfReferenceFrames()));
            const uint32_t refsKv = a.begin(cc("keyv"));
            stringKey(a, "DPBReferenceFrames");
            const uint32_t refsArr = a.begin(cc("aray"));
            for (uint32_t di = 0; di < dpb->count; ++di) {
                const uint32_t fd = a.begin(cc("dict"));
                putIntEntry("FrameNumber", int64_t(dpb->entries[di].frameNumber));
                putIntEntry("ReferenceType", int64_t(dpb->entries[di].refType));
                putNonEmptySubDict("SWRCMetaData");
                putNonEmptySubDict("OriginalBuffer");
                putNonEmptySubDict("RVRABuffer");
                a.end(fd);
            }
            a.end(refsArr);
            a.end(refsKv);
            a.end(dpbDict);
            a.end(dpbKv);
        }
#endif
        a.end(attachments);
        a.end(array);
        a.end(sary);
        a.end(top);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (!a.ok()) {
            failed(82, int32_t(size));
            error = -12902;
            if (f.lowlat) {
                IOLockLock(s->lock);
                s->encFailed = true;
                IOLockUnlock(s->lock);
            }
        } else {
            sbufSize = a.size();
        }
#else
        if (!a.ok()) { failed(82, int32_t(size)); error = -12902; }
        else sbufSize = a.size();
#endif
    }
    // The head parameters, then the sample buffer in pieces of what fits a message.
    const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
    uint32_t sent = 0;
    bool first = true;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    bool emitOk = false;
#endif
    for (;;) {
        Writer w(message, MaxGuestMessage);
        const uint32_t room = first ? MaxGuestMessage - 48 - 24 - 20 - 20 - 32 - 16 : MaxGuestMessage - 48 - 16;
        const uint32_t chunk = sbufSize - sent < room ? sbufSize - sent : room;
        const bool last = sent + chunk == sbufSize;
        w.header(s->tileSession() ? cc("TEem") : cc("Eemt"), last ? FlagHostRequest : 0x10, s->uuid, last ? request : 0);
        if (first) {
            w.s64(s->tileSession() ? cc(",til") : cc(",frm"), f.frame);
            w.s32(cc(",err"), error);
            w.u32(cc(",efl"), error ? 3 : 1);   // kVTEncodeInfo_Asynchronous, | FrameDropped
            w.uuid(cc(",uui"), f.uuid);
        }
        if (chunk) {
            uint8_t prefix[16];
            put32(prefix, 16 + chunk);
            put32(prefix + 4, cc("para"));
            put32(prefix + 8, cc(",sbf"));
            put32(prefix + 12, cc("=sbf"));
            if (w.size() + 16 + chunk <= MaxGuestMessage) {
                memcpy(message + w.size(), prefix, 16);
                memcpy(message + w.size() + 16, sbuf + sent, chunk);
            }
        }
        const uint32_t length = w.size() + (chunk ? 16 + chunk : 0);
        sent += chunk;
        first = false;
        if (last) {
            // The final piece is the host's request: sent and waited for as one.
            IOLockLock(s->lock);
            s->awaitedRequest = request;
            s->replied = false;
            IOLockUnlock(s->lock);
            vt_host_replies = vt_host_replies + 1;
            s->client->send(s->client->transport, message, length);
            IOLockLock(s->lock);
            AbsoluteTime deadline;
            clock_interval_to_deadline(2000, kMillisecondScale, &deadline);
            while (!s->replied && !s->stopping)
                if (IOLockSleepDeadline(s->lock, &s->replied, deadline, THREAD_UNINT) == THREAD_TIMED_OUT) break;
            const bool replied = s->replied;
#ifdef QCOM_IRIS_ENABLE_ENCODER
            const int32_t replyErr = s->replyError;
            if (f.lowlat && (!replied || error || replyErr)) s->encFailed = true;
#endif
            s->awaitedRequest = 0;
            IOLockUnlock(s->lock);
#ifdef QCOM_IRIS_ENABLE_ENCODER
            const bool ok = replied && !error && !replyErr;
            if (ok) {
                vt_host_frames_out = vt_host_frames_out + 1;
                emitOk = true;
                __atomic_fetch_add(&vt_host_enc_frames_out, 1u, __ATOMIC_RELAXED);
                if (f.lowlat)
                    __atomic_fetch_add(&vt_host_enc_lowlat_frames, 1u, __ATOMIC_RELAXED);
            } else {
                __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
                if (!data || sbufSize == 0 || !replied || replyErr != 0)
                    __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
            }
#else
            if (replied && !error) vt_host_frames_out = vt_host_frames_out + 1;
#endif
            if (!replied) failed(83, int32_t(request));
#ifdef QCOM_IRIS_ENABLE_ENCODER
            if (s->tiles && (!replied || replyErr)) s->tileLost = true;
#endif
            break;
        }
        vt_host_replies = vt_host_replies + 1;
        s->client->send(s->client->transport, message, length);
    }
    IOFree(sbuf, capacity);
    IOFree(message, MaxGuestMessage);
#ifdef QCOM_IRIS_ENABLE_ENCODER
    return emitOk;
#endif
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
void retireFrame(Session *s, Session::Frame *f);

// The raw input: NV12 (420v, 420f), and for HEVC P010 (x420, xf20) too, Qualcomm's MSM_VIDC_FMT_P010 with the value in the top 10 bits.
bool tenBitFormat(uint32_t format) { return format == cc("x420") || format == cc("xf20"); }
bool fullRangeFormat(uint32_t format) { return format == cc("420f") || format == cc("xf20"); }
bool encoderFormat(const Session *s, uint32_t format) {
    return format == cc("420v") || format == cc("420f") || (hevcSession(s) && tenBitFormat(format));
}

// Both queues set up and streaming, for the first frame's pixel format: the client's properties come between esta and then, and
// the device takes the profile, the frame rate and the color description only before its queues stream. 0 or the device's errno.
int startEncoderQueues(Session *s, uint32_t format) {
    const bool full = fullRangeFormat(format);
    const uint32_t width = s->width, height = s->height;
    V4l2Format f = {};
    f.type = TypeOutputMplane;
    f.width = width;
    f.height = height;
    f.pixelformat = s->encTenBit ? cc("010P") : cc("21VN");   // V4L2_PIX_FMT_P010, _NV12
    f.num_planes = 1;
    f.quantization = full ? QuantizationFullRange : QuantizationLimRange;
    int r = ioctl(s, IocSFmt, &f, sizeof f, sizeof f);
    if (r) { failed(92, r); return r; }
    s->encStride = f.planes[0].bytesperline;
    s->encScanline = f.height;
    s->encFullRange = full;
    IOLockLock(s->lock);
    s->encRcLocked = true;
    const qcomiris_vt_ll::SessionRcConfig rcCfg = s->encRcCfg;
    EncPropSnapshot snap = {};
    snap.setMask = s->encSet;
    memcpy(snap.values, s->encValue, sizeof snap.values);
    snap.profile = s->encProfile;
    snap.level = s->encLevel;
    memcpy(snap.profileName, s->encProfileName, sizeof snap.profileName);
    snap.clientRc = !s->tiles && rcCfg.clientRateControl();
    IOLockUnlock(s->lock);
    r = applyEncoderControls(s, rcCfg, snap);
    if (r) { failed(92, r); return r; }
    // A client that names no frame rate: the bits by the frames' times, Qualcomm's own default (TIME_DELTA_BASED_RC).
    setEncoderCtrl(s, IrisCidTimeDeltaRateControl, !snap.clientRc && !encSetIn(snap, PropExpectedFrameRate));
    uint32_t request[5] = {OutputBuffers, TypeOutputMplane, MemoryUserPtr, 0, 0};
    r = ioctl(s, IocReqbufs, request, sizeof request, sizeof request);
    if (r || request[0] < OutputBuffers) { failed(93, r ? r : int32_t(request[0])); return r ? r : 12; }
    for (unsigned i = 0; i < OutputBuffers; ++i)
        if (!mapBuffer(s, TypeOutputMplane, i, s->output[i])) return 12;
    uint32_t captures[5] = {6, TypeCaptureMplane, MemoryUserPtr, 0, 0};
    r = ioctl(s, IocReqbufs, captures, sizeof captures, sizeof captures);
    if (r || !captures[0]) { failed(94, r); return r ? r : 12; }
    s->captureCount = captures[0] < MaxCaptureBuffers ? captures[0] : MaxCaptureBuffers;
    for (unsigned i = 0; i < s->captureCount; ++i) {
        if (!mapBuffer(s, TypeCaptureMplane, i, s->capture[i])) return 12;
        requeueCapture(s, i);
    }
    uint32_t type = TypeOutputMplane;
    r = ioctl(s, IocStreamon, &type, 4, 0);
    if (r) { failed(95, r); return r; }
    IOLockLock(s->lock);
    s->outputStreaming = true;
    IOLockUnlock(s->lock);
    type = TypeCaptureMplane;
    r = ioctl(s, IocStreamon, &type, 4, 0);
    if (r) { failed(96, r); return r; }
    s->captureStreaming = true;
    trace("encoder %u streams: %c%c%c%c, properties %#llx", s->v4l2, format >> 24, format >> 16, format >> 8, format,
          static_cast<unsigned long long>(snap.setMask));
    return 0;
}

// The session codes nothing more: every frame it holds handed over failed, and queueEncodeFrame refuses the next. The lock held.
void failEncoder(Session *s) {
    s->encFailed = true;
    while (s->frameTail != s->frameHead) {
        const unsigned slotIdx = s->frameTail++ % Session::FrameRing;
        const Session::Frame f = s->frames[slotIdx];
        if (f.frame == INT64_MIN) continue;
        if (f.lowlat && s->rcSlots) {
            const auto &hp = s->rcSlots[slotIdx].hfiPlan;
            s->encRefTracker.invalidateDroppedFrame(hp.plannedFrameNum, hp.markLtrSlot);
        }
        IOLockUnlock(s->lock);
        if (!f.fed && f.releaseAfterFeed && s->surfaces) {
            IOLockLock(s->surfaceLock);
            releaseSurface(s->surfaces, f.view.id);
            IOLockUnlock(s->surfaceLock);
        }
        emitEncoded(s, f, nullptr, 0, false, -12912);   // kVTVideoEncoderMalfunctionErr
        IOLockLock(s->lock);
    }
}
#endif
#ifdef QCOM_IRIS_ENABLE_ENCODER
// The mean of 64x64 luma samples of a surface's first plane, times 256. For the log only.
uint32_t meanLuma(const uint8_t *surface, const SurfaceView &view, uint32_t bytes) {
    const auto &p = view.plane[0];
    if (p.width < 64 || p.height < 64 || p.offset > view.size || p.bytesPerRow < p.width * bytes ||
        p.bytesPerRow > (view.size - p.offset) / p.height) return 0;
    uint64_t sum = 0;
    for (uint32_t y = 0; y < 64; ++y)
        for (uint32_t x = 0; x < 64; ++x)
            sum += surface[p.offset + y * (p.height / 64) * p.bytesPerRow + (x * (p.width / 64) + 1) * bytes - 1];
    return uint32_t(sum / 16);
}

// A frame comes when its GPU work is scheduled, not when it is done. Apple's encoder takes a fence of the surface for each one
// (AppleAVE2 0xfffffe0008878b14, IOSurface's IOFence); the GPU driver here keeps the writers of each surface by its first page. The
// worker asks and goes on with the device's events while the answer is busy, without a lock another session needs.
// A second at most, the limit of IOSurface's own blocking wait, which ends in kIOReturnTimeout (0xfffffe000a3478e0, 24A446).
constexpr uint32_t SurfaceWaitMs = 1000, SurfacePollMs = 1;

// Counters of the frames of recordings (hw.fuxi_video): asked for, found with a writer, the waits' sum and longest (us), given up;
// then the waits below 1, 2, 4, 8 and 16 ms and the longer ones, and those a submission caused that did not say what it writes.
void noteWriterWait(const Session::Frame &f, uint32_t us, IOReturn status) {
    volatile uint32_t *n = vt_host_writer_waits;
    n[0] = n[0] + 1;
    if (status) n[4] = n[4] + 1;
    if (!f.waited) return;
    n[1] = n[1] + 1;
    n[2] = n[2] + us;
    if (us > n[3]) n[3] = us;
    unsigned bucket = 0;
    while (bucket < 5 && us >= (1000u << bucket)) ++bucket;
    n[5 + bucket] = n[5 + bucket] + 1;
    if (f.writers[2]) n[11] = n[11] + 1;
}

// Whether `f`, the oldest frame not yet fed, can be read: success, kIOReturnBusy or why not. The lock held, released for the question;
// only this thread takes frames out of the ring.
IOReturn writersLeft(Session *s, Session::Frame *f) {
    if (f->ready || !&native_adreno_service_surface_writers) return kIOReturnSuccess;
    if (f->w && s->readySurface == f->view.id) return kIOReturnSuccess;
    IOLockUnlock(s->lock);
    IOReturn status = kIOReturnSuccess;
    if (!f->firstPage) {
        f->waitSince = mach_absolute_time();
        IOMemoryDescriptor *page = IOMemoryDescriptor::withAddressRange(f->view.base, 4096, kIODirectionInOut, s->client->task);
        if (page && page->prepare() == kIOReturnSuccess) {
            IOByteCount run = 0;
            f->firstPage = page->getPhysicalSegment(0, &run, kIOMemoryMapperNone) & ~4095ull;
            page->complete();
        }
        if (page) page->release();
        if (!f->firstPage) status = kIOReturnVMError;
    }
    if (!status) status = native_adreno_service_surface_writers(f->firstPage, f->writers);
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - f->waitSince, &ns);
    if (status == kIOReturnBusy) {
        f->waited = true;
        if (ns >= SurfaceWaitMs * 1000000ull) status = kIOReturnTimeout;
    }
    if (status != kIOReturnBusy) {
        f->ready = true;
        f->waitUs = f->waited ? uint32_t(ns / 1000) : 0;
        if (!f->w) noteWriterWait(*f, f->waitUs, status);
        if (status) failed(79, status);
    }
    IOLockLock(s->lock);
    return status;
}
#endif

// The oldest frame not yet fed, into a free OUTPUT buffer as tightly packed NV12 (the lock held, released for the copy).
bool feedFrame(Session *s) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (!s->outputStreaming) {
        if (s->encFailed || s->frameHead == s->frameTail) return false;
        const uint32_t format = s->frames[s->frameTail % Session::FrameRing].view.format;
        IOLockUnlock(s->lock);
        const int r = startEncoderQueues(s, format);
        IOLockLock(s->lock);
        if (r) failEncoder(s);
        return true;
    }
#endif
    unsigned index = OutputBuffers;
    for (unsigned i = 0; i < OutputBuffers; ++i) if (!s->output[i].queued) { index = i; break; }
    if (index == OutputBuffers) return false;
    Session::Frame *f = nullptr;
    for (unsigned i = s->frameTail; i != s->frameHead; ++i)
        if (!s->frames[i % Session::FrameRing].fed) { f = &s->frames[i % Session::FrameRing]; break; }
    if (!f) return false;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (const IOReturn status = writersLeft(s, f)) {
        if (status == kIOReturnBusy) { s->writersPending = true; return false; }
        // This frame is dropped with an error and the session goes on; a picture without one of its tiles is none, so all of its fail.
        const Session::Frame gone = *f;
        const qcomiris_vt_ll::FrameHfiPlan goneHp =
            (gone.lowlat && s->rcSlots) ? s->rcSlots[unsigned(f - s->frames)].hfiPlan : qcomiris_vt_ll::FrameHfiPlan{};
        if (gone.lowlat && s->rcSlots) {
            s->encRefTracker.invalidateDroppedFrame(goneHp.plannedFrameNum, goneHp.markLtrSlot);
        }
        // Latch encFailed before unlocking so no new efrm sneaks in while emitEncoded waits for guest reply.
        if (gone.w || gone.lowlat) s->encFailed = true;
        IOLockUnlock(s->lock);
        if (gone.releaseAfterFeed) {
            IOLockLock(s->surfaceLock);
            releaseSurface(s->surfaces, gone.view.id);
            IOLockUnlock(s->surfaceLock);
        }
        emitEncoded(s, gone, nullptr, 0, false, -12912);
        retireFrame(s, f);
        IOLockLock(s->lock);
        // Any low-latency drop after planFrame() mutated DPB/POC/RPS state fails the session closed.
        if (gone.w || gone.lowlat) failEncoder(s);
        return true;
    }
    const bool validFmt = encoderFormat(s, f->view.format) && tenBitFormat(f->view.format) == s->encTenBit;
    const int32_t frameFullRange = fullRangeFormat(f->view.format) ? 1 : 0;
    const bool needRangeChange = validFmt && s->encFullRange != frameFullRange;
    if (needRangeChange) {
        // Wait for any in-flight OUTPUT buffers to return before stopping/reconfiguring the raw port.
        for (unsigned i = 0; i < OutputBuffers; ++i)
            if (s->output[i].queued) return false;
    }
    const Session::Frame frameCopy = *f;
    const qcomiris_vt_ll::FrameHfiPlan hfiPlan =
        (frameCopy.lowlat && s->rcSlots) ? s->rcSlots[unsigned(f - s->frames)].hfiPlan : qcomiris_vt_ll::FrameHfiPlan{};
#endif
    f->fed = true;
    s->output[index].queued = true;
    const SurfaceView view = f->view;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    const bool forceKey = f->forceKey;
    const bool releaseAfterFeed = f->releaseAfterFeed;
    const int64_t stamp = f->stamp;
#else
    const int64_t stamp = f->frame;
#endif
    IOLockUnlock(s->lock);
    Mapped &out = s->output[index];
#ifdef QCOM_IRIS_ENABLE_ENCODER
    const uint32_t w = s->width * (s->encTenBit ? 2 : 1), h = s->height;   // bytes in a row, rows
    const uint32_t stride = s->encStride ? s->encStride : w;
    const uint32_t scanline = s->encScanline ? s->encScanline : h;
    const uint32_t yBytes = stride * scanline, uvRows = scanline / 2, need = yBytes + stride * uvRows;
    // A tile's part of the surface, as queueEncodeFrame checked it; where it is smaller than the tile, its last column and row go on.
    const bool tile = frameCopy.w != 0;
    const uint32_t bytes = s->encTenBit ? 2 : 1, partW = tile ? frameCopy.w * bytes : w;
    const uint32_t yRows = tile ? frameCopy.h : h < view.plane[0].height ? h : uint32_t(view.plane[0].height);
    const uint32_t uvInRows = tile ? frameCopy.h / 2 : h / 2 < view.plane[1].height ? h / 2 : uint32_t(view.plane[1].height);
    const uint64_t yStart = tile ? uint64_t(frameCopy.y) * view.plane[0].bytesPerRow + frameCopy.x * bytes : 0;
    const uint64_t uvStart = tile ? uint64_t(frameCopy.y / 2) * view.plane[1].bytesPerRow + frameCopy.x * bytes : 0;
    auto planeFits = [&](uint64_t offset, uint64_t bpr, uint32_t rows) {
        if (!rows || bpr < partW || view.size < partW) return false;
        if (rows > 1 && bpr > (view.size - partW) / (rows - 1)) return false;
        return offset <= view.size - (uint64_t(rows - 1) * bpr + partW);
    };
    const bool formatOk = validFmt && view.planes == 2 &&
                          planeFits(view.plane[0].offset + yStart, view.plane[0].bytesPerRow, yRows) &&
                          planeFits(view.plane[1].offset + uvStart, view.plane[1].bytesPerRow, uvInRows);
    bool copied = false;
    const uint64_t copyBegan = mach_absolute_time();
    if (formatOk && need <= out.length) {
        IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(view.base, view.size, kIODirectionInOut, s->client->task);
        IOMemoryMap *map = memory && memory->prepare() == kIOReturnSuccess ? memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere) : nullptr;
        const uint8_t *surface = map ? reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) : nullptr;
        if (surface && tile && s->readySurface != view.id) {
            IOLog("vt %u surface %#x %llux%llu: waited %u us, luma %u of 65280\n", s->v4l2, view.id, view.plane[0].width,
                  view.plane[0].height, frameCopy.waitUs, meanLuma(surface, view, bytes));
            IOLog("vt %u surface %#x: %llu bytes, rows of %llu at %llu, chroma %llu at %llu\n", s->v4l2, view.id, view.size,
                  view.plane[0].bytesPerRow, view.plane[0].offset, view.plane[1].bytesPerRow, view.plane[1].offset);
            s->readySurface = view.id;
        }
        if (surface && tile) {
            // `unit` bytes a sample (a chroma pair): the part, then its last sample to the row's end, then its last row downwards.
            auto copyPlane = [&](uint8_t *to, const uint8_t *from, uint64_t bpr, uint32_t rows, uint32_t allRows, uint32_t unit) {
                for (uint32_t y = 0; y < allRows; ++y) {
                    uint8_t *dst = to + uint64_t(y) * stride;
                    if (y >= rows) { memcpy(dst, to + uint64_t(rows - 1) * stride, stride); continue; }
                    memcpy(dst, from + y * bpr, partW);
                    for (uint32_t x = partW; x + unit <= stride; x += unit) memcpy(dst + x, dst + partW - unit, unit);
                }
            };
            copyPlane(out.bytes, surface + view.plane[0].offset + yStart, view.plane[0].bytesPerRow, yRows, scanline, bytes);
            copyPlane(out.bytes + yBytes, surface + view.plane[1].offset + uvStart, view.plane[1].bytesPerRow, uvInRows, uvRows, 2 * bytes);
            copied = true;
        } else if (surface) {
            for (uint32_t y = 0; y < yRows; ++y) {
                uint8_t *dst = out.bytes + uint64_t(y) * stride;
                memcpy(dst, surface + view.plane[0].offset + y * view.plane[0].bytesPerRow, w);
                if (stride > w) memset(dst + w, 0, stride - w);
            }
            if (scanline > yRows) memset(out.bytes + uint64_t(yRows) * stride, 0, uint64_t(scanline - yRows) * stride);
            for (uint32_t y = 0; y < uvInRows; ++y) {
                uint8_t *dst = out.bytes + yBytes + uint64_t(y) * stride;
                memcpy(dst, surface + view.plane[1].offset + y * view.plane[1].bytesPerRow, w);
                if (stride > w) memset(dst + w, 0x80, stride - w);
            }
            if (uvRows > uvInRows) memset(out.bytes + yBytes + uint64_t(uvInRows) * stride, 0x80, uint64_t(uvRows - uvInRows) * stride);
            copied = true;
        }
        OSSafeReleaseNULL(map);
        if (memory) { memory->complete(); memory->release(); }
    }
    if (releaseAfterFeed) {
        IOLockLock(s->surfaceLock);
        releaseSurface(s->surfaces, view.id);
        IOLockUnlock(s->surfaceLock);
    }
    if (!copied) {
        failed(84, formatOk ? int32_t(need) : int32_t(view.format));
        if (frameCopy.lowlat) {
            IOLockLock(s->lock);
            s->encRefTracker.invalidateDroppedFrame(hfiPlan.plannedFrameNum, hfiPlan.markLtrSlot);
            s->encFailed = true;
            IOLockUnlock(s->lock);
        }
        emitEncoded(s, frameCopy, nullptr, 0, false, -12902);
        retireFrame(s, f);
        IOLockLock(s->lock);
        out.queued = false;
        if (frameCopy.lowlat) failEncoder(s);
        return true;
    }
    if (!tile) {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - copyBegan, &ns);
        const uint32_t us = uint32_t(ns / 1000);
        vt_host_copies[0] = vt_host_copies[0] + 1;
        vt_host_copies[1] = vt_host_copies[1] + us;
        if (us > vt_host_copies[2]) vt_host_copies[2] = us;
    }
    if (needRangeChange) {
        uint32_t type = TypeOutputMplane;
        bool streamOffOk = false;
        int sr = 0;
        int rr = ioctl(s, IocStreamoff, &type, 4, 0);
        if (!rr) {
            streamOffOk = true;
            V4l2Format fmt = {};
            fmt.type = TypeOutputMplane;
            fmt.width = s->width;
            fmt.height = h;
            fmt.pixelformat = s->encTenBit ? cc("010P") : cc("21VN");
            fmt.num_planes = 1;
            fmt.planes[0].bytesperline = stride;
            fmt.planes[0].sizeimage = need;
            fmt.quantization = frameFullRange ? QuantizationFullRange : QuantizationLimRange;
            rr = ioctl(s, IocSFmt, &fmt, sizeof fmt, sizeof fmt);
            if (!rr) s->encFullRange = frameFullRange;
            sr = ioctl(s, IocStreamon, &type, 4, 0);
            if (sr) rr = sr;
        }
        if (rr) {
            failed(95, rr);
            if (frameCopy.lowlat || (streamOffOk && sr)) {
                IOLockLock(s->lock);
                if (frameCopy.lowlat) s->encRefTracker.invalidateDroppedFrame(hfiPlan.plannedFrameNum, hfiPlan.markLtrSlot);
                s->encFailed = true;
                IOLockUnlock(s->lock);
            }
            emitEncoded(s, frameCopy, nullptr, 0, false, -12911);
            retireFrame(s, f);
            IOLockLock(s->lock);
            out.queued = false;
            if (streamOffOk && sr) s->outputStreaming = false;
            if ((streamOffOk && sr) || frameCopy.lowlat) failEncoder(s);
            return true;
        }
    }
    int ctrlErr = 0;
    if (forceKey) {
        const int kr = setEncoderCtrl(s, CidForceKeyFrame, 1);
        if (frameCopy.lowlat && kr) ctrlErr = kr;
    }
    if (!ctrlErr && hfiPlan.setQp) {
        ctrlErr = setEncoderUniformQp(s, hfiPlan.qp);
    }
    if (!ctrlErr && hfiPlan.markLtrSlot >= 0) {
        ctrlErr = setEncoderCtrl(s, CidMarkLtr, uint32_t(hfiPlan.markLtrSlot));
    }
    if (!ctrlErr && (hfiPlan.useLtrMask || s->encLastUseLtrMask)) {
        ctrlErr = setEncoderCtrl(s, CidUseLtr, hfiPlan.useLtrMask);
        if (!ctrlErr) s->encLastUseLtrMask = hfiPlan.useLtrMask;
    }
    if (ctrlErr && frameCopy.lowlat) {
        failed(85, ctrlErr);
        IOLockLock(s->lock);
        s->encRefTracker.invalidateDroppedFrame(hfiPlan.plannedFrameNum, hfiPlan.markLtrSlot);
        s->encFailed = true;
        IOLockUnlock(s->lock);
        emitEncoded(s, frameCopy, nullptr, 0, false, -12911);
        retireFrame(s, f);
        IOLockLock(s->lock);
        out.queued = false;
        failEncoder(s);
        return true;
    }
#else
    const uint32_t w = s->width, h = s->height, need = w * h * 3 / 2;
    IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(view.base, view.size, kIODirectionInOut, s->client->task);
    IOMemoryMap *map = memory && memory->prepare() == kIOReturnSuccess ? memory->createMappingInTask(kernel_task, 0, kIOMapAnywhere) : nullptr;
    const uint8_t *surface = map ? reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) : nullptr;
    if (surface && need <= out.length) {
        for (uint32_t y = 0; y < h && y < view.plane[0].height; ++y)
            memcpy(out.bytes + uint64_t(y) * w, surface + view.plane[0].offset + y * view.plane[0].bytesPerRow, w);
        for (uint32_t y = 0; y < h / 2 && y < view.plane[1].height; ++y)
            memcpy(out.bytes + uint64_t(w) * h + uint64_t(y) * w, surface + view.plane[1].offset + y * view.plane[1].bytesPerRow, w);
    } else {
        failed(84, int32_t(need));
    }
    OSSafeReleaseNULL(map);
    if (memory) { memory->complete(); memory->release(); }
#endif
    V4l2Buffer b = {};
    b.index = index; b.type = TypeOutputMplane;
    b.sec = stamp;
    b.plane.bytesused = need;
    const int r = queueBuffer(s, b, out);
    IOLockLock(s->lock);
    if (r) {
        failed(85, r);
        out.queued = false;
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (frameCopy.lowlat) {
            s->encRefTracker.invalidateDroppedFrame(hfiPlan.plannedFrameNum, hfiPlan.markLtrSlot);
            s->encFailed = true;
            IOLockUnlock(s->lock);
            emitEncoded(s, frameCopy, nullptr, 0, false, -12911);
            retireFrame(s, f);
            IOLockLock(s->lock);
            failEncoder(s);
        }
#endif
    }
    return true;
}

// The frame given with this time stamp, which the device hands back with what it coded.
Session::Frame *findFrame(Session *s, int64_t stamp) {
    for (unsigned i = s->frameTail; i != s->frameHead; ++i) {
        Session::Frame &f = s->frames[i % Session::FrameRing];
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (f.frame != INT64_MIN && f.stamp == stamp) return &f;
#else
        if (f.frame == stamp) return &f;
#endif
    }
    return nullptr;
}

// A frame handed over: out of the ring (whose tail moves past every frame handed over).
void retireFrame(Session *s, Session::Frame *f) {
    IOLockLock(s->lock);
    f->frame = INT64_MIN;
    while (s->frameTail != s->frameHead && s->frames[s->frameTail % Session::FrameRing].frame == INT64_MIN) ++s->frameTail;
    IOLockUnlock(s->lock);
}

// A coded CAPTURE buffer: its parameter sets kept, its picture handed over.
void handleCoded(Session *s, unsigned index, uint32_t bytesused, uint32_t flags, int64_t frame) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
    // The VPU wrote the encoded bitstream past the CPU's caches: drop stale cache lines before reading it.
    if (s->capture[index].buffer) s->capture[index].buffer->performOperation(kIOMemoryIncoherentIOFlush, 0, bytesused);
    const bool avccCapOk = bytesused <= (UINT32_MAX - 64u) - (bytesused / 3u);
    const uint32_t avccCap = avccCapOk ? (bytesused + bytesused / 3u + 64u) : 0u;
    const uint8_t *p = s->capture[index].bytes, *end = p + bytesused;
    uint8_t *avcc = avccCapOk ? static_cast<uint8_t *>(IOMalloc(avccCap)) : nullptr;
#else
    const uint8_t *p = s->capture[index].bytes, *end = p + bytesused;
    uint8_t *avcc = static_cast<uint8_t *>(IOMalloc(bytesused + 64));
#endif
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (!avcc) {
        // Zero-allocation in-place scan: only attribute an OOM drop to a live frame if this
        // CAPTURE buffer actually carries a VCL picture NAL (standalone SPS/PPS/VPS/AUD buffers
        // have no picture and must not retire or fail-close an unrelated frame).
        bool oomPicture = false;
        const bool hevc = hevcSession(s);
        const uint8_t *sp = p;
        while (sp + 3 < end) {
            if (sp[0] == 0 && sp[1] == 0 && sp[2] == 1) {
                const unsigned type = hevc ? (sp[3] >> 1) & 0x3f : sp[3] & 0x1f;
                if (hevc ? type < 32 : (type >= 1 && type <= 5)) { oomPicture = true; break; }
                sp += 3;
            } else {
                ++sp;
            }
        }
        if (!oomPicture) return;
        IOLockLock(s->lock);
        Session::Frame *f = findFrame(s, frame);
        const Session::Frame gone = f ? *f : Session::Frame();
        if (f) {
            if (gone.lowlat && s->rcSlots) {
                const auto &hp = s->rcSlots[unsigned(f - s->frames)].hfiPlan;
                s->encRefTracker.invalidateDroppedFrame(hp.plannedFrameNum, hp.markLtrSlot);
                s->encFailed = true;
            }
            f->frame = INT64_MIN;
            while (s->frameTail != s->frameHead && s->frames[s->frameTail % Session::FrameRing].frame == INT64_MIN) ++s->frameTail;
            if (s->tiles) {
                s->tileLost = true;
                __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
                __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
            }
        }
        IOLockUnlock(s->lock);
        if (f) {
            if (!s->tiles) emitEncodedDrop(s, gone, -12912);
            if (gone.lowlat) {
                IOLockLock(s->lock);
                failEncoder(s);
                IOLockUnlock(s->lock);
            }
        }
        return;
    }
#else
    if (!avcc) return;
#endif
    uint32_t avccSize = 0;
    bool picture = false, key = flags & BufFlagKeyframe;
    const bool hevc = hevcSession(s);
    while (p < end) {
        // The next start code, then the NAL unit up to the one after it.
        const uint8_t *start = p;
        while (start + 3 <= end && !(start[0] == 0 && start[1] == 0 && start[2] == 1)) ++start;
        if (start + 3 > end) break;
        const uint8_t *nal = start + 3, *next = nal;
        while (next + 3 <= end && !(next[0] == 0 && next[1] == 0 && (next[2] == 1 || (next[2] == 0 && next + 3 < end && next[3] == 1)))) ++next;
        if (next + 3 > end) next = end;
        const uint32_t n = uint32_t(next - nal);
        p = next;
        if (!n) continue;
        const unsigned type = hevc ? (nal[0] >> 1) & 0x3f : nal[0] & 0x1f;
        uint8_t *set = nullptr;
        uint32_t *setSize = nullptr;
        if (hevc ? type == 32 : false) { set = s->vps; setSize = &s->vpsSize; }
        else if (hevc ? type == 33 : type == 7) { set = s->sps; setSize = &s->spsSize; }
        else if (hevc ? type == 34 : type == 8) { set = s->pps; setSize = &s->ppsSize; }
        if (set) {
            if (n <= 256 && (n != *setSize || memcmp(set, nal, n))) {
                memcpy(set, nal, n);
                *setSize = n;
                s->describedToGuest = false;
            }
            continue;
        }
        if (hevc ? (type == 35) : (type == 9)) continue;   // access unit delimiters
        const bool vcl = hevc ? type < 32 : (type >= 1 && type <= 5);
        if (vcl) { picture = true; if (hevc ? (type >= 16 && type <= 21) : type == 5) key = true; }
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (avccSize > avccCap - 4 || n > avccCap - 4 - avccSize) break;
#endif
        const uint8_t length[4] = {uint8_t(n >> 24), uint8_t(n >> 16), uint8_t(n >> 8), uint8_t(n)};
        memcpy(avcc + avccSize, length, 4);
        memcpy(avcc + avccSize + 4, nal, n);
        avccSize += 4 + n;
    }
    IOLockLock(s->lock);
    Session::Frame *f = picture ? findFrame(s, frame) : nullptr;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    const bool encFailed = s->encFailed;
    const Session::Frame frameSnap = f ? *f : Session::Frame();
    const qcomiris_vt_ll::FrameHfiPlan hpSnap =
        (f && frameSnap.lowlat && s->rcSlots) ? s->rcSlots[unsigned(f - s->frames)].hfiPlan : qcomiris_vt_ll::FrameHfiPlan{};
    qcomiris_vt_ll::DpbReport dpbCopy;
    bool hasDpb = false;
    if (f && f->hasDpb && s->rcSlots) {
        dpbCopy = s->rcSlots[unsigned(f - s->frames)].dpbReport;
        hasDpb = dpbCopy.count > 0;
    }
#endif
    IOLockUnlock(s->lock);
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (picture && !f && !encFailed) failed(86, int32_t(frame));
#else
    if (picture && !f) failed(86, int32_t(frame));
#endif
    if (f) {
        if (!s->describedToGuest) s->describedToGuest = describeToGuest(s);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        // A picture of a grid is decoded alone: one that refers to another is no tile.
        bool emitted = false;
        if (s->tiles && (!key || !s->describedToGuest)) emitEncoded(s, frameSnap, nullptr, 0, false, -12912);
        else emitted = emitEncoded(s, frameSnap, avcc, avccSize, key, 0, hasDpb ? &dpbCopy : nullptr);
        IOLockLock(s->lock);
        f->frame = INT64_MIN;
        while (s->frameTail != s->frameHead && s->frames[s->frameTail % Session::FrameRing].frame == INT64_MIN) ++s->frameTail;
        if (frameSnap.lowlat && !emitted) {
            s->encRefTracker.invalidateDroppedFrame(hpSnap.plannedFrameNum, hpSnap.markLtrSlot);
            failEncoder(s);
        }
        IOLockUnlock(s->lock);
#else
        emitEncoded(s, *f, avcc, avccSize, key, 0);
        retireFrame(s, f);
#endif
    }
#ifdef QCOM_IRIS_ENABLE_ENCODER
    IOFree(avcc, avccCap);
#else
    IOFree(avcc, bytesused + 64);
#endif
}

int encoderCommand(Session *s, uint32_t command) {
    uint32_t cmd[10] = {command};
    return ioctl(s, IocEncoderCmd, cmd, sizeof cmd, sizeof cmd);
}

// ecfr's answer, once every frame given is handed over: a codec that keeps frames back is drained; at the deadline the frames
// still out are handed over dropped. The lock held.
void answerEncodeFinish(Session *s) {
    if (!s->finishWanted) return;
    bool fedAll = true;
    for (unsigned i = s->frameTail; i != s->frameHead; ++i) if (!s->frames[i % Session::FrameRing].fed) fedAll = false;
    const bool pending = s->frameTail != s->frameHead;
    if (pending && fedAll && !s->draining && mach_absolute_time() < s->finishDeadline) {
        s->draining = true;
        IOLockUnlock(s->lock);
        const int r = encoderCommand(s, EncCmdStop);
        IOLockLock(s->lock);
        if (r) { failed(87, r); s->draining = false; }
        return;
    }
    if (pending && mach_absolute_time() < s->finishDeadline) return;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    bool droppedLowLat = false;
#endif
    while (s->frameTail != s->frameHead) {
        const unsigned slotIdx = s->frameTail % Session::FrameRing;
        Session::Frame f = s->frames[slotIdx];
        ++s->frameTail;
        if (f.frame == INT64_MIN) continue;
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (f.lowlat && s->rcSlots) {
            const auto &hp = s->rcSlots[slotIdx].hfiPlan;
            s->encRefTracker.invalidateDroppedFrame(hp.plannedFrameNum, hp.markLtrSlot);
            s->encFailed = true;
            droppedLowLat = true;
        }
#endif
        IOLockUnlock(s->lock);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (!f.fed && f.releaseAfterFeed && s->surfaces) {
            IOLockLock(s->surfaceLock);
            releaseSurface(s->surfaces, f.view.id);
            IOLockUnlock(s->surfaceLock);
        }
#endif
        emitEncoded(s, f, nullptr, 0, false, -12911);
        IOLockLock(s->lock);
    }
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (droppedLowLat) failEncoder(s);
#endif
    Header h;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    h.type = s->encFinishType;
#else
    h.type = cc("ecfr");
#endif
    memcpy(h.uuid, s->uuid, 16);
    h.request = s->finishRequest;
    s->finishWanted = false;
    int32_t error = 0;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (s->tiles && (s->tileLost || s->encFailed)) error = -12912;   // kVTVideoEncoderMalfunctionErr
    s->tileLost = false;
#endif
    IOLockUnlock(s->lock);
    replyStatus(s->client, h, error);
    IOLockLock(s->lock);
}

void endEncodeDrain(Session *s) {
    IOLockLock(s->lock);
    const bool draining = s->draining;
    s->draining = false;
    IOLockUnlock(s->lock);
    if (draining) {
        const int r = encoderCommand(s, EncCmdStart);
        if (r) failed(88, r);
    }
}

void encoderWorkerMain(void *argument, wait_result_t) {
    Session *s = static_cast<Session *>(argument);
    for (;;) {
        IOLockLock(s->lock);
        for (;;) {
            if (s->stopping || s->eventHead != s->eventTail) break;
#ifdef QCOM_IRIS_ENABLE_ENCODER
            s->writersPending = false;
#endif
            if (feedFrame(s)) continue;
            answerEncodeFinish(s);
            if (s->stopping || s->eventHead != s->eventTail) break;
#ifdef QCOM_IRIS_ENABLE_ENCODER
            if (s->writersPending) {
                AbsoluteTime deadline;
                clock_interval_to_deadline(SurfacePollMs, kMillisecondScale, &deadline);
                IOLockSleepDeadline(s->lock, &s->events, deadline, THREAD_UNINT);
                continue;
            }
#endif
            if (s->finishWanted) IOLockSleepDeadline(s->lock, &s->events, s->finishDeadline, THREAD_UNINT);
            else IOLockSleep(s->lock, &s->events, THREAD_UNINT);
        }
        if (s->stopping) break;
        const Event e = s->events[s->eventTail++ % 64];
        IOLockUnlock(s->lock);
        if (e.kind == MediaEvtDqbuf && e.type == TypeOutputMplane && e.index < OutputBuffers) {
            IOLockLock(s->lock);
            s->output[e.index].queued = false;
            IOLockUnlock(s->lock);
        } else if (e.kind == MediaEvtDqbuf && e.type == TypeCaptureMplane && e.index < s->captureCount) {
            s->capture[e.index].queued = false;
            if (e.bytesused && !(e.flags & BufFlagError)) handleCoded(s, e.index, e.bytesused, e.flags, e.sec);
#ifdef QCOM_IRIS_ENABLE_ENCODER
            else if (e.flags & BufFlagError) {   // coded into nothing: the client waits for it no more
                IOLockLock(s->lock);
                Session::Frame *f = findFrame(s, e.sec);
                const Session::Frame gone = f ? *f : Session::Frame();
                if (f && gone.lowlat && s->rcSlots) {
                    const auto &hp = s->rcSlots[unsigned(f - s->frames)].hfiPlan;
                    s->encRefTracker.invalidateDroppedFrame(hp.plannedFrameNum, hp.markLtrSlot);
                    s->encFailed = true;
                }
                IOLockUnlock(s->lock);
                if (f) {
                    emitEncoded(s, gone, nullptr, 0, false, -12912);
                    retireFrame(s, f);
                    if (gone.lowlat) {
                        IOLockLock(s->lock);
                        failEncoder(s);
                        IOLockUnlock(s->lock);
                    }
                }
            }
#endif
            if (e.flags & BufFlagLast) endEncodeDrain(s);
            requeueCapture(s, e.index);
        } else if (e.kind == MediaEvtEvent && e.type == EventEos) {
            endEncodeDrain(s);
        } else if (e.kind == MediaEvtError) {
            failed(89, int32_t(iris_media_stats[5]));   // the device's error, or the command it did not answer with success
#ifdef QCOM_IRIS_ENABLE_ENCODER
            IOLockLock(s->lock);
            failEncoder(s);
            IOLockUnlock(s->lock);
#endif
        }
    }
    s->workerRunning = false;
    IOLockUnlock(s->lock);
    IOLockWakeup(s->lock, &s->workerRunning, false);
    thread_terminate(current_thread());
}

// Epba: the pixel buffers the encoder takes (420v/420f, for HEVC x420/xf20 too, of the session's size). Sent, not waited for: this runs on the guest's thread.
void encoderPixelBufferAttributes(Session *s) {
    Plist *p = new Plist();
    uint8_t buffer[512];
    if (!p) return;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    const int formats[4] = {p->integer(cc("420v")), p->integer(cc("420f")), p->integer(cc("x420")), p->integer(cc("xf20"))};
    const int keys[6] = {p->string("Width"), p->string("Height"), p->string("PixelFormatType"), p->string("BytesPerRowAlignment"),
                         p->string("PlaneAlignment"), p->string("IOSurfaceProperties")};
    const int values[6] = {p->integer(s->width), p->integer(s->height), p->array(formats, hevcSession(s) ? 4 : 2), p->integer(64), p->integer(64),
                           p->dict(nullptr, nullptr, 0)};
#else
    const int format = p->integer(875704438);   // '420v'
    const int keys[6] = {p->string("Width"), p->string("Height"), p->string("PixelFormatType"), p->string("BytesPerRowAlignment"),
                         p->string("PlaneAlignment"), p->string("IOSurfaceProperties")};
    const int values[6] = {p->integer(s->width), p->integer(s->height), p->array(&format, 1), p->integer(64), p->integer(64),
                           p->dict(nullptr, nullptr, 0)};
#endif
#ifdef QCOM_IRIS_ENABLE_ENCODER
    if (s->tiles) {
        // TEsa: the pixel buffers tiles are taken from, whatever their size.
        const int attributes = p->dict(keys + 2, values + 2, 4);
        Writer w(buffer, sizeof buffer);
        w.header(cc("TEsa"), FlagHostRequest, s->uuid, __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED));
        w.s32x2(cc(",twh"), int32_t(s->width), int32_t(s->height));
        w.plist(cc(",pba"), *p, attributes);
        sendToGuest(s->client, w, buffer);
        delete p;
        // TEsr, one way: a tile starts at a chroma sample. A tile past the picture's edge comes as the part inside it (,tia) and is filled
        // up here (feedFrame), as Apple's encoder says of itself (24A446 ave.videoencoder 0x2bdae164c). Without it CMPhoto copies the
        // part to a buffer of the tile's size first (0x1a655e674, 0x1a658ef18), and that copy may precede the GPU's writes.
        p = new Plist();
        if (!p) return;
        const int names[3] = {p->string("HorizontalOffsetAlignment"), p->string("VerticalOffsetAlignment"), p->string("EncoderSupportsSourcePadding")};
        const int needs[3] = {p->integer(2), p->integer(2), p->boolean(true)};
        const int requirements = p->dict(names, needs, 3);
        Writer r(buffer, sizeof buffer);
        r.header(cc("TEsr"), 0, s->uuid, 0);
        r.plist(cc(",ter"), *p, requirements);
        sendToGuest(s->client, r, buffer);
        delete p;
        return;
    }
#endif
    const int attributes = p->dict(keys, values, 6);
    Writer w(buffer, sizeof buffer);
    w.header(cc("Epba"), FlagHostRequest, s->uuid, __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED));
    w.plist(cc(",pba"), *p, attributes);
    sendToGuest(s->client, w, buffer);
    delete p;
}

// esta (ests, a tile session): the encoder's iris media session, its queues started by the worker at the first frame (startEncoderQueues).
int startEncoder(Session *s, const uint8_t *m, uint32_t n, bool tiles = false) {
    if (!VtEncoder) return -12906;
    Param size;
    if (!param(m, n, tiles ? cc(",twh") : cc(",vdi"), size) || size.size < 8) return -12902;
    if (tiles && !hevcSession(s)) return -12906;
    const uint32_t width = be32(size.value), height = be32(size.value + 4);
    if (!width || !height || (width & 1) || (height & 1)) return -12902;
    teardown(s);
    s->width = width;
    s->height = height;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    s->tiles = tiles;
    s->tileLost = false;
#endif
    s->spsSize = s->ppsSize = s->vpsSize = 0;
    s->describedToGuest = false;
    s->device = encoderDevice();
    if (s->device == ~0u) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
#endif
        return -12908;
    }
    int r = iris_media_open(s->device, &s->v4l2);
    if (r) {
        failed(90, r);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
#endif
        return -12915;
    }   // kVTVideoEncoderNotAvailableNowErr
    s->open = true;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    auto refuse = [s](int error) {
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
        closeDevice(s);
        return error;
    };
#else
    auto refuse = [s](int error) { closeDevice(s); return error; };
#endif
    registerSession(s);
    s->fast = true;
    uint32_t subscription[8] = {EventEos, 0, 0, 0, 0, 0, 0, 0};
    ioctl(s, IocSubscribeEvent, subscription, sizeof subscription, 0);
    V4l2Format f = {};
    f.type = TypeCaptureMplane;
    f.width = width;
    f.height = height;
    f.pixelformat = hevcSession(s) ? cc("CVEH") : cc("462H");
    f.num_planes = 1;
    r = ioctl(s, IocSFmt, &f, sizeof f, sizeof f);
    if (r) { failed(91, r); return refuse(-12912); }
    s->stopping = false;
    s->workerRunning = true;
    if (kernel_thread_start(encoderWorkerMain, s, &s->worker) != KERN_SUCCESS) { s->workerRunning = false; return refuse(-12904); }
    thread_deallocate(s->worker);
    encoderPixelBufferAttributes(s);
#ifdef QCOM_IRIS_ENABLE_ENCODER
    __atomic_fetch_add(&vt_host_enc_sessions, 1u, __ATOMIC_RELAXED);
#endif
    trace("encoder session %u %ux%u %c%c%c%c", s->v4l2, width, height, s->codec >> 24, s->codec >> 16, s->codec >> 8, s->codec);
    return 0;
}

// A CMTime of a 'para' (big endian) in nanoseconds, -1 for one that is no time.
int64_t timeNs(const uint8_t *time) {
    const int64_t value = int64_t(be64(time));
    const int32_t scale = int32_t(be32(time + 8));
    if ((be32(time + 12) & 0x1d) != 1 || scale <= 0 || value < 0 || value / scale > INT64_MAX / 2000000000) return -1;   // valid, a number
    return value / scale * 1000000000 + value % scale * 1000000000 / scale;
}

// efrm (etil, a tile): the frame's IOSurface looked up on the guest's thread, the copy left to the worker.
int queueEncodeFrame(Session *s, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned surfaceCount) {
    if (!VtEncoder) return -12903;
    int64_t frame = 0;
    Param pts, duration, uuid;
    const bool tile = s->tileSession();
    if (!s->workerRunning || !surfaceCount || !paramS64(m, n, tile ? cc(",til") : cc(",frm"), frame) ||
        (!tile && (!param(m, n, cc(",pts"), pts) || pts.size < 24)) ||
        !param(m, n, cc(",uui"), uuid) || uuid.size < 16) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
#endif
        return -12902;
    }
    SurfaceView view;
    bool surface = false;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    IOLockLock(s->lock);
    const bool alreadyFailed = s->encFailed;
    const bool haveDepth = s->encLastStamp >= 0;
    const bool expectedTenBit = s->encTenBit;
    IOLockUnlock(s->lock);
    if (alreadyFailed) return -12912;
    bool releaseAfterFeed = false;
    IOLockLock(s->surfaceLock);
    for (unsigned i = 0; i < s->knownCount && !surface; ++i) {
        if (s->known[i].id == surfaces[0]) {
            view = s->known[i].view;
            if (i + 1 < s->knownCount) {
                const auto hit = s->known[i];
                memmove(&s->known[i], &s->known[i + 1], (s->knownCount - 1 - i) * sizeof s->known[0]);
                s->known[s->knownCount - 1] = hit;
            }
            surface = true;
        }
    }
    if (!surface) {
        if (!s->surfaces) s->surfaces = openSurfaceClient(s->client->task);
        IOReturn lookupErr = kIOReturnSuccess;
        surface = s->surfaces && lookupSurface(s->surfaces, surfaces[0], view, nullptr, &lookupErr);
        if (!surface && s->surfaces && lookupRefused(lookupErr)) {
            if (!s->holder) s->holder = processSurfaceClient(s->client->pid);
            surface = s->holder && lookupSurface(s->surfaces, surfaces[0], view, s->holder);
        }
        if (surface) {
            // A session codes one bit depth, its first frame's.
            if (!encoderFormat(s, view.format) || (haveDepth && tenBitFormat(view.format) != expectedTenBit)) {
                releaseSurface(s->surfaces, view.id);
                IOLockUnlock(s->surfaceLock);
                trace("encoder unsupported surface format %#x", view.format);
                __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
                return -12902;
            }
            constexpr unsigned cap = sizeof s->known / sizeof s->known[0];
            if (s->knownCount >= cap) {
                unsigned victim = 0;
                IOLockLock(s->lock);
                for (; victim < s->knownCount; ++victim) {
                    bool busy = false;
                    for (unsigned fi = s->frameTail; fi != s->frameHead; ++fi) {
                        const Session::Frame &qf = s->frames[fi % Session::FrameRing];
                        if (qf.frame != INT64_MIN && !qf.fed && qf.view.id == s->known[victim].id) { busy = true; break; }
                    }
                    if (!busy) break;
                }
                IOLockUnlock(s->lock);
                if (victim < s->knownCount) {
                    releaseSurface(s->surfaces, s->known[victim].id);
                    memmove(&s->known[victim], &s->known[victim + 1], (s->knownCount - 1 - victim) * sizeof s->known[0]);
                    --s->knownCount;
                }
            }
            if (s->knownCount < cap) s->known[s->knownCount++] = {surfaces[0], view};
            else releaseAfterFeed = true;
        }
    }
    IOLockUnlock(s->surfaceLock);
    if (!surface) {
        failed(97, int32_t(surfaces[0]));
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
        return -12902;
    }
    IOLockLock(s->lock);
    const bool useLowLatSnap = !tile && s->encRcCfg.clientRateControl();
    const bool needRcSlots = useLowLatSnap && !s->rcSlots;
    IOLockUnlock(s->lock);
    qcomiris_vt_ll::FrameRcInput rcIn;
    Param props;
    int parseErr = 0;
    if (useLowLatSnap) {
        if (param(m, n, cc(",fpr"), props)) parseErr = parseFrameRcOptions(props.value, props.size, rcIn);
        else if (param(m, n, cc(",prp"), props)) parseErr = parseFrameRcOptions(props.value, props.size, rcIn);
    } else if (!tile && param(m, n, cc(",fpr"), props)) {
        plistEachEntry(props.value, props.size, [&](const char *name, uint64_t off) {
            int64_t value = 0;
            if ((!strcmp(name, "EncoderForceKeyframe") || !strcmp(name, "ForceKeyFrame")) &&
                plistNodeFixed(props.value, props.size, off, value))
                rcIn.forceKey = value != 0;
        });
    }
    if (parseErr) {
        if (releaseAfterFeed) {
            IOLockLock(s->surfaceLock);
            releaseSurface(s->surfaces, view.id);
            IOLockUnlock(s->surfaceLock);
        }
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
        return parseErr;
    }
    uint32_t part[4] = {};   // x, y, width, height
    if (tile) {
        Param offset, size;
        rcIn.forceKey = true;
        bool good = param(m, n, cc(",tio"), offset) && offset.size >= 8 && param(m, n, cc(",tia"), size) && size.size >= 8;
        if (good) {
            part[0] = be32(offset.value); part[1] = be32(offset.value + 4); part[2] = be32(size.value); part[3] = be32(size.value + 4);
            // Whole chroma samples of a part that lies in the surface and fills the tile at most.
            good = !((part[0] | part[1] | part[2] | part[3]) & 1) && part[2] && part[3] && part[2] <= s->width && part[3] <= s->height &&
                   view.planes == 2 && part[0] < view.plane[0].width && part[2] <= view.plane[0].width - part[0] &&
                   part[1] < view.plane[0].height && part[3] <= view.plane[0].height - part[1];
        }
        if (!good) {
            trace("encoder tile %u,%u %ux%u of %llux%llu", part[0], part[1], part[2], part[3], view.plane[0].width, view.plane[0].height);
            if (releaseAfterFeed) {
                IOLockLock(s->surfaceLock);
                releaseSurface(s->surfaces, view.id);
                IOLockUnlock(s->surfaceLock);
            }
            __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
            return -12902;
        }
    }
    qcomiris_vt_ll::FrameHfiPlan hfiPlan;
    qcomiris_vt_ll::DpbReport dpbReport;
    // Allocate the ~54 KiB LLRC side-table outside s->lock so blocking kalloc never stalls
    // unrelated sessions while mediaSink() acquires s->lock under gTableLock.
    Session::RcSlot *allocRcSlots = nullptr;
    if (needRcSlots) {
        allocRcSlots = static_cast<Session::RcSlot *>(IOMallocZero(sizeof(Session::RcSlot) * Session::FrameRing));
    }
    auto releaseEarly = [&]() {
        if (allocRcSlots) IOFree(allocRcSlots, sizeof(Session::RcSlot) * Session::FrameRing);
        if (releaseAfterFeed) {
            IOLockLock(s->surfaceLock);
            releaseSurface(s->surfaces, view.id);
            IOLockUnlock(s->surfaceLock);
        }
    };
    IOLockLock(s->lock);
    if (s->encFailed) {
        IOLockUnlock(s->lock);
        releaseEarly();
        return -12912;
    }
    if (s->frameHead - s->frameTail >= (tile ? Session::FrameRing : 64u)) {
        IOLockUnlock(s->lock);
        releaseEarly();
        failed(98, 0);
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
        return -12911;
    }
    const bool useLowLat = !tile && s->encRcCfg.clientRateControl();
    if (useLowLat != useLowLatSnap) {
        IOLockUnlock(s->lock);
        releaseEarly();
        __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
        return -12902;
    }
    if (useLowLat && !s->rcSlots) {
        if (!allocRcSlots) {
            IOLockUnlock(s->lock);
            releaseEarly();
            failed(98, -12911);
            __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
            return -12911;
        }
        s->rcSlots = allocRcSlots;
        allocRcSlots = nullptr;
    }
    if (useLowLat) {
        const int rcErr = s->encRefTracker.planFrame(rcIn, s->encRcCfg.ltrSlotCount(), hfiPlan, dpbReport);
        if (rcErr != 0) {
            IOLockUnlock(s->lock);
            releaseEarly();
            __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
            return rcErr;
        }
    }
    if (s->encLastStamp < 0) s->encTenBit = tenBitFormat(view.format);
    s->encRcLocked = true;
    const unsigned slotIdx = s->frameHead++ % Session::FrameRing;
    Session::Frame &f = s->frames[slotIdx];
    f.frame = frame;
    memcpy(f.uuid, uuid.value, 16);
    if (tile) memset(f.pts, 0, 24);   // a tile has no time: kCMTimeInvalid
    else memcpy(f.pts, pts.value, 24);
    if (!tile && param(m, n, cc(",dur"), duration) && duration.size >= 24) memcpy(f.duration, duration.value, 24);
    else memset(f.duration, 0, 24);
    f.view = view;
    f.fed = false;
    f.forceKey = rcIn.forceKey || hfiPlan.requestSyncFrame;
    f.releaseAfterFeed = releaseAfterFeed;
    f.x = part[0]; f.y = part[1]; f.w = part[2]; f.h = part[3];
    f.ready = f.waited = false;
    f.waitUs = 0;
    f.waitSince = f.firstPage = 0;
    memset(f.writers, 0, sizeof f.writers);
    f.stamp = tile ? -1 : timeNs(pts.value);
    if (f.stamp <= s->encLastStamp) f.stamp = s->encLastStamp + 1;
    s->encLastStamp = f.stamp;
    f.lowlat = useLowLat;
    f.hasDpb = useLowLat && dpbReport.count > 0;
    if (useLowLat && s->rcSlots) {
        s->rcSlots[slotIdx].hfiPlan = hfiPlan;
        s->rcSlots[slotIdx].dpbReport = dpbReport;
    }
    IOLockUnlock(s->lock);
    if (allocRcSlots) IOFree(allocRcSlots, sizeof(Session::RcSlot) * Session::FrameRing);
#else
    IOLockLock(s->surfaceLock);
    for (unsigned i = 0; i < s->knownCount && !surface; ++i)
        if (s->known[i].id == surfaces[0]) { view = s->known[i].view; surface = true; }
    if (!surface) {
        if (!s->surfaces) s->surfaces = openSurfaceClient(s->client->task);
        if (!s->holder) s->holder = processSurfaceClient(s->client->pid);
        surface = s->surfaces && s->holder && lookupSurface(s->surfaces, surfaces[0], view, s->holder);
        if (surface && s->knownCount < 48) s->known[s->knownCount++] = {surfaces[0], view};
    }
    IOLockUnlock(s->surfaceLock);
    if (!surface) { failed(97, int32_t(surfaces[0])); return -12902; }
    IOLockLock(s->lock);
    if (s->frameHead - s->frameTail >= 64) { IOLockUnlock(s->lock); failed(98, 0); return -12911; }
    Session::Frame &f = s->frames[s->frameHead++ % Session::FrameRing];
    f.frame = frame;
    memcpy(f.uuid, uuid.value, 16);
    memcpy(f.pts, pts.value, 24);
    if (param(m, n, cc(",dur"), duration) && duration.size >= 24) memcpy(f.duration, duration.value, 24);
    else memset(f.duration, 0, 24);
    f.view = view;
    f.fed = false;
    IOLockUnlock(s->lock);
#endif
    IOLockWakeup(s->lock, &s->events, false);
    vt_host_frames_in = vt_host_frames_in + 1;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    __atomic_fetch_add(&vt_host_enc_frames_in, 1u, __ATOMIC_RELAXED);
#endif
    return 0;
}

// --- Requests from the guest -----------------------------------------------------------------------------------------------
Session *findSession(Client *c, const uint8_t *uuid) {
    for (Session *s = c->sessions; s; s = s->next)
        if (!memcmp(s->uuid, uuid, 16)) return s;
    return nullptr;
}

// The iris media session and everything of the device's the session holds (teardown, or its worker when the session idles).
void closeDevice(Session *s) {
    if (s->open) {
        uint32_t type = TypeOutputMplane;
        if (s->outputStreaming) ioctl(s, IocStreamoff, &type, 4, 0);
        type = TypeCaptureMplane;
        if (s->captureStreaming) ioctl(s, IocStreamoff, &type, 4, 0);
        for (Mapped &m : s->output) unmapBuffer(s, m);
        if (s->direct) giveSurfacesBack(s);
        for (Mapped &m : s->capture) unmapBuffer(s, m);
        unregisterSession(s);
        iris_media_close(s->device, s->v4l2);
    }
#ifdef QCOM_IRIS_ENABLE_ENCODER
    IOLockLock(s->lock);
    s->open = s->outputStreaming = s->captureStreaming = s->fast = s->direct = false;
    IOLockUnlock(s->lock);
#else
    s->open = s->outputStreaming = s->captureStreaming = s->fast = s->direct = false;
#endif
    s->sourceChange = SourceSteady;
    s->captureCount = 0;
    // Drop cached IOSurface references when a decoder session idles out without dinv so lingering
    // aerial sessions do not pin retired 4K pool surfaces; resume re-opens s->surfaces on demand.
    if (!s->encoder && s->surfaces) {
        IOLockLock(s->surfaceLock);
        s->surfaces->clientClose();
        OSSafeReleaseNULL(s->surfaces);
        s->knownCount = 0;
        IOLockUnlock(s->surfaceLock);
    }
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
void emitEncodedDrop(Session *s, const Session::Frame &f, int32_t error) {
    const uint64_t request = __atomic_fetch_add(&s->nextHostRequest, 1, __ATOMIC_RELAXED);
    uint8_t buffer[160];
    Writer w(buffer, sizeof buffer);
    w.header(cc("Eemt"), FlagHostRequest, s->uuid, request);
    w.s64(cc(",frm"), f.frame);
    w.s32(cc(",err"), error);
    w.u32(cc(",efl"), 3);   // kVTEncodeInfo_Asynchronous | kVTEncodeInfo_FrameDropped
    w.uuid(cc(",uui"), f.uuid);
    __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
    if (error) __atomic_fetch_add(&vt_host_enc_errors, 1u, __ATOMIC_RELAXED);
    sendToGuest(s->client, w, buffer);
}

// Answer any in-flight encode frames and pending ecfr/efin with kVTInvalidSessionErr (-12903)
// without blocking on guest replies so VTCompressionSessionInvalidate never deadlocks.
void cancelEncodeSession(Session *s) {
    if (!s->encoder) return;
    if (s->workerRunning) {
        IOLockLock(s->lock);
        s->stopping = true;
        IOLockWakeup(s->lock, &s->events, false);
        IOLockWakeup(s->lock, &s->replied, false);
        while (s->workerRunning) IOLockSleep(s->lock, &s->workerRunning, THREAD_UNINT);
        IOLockUnlock(s->lock);
        s->stopping = false;
    }
    if (s->client) {
        while (s->frameTail != s->frameHead) {
            const Session::Frame f = s->frames[s->frameTail++ % Session::FrameRing];
            if (f.frame == INT64_MIN) continue;
            if (!f.fed && f.releaseAfterFeed && s->surfaces) {
                IOLockLock(s->surfaceLock);
                releaseSurface(s->surfaces, f.view.id);
                IOLockUnlock(s->surfaceLock);
            }
            if (s->tiles) {
                s->tileLost = true;
                __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
            } else {
                emitEncodedDrop(s, f, -12903);
            }
        }
        if (s->finishWanted) {
            Header fh;
            fh.type = s->encFinishType;
            memcpy(fh.uuid, s->uuid, 16);
            fh.request = s->finishRequest;
            s->finishWanted = false;
            replyStatus(s->client, fh, -12903);
        }
    }
}
#endif

void teardown(Session *s) {
    if (s->workerRunning) {
        IOLockLock(s->lock);
        s->stopping = true;
        IOLockWakeup(s->lock, &s->events, false);
        IOLockWakeup(s->lock, &s->replied, false);
        while (s->workerRunning) IOLockSleep(s->lock, &s->workerRunning, THREAD_UNINT);
        IOLockUnlock(s->lock);
        s->stopping = false;
    }
    closeDevice(s);
    s->decodeOrder = false;
    s->sentDemtCount = 0;
    s->idleClosed = s->finished = s->evict = s->resync = false;
    s->evictDrainUntil = 0;
    s->idleDrained = false;
    s->statIn = s->statOut = s->statDropped = 0;
    s->lastOutAt = 0;
    s->shed = 0;
    s->shedAfter = 0;
    while (s->inputTail != s->inputHead) {
        const Session::Input &input = s->inputs[s->inputTail++ % MaxInputs];
        IOFree(input.bytes, input.capacity);
    }
    s->pendingFrames = 0;
    s->outstandingCount = 0;
    s->lastShownUs = INT64_MIN;
    for (Session::FrameTime &t : s->frameTimes) t = {-1, -1};
    s->lastInputUs = INT64_MIN;
    s->minStepUs = INT64_MAX;
    s->steps = 0;
    s->skipLogged = false;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    while (s->frameTail != s->frameHead) {
        const Session::Frame &f = s->frames[s->frameTail++ % Session::FrameRing];
        if (f.frame == INT64_MIN) continue;
        if (!f.fed && f.releaseAfterFeed && s->surfaces) {
            IOLockLock(s->surfaceLock);
            releaseSurface(s->surfaces, f.view.id);
            IOLockUnlock(s->surfaceLock);
        }
        __atomic_fetch_add(&vt_host_enc_dropped, 1u, __ATOMIC_RELAXED);
    }
    s->frameHead = s->frameTail = 0;
    if (s->rcSlots) {
        IOFree(s->rcSlots, sizeof(Session::RcSlot) * Session::FrameRing);
        s->rcSlots = nullptr;
    }
    s->encLastUseLtrMask = 0;
    s->encRcLocked = false;
    s->encLastStamp = -1;
    s->encTenBit = false;
    s->encFailed = false;
    s->encRefTracker.reset();
#else
    s->frameHead = s->frameTail = 0;
#endif
    s->finishWanted = s->draining = false;
    if (s->surfaces) {
        IOLockLock(s->surfaceLock);
        s->surfaces->clientClose();
        OSSafeReleaseNULL(s->surfaces);
        s->knownCount = 0;
        IOLockUnlock(s->surfaceLock);
    }
    OSSafeReleaseNULL(s->holder);
}

// dsup/esup: the properties the codec has, by name, each {PropertyType, ReadWriteStatus} (as macOS's host lists its
// hardware codecs'). VideoToolbox answers a property missing here itself (kVTPropertyNotSupportedErr) and sends no dcop/ecop
// or dset/eset for it: that the codec runs on hardware, which dcop/ecop answer, and the encoder's (EncoderProperties).
void supportedProperties(Client *c, const Header &h) {
    Plist *p = new Plist();
    constexpr uint32_t Capacity = 8192;
    uint8_t *buffer = static_cast<uint8_t *>(IOMallocZero(Capacity));
    if (p && buffer) {
        const int typeKeys[3] = {p->string("PropertyType"), p->string("ReadWriteStatus"), p->string("SupportedValueList")};
        const int boolean = p->string("Boolean"), readOnly = p->string("ReadOnly");
        int names[40], values[40];
        uint32_t count = 0;
        const int hardware[2] = {boolean, readOnly};
        names[count] = p->string(h.type == cc("dsup") ? "UsingHardwareAcceleratedVideoDecoder" : "UsingHardwareAcceleratedVideoEncoder");
        values[count++] = p->dict(typeKeys, hardware, 2);
#ifdef QCOM_IRIS_ENABLE_ENCODER
        const Session *s = h.type == cc("esup") ? findSession(c, h.uuid) : nullptr;
        if (s && s->encoder) {
            const int readWrite = p->string("ReadWrite"), number = p->string("Number"), enumeration = p->string("Enumeration");
            const int numberValues[2] = {number, readWrite}, booleanValues[2] = {boolean, readWrite};
            const int numbers = p->dict(typeKeys, numberValues, 2), booleans = p->dict(typeKeys, booleanValues, 2);
            auto enumerated = [&](const char *const *list, unsigned n) {
                int items[40];
                for (unsigned i = 0; i < n; ++i) items[i] = p->string(list[i]);
                const int v[3] = {enumeration, readWrite, p->array(items, n)};
                return p->dict(typeKeys, v, 3);
            };
            auto colors = [&](unsigned property) {
                const char *list[8];
                unsigned n = 0;
                for (const auto &c : EncoderColors) if (c.property == property) list[n++] = c.name;
                return enumerated(list, n);
            };
            static const char *const h264[] = {   // the kVTProfileLevel_H264_ constants of these profiles
                "H264_Baseline_1_3", "H264_Baseline_3_0", "H264_Baseline_3_1", "H264_Baseline_3_2", "H264_Baseline_4_0", "H264_Baseline_4_1",
                "H264_Baseline_4_2", "H264_Baseline_5_0", "H264_Baseline_5_1", "H264_Baseline_5_2", "H264_Baseline_AutoLevel",
                "H264_ConstrainedBaseline_AutoLevel", "H264_Main_3_0", "H264_Main_3_1", "H264_Main_3_2", "H264_Main_4_0", "H264_Main_4_1",
                "H264_Main_4_2", "H264_Main_5_0", "H264_Main_5_1", "H264_Main_5_2", "H264_Main_AutoLevel", "H264_High_3_0", "H264_High_3_1",
                "H264_High_3_2", "H264_High_4_0", "H264_High_4_1", "H264_High_4_2", "H264_High_5_0", "H264_High_5_1", "H264_High_5_2",
                "H264_High_AutoLevel", "H264_ConstrainedHigh_AutoLevel"};
            static const char *const hevc[] = {"HEVC_Main_AutoLevel", "HEVC_Main10_AutoLevel", "HEVC_MainStill_AutoLevel"};   // the last a tile session's
            static const char *const entropy[] = {"CAVLC", "CABAC"};
            for (unsigned i = 0; i < propertyCount(s); ++i) {
                if (i == PropH264EntropyMode && hevcSession(s)) continue;
                if (s->tiles && isLowLatencyRcProperty(i)) continue;
                names[count] = p->string(EncoderProperties[i].name);
                values[count++] = i == PropProfileLevel ? (hevcSession(s) ? enumerated(hevc, s->tiles ? 3 : 2) : enumerated(h264, sizeof h264 / sizeof h264[0]))
                                  : i == PropH264EntropyMode ? enumerated(entropy, 2)
                                  : i >= PropColorPrimaries && i <= PropYCbCrMatrix ? colors(i)
                                  : EncoderProperties[i].type == 'b' ? booleans : numbers;
            }
        }
#endif
        const int supported = p->dict(names, values, count);
        Writer w(buffer, Capacity);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.s32(cc(",err"), 0);
        w.plist(cc(",sup"), *p, supported);
        sendToGuest(c, w, buffer);
    }
    delete p;
    if (buffer) IOFree(buffer, Capacity);
}

bool hevcOffered() {
    static int offered = -1;
    if (offered < 0) {
        int value = 1;
        PE_parse_boot_argn("vt-hevc", &value, sizeof value);
        offered = value != 0;
    }
    return offered != 0;
}

bool vp9Offered() {
    static int offered = -1;
    if (offered < 0) {
        int value = 1;
        PE_parse_boot_argn("vt-vp9", &value, sizeof value);
        offered = value != 0;
    }
    return offered != 0;
}

bool av1Offered() {
    static int offered = -1;
    if (offered < 0) {
        int value = 1;
        PE_parse_boot_argn("vt-av1", &value, sizeof value);
        offered = value != 0;
    }
    return offered != 0;
}

void decoderList(Client *c, const Header &h) {
    Plist *p = new Plist();
    uint8_t *buffer = static_cast<uint8_t *>(IOMallocZero(4096));
    if (p && buffer) {
        // H.264, HEVC, VP9, and AV1: what the SM8550 iris media decoder supports.
        static const char *const codecs[4][3] = {
            {"avc1", "com.unixnu.videodecoder.iris.avc", "UniXNU Video Decoder - AVC (iris)"},
            {"hvc1", "com.unixnu.videodecoder.iris.hevc", "UniXNU Video Decoder - HEVC (iris)"},
            {"vp09", "com.unixnu.videodecoder.iris.vp9", "UniXNU Video Decoder - VP9 (iris)"},
            {"av01", "com.unixnu.videodecoder.iris.av1", "UniXNU Video Decoder - AV1 (iris)"},
        };
        int entries[4], count = 0;
        if (decoderDevice() != ~0u) {
            const bool allow[4] = {true, hevcOffered(), vp9Offered(), av1Offered()};
            for (int i = 0; i < 4; ++i) {
                if (!allow[i]) continue;
                const int type = p->string(codecs[i][0]);
                const int keys[5] = {p->string("VTCodecType"), p->string("CMClassImplementationName"), p->string("IsPreferredInternalPlugin"),
                                     p->string("VTRating"), p->string("CMClassImplementationID")};
                const int values[5] = {p->array(&type, 1), p->string(codecs[i][2]), p->boolean(false), p->integer(400), p->string(codecs[i][1])};
                entries[count++] = p->dict(keys, values, 5);
            }
        }
        const int list = p->array(entries, count);
        Writer w(buffer, 4096);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.plist(cc(",dec"), *p, list);
        w.u32(cc(",ver"), 6);
        sendToGuest(c, w, buffer);
    }
    delete p;
    if (buffer) IOFree(buffer, 4096);
}

#ifdef QCOM_IRIS_ENABLE_ENCODER
// --- The JPEG session -------------------------------------------------------------------------------------------------------
// CMPhoto's hardware JPEG (24A446: VideoToolbox 0x18edc8064 to 0x18edc8510, CMPhoto 0x1a6758c9c to 0x1a6759448), without a session
// on this side: a request has all of its state.
//   jcap   answered with ,err and ,jca: Version and NumberOfCores must be there; SupportsInterchangeFormats, SupportsMissingEOI,
//          SupportsRSTLogging and Supports16BitQuantizationTables are false when left out. CMPhoto asks once in a process.
//   jenc   the surfaces of the picture and of the file, and ,joo: PixelsX, PixelsY, XOffset, YOffset, Subsampling (0 is 4:2:0,
//          table 0x1a67b87e8), Flags, RecordRSTOffsets, LumaQuant and ChromaQuant (64 bytes each, by rows). Answered with ,err and
//          ,jes, the size of the file. 0xe00002e8 has CMPhoto try again with a larger surface or a lower quality (0x1a6545bc4).
//   jdec   refused: the camera subsystem has an encoder only. CMPhoto then decodes in software unless its client asked for hardware
//          (0x1a650db94 to 0x1a650dbd8), which CMCapture does not when it decodes a Live Photo's frames (0x1b0630244).
// The encoder has power only while the camera runs, so the capture daemon alone is offered it. One thread does the requests: a
// frame takes milliseconds, and the guest holds its transport's lock while it sends.
struct JpegJob {
    Client *client;
    Header header;
    OSObject *source, *target;
    uint32_t width, height;
    uint16_t quant[128];
};
struct JpegQueue {
    static constexpr unsigned Room = 8;
    IOLock *lock = nullptr;
    JpegJob jobs[Room] = {};
    unsigned head = 0, tail = 0;
    Client *running = nullptr;   // whose request the thread has
    bool started = false;
};
JpegQueue *gJpeg;

bool jpegOffered() {
    if (!&qcom_camera_jpeg_available || !&qcom_camera_jpeg_encode || !&native_legacy_surface_lookup || !&native_legacy_surface_descriptor ||
        !&native_legacy_surface_format || !&native_legacy_surface_planes || !&fuxi_surface_plane_offset || !&fuxi_surface_plane_stride ||
        !&fuxi_surface_plane_width || !&fuxi_surface_plane_height) return false;
    char name[32] = "";
    proc_selfname(name, sizeof name);
    return !strcmp(name, "cameracaptured") && qcom_camera_jpeg_available();
}

void releaseJpeg(JpegJob &job) {
    OSSafeReleaseNULL(job.source);
    OSSafeReleaseNULL(job.target);
}

int encodeJpeg(const JpegJob &job, uint32_t &bytes) {
    OSObject *source = job.source;
    const uint64_t stride = fuxi_surface_plane_stride(source, 0);
    if (native_legacy_surface_format(source) != cc("420f") || native_legacy_surface_planes(source) != 2 ||
        fuxi_surface_plane_width(source, 0) < job.width || fuxi_surface_plane_height(source, 0) < job.height ||
        fuxi_surface_plane_height(source, 1) < job.height / 2 || stride > UINT32_MAX || fuxi_surface_plane_stride(source, 1) != stride)
        return kIOReturnUnsupported;
    IOMemoryDescriptor *from = native_legacy_surface_descriptor(source), *to = native_legacy_surface_descriptor(job.target);
    if (!from || !to) return kIOReturnBadArgument;
    if (&native_adreno_service_wait_writers) {
        IOByteCount run = 0;
        const uint64_t first = from->getPhysicalSegment(0, &run, kIOMemoryMapperNone);
        const IOReturn status = first ? native_adreno_service_wait_writers(first & ~4095ull, SurfaceWaitMs) : kIOReturnVMError;
        if (status != kIOReturnSuccess) return status;
    }
    return qcom_camera_jpeg_encode(from, job.width, job.height, uint32_t(stride), fuxi_surface_plane_offset(source, 0),
                                   fuxi_surface_plane_offset(source, 1), job.quant, to, &bytes);
}

void jpegWorkerMain(void *argument, wait_result_t) {
    JpegQueue *q = static_cast<JpegQueue *>(argument);
    IOLockLock(q->lock);
    for (;;) {
        while (q->head == q->tail) IOLockSleep(q->lock, &q->head, THREAD_UNINT);
        JpegJob job = q->jobs[q->tail++ % JpegQueue::Room];
        q->running = job.client;
        IOLockUnlock(q->lock);
        uint32_t bytes = 0;
        const int error = encodeJpeg(job, bytes);
        releaseJpeg(job);
        uint8_t buffer[128];
        Writer w(buffer, sizeof buffer);
        w.header(job.header.type, FlagReply, job.header.uuid, job.header.request);
        w.s32(cc(",err"), error);
        if (!error) w.u32(cc(",jes"), bytes);
        sendToGuest(job.client, w, buffer);
        IOLockLock(q->lock);
        q->running = nullptr;
        IOLockWakeup(q->lock, &q->running, false);
    }
}

JpegQueue *jpegQueue() {
    if (!gJpeg) {
        JpegQueue *q = new JpegQueue();
        if (!q) return nullptr;
        q->lock = IOLockAlloc();
        if (!q->lock || !OSCompareAndSwapPtr(nullptr, q, &gJpeg)) {
            if (q->lock) IOLockFree(q->lock);
            delete q;
        }
    }
    return gJpeg;
}

void jpegCapabilities(Client *c, const Header &h) {
    Plist *p = jpegOffered() ? new Plist() : nullptr;
    if (!p) { replyStatus(c, h, -12900); return; }
    const int keys[2] = {p->string("Version"), p->string("NumberOfCores")}, values[2] = {p->integer(1), p->integer(1)};
    const int capabilities = p->dict(keys, values, 2);
    uint8_t buffer[256];
    Writer w(buffer, sizeof buffer);
    w.header(h.type, FlagReply, h.uuid, h.request);
    w.s32(cc(",err"), 0);
    w.plist(cc(",jca"), *p, capabilities);
    sendToGuest(c, w, buffer);
    delete p;
}

bool jpegTable(const uint8_t *p, uint32_t n, uint64_t off, uint16_t *out) {
    uint64_t at = off + 1, length = 0;
    if ((p[off] & 0xf0) != 0x40 || !plistLength(p, n, at, p[off], length) || length != 64 || at + length > n - 32) return false;
    for (unsigned i = 0; i < 64; ++i) out[i] = p[at + i];
    return true;
}

// jenc: 0 once the thread has it and will answer.
int queueJpeg(Client *c, const Header &h, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned surfaceCount) {
    JpegQueue *q = jpegOffered() ? jpegQueue() : nullptr;
    if (!q) return -12900;
    Param options;
    if (surfaceCount != 2 || !param(m, n, cc(",joo"), options)) return -12902;
    JpegJob job = {};
    job.client = c;
    job.header = h;
    int64_t x = -1, y = -1, subsampling = -1, restarts = 0, width = 0, height = 0;
    bool luma = false, chroma = false;
    const struct { const char *name; int64_t *value; } numbers[] = {
        {"PixelsX", &width}, {"PixelsY", &height}, {"XOffset", &x}, {"YOffset", &y}, {"Subsampling", &subsampling}, {"RecordRSTOffsets", &restarts},
    };
    plistEachEntry(options.value, options.size, [&](const char *name, uint64_t off) {
        int64_t value;
        for (const auto &e : numbers)
            if (!strcmp(name, e.name) && plistNodeFixed(options.value, options.size, off, value)) *e.value = value / (1 << 16);
        if (!strcmp(name, "LumaQuant")) luma = jpegTable(options.value, options.size, off, job.quant);
        if (!strcmp(name, "ChromaQuant")) chroma = jpegTable(options.value, options.size, off, job.quant + 64);
    });
    if (width <= 0 || width > 0xffff || height <= 0 || height > 0xffff || !luma || !chroma) return -12902;
    if (x || y || subsampling || restarts) return kIOReturnUnsupported;
    job.width = uint32_t(width);
    job.height = uint32_t(height);
    IOService *root = surfaceRoot();
    job.source = root ? native_legacy_surface_lookup(root, surfaces[0], c->task) : nullptr;
    job.target = root ? native_legacy_surface_lookup(root, surfaces[1], c->task) : nullptr;
    int error = job.source && job.target ? 0 : int(kIOReturnNotFound);
    IOLockLock(q->lock);
    if (!error && !q->started) {
        thread_t thread;
        q->started = kernel_thread_start(jpegWorkerMain, q, &thread) == KERN_SUCCESS;
        if (q->started) thread_deallocate(thread);
        else error = -12904;
    }
    if (!error && q->head - q->tail >= JpegQueue::Room) error = kIOReturnNoResources;
    if (!error) {
        q->jobs[q->head++ % JpegQueue::Room] = job;
        IOLockWakeup(q->lock, &q->head, false);
    }
    IOLockUnlock(q->lock);
    if (error) releaseJpeg(job);
    return error;
}

// The client goes: its waiting requests with it, once the one being done is over.
void forgetJpeg(Client *c) {
    JpegQueue *q = gJpeg;
    if (!q) return;
    IOLockLock(q->lock);
    unsigned kept = q->tail;
    for (unsigned i = q->tail; i != q->head; ++i) {
        JpegJob &job = q->jobs[i % JpegQueue::Room];
        if (job.client == c) releaseJpeg(job);
        else if (i == kept) ++kept;
        else q->jobs[kept++ % JpegQueue::Room] = job;
    }
    q->head = kept;
    while (q->running == c) IOLockSleep(q->lock, &q->running, THREAD_UNINT);
    IOLockUnlock(q->lock);
}
#endif

// encs: H.264 and HEVC encoders over the iris media encoder (VTCodecType a number here, as the Mac's host answers).
void encoderList(Client *c, const Header &h) {
    Plist *p = new Plist();
    uint8_t *buffer = static_cast<uint8_t *>(IOMallocZero(4096));
    if (p && buffer) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
        const struct { uint32_t type; const char *name, *id, *description; } codecs[2] = {
            {cc("avc1"), "H.264", qcomiris_vt_ll::encoderIdForCodec(false, encoderAveId()), "UniXNU Video Encoder - AVC (iris)"},
            {cc("hvc1"), "HEVC", qcomiris_vt_ll::encoderIdForCodec(true, encoderAveId()), "UniXNU Video Encoder - HEVC (iris)"},
        };
#else
        static const struct { uint32_t type; const char *name, *id, *description; } codecs[2] = {
            {cc("avc1"), "H.264", "com.unixnu.videoencoder.iris.avc", "UniXNU Video Encoder - AVC (iris)"},
            {cc("hvc1"), "HEVC", "com.unixnu.videoencoder.iris.hevc", "UniXNU Video Encoder - HEVC (iris)"},
        };
#endif
        int entries[2] = {};
        for (int i = 0; VtEncoder && i < 2; ++i) {
            const int keys[5] = {p->string("VTCodecType"), p->string("VTCodecName"), p->string("CMClassImplementationName"),
                                 p->string("VTRating"), p->string("CMClassImplementationID")};
            const int values[5] = {p->integer(codecs[i].type), p->string(codecs[i].name), p->string(codecs[i].description),
                                   p->integer(400), p->string(codecs[i].id)};
            entries[i] = p->dict(keys, values, 5);
        }
        const int list = p->array(entries, VtEncoder && encoderDevice() != ~0u ? 2 : 0);
        Writer w(buffer, 4096);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.plist(cc(",enc"), *p, list);
        w.u32(cc(",ver"), 6);
        sendToGuest(c, w, buffer);
    }
    delete p;
    if (buffer) IOFree(buffer, 4096);
}

void createDecoder(Client *c, const Header &h, const uint8_t *m, uint32_t n) {
    int32_t codec = 0;
    paramS32(m, n, cc(",cod"), codec);
    Session *s = findSession(c, h.uuid);
    if (!s) {
        s = new Session();
        if (!s || !(s->lock = IOLockAlloc()) || !(s->surfaceLock = IOLockAlloc())) {
            if (s && s->lock) IOLockFree(s->lock);
            delete s;
            replyStatus(c, h, -12904);
            return;
        }
        s->client = c;
        PE_parse_boot_argn("vt-max-fps", &s->deliveryLimitFps, sizeof s->deliveryLimitFps);
        if (s->deliveryLimitFps > 1000) s->deliveryLimitFps = 0;
        memcpy(s->uuid, h.uuid, 16);
        IOLockLock(c->listLock);
        s->next = c->sessions;
        c->sessions = s;
        IOLockUnlock(c->listLock);
        vt_host_sessions = vt_host_sessions + 1;
    }
    s->codec = uint32_t(codec);
    s->encoder = h.type == cc("+enc");
    Plist *p = new Plist();
    uint8_t buffer[256];
    if (p) {
        const int keys[1] = {p->string("VTHostBuildVersion")};
        const int values[1] = {p->string("UniXNU iris")};
        const int info = p->dict(keys, values, 1);
        Writer w(buffer, sizeof buffer);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.s32(cc(",err"), 0);
        w.u32(cc(",ver"), 6);
        w.plist(cc(",hin"), *p, info);
        sendToGuest(c, w, buffer);
    }
    delete p;
}

// Dpba: the pixel buffers the guest should make for this session's frames.
void pixelBufferAttributes(Session *s) {
    Plist *p = new Plist();
    uint8_t buffer[512];
    if (!p) return;
    // '420v', or 'x420' for a 10-bit stream ('420f', 'xf20' for a full-range one, as Apple's decoders give): the player of a 10-bit (HDR) video takes nothing else and drops 420v frames
    // unseen (the lock screen's aerials stayed black), so the device's 8 bits are widened into it (copyFrame).
    const int format = p->integer(s->tenBit ? s->fullRange ? cc("xf20") : cc("x420") : s->fullRange ? cc("420f") : cc("420v"));
    // A 10-bit stream's surfaces as tall as the device's padded rows (P3): the reference decoder's P010 puts the chroma right after a luma
    // plane of the height aligned to 32 (2176 for 2160). The device's own number once its CAPTURE format is known
    // (setUpCapture sends Dpba again if it differs), this guess till then.
    const int keys[7] = {p->string("Width"), p->string("Height"), p->string("PixelFormatType"), p->string("BytesPerRowAlignment"),
                         p->string("PlaneAlignment"), p->string("IOSurfaceProperties"), p->string("ExtendedPixelsBottom")};
    // Planes aligned to the host's pages for P3: CoreVideo puts the luma 512 bytes into the surface at 256, and the device takes
    // only page-aligned guest memory (udmabuf); at 4096 the luma starts at 4096 and the chroma right after its padded rows.
    const int values[7] = {p->integer(s->width), p->integer(s->height), p->array(&format, 1), p->integer(s->tenBit ? 64 : 128),
                           p->integer(directLayout() ? 4096 : 256),
                           p->dict(nullptr, nullptr, 0), p->integer(s->extendBottom)};
    const int attributes = p->dict(keys, values, s->extendBottom ? 7 : 6);
    Writer w(buffer, sizeof buffer);
    w.header(cc("Dpba"), 0, s->uuid, 0);
    w.plist(cc(",pba"), *p, attributes);
    sendToGuest(s->client, w, buffer);
    delete p;
}

// What the decoder is not given, so that VideoToolbox decodes it in software instead: a picture outside the coded sizes
// the device reports (ENUM_FRAMESIZES; Qualcomm's start at 96x96), or a stream that is not 4:2:0, since the CAPTURE queue is
// Whether an H.264 sequence parameter set (its NAL unit) says frame_mbs_only_flag 0: H.264 7.3.2.1.1. One cut short: no.
bool h264Interlaced(const uint8_t *nal, uint32_t n) {
    uint32_t at = 4 * 8;   // bits of the NAL unit past its header, profile_idc, the constraint flags and level_idc; emulation bytes skipped
    uint32_t byte = 0, zeros = 0, read = 0;
    bool over = false;
    uint8_t current = 0;
    auto bit = [&]() -> uint32_t {
        if (!(read & 7)) {
            if (byte < n && zeros >= 2 && nal[byte] == 3) { ++byte; zeros = 0; }
            if (byte >= n) { over = true; return 0; }
            current = nal[byte++];
            zeros = current ? 0 : zeros + 1;
        }
        return current >> (7 - (read++ & 7)) & 1;
    };
    auto bits = [&](uint32_t count) { uint32_t v = 0; while (count--) v = v << 1 | bit(); return v; };
    auto ue = [&]() -> uint32_t {
        uint32_t leading = 0;
        while (!over && leading < 32 && !bit()) ++leading;
        return over || leading > 31 ? 0 : (1u << leading) - 1 + bits(leading);
    };
    while (at--) (void)bit();
    if (over) return false;
    const uint8_t profile = nal[1];
    ue();                                                        // seq_parameter_set_id
    if (profile == 100) {
        if (ue() == 3) bit();                                    // chroma_format_idc, separate_colour_plane_flag
        ue(); ue(); bit();                                       // bit_depth_luma_minus8, _chroma_minus8, qpprime_y_zero_transform_bypass_flag
        if (bit())                                               // seq_scaling_matrix_present_flag
            for (unsigned list = 0; list < 8 && !over; ++list) {
                if (!bit()) continue;
                uint32_t last = 8, following = 8;                // scaling_list()
                for (unsigned i = 0, count = list < 6 ? 16 : 64; i < count && !over; ++i) {
                    if (following) {
                        const uint32_t code = ue();              // delta_scale, se(v)
                        following = (last + (code & 1 ? (code + 1) / 2 : 0u - code / 2)) & 255;
                    }
                    last = following ? following : last;
                }
            }
    }
    ue();                                                        // log2_max_frame_num_minus4
    const uint32_t order = ue();                                 // pic_order_cnt_type
    if (order == 0) ue();
    else if (order == 1) {
        bit(); ue(); ue();                                       // delta_pic_order_always_zero_flag, the two offsets
        for (uint32_t cycle = ue(); cycle-- && !over;) ue();
    }
    ue(); bit(); ue(); ue();                                     // max_num_ref_frames, gaps_allowed, the width and height in macroblocks
    const uint32_t framesOnly = bit();
    return !over && !framesOnly;
}

// NV12 alone (H.264 High 10, 4:2:2 and 4:4:4 profiles, which the codec fails frame by frame; HEVC by the hvcC's chroma format
// and bit depths: Main 10 comes out as 8-bit NV12, which the 420v pixel buffers VideoToolbox is given want anyway).
bool decodableFormat(const ImageDescription &d) {
    Atom record;
    if (find(d.extensions, d.extensionsSize, cc("avcC"), record)) {
        if (record.size < 4) return false;
        const uint8_t profile = record.body[1];
        if (profile != 66 && profile != 77 && profile != 100) return false;   // Baseline, Main, High
        // Frames alone: the codec takes no field or MBAFF pictures (the settings change refuses them, iris_hfi_gen2_response.c).
        const uint32_t n = record.size < 8 || !(record.body[5] & 0x1f) ? 0 : be16(record.body + 6);
        return !n || record.size - 8 < n || !h264Interlaced(record.body + 8, n);
    }
    if (find(d.extensions, d.extensionsSize, cc("hvcC"), record)) {
        if (record.size < 23) return false;
        const uint8_t chroma = record.body[16] & 3, lumaDepth = (record.body[17] & 7) + 8, chromaDepth = (record.body[18] & 7) + 8;
        return chroma == 1 && lumaDepth == chromaDepth && (lumaDepth == 8 || lumaDepth == 10);   // the depths NV12 and P010 have
    }
    if (find(d.extensions, d.extensionsSize, cc("vpcC"), record)) {
        if (record.size < 12 || record.body[0] != 1) return false;
        const uint8_t profile = record.body[4], bitDepth = (record.body[6] >> 4) & 0x0f;
        return (profile == 0 || profile == 2) && (bitDepth == 8 || bitDepth == 10);
    }
    if (find(d.extensions, d.extensionsSize, cc("av1C"), record)) {
        if (record.size < 4 || (record.body[0] & 0x80) == 0) return false;
        const uint8_t seqProfile = (record.body[1] >> 5) & 7;
        const uint8_t twelveBit = (record.body[2] >> 5) & 1;
        const uint8_t monochrome = (record.body[2] >> 4) & 1;
        const uint8_t chromaSubX = (record.body[2] >> 3) & 1;
        const uint8_t chromaSubY = (record.body[2] >> 2) & 1;
        return seqProfile == 0 && !twelveBit && !monochrome && chromaSubX == 1 && chromaSubY == 1;
    }
    return false;
}

bool decodableSize(Session *s, uint32_t pixelformat) {
    uint32_t sizes[11] = {0, pixelformat};   // struct v4l2_frmsizeenum: index, pixel_format, type, stepwise, reserved
    const int r = ioctl(s, IocEnumFramesizes, sizes, sizeof sizes, sizeof sizes);
    if (r) return true;   // a device that does not say lets the codec decide
    const uint32_t minWidth = sizes[3], maxWidth = sizes[4], minHeight = sizes[6], maxHeight = sizes[7];
    const uint32_t macroblocks = ((s->width + 15) / 16) * ((s->height + 15) / 16), most = sizes[9];   // iris media's
    const bool fits = s->width >= minWidth && s->width <= maxWidth && s->height >= minHeight && s->height <= maxHeight && (!most || macroblocks <= most);
    if (!fits) trace("%ux%u outside %u..%u x %u..%u", s->width, s->height, minWidth, maxWidth, minHeight, maxHeight);
    return fits;
}

void clearReplay(Session *s) {
    for (unsigned i = 0; i < s->replayCount; ++i) IOFree(s->replay[i].bytes, s->replay[i].size);
    s->replayCount = 0;
    s->replaySize = 0;
    s->replayable = false;
}

// The saved frames given to the device again ahead of the next (the lock held, the device session just started again): decoded
// for the frames after them to refer to, none handed over (not outstanding, emitFrame and feedInput pass them by).
void replayInputs(Session *s) {
    for (unsigned i = 0; i < s->replayCount; ++i) {
        const Session::Saved &saved = s->replay[i];
        const uint32_t prefix = s->parametersSent ? 0 : s->parameterSetsSize;
        uint8_t *bytes = static_cast<uint8_t *>(IOMalloc(prefix + saved.size));
        if (!bytes) return;
        memcpy(bytes, s->parameterSets, prefix);
        memcpy(bytes + prefix, saved.bytes, saved.size);
        s->parametersSent = true;
        s->inputs[s->inputHead++ % MaxInputs] = {saved.frame, bytes, prefix + saved.size, prefix + saved.size, saved.ptsUs, saved.tid};
    }
}

void forgetStartMessage(Session *s) {
    clearReplay(s);
    if (s->startMessage) IOFree(s->startMessage, s->startSize);
    s->startMessage = nullptr;
    s->startSize = 0;
}

void keepStartMessage(Session *s, const uint8_t *m, uint32_t n) {
    if (s->startMessage == m) return;
    forgetStartMessage(s);
    if (!(s->startMessage = static_cast<uint8_t *>(IOMalloc(n)))) return;
    memcpy(s->startMessage, m, n);
    s->startSize = n;
}

int startSession(Session *s, const uint8_t *m, uint32_t n, bool fresh = true);

// A frame for a session whose device session went idle (workerMain): a new one, started as the last dsta did. A stream goes on
// from a sync sample after a dfin (a seek, a loop); a frame before one decodes wrong until the next.
void resumeSession(Session *s) {
    if (!s->startMessage) return;
    // The same stream: the layers kept stay as they were (frames above them were never given, and nothing can refer to them).
    const int64_t minStepUs = s->minStepUs, lastInputUs = s->lastInputUs;
    const unsigned steps = s->steps;
    const int error = startSession(s, s->startMessage, s->startSize, false);
    if (error) failed(90, error);
    s->minStepUs = minStepUs;
    s->lastInputUs = lastInputUs;
    s->steps = steps;
}

// Room for `self`'s device session (SoftDeviceSessions, HardDeviceSessions): the least recently fed other sessions told to let
// theirs go, and waited for -- briefly, and by looking in gTable only: the session may be another process's, gone at any time
// outside gTableLock. Its worker lets go at its next turn and waits on nothing of this thread's. `force`: the device refused
// `self`, the least recently fed other session goes whatever the counts. Whether any went.
bool makeRoom(Session *self, bool force = false) {
    bool any = false;
    uint64_t idleTicks;
    nanoseconds_to_absolutetime(uint64_t(EvictIdleMs) * 1000000, &idleTicks);
    for (;;) {
        const uint64_t now = mach_absolute_time();
        IOLockLock(gTableLock);
        unsigned open = 0;
        uint64_t activePixels = uint64_t(self->width) * self->height;
        bool anyTenBit = self->tenBit;
        Session *oldest = nullptr, *oldestIdle = nullptr, *oldestDone = nullptr;
        for (Session *s : gTable) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
            if (!s || s == self || s->encoder || !s->open || !s->workerRunning || s->evict) continue;
#else
            if (!s || s == self || !s->open || !s->workerRunning || s->evict) continue;
#endif
            ++open;
            activePixels += uint64_t(s->width) * s->height;
            if (s->tenBit) anyTenBit = true;
            if (!oldest || s->lastInputAt < oldest->lastInputAt) oldest = s;
            const bool drainable = s->outstandingCount <= EvictFrames && s->inputHead == s->inputTail;
            if (drainable && (!oldestDone || s->lastInputAt < oldestDone->lastInputAt)) oldestDone = s;
            // Of those idle for EvictIdleMs with every frame fed and at most EvictFrames to come out (drained before it goes),
            // one whose stream finished (dfin) first, then the least recently fed. Not one with more: the player reads a clip in
            // at once and shows it over seconds -- the clip on screen, cut (11-04: its frames failed, the player killed).
            if (now - s->lastInputAt >= idleTicks && drainable &&
                (!oldestIdle || (s->finished && !oldestIdle->finished) ||
                 (s->finished == oldestIdle->finished && s->lastInputAt < oldestIdle->lastInputAt)))
                oldestIdle = s;
        }
        unsigned softCap = SoftDeviceSessions, hardCap = HardDeviceSessions;
        sessionLimits(activePixels, anyTenBit, softCap, hardCap);
        // Never one with more than EvictFrames still to hand over, but for a device refusal: the player shows a clip seconds
        // after reading it in, and a clip on screen whose frames all came back without pixels killed it (11-04 on the reference device, v3:
        // dropped or failed alike). Past hardCap, the least recently fed of those, idle or not (it starts again).
        Session *victim = force && !any ? oldest : open >= hardCap ? oldestDone : open >= softCap ? oldestIdle : nullptr;
        if (victim) {
            IOLockLock(victim->lock);
            victim->evict = true;
            IOLockUnlock(victim->lock);
            IOLockWakeup(victim->lock, &victim->events, false);
            IOLockWakeup(victim->lock, &victim->replied, false);
            IOLog("vt %u let go (%u open, last %llu ms)\n", victim->v4l2, open,
                  (now - victim->lastInputAt) * EvictIdleMs / idleTicks);
        }
        IOLockUnlock(gTableLock);
        if (!victim) return any;
        any = true;
        for (unsigned waited = 0; waited < 500 + EvictDrainMs; waited += 2) {
            bool registered = false;
            IOLockLock(gTableLock);
            for (Session *s : gTable) registered = registered || s == victim;
            IOLockUnlock(gTableLock);
            if (!registered) break;
            IOSleep(2);
        }
    }
}

// `fresh`: a dsta's (a device refusal then makes room by force, once); not a session started again after it was let go, which
// would take the device from another as often as both get a sync sample.
int startSession(Session *s, const uint8_t *m, uint32_t n, bool fresh) {
    Param fds;
    ImageDescription d;
    if (!param(m, n, cc(",fds"), fds) || !imageDescription(fds.value, fds.size, d)) return -12902;
    if (d.codec != cc("avc1") && d.codec != cc("hvc1") && d.codec != cc("hev1") && d.codec != cc("vp09") && d.codec != cc("av01")) return -12906;
    if ((d.codec == cc("hvc1") || d.codec == cc("hev1")) && !hevcOffered()) return -12906;
    if (d.codec == cc("vp09") && !vp9Offered()) return -12906;
    if (d.codec == cc("av01") && !av1Offered()) return -12906;
    if (!decodableFormat(d)) return -12910;   // kVTVideoDecoderUnsupportedDataFormatErr
    if (!parameterSets(s, d)) {
        trace("vt configuration refused: codec %08x extensions %u copied %u capacity %u",
              d.codec, d.extensionsSize, s->parameterSetsSize, s->parameterSetsCapacity);
        return -12909;
    }
    trace("vt configuration: codec %08x NAL bytes %u length %u temporal layers %u delivery limit %u",
          d.codec, s->parameterSetsSize, s->nalLength, s->temporalLayers, s->deliveryLimitFps);
    teardown(s);
    s->lastInputAt = mach_absolute_time();
    s->width = d.width;
    s->height = d.height;
    s->parametersSent = false;
    s->pendingFrames = 0;
    s->device = decoderDevice();
    if (s->device == ~0u) return -12906;
    makeRoom(s);
    int r = iris_media_open(s->device, &s->v4l2);
    if (r) { failed(1, r); return -12911; }
    s->open = true;
    // A session that does not start lets its device session go at once (VideoToolbox decodes in software then; held, it was a
    // device session no one would close until the dinv).
    auto refuse = [s](int error) { closeDevice(s); return error; };
    registerSession(s);
    s->fast = true;
    const uint32_t v4l2Codec = d.codec == cc("avc1") ? cc("462H") :
                               d.codec == cc("vp09") ? cc("09PV") :
                               d.codec == cc("av01") ? cc("10VA") : cc("CVEH");
    if (!decodableSize(s, v4l2Codec)) { teardown(s); return -12910; }
    uint32_t subscription[8] = {EventSourceChange, 0, 0, 0, 0, 0, 0, 0};
    r = ioctl(s, IocSubscribeEvent, subscription, sizeof subscription, 0);
    if (r) failed(2, r);
    subscription[0] = EventEos;
    ioctl(s, IocSubscribeEvent, subscription, sizeof subscription, 0);
    V4l2Format f = {};
    f.type = TypeOutputMplane;
    f.width = d.width;
    f.height = d.height;
    f.pixelformat = v4l2Codec;   // V4L2_PIX_FMT_H264 'H264', _HEVC 'HEVC', _VP9 'VP90', _AV1 'AV01' (little endian)
    f.num_planes = 1;
    f.planes[0].sizeimage = OutputBytes;
    r = ioctl(s, IocSFmt, &f, sizeof f, sizeof f);
    if (r) { failed(3, r); return refuse(-12911); }
    // Decode order (display delay 0): every frame out as soon as decoded, as Apple's host gives them (a device without it says
    // EINVAL: display order, every dfrm answered at once as before).
    // vt-order=0 keeps the device's display order (pictures held back until later ones arrive, the tail out at a drain).
    int order = 1;
    PE_parse_boot_argn("vt-order", &order, sizeof order);
    uint32_t control[2] = {CidDecDisplayDelayEnable, 1};
    s->decodeOrder = order && !ioctl(s, IocSCtrl, control, sizeof control, sizeof control);
    control[0] = CidDecDisplayDelay;
    control[1] = 0;
    if (s->decodeOrder) s->decodeOrder = !ioctl(s, IocSCtrl, control, sizeof control, sizeof control);
    uint32_t request[5] = {OutputBuffers, TypeOutputMplane, MemoryUserPtr, 0, 0};
    r = ioctl(s, IocReqbufs, request, sizeof request, sizeof request);
    if (r || request[0] < OutputBuffers) { failed(4, r ? r : int32_t(request[0])); return refuse(-12904); }
    for (unsigned i = 0; i < OutputBuffers; ++i)
        if (!mapBuffer(s, TypeOutputMplane, i, s->output[i])) return refuse(-12904);
    uint32_t type = TypeOutputMplane;
    r = ioctl(s, IocStreamon, &type, 4, 0);
    if (r) {
        failed(5, r);
        refuse(0);
        if (fresh && makeRoom(s, true)) return startSession(s, m, n, false);
        return -12911;
    }
    s->outputStreaming = true;
    s->stopping = false;
    s->workerRunning = true;
    if (kernel_thread_start(workerMain, s, &s->worker) != KERN_SUCCESS) { s->workerRunning = false; return refuse(-12904); }
    thread_deallocate(s->worker);
    s->extendBottom = directLayout() ? ((s->height + 31) & ~31u) - s->height : 0;
    s->fullRange = false;
    pixelBufferAttributes(s);
    IOLog("vt: session %u %ux%u %c%c%c%c\n", s->v4l2, s->width, s->height, d.codec >> 24, d.codec >> 16, d.codec >> 8, d.codec);
    return 0;
}

// The presentation time of a sample buffer's first sample, in microseconds, from its stia (CMSampleTimingInfo: duration,
// presentation and decode CMTime, each value int64, timescale int32, flags uint32, epoch int64, little endian); -1 if none.
int64_t presentationUs(const Atom &sbuf) {
    Atom stia;
    if (!find(sbuf.body, sbuf.size, cc("stia"), stia) || stia.size < 48) return -1;
    int64_t value;
    int32_t timescale;
    uint32_t flags;
    memcpy(&value, stia.body + 24, 8);
    memcpy(&timescale, stia.body + 32, 4);
    memcpy(&flags, stia.body + 36, 4);
    if (!(flags & 1) || timescale <= 0 || value < 0) return -1;   // kCMTimeFlags_Valid
    return value / timescale * 1000000 + value % timescale * 1000000 / timescale;
}

// Return true if an AV1 low-overhead OBU sample already carries an OBU_SEQUENCE_HEADER (type 1).
bool av1HasSequenceHeader(const uint8_t *p, uint32_t size) {
    uint32_t off = 0;
    for (unsigned n = 0; n < 8 && off < size; ++n) {
        const uint8_t hdr = p[off++];
        if (hdr & 0x80u) return false;   // obu_forbidden_bit must be 0
        const uint8_t obuType = (hdr >> 3) & 0x0fu;
        const bool hasExt = (hdr & 0x04u) != 0;
        const bool hasSize = (hdr & 0x02u) != 0;
        if (hasExt) {
            if (off >= size) return false;
            ++off;
        }
        if (obuType == 1u) return true;   // OBU_SEQUENCE_HEADER
        if (obuType == 3u || obuType == 6u) return false;   // frame header / frame precedes no seq header
        if (!hasSize) return false;
        uint64_t obuSize = 0;
        bool done = false;
        for (unsigned k = 0; k < 5 && off < size; ++k) {
            const uint8_t b = p[off++];
            obuSize |= uint64_t(b & 0x7fu) << (7u * k);
            if ((b & 0x80u) == 0) { done = true; break; }
        }
        if (!done || obuSize > uint64_t(size - off)) return false;
        off += uint32_t(obuSize);
    }
    return false;
}

// If an AV1 sample begins with an OBU_TEMPORAL_DELIMITER (type 2), return its byte length so
// av1C configOBU can be inserted immediately after it (preserving canonical TU ordering).
uint32_t av1LeadingTdLength(const uint8_t *p, uint32_t size) {
    if (size < 2u || (p[0] & 0x80u) || ((p[0] >> 3) & 0x0fu) != 2u) return 0;
    uint32_t off = 1u;
    if (p[0] & 0x04u) {
        if (off >= size) return 0;
        ++off;
    }
    if ((p[0] & 0x02u) == 0u) return 0;
    uint64_t obuSize = 0;
    bool done = false;
    for (unsigned k = 0; k < 5 && off < size; ++k) {
        const uint8_t b = p[off++];
        obuSize |= uint64_t(b & 0x7fu) << (7u * k);
        if ((b & 0x80u) == 0u) { done = true; break; }
    }
    if (!done || obuSize > uint64_t(size - off)) return 0;
    return off + uint32_t(obuSize);
}

// Whether a sample is a sync sample: its first VCL NAL unit an HEVC IRAP picture (types 16-23) or an H.264 IDR one (5).
bool syncSample(const Session *s, const uint8_t *p, const uint8_t *end) {
    if (s->nalLength == 0) {
        if (s->codec == cc("vp09")) {
            if (p >= end || (p[0] >> 6) != 2u) return false;
            const uint32_t profile = ((p[0] >> 5) & 1u) | (((p[0] >> 4) & 1u) << 1);
            const uint32_t showExisting = (profile == 3u) ? ((p[0] >> 2) & 1u) : ((p[0] >> 3) & 1u);
            if (showExisting) return false;
            const uint32_t frameType = (profile == 3u) ? ((p[0] >> 1) & 1u) : ((p[0] >> 2) & 1u);
            return frameType == 0;
        }
        return true;   // AV1 OBU: let sequence/keyframe OBUs pass conservatively
    }
    while (uint32_t(end - p) > s->nalLength) {
        uint32_t length = 0;
        for (uint32_t i = 0; i < s->nalLength; ++i) length = length << 8 | p[i];
        p += s->nalLength;
        if (!length || length > uint32_t(end - p)) return false;
        if (hevcSession(s)) {
            const unsigned type = (p[0] >> 1) & 0x3f;
            if (type < 32) return type >= 16 && type <= 23;
        } else {
            const unsigned type = p[0] & 0x1f;
            if (type >= 1 && type <= 5) return type == 5;
        }
        p += length;
    }
    return false;
}

// dfrm: the frame's NAL units as Annex B, kept for the worker (selector 3 never waits for an OUTPUT buffer).
int queueFrame(Session *s, const uint8_t *m, uint32_t n);

// A dfrm: a synchronous one, in decode order, answered after its frame's Demt (answerFrame: Deferred); otherwise answered by the
// caller with what queueFrame says, at once.
constexpr int Deferred = 1;
int queueFrameAnswered(Session *s, const uint8_t *m, uint32_t n, uint64_t request, bool sync) {
    int64_t frame = 0;
    paramS64(m, n, cc(",frm"), frame);
    IOLockLock(s->lock);
    const bool deferred = sync && s->decodeOrder && s->syncReplyCount < MaxSyncReplies;
    if (deferred) s->syncReplies[s->syncReplyCount++] = {frame, request, 0, false};
    IOLockUnlock(s->lock);
    const int error = queueFrame(s, m, n);
    if (!deferred && !sync && !error) {
        // Asynchronous: answered once fewer than AsyncInFlight of the session's frames are out.
        IOLockLock(s->lock);
        const bool held = s->decodeOrder && asyncOut(s) > AsyncInFlight && s->syncReplyCount < MaxSyncReplies;
        if (held) s->syncReplies[s->syncReplyCount++] = {frame, request, 0, true};
        IOLockUnlock(s->lock);
        if (!held) return 0;
        releaseAsync(s);   // a frame handed over meanwhile
        return Deferred;
    }
    if (!deferred) return error;
    if (error) answerFrame(s, frame, error);   // never queued: answered now (nothing if a Demt answered it already)
    return Deferred;
}

int queueFrame(Session *s, const uint8_t *m, uint32_t n) {
    IOLockLock(s->lock);   // the worker's idle close reads them
    s->lastInputAt = mach_absolute_time();
    const bool wasFinished = s->finished;
    s->finished = false;
    s->idleDrained = false;
    IOLockUnlock(s->lock);
    int64_t frame = 0;
    paramS64(m, n, cc(",frm"), frame);
    Param sbf;
    Atom sbuf, sdat;
    if (!param(m, n, cc(",sbf"), sbf) || !find(sbf.value, sbf.size, cc("sbuf"), sbuf) || !find(sbuf.body, sbuf.size, cc("sdat"), sdat))
        return -12902;
    const bool sync = syncSample(s, sdat.body, sdat.body + sdat.size);
    if (wasFinished && !sync) s->goesOn = true;
    // Its device session let go, or behind: nothing till a sync sample, which (re)starts the device session as the dsta did.
    // A session let go with every frame since its last sync sample kept starts again at any frame, from those.
    if (s->resync) {
        if (!sync && !(s->idleClosed && s->replayable && s->replayCount)) {
            handOverDropped(s, frame, false);
            vt_host_frames_in = vt_host_frames_in + 1;
            return 0;
        }
        if (s->idleClosed) {
            if (s->lastInputAt >= s->resumeAfter) resumeSession(s);
            if (!s->outputStreaming) {   // the device would not: a sync sample a second later tries again
                s->idleClosed = s->resync = true;
                if (s->lastInputAt >= s->resumeAfter) {
                    uint64_t second;
                    nanoseconds_to_absolutetime(1000000000ULL, &second);
                    s->resumeAfter = s->lastInputAt + second;
                }
                handOverDropped(s, frame, false);
                vt_host_frames_in = vt_host_frames_in + 1;
                return 0;
            }
            if (!sync) {
                IOLockLock(s->lock);
                replayInputs(s);
                IOLockUnlock(s->lock);
            }
            IOLog("vt %u again at %lld (%u replayed)\n", s->v4l2, frame,
                  sync ? 0 : s->replayCount);
        }
        s->resync = false;
    }
    if (!s->outputStreaming) return -12902;
    const uint32_t capacity = sdat.size + (s->nalLength < 4 ? sdat.size : 0) + (s->parametersSent ? 0 : s->parameterSetsSize) + 64;
    uint8_t *bytes = static_cast<uint8_t *>(IOMalloc(capacity));
    if (!bytes) return -12904;
    uint32_t at = 0;
    const uint8_t start[4] = {0, 0, 0, 1};
    uint32_t bodyOff = 0;
    if (!s->parametersSent) {
        const bool isAv1 = s->codec == cc("av01");
        const bool skipDupSeq = isAv1 && s->parameterSetsSize &&
                                av1HasSequenceHeader(sdat.body, sdat.size);
        if (s->parameterSetsSize && !skipDupSeq) {
            const uint32_t tdLen = isAv1 ? av1LeadingTdLength(sdat.body, sdat.size) : 0;
            if (tdLen && tdLen <= capacity) {
                memcpy(bytes, sdat.body, tdLen);
                at = tdLen;
                bodyOff = tdLen;
            }
            if (at + s->parameterSetsSize <= capacity) {
                memcpy(bytes + at, s->parameterSets, s->parameterSetsSize);
                at += s->parameterSetsSize;
            }
        }
        s->parametersSent = true;
    }
    const uint32_t prefix = at;
    const uint8_t *p = sdat.body + bodyOff, *end = sdat.body + sdat.size;
    // The temporal layer of the frame's first VCL NAL unit (HEVC types 0-31; nuh_temporal_id_plus1 the low 3 bits of byte 2).
    uint8_t tid = 0;
    bool vcl = !hevcSession(s);
    if (s->nalLength == 0) {
        const uint32_t rem = sdat.size - bodyOff;
        if (at + rem <= capacity) {
            memcpy(bytes + at, sdat.body + bodyOff, rem);
            at += rem;
        } else failed(7, int32_t(rem));
    } else while (uint32_t(end - p) > s->nalLength) {
        uint32_t length = 0;
        for (uint32_t i = 0; i < s->nalLength; ++i) length = length << 8 | p[i];
        p += s->nalLength;
        if (length > uint32_t(end - p) || at + 4 + length > capacity) { failed(7, int32_t(length)); break; }
        if (!vcl && length >= 2 && ((p[0] >> 1) & 0x3f) < 32) { vcl = true; tid = (p[1] & 7) ? uint8_t((p[1] & 7) - 1) : 0; }
        memcpy(bytes + at, start, 4);
        memcpy(bytes + at + 4, p, length);
        at += 4 + length;
        p += length;
    }
    IOLockLock(s->lock);
    const int64_t ptsUs = presentationUs(sbuf);
    if (ptsUs >= 0 && s->lastInputUs != INT64_MIN) {
        const int64_t step = ptsUs > s->lastInputUs ? ptsUs - s->lastInputUs : s->lastInputUs - ptsUs;
        if (step > 0 && step < 1000000) { if (step < s->minStepUs) s->minStepUs = step; ++s->steps; }
    }
    if (ptsUs >= 0) s->lastInputUs = ptsUs;
    if (tid > keptLayer(s)) {
        // Z0 here and now: handed over as dropped on the player's own thread, which is held back by it -- queued, the 7 in 8
        // the device never sees outran the worker and filled MaxInputs (-12911) at the player's 4000-5000 frames a second.
        // VideoToolbox takes frames back in any order (decode order is not output order).
        IOLockUnlock(s->lock);
        IOFree(bytes, capacity);
        handOverDropped(s, frame, false);
        vt_host_frames_skipped = vt_host_frames_skipped + 1;
        vt_host_frames_in = vt_host_frames_in + 1;
        return 0;
    }
    if (!s->decodeOrder && s->inputHead - s->inputTail >= MaxBacklog && hevcSession(s) && s->temporalLayers >= 2 && keptLayer(s) > 0 &&
        s->lastInputAt >= s->shedAfter) {
        // Behind: one temporal layer more given up; feedInput hands over the frames of it already waiting, as dropped.
        ++s->shed;
        uint64_t wait;
        nanoseconds_to_absolutetime(uint64_t(ShedMs) * 1000000, &wait);
        s->shedAfter = s->lastInputAt + wait;
        const unsigned kept = keptLayer(s), waiting = s->inputHead - s->inputTail;
        IOLockUnlock(s->lock);
        IOLog("vt %u behind (%u): keeps layers 0-%u\n", s->v4l2, waiting, kept);
        IOLockLock(s->lock);
    }
    if (s->inputHead - s->inputTail >= MaxInputs) {
        IOLockUnlock(s->lock);
        IOFree(bytes, capacity);
        failed(6, 0);
        return -12911;
    }
    // Kept for a start again: from a sync sample on, while all fit.
    if (sync) { clearReplay(s); s->replayable = true; }
    if (s->replayable) {
        uint8_t *copy = nullptr;
        if (s->replayCount < MaxReplay && s->replaySize + (at - prefix) <= MaxReplayBytes &&
            (copy = static_cast<uint8_t *>(IOMalloc(at - prefix)))) {
            memcpy(copy, bytes + prefix, at - prefix);
            s->replay[s->replayCount++] = {frame, copy, at - prefix, ptsUs, tid};
            s->replaySize += at - prefix;
        } else {
            clearReplay(s);
        }
    }
    s->inputs[s->inputHead++ % MaxInputs] = {frame, bytes, at, capacity, ptsUs, tid};
    ++s->pendingFrames;
    ++s->statIn;
    if (s->outstandingCount < MaxInputs) s->outstanding[s->outstandingCount++] = frame;
    IOLockUnlock(s->lock);
    IOLockWakeup(s->lock, &s->events, false);
    vt_host_frames_in = vt_host_frames_in + 1;
    return 0;
}

}  // namespace

extern "C" {

// Whether the board has a media decoder or encoder: the transport publishes Apple's driver only then.
bool vt_host_available(void) { return decoderDevice() != ~0u || encoderDevice() != ~0u; }

void *vt_host_client_open(void *transport, bool (*send)(void *, const uint8_t *, uint32_t), task_t task, int pid) {
    if (!gTableLock) {
        IOLock *lock = IOLockAlloc();
        if (!OSCompareAndSwapPtr(nullptr, lock, &gTableLock)) IOLockFree(lock);
    }
    if (!gSgLock) {
        IOLock *lock = IOLockAlloc();
        if (!OSCompareAndSwapPtr(nullptr, lock, &gSgLock)) IOLockFree(lock);
    }
    Client *c = new Client();
    if (!c) return nullptr;
    c->transport = transport;
    c->send = send;
    c->task = task;
    c->pid = pid;
    c->lock = IOLockAlloc();
    c->listLock = IOLockAlloc();
    c->sessions = nullptr;
    return c;
}

void vt_host_client_close(void *host) {
    Client *c = static_cast<Client *>(host);
    if (!c) return;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    forgetJpeg(c);
#endif
    for (;;) {
        IOLockLock(c->listLock);
        Session *s = c->sessions;
        if (s) c->sessions = s->next;
        IOLockUnlock(c->listLock);
        if (!s) break;
        teardown(s);
        answerAllFrames(s, -12903);
        IOLockFree(s->lock);
        IOLockFree(s->surfaceLock);
        forgetStartMessage(s);
        delete s;
    }
    if (c->lock) IOLockFree(c->lock);
    if (c->listLock) IOLockFree(c->listLock);
    delete c;
}

bool findKnownSurface(Session *s, uint32_t id, SurfaceView &view) {
    for (unsigned i = 0; i < s->knownCount; ++i) {
        if (s->known[i].id == id) {
            view = s->known[i].view;
            if (i + 1 < s->knownCount) {
                const auto hit = s->known[i];
                memmove(&s->known[i], &s->known[i + 1], (s->knownCount - 1 - i) * sizeof s->known[0]);
                s->known[s->knownCount - 1] = hit;
            }
            return true;
        }
    }
    return false;
}

void rememberSurface(Session *s, uint32_t id, const SurfaceView &view) {
    constexpr unsigned cap = sizeof s->known / sizeof s->known[0];
    static_assert(MaxCaptureBuffers < cap, "known surface cache must exceed MaxCaptureBuffers");
    if (s->knownCount >= cap) {
        unsigned victim = 0;
        for (; victim < s->knownCount; ++victim) {
            bool busy = false;
            for (unsigned c = 0; c < MaxCaptureBuffers; ++c) {
                if (__atomic_load_n(&s->capture[c].surfaceId, __ATOMIC_ACQUIRE) == s->known[victim].id) {
                    busy = true;
                    break;
                }
            }
            if (!busy) break;
        }
        if (victim < s->knownCount) {
            releaseSurface(s->surfaces, s->known[victim].id);
            memmove(&s->known[victim], &s->known[victim + 1], (s->knownCount - 1 - victim) * sizeof s->known[0]);
            --s->knownCount;
        }
    }
    if (s->knownCount < cap) s->known[s->knownCount++] = {id, view};
    else releaseSurface(s->surfaces, id);
}

// One message from the guest, on the guest's thread, with the IDs of the IOSurfaces that came with it.
int vt_host_message(void *host, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned surfaceCount) {
    Client *c = static_cast<Client *>(host);
    Header h;
    if (!c || !header(m, n, h)) return -1;
    // The guest's replies to the host's requests (Dbuf, Demt).
    if (h.flags & FlagGuestReply) {
        IOLockLock(c->listLock);
        Session *s = findSession(c, h.uuid);
        if (!s) { IOLockUnlock(c->listLock); return 0; }
        int32_t error = 0;
        paramS32(m, n, cc(",err"), error);
        Param uuid;
        SurfaceView view;
        bool surface = false;
        const bool hasUuid = h.type == cc("Dbuf") && !error && param(m, n, cc(",uui"), uuid) && uuid.size >= 16;
        if (hasUuid && surfaceCount) {
            IOLockLock(s->surfaceLock);
            surface = findKnownSurface(s, surfaces[0], view);
            if (!surface) {
                if (!s->surfaces) s->surfaces = openSurfaceClient(c->task);
                IOReturn lookupErr = kIOReturnSuccess;
                surface = s->surfaces && lookupSurface(s->surfaces, surfaces[0], view, nullptr, &lookupErr);
                // A pool another process made (WebKit's: the task may not look it up by ID, kIOReturnNotPermitted): through the
                // process's own client, as an efrm's frame.
                if (!surface && s->surfaces && lookupErr == kIOReturnNotPermitted) {
                    if (!s->holder) s->holder = processSurfaceClient(c->pid);
                    surface = s->holder && lookupSurface(s->surfaces, surfaces[0], view, s->holder);
                }
                if (surface) rememberSurface(s, surfaces[0], view);
            }
            IOLockUnlock(s->surfaceLock);
            if (!surface) failed(42, int32_t(surfaces[0]));
        }
        bool matched = false;
        IOLockLock(s->lock);
        if (s->awaitedRequest == h.request) {
            s->replyError = error;
            s->replyHasUuid = hasUuid;
            s->replyHasSurface = surface;
            if (hasUuid) memcpy(s->replyUuid, uuid.value, 16);
            if (surface) s->replySurface = view;
            s->replied = true;
            matched = true;
        }
        IOLockUnlock(s->lock);
        if (!matched && hasUuid) {
            uint8_t lateUuid[16];
            memcpy(lateUuid, uuid.value, 16);
            forgetSurfaces(s, &lateUuid, 1);
        }
        IOLockWakeup(s->lock, &s->replied, false);
        if (h.type == cc("Demt")) {
            answerFrame(s, 0, 0, h.request);   // a dropped frame's sent from here (sendDemt)
            forgetDemt(s, h.request);
            releaseAsync(s);
        }
        IOLockUnlock(c->listLock);
        return 0;
    }
    IOLockLock(c->lock);
    Session *s = findSession(c, h.uuid);
    switch (h.type) {
    case cc("decs"): decoderList(c, h); break;
    case cc("encs"): encoderList(c, h); break;
    case cc("+enc"): createDecoder(c, h, m, n); break;
#ifdef QCOM_IRIS_ENABLE_ENCODER
    case cc("jcap"): jpegCapabilities(c, h); break;
    case cc("jenc"):
        if (const int error = queueJpeg(c, h, m, n, surfaces, surfaceCount)) replyStatus(c, h, error);
        break;
    case cc("jdec"): replyStatus(c, h, -12900); break;
    case cc("eset"): replyStatus(c, h, s && s->encoder ? setEncoderProperty(s, m, n) : -12903); break;
    case cc("emul"): replyStatus(c, h, s && s->encoder ? setEncoderProperties(s, m, n) : -12903); break;
    case cc("epfr"): replyStatus(c, h, 0); break;
    case cc("ests"): replyStatus(c, h, s && s->encoder ? startEncoder(s, m, n, true) : -12903); break;
    case cc("epti"):
        if (s && s->tiles && s->workerRunning) {
            IOLockLock(s->lock);
            s->readySurface = 0;   // the next picture may come in the same surface
            IOLockUnlock(s->lock);
            replyStatus(c, h, 0);
        } else {
            replyStatus(c, h, -12903);
        }
        break;
    case cc("etil"): {
        const int error = s && s->tiles ? queueEncodeFrame(s, m, n, surfaces, surfaceCount) : -12903;
        uint8_t buffer[128];
        Writer w(buffer, sizeof buffer);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.s32(cc(",err"), error);
        w.u32(cc(",efl"), 1);   // kVTEncodeInfo_Asynchronous
        sendToGuest(c, w, buffer);
        break;
    }
#else
    case cc("eset"): case cc("emul"): case cc("epfr"):
        replyStatus(c, h, 0);
        break;
#endif
    case cc("esta"): replyStatus(c, h, s ? startEncoder(s, m, n) : -12903); break;
    case cc("efrm"): {
        const int error = s && !s->tileSession() ? queueEncodeFrame(s, m, n, surfaces, surfaceCount) : -12903;
        uint8_t buffer[128];
        Writer w(buffer, sizeof buffer);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.s32(cc(",err"), error);
        w.u32(cc(",inf"), 1);
        sendToGuest(c, w, buffer);
        break;
    }
#ifdef QCOM_IRIS_ENABLE_ENCODER
    case cc("ecfr"): case cc("efin"): case cc("ecti"):
        if (h.type == cc("ecti") && !(s && s->tiles && s->workerRunning)) {
            replyStatus(c, h, -12903);
        } else if (s && s->workerRunning) {
            IOLockLock(s->lock);
            s->finishWanted = true;
            s->finishRequest = h.request;
            s->encFinishType = h.type;
            clock_interval_to_deadline(2000, kMillisecondScale, &s->finishDeadline);
            IOLockUnlock(s->lock);
            IOLockWakeup(s->lock, &s->events, false);
        } else {
            replyStatus(c, h, 0);
        }
        break;
#else
    case cc("ecfr"):
        if (s && s->workerRunning) {
            IOLockLock(s->lock);
            s->finishWanted = true;
            s->finishRequest = h.request;
            clock_interval_to_deadline(2000, kMillisecondScale, &s->finishDeadline);
            IOLockUnlock(s->lock);
            IOLockWakeup(s->lock, &s->events, false);
        } else {
            replyStatus(c, h, 0);
        }
        break;
#endif
    case cc("einv"):
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (s) cancelEncodeSession(s);
#endif
        if (s) teardown(s);
        replyStatus(c, h, 0);
        break;
    case cc("-enc"):
        if (s) {
#ifdef QCOM_IRIS_ENABLE_ENCODER
            cancelEncodeSession(s);
#endif
            teardown(s);
            IOLockLock(c->listLock);
            for (Session **at = &c->sessions; *at; at = &(*at)->next)
                if (*at == s) { *at = s->next; break; }
            IOLockUnlock(c->listLock);
            IOLockFree(s->lock);
            IOLockFree(s->surfaceLock);
            forgetStartMessage(s);
            delete s;
        }
        break;
    case cc("+dec"): createDecoder(c, h, m, n); break;
    case cc("dset"): replyStatus(c, h, 0); break;
    case cc("dmul"): replyStatus(c, h, 0); break;
    case cc("dsta"): {
        const int error = s ? startSession(s, m, n) : -12903;
        if (!error) keepStartMessage(s, m, n);
        replyStatus(c, h, error);
        break;
    }
    case cc("dsup"): case cc("esup"):
        supportedProperties(c, h);
        break;
    case cc("dcop"): case cc("ecop"): {
        // Properties the session asks of the codec. The one it has is that it runs on hardware; anything else (an HEVC encoder
        // session asks MVHEVCVideoLayerIDs, the layers of a multiview stream) is kVTPropertyNotSupportedErr, as a codec without it
        // answers.
        Param key;
        char name[96] = "";
        if (param(m, n, cc(",key"), key)) plistString(key.value, key.size, name, sizeof name);
        if (!strcmp(name, h.type == cc("dcop") ? "UsingHardwareAcceleratedVideoDecoder" : "UsingHardwareAcceleratedVideoEncoder")) {
            Plist *p = new Plist();
            uint8_t buffer[192];
            if (p) {
                const int yes = p->boolean(true);
                Writer w(buffer, sizeof buffer);
                w.header(h.type, FlagReply, h.uuid, h.request);
                w.s32(cc(",err"), 0);
                w.plist(cc(",val"), *p, yes);
                sendToGuest(c, w, buffer);
            }
            delete p;
            break;
        }
#ifdef QCOM_IRIS_ENABLE_ENCODER
        if (h.type == cc("ecop") && s && s->encoder) {
            Plist *p = new Plist();
            uint8_t buffer[256];
            const int value = p ? encoderProperty(s, name, *p) : -1;
            if (value >= 0) {
                Writer w(buffer, sizeof buffer);
                w.header(h.type, FlagReply, h.uuid, h.request);
                w.s32(cc(",err"), 0);
                w.plist(cc(",val"), *p, value);
                sendToGuest(c, w, buffer);
            }
            delete p;
            if (value >= 0) break;
        }
#endif
        replyStatus(c, h, -12900);
        break;
    }
    case cc("dfrm"): {
        // ,dfl: kVTDecodeFrame_EnableAsynchronousDecompression the low bit; absent, 0 (synchronous).
        int32_t flags = 0;
        paramS32(m, n, cc(",dfl"), flags);
        const bool sync = !(flags & 1);
        if (s && !s->dflLogged) {
            s->dflLogged = true;
            IOLog("vt %u first dfrm ,dfl %d (%s, %s order)\n", s->v4l2, flags, sync ? "sync" : "async",
                  s->decodeOrder ? "decode" : "display");
        }
        const int error = s ? queueFrameAnswered(s, m, n, h.request, sync) : -12903;
        if (error == Deferred) break;
        uint8_t buffer[128];
        Writer w(buffer, sizeof buffer);
        w.header(h.type, FlagReply, h.uuid, h.request);
        w.s32(cc(",err"), error);
        w.u32(cc(",inf"), sync ? 0 : 1);
        sendToGuest(c, w, buffer);
        break;
    }
    case cc("dfin"):
        if (s && s->workerRunning) {
            IOLockLock(s->lock);
            s->finishWanted = true;
            s->finishRequest = h.request;
            clock_interval_to_deadline(FinishMs, kMillisecondScale, &s->finishDeadline);
            s->pendingAtDeadline = s->pendingFrames;
            IOLockUnlock(s->lock);
            IOLockWakeup(s->lock, &s->events, false);
        } else {
            replyStatus(c, h, 0);
        }
        break;
    case cc("dinv"):
        if (s) logEnd(s, "dinv");
        if (s) teardown(s);
        if (s) answerAllFrames(s, -12903);   // kVTInvalidSessionErr: never coming (not at startSession's teardown: a resume's)
        replyStatus(c, h, 0);
        break;
    case cc("-dec"):
        if (s) {
            logEnd(s, "-dec");
            teardown(s);
            answerAllFrames(s, -12903);
            IOLockLock(c->listLock);
            for (Session **at = &c->sessions; *at; at = &(*at)->next)
                if (*at == s) { *at = s->next; break; }
            IOLockUnlock(c->listLock);
            IOLockFree(s->lock);
            IOLockFree(s->surfaceLock);
            forgetStartMessage(s);
            delete s;
        }
        break;
    default:
        vt_host_unknown = vt_host_unknown + 1;
        vt_host_last_unknown = h.type;
        if (h.flags & FlagRequest) replyStatus(c, h, -12900);
        break;
    }
    IOLockUnlock(c->lock);
    return 0;
}

}  // extern "C"
