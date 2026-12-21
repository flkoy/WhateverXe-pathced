// DRRCompanion — Standalone Lilu plugin for HUAWEI MateBook E 2023 (DRR-WXX)
// Ports verified USB 12d1:10b8 keyboard/trackpad/touchscreen + VoodooInput 1.1.7 bridge
// and VoodooHDA 4-channel remap / cad=2 iGPU HDMI codec deadlock skip from Huajidows/DRC-WXX-Hackintosh.

#include <Headers/kern_api.hpp>
#include <Headers/kern_util.hpp>
#include <Headers/plugin_start.hpp>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSerialize.h>
#include <libkern/c++/OSString.h>
#include <kern/thread_call.h>
#include <stddef.h>
#include <stdint.h>

static uint32_t drcPipeProbe[8] {};
static uint32_t drcUSBPipe[16] {};
static uint32_t drcHIDPkt[16] {};
static uint32_t drcHIDDiag[8] {};
static uint32_t drcPipeComp[8] {};
static uint32_t drcUSBResetDiag[16] {};
static uint8_t drcRep09Buf[260] {};
static mach_vm_address_t drcFnUSBDevReset = 0;
static mach_vm_address_t drcFnPipeGetState = 0;
static mach_vm_address_t drcFnPipeClearStall = 0;
static mach_vm_address_t drcFnPipeSyncIO = 0;
static mach_vm_address_t drcFnPortReset = 0;
static bool drcUSBResetDone = false;
static void *drcPipeIF0In = nullptr;
static void *drcPipeIF2In = nullptr;
static void *drcPipeIF0Out = nullptr;
static void *drcPipeIF2Out = nullptr;

static mach_vm_address_t drcOrgParseReportDesc = 0;
static mach_vm_address_t drcOrgHandleRepTime = 0;
static mach_vm_address_t drcOrgHandleRepAsync = 0;
static mach_vm_address_t drcOrgIfaceHandleRep = 0;
static mach_vm_address_t drcOrgUSBDevReqMem = 0;
static mach_vm_address_t drcOrgUSBDevReqBuf = 0;
static mach_vm_address_t drcOrgUSBDevReqAsyncMem = 0;
static mach_vm_address_t drcOrgUSBDevReqAsyncBuf = 0;
static mach_vm_address_t drcOrgDevDevReqAsyncBuf = 0;
static mach_vm_address_t drcOrgDevDevReqAsyncMem = 0;
static mach_vm_address_t drcOrgDevDevReqSyncBuf = 0;
static mach_vm_address_t drcOrgDevDevReqSyncMem = 0;
static mach_vm_address_t drcOrgUSBCopyPipe = 0;
static mach_vm_address_t drcOrgUSBPipeIO = 0;
static mach_vm_address_t drcOrgVHDAClipOut = 0;
static mach_vm_address_t drcOrgVHDAProbeCodec = 0;
static uint32_t drcAudioDiag[4] {}; // [0]=routed bits (1=clip,2=probe), [1]=calls4ch, [2]=frames4ch, [3]=skippedCad2
static bool drcAudioDiagSerialize(void *, void *, OSSerialize *s) {
 auto d = OSData::withBytes(drcAudioDiag, sizeof(drcAudioDiag));
 if (!d) return false;
 const bool ok = d->serialize(s);
 d->release();
 return ok;
}
static void drcWrapVHDAProbeCodec(void *dev, void *codec) {
 if (codec) {
  const uint32_t cad = *reinterpret_cast<const uint32_t *>(static_cast<const uint8_t *>(codec) + 0x08);
  if (cad == 2U) {
   // Skip Intel 8086:2812 iGPU HDMI codec (cad=2): when iGPU PG2 powers off during boot,
   // cad=2 times out -> pinSense=0xFFFFFFFF -> deadlocks VoodooHDAEngine::start & HDAS (60s busy timeout)!
   *reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(codec) + 0x0C) = 0xFFFFFFFFU;
   __atomic_fetch_add(&drcAudioDiag[3], 1, __ATOMIC_RELAXED);
   return;
  }
 }
 FunctionCast(drcWrapVHDAProbeCodec, drcOrgVHDAProbeCodec)(dev, codec);
}
static IOReturn drcWrapVHDAClipOut(void *engine, const void *mixBuf, void *sampleBuf,
                                   uint32_t firstSampleFrame, uint32_t numSampleFrames,
                                   const void *streamFormat, void *audioStream) {
 if (mixBuf && streamFormat && numSampleFrames > 0) {
  const uint32_t numCh = *reinterpret_cast<const uint32_t *>(streamFormat);
  if (numCh == 4U) {
   // Huawei MateBook E 2022 (DRC-WXX) quad-speaker wiring (verified: Ch1+2=Left, Ch3+4=Right):
   // Remap macOS CoreAudio stereo [L, R, 0, 0] -> [L, L, R, R] via pure integer bitwise copy (no FPU/XMM!).
   auto *u = const_cast<uint32_t *>(reinterpret_cast<const uint32_t *>(mixBuf)) +
             static_cast<size_t>(firstSampleFrame) * 4U;
   for (uint32_t i = 0; i < numSampleFrames; ++i) {
    const uint32_t l = u[0];
    const uint32_t r = u[1];
    u[1] = l;
    u[2] = r;
    u[3] = r;
    u += 4;
   }
   __atomic_fetch_add(&drcAudioDiag[1], 1, __ATOMIC_RELAXED);
   __atomic_fetch_add(&drcAudioDiag[2], numSampleFrames, __ATOMIC_RELAXED);
  } else {
   __atomic_fetch_add(&drcAudioDiag[3], 1, __ATOMIC_RELAXED);
  }
 }
 return FunctionCast(drcWrapVHDAClipOut, drcOrgVHDAClipOut)(
  engine, mixBuf, sampleBuf, firstSampleFrame, numSampleFrames, streamFormat, audioStream);
}
static const char *kextDRCHIDPaths[] { "/System/Library/Extensions/IOHIDFamily.kext/Contents/MacOS/IOHIDFamily" };
static const char *kextDRCUSBPaths[] { "/System/Library/Extensions/IOUSBHostFamily.kext/Contents/MacOS/IOUSBHostFamily" };
static const char *kextDRCVHDAPaths[] { "/Library/Extensions/VoodooHDA.kext/Contents/MacOS/VoodooHDA" };
static KernelPatcher::KextInfo kextDRCHIDPair[] {
 { "com.apple.iokit.IOHIDFamily", kextDRCHIDPaths, 1, {true}, {}, KernelPatcher::KextInfo::Unloaded },
 { "com.apple.iokit.IOUSBHostFamily", kextDRCUSBPaths, 1, {true}, {}, KernelPatcher::KextInfo::Unloaded },
 { "org.voodoo.driver.VoodooHDA", kextDRCVHDAPaths, 1, {true}, {}, KernelPatcher::KextInfo::Unloaded },
};
static void drcProcessHIDKext(void *, KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
static bool drcHIDDiagSerialize(void *, void *, OSSerialize *s) {
 auto d = OSData::withBytes(drcHIDDiag, sizeof(drcHIDDiag));
 if (!d) return false;
 const bool ok = d->serialize(s);
 d->release();
 return ok;
}
static void drcPatchHIDBuf(uint8_t *buf, size_t len) {
 if (!buf) return;
 if (len == 679 && buf[52] == 0x15 && buf[53] == 0x00 && buf[54] == 0x25 && buf[55] == 0xFF && buf[56] == 0x05 && buf[57] == 0x07) {
  buf[55] = 0x7F;
  // Stage 4U: Upgrade IF2 RID 0x0C (62B at offset 126..187) to 6B Mouse + Vertical Wheel + Horizontal AC Pan
  if (buf[126] == 0x05 && buf[127] == 0x01 && buf[128] == 0x09 && buf[129] == 0x02 &&
      buf[130] == 0xA1 && buf[131] == 0x01 && buf[132] == 0x85 && buf[133] == 0x0C) {
   static constexpr uint8_t kRid0cPatch[62] {
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,       // UsagePage(GD), Usage(Mouse), Coll(App)
    0x85, 0x0C,                               // ReportID(0x0C)
    0x09, 0x01, 0xA1, 0x00,                   // Usage(Pointer), Coll(Phys)
    0x05, 0x09, 0x19, 0x01, 0x29, 0x05,       // UsagePage(Button), Min(1), Max(5)
    0x15, 0x00, 0x25, 0x01,                   // LogMin(0), LogMax(1)
    0x75, 0x01, 0x95, 0x05, 0x81, 0x02,       // 5x1b Data,Var,Abs (Buttons)
    0x95, 0x03, 0x81, 0x01,                   // 3x1b Const (Pad)
    0x05, 0x01,                               // UsagePage(GD)
    0x09, 0x30, 0x09, 0x31, 0x09, 0x38,       // Usage(X), Usage(Y), Usage(Wheel)
    0x16, 0x81, 0xFF, 0x25, 0x7F,             // LogMin(-127), LogMax(127)
    0x75, 0x08, 0x95, 0x03, 0x81, 0x06,       // 3x8b Data,Var,Rel (dx, dy, wheel)
    0x05, 0x0C, 0x0A, 0x38, 0x02,             // UsagePage(Consumer), Usage(AC Pan)
    0x95, 0x01, 0x81, 0x06,                   // 1x8b Data,Var,Rel (ac_pan)
    0xC0, 0xC0                                // EndColl, EndColl
   };
   lilu_os_memcpy(buf + 126, kRid0cPatch, sizeof(kRid0cPatch));
  }
  __atomic_fetch_add(&drcHIDDiag[0], 1, __ATOMIC_RELAXED);
 } else if (len == 483) {
  bool hit = false;
  if (buf[341] == 0x15 && buf[342] == 0x00 && buf[343] == 0x25 && buf[344] == 0xFF) { buf[344] = 0x7F; hit = true; }
  if (buf[353] == 0x15 && buf[354] == 0x00 && buf[355] == 0x25 && buf[356] == 0xFF) { buf[356] = 0x7F; hit = true; }
  if (hit) __atomic_fetch_add(&drcHIDDiag[1], 1, __ATOMIC_RELAXED);
 }
}
static void drcPatchHIDMem(IOMemoryDescriptor *mem, size_t len) {
 if (!mem) return;
 if (len == 679) {
  uint8_t sig[6] {};
  if (mem->readBytes(52, sig, 6) == 6 && sig[0] == 0x15 && sig[1] == 0x00 && sig[2] == 0x25 && sig[3] == 0xFF && sig[4] == 0x05 && sig[5] == 0x07) {
   const uint8_t fix = 0x7F;
   mem->writeBytes(55, &fix, 1);
   __atomic_fetch_add(&drcHIDDiag[0], 1, __ATOMIC_RELAXED);
  }
 } else if (len == 483) {
  uint8_t s1[4] {}, s2[4] {};
  const uint8_t fix = 0x7F;
  bool hit = false;
  if (mem->readBytes(341, s1, 4) == 4 && s1[0] == 0x15 && s1[1] == 0x00 && s1[2] == 0x25 && s1[3] == 0xFF) {
   mem->writeBytes(344, &fix, 1); hit = true;
  }
  if (mem->readBytes(353, s2, 4) == 4 && s2[0] == 0x15 && s2[1] == 0x00 && s2[2] == 0x25 && s2[3] == 0xFF) {
   mem->writeBytes(356, &fix, 1); hit = true;
  }
  if (hit) __atomic_fetch_add(&drcHIDDiag[1], 1, __ATOMIC_RELAXED);
 }
}
static IOReturn drcWrapParseReportDesc(void *dev, IOMemoryDescriptor *report, uint32_t options) {
 if (report) {
  const auto len = report->getLength();
  if (len == 679) {
   __atomic_fetch_add(&drcHIDDiag[6], 1, __ATOMIC_RELAXED);
   uint8_t tmp[680] {};
   if (report->readBytes(0, tmp, len) == len) {
    drcPatchHIDBuf(tmp, len);
    report->writeBytes(0, tmp, len);
    if (dev) {
     if (auto osd = OSData::withBytes(tmp, static_cast<unsigned int>(len))) {
      static_cast<IOService *>(dev)->setProperty("ReportDescriptor", osd);
      osd->release();
      __atomic_fetch_add(&drcHIDDiag[7], 1, __ATOMIC_RELAXED);
     }
    }
   }
  } else if (len == 483) {
   __atomic_fetch_add(&drcHIDDiag[6], 1, __ATOMIC_RELAXED);
   uint8_t tmp[484] {};
   if (report->readBytes(0, tmp, 483) == 483 &&
       tmp[364] == 0x05 && tmp[365] == 0x0D && tmp[366] == 0x09 && tmp[367] == 0x02) {
    // Stage 4W: Replace IF0's Windows TouchScreen+Vendor with clean 194-byte descriptor:
    //   [0..74]   RID 0x0E = Native Absolute Mouse (X:0..25600 Abs, Y:0..16000 Abs, Btn 1..3, Wheel, AC Pan)
    //   [75..193] RID 0x08 = Original M-Pencil Stylus (119B untouched)
    static constexpr uint8_t kIf0AbsMouse[75] {
     0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,       // UsagePage(GD), Usage(Mouse), Coll(App)
     0x85, 0x0E,                               // ReportID(0x0E)
     0x09, 0x01, 0xA1, 0x00,                   // Usage(Pointer), Coll(Phys)
     0x05, 0x09, 0x19, 0x01, 0x29, 0x03,       // UsagePage(Button), Min(1), Max(3)
     0x15, 0x00, 0x25, 0x01,                   // LogMin(0), LogMax(1)
     0x75, 0x01, 0x95, 0x03, 0x81, 0x02,       // 3x1b Data,Var,Abs (Buttons)
     0x95, 0x05, 0x81, 0x01,                   // 5x1b Const (Pad)
     0x05, 0x01,                               // UsagePage(GD)
     0x15, 0x00, 0x26, 0x00, 0x64,             // LogMin(0), LogMax(25600)
     0x75, 0x10, 0x95, 0x01, 0x09, 0x30, 0x81, 0x02, // 1x16b X (Abs)
     0x26, 0x80, 0x3E, 0x09, 0x31, 0x81, 0x02, // LogMax(16000), 1x16b Y (Abs)
     0x09, 0x38,                               // Usage(Wheel)
     0x15, 0x81, 0x25, 0x7F,                   // LogMin(-127), LogMax(127)
     0x75, 0x08, 0x95, 0x01, 0x81, 0x06,       // 1x8b Wheel (Rel)
     0x05, 0x0C, 0x0A, 0x38, 0x02, 0x81, 0x06, // Consumer / AC Pan (Rel)
     0xC0, 0xC0                                // EndColl, EndColl
    };
    uint8_t patched[194] {};
    lilu_os_memcpy(patched, kIf0AbsMouse, 75);
    lilu_os_memcpy(patched + 75, tmp + 364, 119);
    __atomic_fetch_add(&drcHIDDiag[1], 1, __ATOMIC_RELAXED);
    if (dev) {
     if (auto osd = OSData::withBytes(patched, sizeof(patched))) {
      static_cast<IOService *>(dev)->setProperty("ReportDescriptor", osd);
      osd->release();
      __atomic_fetch_add(&drcHIDDiag[7], 1, __ATOMIC_RELAXED);
     }
    }
    if (auto md = IOBufferMemoryDescriptor::withBytes(patched, sizeof(patched), kIODirectionOut)) {
     md->prepare(kIODirectionOut);
     const IOReturn r = FunctionCast(drcWrapParseReportDesc, drcOrgParseReportDesc)(dev, md, options);
     md->complete(kIODirectionOut);
     md->release();
     return r;
    }
   }
  }
 }
 return FunctionCast(drcWrapParseReportDesc, drcOrgParseReportDesc)(dev, report, options);
}
static void drcRecordAndFixUSBReq(void *iface, void *reqPtr);
static IOReturn drcWrapUSBDevReqMem(void *iface, void *req, IOMemoryDescriptor *buf, uint32_t &transferred, uint32_t timeout) {
 drcRecordAndFixUSBReq(iface, req);
 const IOReturn r = FunctionCast(drcWrapUSBDevReqMem, drcOrgUSBDevReqMem)(iface, req, buf, transferred, timeout);
 if (r == kIOReturnSuccess && buf && (transferred == 679 || transferred == 483)) {
  __atomic_fetch_add(&drcHIDDiag[2], 1, __ATOMIC_RELAXED);
  drcPatchHIDMem(buf, transferred);
 }
 return r;
}
static IOReturn drcWrapUSBDevReqBuf(void *iface, void *req, void *buf, uint32_t &transferred, uint32_t timeout) {
 drcRecordAndFixUSBReq(iface, req);
 const IOReturn r = FunctionCast(drcWrapUSBDevReqBuf, drcOrgUSBDevReqBuf)(iface, req, buf, transferred, timeout);
 if (r == kIOReturnSuccess && buf && (transferred == 679 || transferred == 483)) {
  __atomic_fetch_add(&drcHIDDiag[3], 1, __ATOMIC_RELAXED);
  drcPatchHIDBuf(static_cast<uint8_t *>(buf), transferred);
 }
 return r;
}
static bool drcHIDPktSerialize(void *, void *, OSSerialize *s) {
 auto d = OSData::withBytes(drcHIDPkt, sizeof(drcHIDPkt));
 if (!d) return false;
 const bool ok = d->serialize(s);
 d->release();
 return ok;
}
static void drcInspectHIDPkt(void *obj, IOMemoryDescriptor *report) {
 if (!obj || !report) return;
 auto svc = static_cast<IOService *>(obj);
 auto vid = OSDynamicCast(OSNumber, svc->getProperty("VendorID"));
 auto pid = OSDynamicCast(OSNumber, svc->getProperty("ProductID"));
 if (!vid || !pid || vid->unsigned32BitValue() != 0x12d1 || pid->unsigned32BitValue() != 0x10b8) return;
 auto up = OSDynamicCast(OSNumber, svc->getProperty("PrimaryUsagePage"));
 const uint32_t page = up ? up->unsigned32BitValue() : 0;
 const uint32_t len = static_cast<uint32_t>(report->getLength());
 uint32_t tmp[4] {};
 const size_t copyLen = len < 16 ? len : 16;
 if (copyLen > 0) report->readBytes(0, tmp, copyLen);
 if (page == 13) {
  __atomic_fetch_add(&drcHIDPkt[3], 1, __ATOMIC_RELAXED);
  drcHIDPkt[6] = len;
  for (int i = 0; i < 4; ++i) drcHIDPkt[8 + i] = tmp[i];
 } else {
  __atomic_fetch_add(&drcHIDPkt[4], 1, __ATOMIC_RELAXED);
  drcHIDPkt[7] = len;
  for (int i = 0; i < 4; ++i) drcHIDPkt[12 + i] = tmp[i];
 }
}
static IOReturn drcWrapHandleRepTime(void *dev, uint64_t ts, IOMemoryDescriptor *report, uint32_t rtype, uint32_t opts);

// Stage 4W: Binary-verified VoodooInput 1.1.7 ABI (Apple Magic Trackpad 2 simulator!)
static constexpr uint32_t kDRCVoodooTrackpadMsg = 0x3039U;
struct DRCVoodooDims {
 uint32_t x;
 uint32_t y;
 uint8_t pressure;
 uint8_t width;
 uint8_t pad[2];
};
struct DRCVoodooTransducer {
 uint64_t timestamp;
 uint32_t fingerType;         // 2=Index, 3=Middle, 4=Ring, 5=Little, 1=Thumb
 uint32_t secondaryId;        // Contact ID (0..14)
 uint32_t type;               // 1 = Finger
 bool isValid;
 bool isPhysicalButtonDown;
 bool isTransducerActive;
 bool supportsPressure;
 DRCVoodooDims currentCoordinates;
 DRCVoodooDims previousCoordinates;
 uint32_t padTail[2];
};
static_assert(sizeof(DRCVoodooTransducer) == 0x38, "VoodooInputTransducer must be 0x38 bytes");
struct DRCVoodooEvent {
 uint8_t contact_count;
 uint8_t pad[7];
 uint64_t timestamp;
 DRCVoodooTransducer transducers[10];
};
static_assert(offsetof(DRCVoodooEvent, timestamp) == 0x08, "VoodooInputEvent timestamp offset");
static_assert(offsetof(DRCVoodooEvent, transducers) == 0x10, "VoodooInputEvent transducers offset");

static IOService *drcTrackpadNub = nullptr;
static thread_call_t drcTrackpadNubTimer = nullptr;
static void drcStartTrackpadNubTick(thread_call_param_t, thread_call_param_t) {
 if (drcTrackpadNub) return;
 auto plat = IOService::getPlatform();
 if (!plat) return;
 auto dict = OSDictionary::withCapacity(8);
 if (!dict) return;
 dict->setObject("VoodooInputSupported", kOSBooleanTrue);
 auto setU32 = [&](const char *k, uint32_t v) {
  if (auto n = OSNumber::withNumber(static_cast<unsigned long long>(v), 32)) {
   dict->setObject(k, n);
   n->release();
  }
 };
 setU32("IOFBTransform", 0);
 setU32("Logical Max X", 1480);
 setU32("Logical Max Y", 800);
 setU32("Physical Max X", 11250); // 112.50 mm
 setU32("Physical Max Y", 5510);  //  55.10 mm
 if (auto s = OSString::withCString("Huawei MateBook E Trackpad")) {
  dict->setObject("Product", s);
  s->release();
 }
 auto nub = new IOService;
 if (nub) {
  if (nub->init(dict)) {
   nub->setName("DRCTrackpadNub");
   if (nub->attach(plat)) {
    nub->registerService();
    drcTrackpadNub = nub;
   } else {
    nub->release();
   }
  } else {
   nub->release();
  }
 }
 dict->release();
}

// Previous-frame finger tracker for VoodooInput clean touch-up transitions
struct DRCViFinger { bool active; uint8_t cid; uint32_t x; uint32_t y; uint32_t ftype; };
static DRCViFinger drcViPrev[5] {};
static bool drcViPrevPhysBtn = false;

// IF0 Touchscreen (RID 0x01, 32B) -> Native Absolute Mouse + Wheel + AC Pan (RID 0x0E, 8B) state
static int drcTouchPrevN = 0;
static bool drcTouchWasMulti = false;
static uint16_t drcTouchLastX = 0;
static uint16_t drcTouchLastY = 0;
static int drcTouchPrevCx = 0;
static int drcTouchPrevCy = 0;
static int drcTouchScrollAccX = 0;
static int drcTouchScrollAccY = 0;

// IF2 Fallback Mouse+Wheel+Pan (used only if VoodooInput didn't attach)
static int drcPadPrevN = 0;
static uint8_t drcPadPrevCid = 0xFF;
static int drcPadPrevX = 0;
static int drcPadPrevY = 0;
static int drcPadPrevCx = 0;
static int drcPadPrevCy = 0;
static int drcPadAccX = 0;
static int drcPadAccY = 0;
static int drcPadScrollAccX = 0;
static int drcPadScrollAccY = 0;
static uint8_t drcPadHeldBtn = 0;
static uint8_t drcPadLastSentBtn = 0;
static bool drcPadPrevPhysBtn = false;

static inline int8_t drcClampI8(int v) {
 return static_cast<int8_t>(v < -127 ? -127 : (v > 127 ? 127 : v));
}

// Stage 4W:
// - IF0 Touchscreen (RID 0x01): in-place -> RID 0x0E Absolute Mouse (1-finger click/drag, 2-finger smooth scroll)
// - IF2 Trackpad (RID 0x07): forward directly to VoodooInput 1.1.7 Magic Trackpad 2 (with RID 0x0C fallback)
static bool drcTranslate12d1Report(void *dev, uint64_t ts, IOMemoryDescriptor *report, uint32_t rtype, uint32_t opts, IOReturn &outRet) {
 if (!dev || !report || rtype != 0) return false;
 auto svc = static_cast<IOService *>(dev);
 auto vid = OSDynamicCast(OSNumber, svc->getProperty("VendorID"));
 auto pid = OSDynamicCast(OSNumber, svc->getProperty("ProductID"));
 if (!vid || !pid || vid->unsigned32BitValue() != 0x12d1 || pid->unsigned32BitValue() != 0x10b8) return false;
 const size_t len = report->getLength();
 if (len < 6 || len > 64) return false;
 uint8_t buf[64] {};
 if (report->readBytes(0, buf, len) != len) return false;

 // 1) IF0 Touchscreen: RID 0x01 (32B, 5-finger 25600x16000) -> RID 0x0E (8B Absolute Mouse + Wheel + Pan) in-place
 if (buf[0] == 0x01 && len >= 32) {
  int n = 0;
  uint16_t fx[5] {}, fy[5] {};
  for (int k = 0; k < 5; ++k) {
   const size_t off = 1 + static_cast<size_t>(k) * 6;
   if (buf[off] & 0x01) {
    uint16_t x = static_cast<uint16_t>(buf[off + 2] | (uint16_t(buf[off + 3]) << 8));
    uint16_t y = static_cast<uint16_t>(buf[off + 4] | (uint16_t(buf[off + 5]) << 8));
    if (x > 25600) x = 25600;
    if (y > 16000) y = 16000;
    fx[n] = x; fy[n] = y;
    ++n;
   }
  }
  uint8_t out[64] {};
  bool emit = false;
  uint8_t btn = 0;
  uint16_t ox = drcTouchLastX, oy = drcTouchLastY;
  int wheel = 0, pan = 0;

  if (n == 1) {
   ox = fx[0]; oy = fy[0];
   drcTouchLastX = ox; drcTouchLastY = oy;
   btn = drcTouchWasMulti ? 0 : 1; // 1-finger tap/drag = Left Click; don't click after 2-finger scroll!
   emit = true;
  } else if (n >= 2) {
   drcTouchWasMulti = true;
   const int cx = (static_cast<int>(fx[0]) + static_cast<int>(fx[1])) / 2;
   const int cy = (static_cast<int>(fy[0]) + static_cast<int>(fy[1])) / 2;
   ox = static_cast<uint16_t>(cx);
   oy = static_cast<uint16_t>(cy);
   drcTouchLastX = ox; drcTouchLastY = oy;
   btn = 0; // release left button during 2-finger scroll
   if (drcTouchPrevN >= 2) {
    const int dcx = cx - drcTouchPrevCx;
    const int dcy = cy - drcTouchPrevCy;
    if (dcx > -3500 && dcx < 3500 && dcy > -3500 && dcy < 3500) {
     drcTouchScrollAccY += dcy;
     drcTouchScrollAccX += dcx;
     while (drcTouchScrollAccY >= 200)  { ++wheel; drcTouchScrollAccY -= 200; }
     while (drcTouchScrollAccY <= -200) { --wheel; drcTouchScrollAccY += 200; }
     while (drcTouchScrollAccX >= 240)  { --pan;   drcTouchScrollAccX -= 240; }
     while (drcTouchScrollAccX <= -240) { ++pan;   drcTouchScrollAccX += 240; }
    }
   } else {
    drcTouchScrollAccX = 0; drcTouchScrollAccY = 0;
   }
   drcTouchPrevCx = cx; drcTouchPrevCy = cy;
   emit = (drcTouchPrevN < 2 || wheel != 0 || pan != 0);
  } else if (drcTouchPrevN > 0) {
   // All fingers lifted -> release button cleanly at last position
   btn = 0;
   drcTouchWasMulti = false;
   drcTouchScrollAccX = 0; drcTouchScrollAccY = 0;
   emit = true;
  }
  drcTouchPrevN = n;
  if (emit) {
   out[0] = 0x0E;
   out[1] = btn;
   out[2] = static_cast<uint8_t>(ox & 0xFF);
   out[3] = static_cast<uint8_t>((ox >> 8) & 0xFF);
   out[4] = static_cast<uint8_t>(oy & 0xFF);
   out[5] = static_cast<uint8_t>((oy >> 8) & 0xFF);
   out[6] = static_cast<uint8_t>(drcClampI8(wheel));
   out[7] = static_cast<uint8_t>(drcClampI8(pan));
   report->writeBytes(0, out, len);
   outRet = FunctionCast(drcWrapHandleRepTime, drcOrgHandleRepTime)(dev, ts, report, rtype, opts);
  } else {
   outRet = kIOReturnSuccess;
  }
  return true;
 }

 // 2) IF2 Precision Touchpad: RID 0x07 (30B, 5-finger 1480x800)
 if (buf[0] == 0x07 && len >= 30) {
  int n = 0;
  uint8_t cids[5] {};
  int fx[5] {}, fy[5] {};
  for (int k = 0; k < 5; ++k) {
   const size_t off = 1 + static_cast<size_t>(k) * 5;
   const bool conf = (buf[off] & 0x01) != 0;
   const bool tip  = (buf[off] & 0x02) != 0;
   if (tip && conf) {
    cids[n] = (buf[off] >> 2) & 0x0F;
    fx[n] = static_cast<int>(buf[off + 1] | (uint16_t(buf[off + 2]) << 8));
    fy[n] = static_cast<int>(buf[off + 3] | (uint16_t(buf[off + 4]) << 8));
    if (fx[n] < 0) fx[n] = 0; else if (fx[n] > 1480) fx[n] = 1480;
    if (fy[n] < 0) fy[n] = 0; else if (fy[n] > 800) fy[n] = 800;
    ++n;
   }
  }
  const bool physBtn = (buf[29] & 0x01) != 0;

  // Primary path: Native Apple Magic Trackpad 2 via VoodooInput 1.1.7!
  if (drcTrackpadNub && drcTrackpadNub->getClient() != nullptr) {
   DRCVoodooEvent evt {};
   clock_get_uptime(&evt.timestamp);
   uint8_t cnt = 0;
   static constexpr uint32_t kFtypes[5] { 2, 3, 4, 5, 1 }; // Index, Middle, Ring, Little, Thumb
   DRCViFinger cur[5] {};
   for (int i = 0; i < n && cnt < 10; ++i) {
    uint32_t ft = kFtypes[i];
    // Preserve previous fingerType for same cid
    for (int p = 0; p < 5; ++p) {
     if (drcViPrev[p].active && drcViPrev[p].cid == cids[i]) { ft = drcViPrev[p].ftype; break; }
    }
    cur[i] = { true, cids[i], static_cast<uint32_t>(fx[i]), static_cast<uint32_t>(fy[i]), ft };
    auto &t = evt.transducers[cnt++];
    t.timestamp = evt.timestamp;
    t.fingerType = ft;
    t.secondaryId = cids[i];
    t.type = 1; // DigitizerTransducerType::Finger
    t.isValid = true;
    t.isPhysicalButtonDown = physBtn;
    t.isTransducerActive = true;
    t.supportsPressure = false;
    t.currentCoordinates.x = static_cast<uint32_t>(fx[i]);
    t.currentCoordinates.y = static_cast<uint32_t>(fy[i]);
   }
   // Include any finger that just lifted this frame with isTransducerActive = false
   for (int p = 0; p < 5 && cnt < 10; ++p) {
    if (!drcViPrev[p].active) continue;
    bool stillHere = false;
    for (int i = 0; i < n; ++i) { if (cids[i] == drcViPrev[p].cid) { stillHere = true; break; } }
    if (!stillHere) {
     auto &t = evt.transducers[cnt++];
     t.timestamp = evt.timestamp;
     t.fingerType = drcViPrev[p].ftype;
     t.secondaryId = drcViPrev[p].cid;
     t.type = 1;
     t.isValid = true;
     t.isPhysicalButtonDown = physBtn;
     t.isTransducerActive = false;
     t.supportsPressure = false;
     t.currentCoordinates.x = drcViPrev[p].x;
     t.currentCoordinates.y = drcViPrev[p].y;
    }
   }
   for (int i = 0; i < 5; ++i) drcViPrev[i] = cur[i];
   evt.contact_count = cnt;
   if (cnt == 0) evt.transducers[0].isPhysicalButtonDown = physBtn;
   if (cnt > 0 || physBtn != drcViPrevPhysBtn) {
    drcViPrevPhysBtn = physBtn;
    drcTrackpadNub->messageClients(kDRCVoodooTrackpadMsg, &evt);
   }
   outRet = kIOReturnSuccess;
   return true;
  }

  // Fallback path (only if VoodooInput did not attach): in-place RID 0x0C Mouse+Wheel+Pan
  if (physBtn && !drcPadPrevPhysBtn) {
   if (n >= 2 || (n == 1 && fx[0] > 1050 && fy[0] > 550)) drcPadHeldBtn = 2;
   else drcPadHeldBtn = 1;
  } else if (!physBtn && drcPadPrevPhysBtn) {
   drcPadHeldBtn = 0;
  }
  drcPadPrevPhysBtn = physBtn;

  int outDx = 0, outDy = 0, outWheel = 0, outPan = 0;
  if (drcPadPrevN == 0 && n > 0) {
   drcPadAccX = 0; drcPadAccY = 0;
   drcPadScrollAccX = 0; drcPadScrollAccY = 0;
  }
  if (n == 1) {
   if (drcPadPrevN == 1 && cids[0] == drcPadPrevCid) {
    const int rdx = fx[0] - drcPadPrevX;
    const int rdy = fy[0] - drcPadPrevY;
    if (rdx > -260 && rdx < 260 && rdy > -260 && rdy < 260) {
     drcPadAccX += rdx * 14;
     drcPadAccY += rdy * 14;
     outDx = drcPadAccX / 10;
     outDy = drcPadAccY / 10;
     drcPadAccX -= outDx * 10;
     drcPadAccY -= outDy * 10;
    }
   } else {
    drcPadAccX = 0; drcPadAccY = 0;
   }
   drcPadPrevCid = cids[0];
   drcPadPrevX = fx[0];
   drcPadPrevY = fy[0];
  } else if (n == 2) {
   const int cx = (fx[0] + fx[1]) / 2;
   const int cy = (fy[0] + fy[1]) / 2;
   if (drcPadPrevN == 2) {
    const int dcx = cx - drcPadPrevCx;
    const int dcy = cy - drcPadPrevCy;
    if (dcx > -200 && dcx < 200 && dcy > -200 && dcy < 200) {
     drcPadScrollAccY += dcy;
     drcPadScrollAccX += dcx;
     while (drcPadScrollAccY >= 14)  { ++outWheel; drcPadScrollAccY -= 14; }
     while (drcPadScrollAccY <= -14) { --outWheel; drcPadScrollAccY += 14; }
     while (drcPadScrollAccX >= 18)  { --outPan;   drcPadScrollAccX -= 18; }
     while (drcPadScrollAccX <= -18) { ++outPan;   drcPadScrollAccX += 18; }
    }
   } else {
    drcPadScrollAccX = 0; drcPadScrollAccY = 0;
   }
   drcPadPrevCx = cx;
   drcPadPrevCy = cy;
  } else if (n == 0) {
   drcPadPrevCid = 0xFF;
  }
  drcPadPrevN = n;
  if (drcPadHeldBtn != drcPadLastSentBtn || outDx != 0 || outDy != 0 || outWheel != 0 || outPan != 0) {
   uint8_t out[64] {};
   out[0] = 0x0C;
   out[1] = drcPadHeldBtn;
   out[2] = static_cast<uint8_t>(drcClampI8(outDx));
   out[3] = static_cast<uint8_t>(drcClampI8(outDy));
   out[4] = static_cast<uint8_t>(drcClampI8(outWheel));
   out[5] = static_cast<uint8_t>(drcClampI8(outPan));
   drcPadLastSentBtn = drcPadHeldBtn;
   report->writeBytes(0, out, len);
   outRet = FunctionCast(drcWrapHandleRepTime, drcOrgHandleRepTime)(dev, ts, report, rtype, opts);
  } else {
   outRet = kIOReturnSuccess;
  }
  return true;
 }
 return false;
}

static IOReturn drcWrapHandleRepTime(void *dev, uint64_t ts, IOMemoryDescriptor *report, uint32_t rtype, uint32_t opts) {
 __atomic_fetch_add(&drcHIDPkt[0], 1, __ATOMIC_RELAXED);
 drcInspectHIDPkt(dev, report);
 IOReturn tr = kIOReturnSuccess;
 if (drcTranslate12d1Report(dev, ts, report, rtype, opts, tr)) return tr;
 return FunctionCast(drcWrapHandleRepTime, drcOrgHandleRepTime)(dev, ts, report, rtype, opts);
}
static IOReturn drcWrapHandleRepAsync(void *dev, uint64_t ts, IOMemoryDescriptor *report, uint32_t rtype, uint32_t opts, uint32_t timeout, void *comp) {
 __atomic_fetch_add(&drcHIDPkt[1], 1, __ATOMIC_RELAXED);
 drcInspectHIDPkt(dev, report);
 return FunctionCast(drcWrapHandleRepAsync, drcOrgHandleRepAsync)(dev, ts, report, rtype, opts, timeout, comp);
}
static void drcWrapIfaceHandleRep(void *iface, uint64_t ts, IOMemoryDescriptor *report, uint32_t rtype, uint32_t opts) {
 __atomic_fetch_add(&drcHIDPkt[2], 1, __ATOMIC_RELAXED);
 drcInspectHIDPkt(iface, report);
 FunctionCast(drcWrapIfaceHandleRep, drcOrgIfaceHandleRep)(iface, ts, report, rtype, opts);
}
struct DRCUSBReq { uint8_t bmRequestType; uint8_t bRequest; uint16_t wValue; uint16_t wIndex; uint16_t wLength; } __attribute__((packed));
static bool drcIs12d1Iface(void *iface) {
 if (!iface) return false;
 auto svc = static_cast<IOService *>(iface);
 auto vid = OSDynamicCast(OSNumber, svc->getProperty("idVendor"));
 auto pid = OSDynamicCast(OSNumber, svc->getProperty("idProduct"));
 return vid && pid && vid->unsigned32BitValue() == 0x12d1 && pid->unsigned32BitValue() == 0x10b8;
}
static bool drcUSBPipeSerialize(void *, void *, OSSerialize *s) {
 auto d = OSData::withBytes(drcUSBPipe, sizeof(drcUSBPipe));
 if (!d) return false;
 const bool ok = d->serialize(s);
 d->release();
 return ok;
}
static void drcRecordAndFixUSBReq(void *iface, void *reqPtr) {
 if (!reqPtr || !drcIs12d1Iface(iface)) return;
 auto *r = static_cast<DRCUSBReq *>(reqPtr);
 const uint32_t idx = __atomic_fetch_add(&drcUSBPipe[8], 1, __ATOMIC_RELAXED);
 drcUSBPipe[12 + (idx & 3)] = (uint32_t(r->bmRequestType) << 24) | (uint32_t(r->bRequest) << 16) | uint32_t(r->wValue);
 // Force SET_IDLE duration = 0 (like Linux usbhid) and also send SET_PROTOCOL(1 = Report) on IF2
 if (r->bmRequestType == 0x21 && r->bRequest == 0x0A && r->wValue != 0) {
  r->wValue = 0;
  __atomic_fetch_add(&drcUSBPipe[9], 1, __ATOMIC_RELAXED);
  if (r->wIndex == 2 && drcOrgUSBDevReqBuf) {
   DRCUSBReq proto { 0x21, 0x0B, 1, 2, 0 };
   uint32_t xfer = 0;
   const IOReturn pr = FunctionCast(drcWrapUSBDevReqBuf, drcOrgUSBDevReqBuf)(iface, &proto, nullptr, xfer, 1000);
   __atomic_fetch_add(&drcUSBPipe[10], 1, __ATOMIC_RELAXED);
   drcUSBPipe[11] = static_cast<uint32_t>(pr);
  }
 }
}
static IOReturn drcWrapUSBDevReqAsyncMem(void *iface, void *req, IOMemoryDescriptor *buf, void *comp, uint32_t timeout) {
 drcRecordAndFixUSBReq(iface, req);
 return FunctionCast(drcWrapUSBDevReqAsyncMem, drcOrgUSBDevReqAsyncMem)(iface, req, buf, comp, timeout);
}
static IOReturn drcWrapUSBDevReqAsyncBuf(void *iface, void *req, void *buf, void *comp, uint32_t timeout) {
 drcRecordAndFixUSBReq(iface, req);
 return FunctionCast(drcWrapUSBDevReqAsyncBuf, drcOrgUSBDevReqAsyncBuf)(iface, req, buf, comp, timeout);
}
static void *drcWrapUSBCopyPipe(void *iface, uint8_t addr) {
 void *pipe = FunctionCast(drcWrapUSBCopyPipe, drcOrgUSBCopyPipe)(iface, addr);
 if (pipe && drcIs12d1Iface(iface)) {
  if (addr == 0x83) { drcPipeIF0In = pipe; drcUSBPipe[1] |= 1U; }
  else if (addr == 0x81) { drcPipeIF2In = pipe; drcUSBPipe[1] |= 2U; }
  else if (addr == 0x06) { drcPipeIF0Out = pipe; drcUSBPipe[1] |= 4U; }
  else if (addr == 0x04) { drcPipeIF2Out = pipe; drcUSBPipe[1] |= 8U; }
 }
 return pipe;
}
struct DRCUSBComp {
 void *owner;
 void (*action)(void *owner, void *parameter, IOReturn status, uint32_t bytesTransferred);
 void *parameter;
};
struct DRCPipeCompCtx {
 void *origOwner;
 void (*origAction)(void *, void *, IOReturn, uint32_t);
 void *origParam;
 uint32_t slot; // 0 = IF0, 1 = IF2
};
static DRCPipeCompCtx drcPipeCtx[2] {};
static bool drcPipeCompSerialize(void *, void *, OSSerialize *s) {
 auto d = OSData::withBytes(drcPipeComp, sizeof(drcPipeComp));
 if (!d) return false;
 const bool ok = d->serialize(s);
 d->release();
 return ok;
}
static void drcPipeCompCB(void *owner, void *, IOReturn status, uint32_t bytesTransferred) {
 auto *ctx = static_cast<DRCPipeCompCtx *>(owner);
 const uint32_t base = ctx->slot ? 3U : 0U;
 __atomic_fetch_add(&drcPipeComp[base + 0], 1, __ATOMIC_RELAXED);
 drcPipeComp[base + 1] = static_cast<uint32_t>(status);
 drcPipeComp[base + 2] = bytesTransferred;
 if (ctx->origAction) ctx->origAction(ctx->origOwner, ctx->origParam, status, bytesTransferred);
}
static bool drcUSBResetSerialize(void *, void *, OSSerialize *s) {
 auto d = OSData::withBytes(drcUSBResetDiag, sizeof(drcUSBResetDiag));
 if (!d) return false;
 const bool ok = d->serialize(s);
 d->release();
 return ok;
}
static IOReturn drcWrapDevDevReqSyncBuf(void *dev, IOService *client, void *req, void *buf, uint32_t &xfer, uint32_t timeout);
static void drcRecordAndFixDevReq(void *dev, IOService *client, void *reqPtr) {
 if (!reqPtr || !drcIs12d1Iface(dev)) return;
 __atomic_fetch_add(&drcPipeComp[7], 1, __ATOMIC_RELAXED);
 auto *r = static_cast<DRCUSBReq *>(reqPtr);
 const uint32_t idx = __atomic_fetch_add(&drcUSBPipe[8], 1, __ATOMIC_RELAXED);
 drcUSBPipe[12 + (idx & 3)] = (uint32_t(r->bmRequestType) << 24) | (uint32_t(r->bRequest) << 16) | uint32_t(r->wValue);
 // Stage 4T #1: NEVER send SET_FEATURE(DEVICE_REMOTE_WAKEUP) during active U0 enumeration!
 // Convert SET_FEATURE(RW=1) -> CLEAR_FEATURE(RW=1) in-place (safe for both sync & async).
 if (r->bmRequestType == 0x00 && r->bRequest == 0x03 && r->wValue == 0x0001 && r->wIndex == 0 && r->wLength == 0) {
  r->bRequest = 0x01;
  __atomic_fetch_add(&drcUSBResetDiag[8], 1, __ATOMIC_RELAXED);
  return;
 }
 // Stage 4T #2: Linux NEVER sends SET_PROTOCOL(1) to 12d1:10b8; rewrite SET_PROTOCOL -> SET_IDLE(0).
 if (r->bmRequestType == 0x21 && r->bRequest == 0x0B && r->wLength == 0) {
  r->bRequest = 0x0A;
  r->wValue = 0;
  __atomic_fetch_add(&drcUSBResetDiag[14], 1, __ATOMIC_RELAXED);
  return;
 }
 if (r->bmRequestType == 0x21 && r->bRequest == 0x0A && r->wValue != 0) {
  r->wValue = 0;
  __atomic_fetch_add(&drcUSBPipe[9], 1, __ATOMIC_RELAXED);
  if (!drcUSBResetDone && dev && client && drcOrgDevDevReqSyncBuf) {
   drcUSBResetDone = true;
   auto sendReq = [&](DRCUSBReq &req, void *buf, uint32_t &xfer) -> IOReturn {
    return FunctionCast(drcWrapDevDevReqSyncBuf, drcOrgDevDevReqSyncBuf)(dev, client, &req, buf, xfer, 1000);
   };
   uint32_t xfer = 0;
   // Check & clear DEVICE_REMOTE_WAKEUP + check EP 0x81/0x83 halt status
   uint16_t st0 = 0xFFFF, st1 = 0xFFFF, ep81st = 0xFFFF, ep83st = 0xFFFF;
   DRCUSBReq getDevSt { 0x80, 0x00, 0, 0, 2 };
   xfer = 0; sendReq(getDevSt, &st0, xfer); drcUSBResetDiag[9] = st0;
   DRCUSBReq clrRW { 0x00, 0x01, 1, 0, 0 };
   xfer = 0; drcUSBResetDiag[10] = static_cast<uint32_t>(sendReq(clrRW, nullptr, xfer));
   xfer = 0; sendReq(getDevSt, &st1, xfer); drcUSBResetDiag[11] = st1;
   DRCUSBReq getEp81 { 0x82, 0x00, 0, 0x81, 2 };
   DRCUSBReq getEp83 { 0x82, 0x00, 0, 0x83, 2 };
   xfer = 0; sendReq(getEp81, &ep81st, xfer);
   xfer = 0; sendReq(getEp83, &ep83st, xfer);
   drcUSBResetDiag[12] = (uint32_t(ep83st) << 16) | ep81st;
   // Full Linux usbhid + hid-multitouch init sequence (including Feature 0x09 THQA cert!)
   DRCUSBReq idle0 { 0x21, 0x0A, 0x0000, 0, 0 };
   xfer = 0; drcUSBResetDiag[0] = static_cast<uint32_t>(sendReq(idle0, nullptr, xfer));
   uint8_t rep02[2] {};
   DRCUSBReq get02 { 0xA1, 0x01, 0x0302, 0, 2 };
   xfer = 0; drcUSBResetDiag[1] = static_cast<uint32_t>(sendReq(get02, rep02, xfer));
   drcUSBResetDiag[5] = (uint32_t(rep02[0]) << 8) | rep02[1];
   uint8_t rep08[2] {};
   DRCUSBReq get08 { 0xA1, 0x01, 0x0308, 2, 2 };
   xfer = 0; drcUSBResetDiag[2] = static_cast<uint32_t>(sendReq(get08, rep08, xfer));
   drcUSBResetDiag[6] = (uint32_t(rep08[0]) << 8) | rep08[1];
   DRCUSBReq get09 { 0xA1, 0x01, 0x0309, 2, 257 };
   xfer = 0; drcUSBResetDiag[13] = static_cast<uint32_t>(sendReq(get09, drcRep09Buf, xfer));
   drcUSBResetDiag[15] = xfer;
   uint8_t feat0A[2] { 0x0A, 0x03 };
   DRCUSBReq set0A { 0x21, 0x09, 0x030A, 2, 2 };
   xfer = 0; drcUSBResetDiag[3] = static_cast<uint32_t>(sendReq(set0A, feat0A, xfer));
   uint8_t feat0B[2] { 0x0B, 0x03 };
   DRCUSBReq set0B { 0x21, 0x09, 0x030B, 2, 2 };
   xfer = 0; drcUSBResetDiag[4] = static_cast<uint32_t>(sendReq(set0B, feat0B, xfer));
   drcUSBResetDiag[7] = 0x54545454U; // Stage 4T marker
  }
 }
}
static IOReturn drcWrapDevDevReqAsyncBuf(void *dev, IOService *client, void *req, void *buf, void *comp, uint32_t timeout) {
 drcRecordAndFixDevReq(dev, client, req);
 return FunctionCast(drcWrapDevDevReqAsyncBuf, drcOrgDevDevReqAsyncBuf)(dev, client, req, buf, comp, timeout);
}
static IOReturn drcWrapDevDevReqAsyncMem(void *dev, IOService *client, void *req, IOMemoryDescriptor *buf, void *comp, uint32_t timeout) {
 drcRecordAndFixDevReq(dev, client, req);
 return FunctionCast(drcWrapDevDevReqAsyncMem, drcOrgDevDevReqAsyncMem)(dev, client, req, buf, comp, timeout);
}
static IOReturn drcWrapDevDevReqSyncBuf(void *dev, IOService *client, void *req, void *buf, uint32_t &xfer, uint32_t timeout) {
 drcRecordAndFixDevReq(dev, client, req);
 return FunctionCast(drcWrapDevDevReqSyncBuf, drcOrgDevDevReqSyncBuf)(dev, client, req, buf, xfer, timeout);
}
static IOReturn drcWrapDevDevReqSyncMem(void *dev, IOService *client, void *req, IOMemoryDescriptor *buf, uint32_t &xfer, uint32_t timeout) {
 drcRecordAndFixDevReq(dev, client, req);
 return FunctionCast(drcWrapDevDevReqSyncMem, drcOrgDevDevReqSyncMem)(dev, client, req, buf, xfer, timeout);
}
static IOReturn drcWrapUSBPipeIO(void *pipe, IOMemoryDescriptor *buf, uint32_t len, void *comp, uint32_t timeout) {
 __atomic_fetch_add(&drcUSBPipe[2], 1, __ATOMIC_RELAXED);
 const IOReturn r = FunctionCast(drcWrapUSBPipeIO, drcOrgUSBPipeIO)(pipe, buf, len, comp, timeout);
 if (pipe) {
  if (pipe == drcPipeIF0In) { __atomic_fetch_add(&drcUSBPipe[3], 1, __ATOMIC_RELAXED); drcUSBPipe[5] = static_cast<uint32_t>(r); }
  else if (pipe == drcPipeIF2In) {
   __atomic_fetch_add(&drcUSBPipe[4], 1, __ATOMIC_RELAXED);
   drcUSBPipe[6] = static_cast<uint32_t>(r);
   drcPipeProbe[4] = len;
   drcPipeProbe[5] = timeout;
  }
  else if (pipe == drcPipeIF2Out) { __atomic_fetch_add(&drcUSBPipe[7], 1, __ATOMIC_RELAXED); }
 }
 return r;
}
static void drcProcessHIDKext(void *, KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
 if (index == kextDRCHIDPair[0].loadIndex) {
  KernelPatcher::RouteRequest req("__ZN11IOHIDDevice21parseReportDescriptorEP18IOMemoryDescriptorj", drcWrapParseReportDesc, drcOrgParseReportDesc);
  if (patcher.routeMultiple(index, &req, 1, address, size)) drcHIDDiag[4] |= 1U;
  patcher.clearError();
  KernelPatcher::RouteRequest rht("__ZN11IOHIDDevice20handleReportWithTimeEyP18IOMemoryDescriptor15IOHIDReportTypej", drcWrapHandleRepTime, drcOrgHandleRepTime);
  if (patcher.routeMultiple(index, &rht, 1, address, size)) drcHIDPkt[5] |= 1U;
  patcher.clearError();
  KernelPatcher::RouteRequest rha("__ZN11IOHIDDevice25handleReportWithTimeAsyncEyP18IOMemoryDescriptor15IOHIDReportTypejjP15IOHIDCompletion", drcWrapHandleRepAsync, drcOrgHandleRepAsync);
  if (patcher.routeMultiple(index, &rha, 1, address, size)) drcHIDPkt[5] |= 2U;
  patcher.clearError();
  KernelPatcher::RouteRequest rih("__ZN14IOHIDInterface12handleReportEyP18IOMemoryDescriptor15IOHIDReportTypej", drcWrapIfaceHandleRep, drcOrgIfaceHandleRep);
  if (patcher.routeMultiple(index, &rih, 1, address, size)) drcHIDPkt[5] |= 4U;
  patcher.clearError();
 } else if (index == kextDRCHIDPair[1].loadIndex) {
  KernelPatcher::RouteRequest r1("__ZN18IOUSBHostInterface13deviceRequestERN11StandardUSB13DeviceRequestEP18IOMemoryDescriptorRjj", drcWrapUSBDevReqMem, drcOrgUSBDevReqMem);
  if (patcher.routeMultiple(index, &r1, 1, address, size)) drcHIDDiag[5] |= 1U;
  patcher.clearError();
  KernelPatcher::RouteRequest r2("__ZN18IOUSBHostInterface13deviceRequestERN11StandardUSB13DeviceRequestEPvRjj", drcWrapUSBDevReqBuf, drcOrgUSBDevReqBuf);
  if (patcher.routeMultiple(index, &r2, 1, address, size)) drcHIDDiag[5] |= 2U;
  patcher.clearError();
  KernelPatcher::RouteRequest r3("__ZN18IOUSBHostInterface8copyPipeEh", drcWrapUSBCopyPipe, drcOrgUSBCopyPipe);
  if (patcher.routeMultiple(index, &r3, 1, address, size)) drcUSBPipe[0] |= 1U;
  patcher.clearError();
  KernelPatcher::RouteRequest r4("__ZN13IOUSBHostPipe2ioEP18IOMemoryDescriptorjP19IOUSBHostCompletionj", drcWrapUSBPipeIO, drcOrgUSBPipeIO);
  if (patcher.routeMultiple(index, &r4, 1, address, size)) drcUSBPipe[0] |= 2U;
  patcher.clearError();
  KernelPatcher::RouteRequest r5("__ZN18IOUSBHostInterface13deviceRequestERN11StandardUSB13DeviceRequestEP18IOMemoryDescriptorP19IOUSBHostCompletionj", drcWrapUSBDevReqAsyncMem, drcOrgUSBDevReqAsyncMem);
  if (patcher.routeMultiple(index, &r5, 1, address, size)) drcUSBPipe[0] |= 4U;
  patcher.clearError();
  KernelPatcher::RouteRequest r6("__ZN18IOUSBHostInterface13deviceRequestERN11StandardUSB13DeviceRequestEPvP19IOUSBHostCompletionj", drcWrapUSBDevReqAsyncBuf, drcOrgUSBDevReqAsyncBuf);
  if (patcher.routeMultiple(index, &r6, 1, address, size)) drcUSBPipe[0] |= 8U;
  patcher.clearError();
  KernelPatcher::RouteRequest d1("__ZN15IOUSBHostDevice13deviceRequestEP9IOServiceRN11StandardUSB13DeviceRequestEPvP19IOUSBHostCompletionj", drcWrapDevDevReqAsyncBuf, drcOrgDevDevReqAsyncBuf);
  if (patcher.routeMultiple(index, &d1, 1, address, size)) drcPipeComp[6] |= 1U;
  patcher.clearError();
  KernelPatcher::RouteRequest d2("__ZN15IOUSBHostDevice13deviceRequestEP9IOServiceRN11StandardUSB13DeviceRequestEP18IOMemoryDescriptorP19IOUSBHostCompletionj", drcWrapDevDevReqAsyncMem, drcOrgDevDevReqAsyncMem);
  if (patcher.routeMultiple(index, &d2, 1, address, size)) drcPipeComp[6] |= 2U;
  patcher.clearError();
  KernelPatcher::RouteRequest d3("__ZN15IOUSBHostDevice13deviceRequestEP9IOServiceRN11StandardUSB13DeviceRequestEPvRjj", drcWrapDevDevReqSyncBuf, drcOrgDevDevReqSyncBuf);
  if (patcher.routeMultiple(index, &d3, 1, address, size)) drcPipeComp[6] |= 4U;
  patcher.clearError();
  KernelPatcher::RouteRequest d4("__ZN15IOUSBHostDevice13deviceRequestEP9IOServiceRN11StandardUSB13DeviceRequestEP18IOMemoryDescriptorRjj", drcWrapDevDevReqSyncMem, drcOrgDevDevReqSyncMem);
  if (patcher.routeMultiple(index, &d4, 1, address, size)) drcPipeComp[6] |= 8U;
  patcher.clearError();
  drcFnUSBDevReset = patcher.solveSymbol(index, "__ZN15IOUSBHostDevice5resetEv", address, size);
  patcher.clearError();
  drcFnPipeGetState = patcher.solveSymbol(index, "__ZN16IOUSBHostIOSource8getStateEv", address, size);
  patcher.clearError();
  drcFnPipeClearStall = patcher.solveSymbol(index, "__ZN13IOUSBHostPipe10clearStallEb", address, size);
  patcher.clearError();
  drcFnPipeSyncIO = patcher.solveSymbol(index, "__ZN13IOUSBHostPipe2ioEP18IOMemoryDescriptorjRjj", address, size);
  if (drcFnPipeSyncIO) drcPipeProbe[0] = 1;
  patcher.clearError();
  drcFnPortReset = patcher.solveSymbol(index, "__ZN16AppleUSBHostPort5resetENS_37AppleUSBHostPortTerminateDeviceReasonE", address, size);
  patcher.clearError();
 } else if (index == kextDRCHIDPair[2].loadIndex) {
  KernelPatcher::RouteRequest va("__ZN15VoodooHDAEngine17clipOutputSamplesEPKvPvjjPK20_IOAudioStreamFormatP13IOAudioStream", drcWrapVHDAClipOut, drcOrgVHDAClipOut);
  if (patcher.routeMultiple(index, &va, 1, address, size)) drcAudioDiag[0] |= 1U;
  patcher.clearError();
  KernelPatcher::RouteRequest vp("__ZN15VoodooHDADevice10probeCodecEP6_Codec", drcWrapVHDAProbeCodec, drcOrgVHDAProbeCodec);
  if (patcher.routeMultiple(index, &vp, 1, address, size)) drcAudioDiag[0] |= 2U;
  patcher.clearError();
 }
}

static bool drcHIDDiagSerialize(void *, void *, OSSerialize *s);

static void drrCompanionOnPatcherLoad(void *, KernelPatcher &) {
    if (auto root = IORegistryEntry::getRegistryRoot()) {
        if (auto audd = OSSerializer::forTarget(nullptr, drcAudioDiagSerialize)) {
            root->setProperty("DRCAudioRemap", audd);
            audd->release();
        }
        if (auto hidd = OSSerializer::forTarget(nullptr, drcHIDDiagSerialize)) {
            root->setProperty("DRCHIDDiag", hidd);
            hidd->release();
        }
    }
    if (!drcTrackpadNubTimer) {
        drcTrackpadNubTimer = thread_call_allocate(drcStartTrackpadNubTick, nullptr);
        if (drcTrackpadNubTimer) {
            uint64_t dl = 0;
            clock_interval_to_deadline(3000, kMillisecondScale, &dl);
            thread_call_enter_delayed(drcTrackpadNubTimer, dl);
        }
    }
}

static void drrCompanionStart() {
    lilu.onPatcherLoadForce(drrCompanionOnPatcherLoad, nullptr);
    lilu.onKextLoadForce(kextDRCHIDPair, arrsize(kextDRCHIDPair), drcProcessHIDKext, nullptr);
}

static const char *bootargOff[] { "-drrcompoff" };
static const char *bootargDebug[] { "-drrcompdbg" };
static const char *bootargBeta[] { "-drrcompbeta" };

PluginConfiguration ADDPR(config) {
    xStringify(PRODUCT_NAME),
    parseModuleVersion(xStringify(MODULE_VERSION)),
    LiluAPI::AllowNormal | LiluAPI::AllowInstallerRecovery | LiluAPI::AllowSafeMode,
    bootargOff,
    arrsize(bootargOff),
    bootargDebug,
    arrsize(bootargDebug),
    bootargBeta,
    arrsize(bootargBeta),
    KernelVersion::BigSur,
    static_cast<KernelVersion>(26),
    drrCompanionStart
};

// Match Xcode's kext lifecycle and WhateverXe/kern_start.cpp.
// OpenCore's KextFindKmodAddress requires exported _kmod_info.
extern "C" {
extern kern_return_t _start(kmod_info_t *, void *);
extern kern_return_t _stop(kmod_info_t *, void *);
extern kern_return_t DRRCompanion_kern_start(kmod_info_t *, void *);
extern kern_return_t DRRCompanion_kern_stop(kmod_info_t *, void *);
__attribute__((visibility("default"))) KMOD_EXPLICIT_DECL(com.huawei.DRRCompanion, "1.0.0", _start, _stop)
__attribute__((visibility("hidden"))) kmod_start_func_t *_realmain = DRRCompanion_kern_start;
__attribute__((visibility("hidden"))) kmod_stop_func_t *_antimain = DRRCompanion_kern_stop;
__attribute__((visibility("hidden"))) int _kext_apple_cc = __APPLE_CC__;
}
