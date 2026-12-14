// DSI attachment owners and identity predicates. Included inside the
// existing anonymous namespace; no new owner, lock or initialization phase.

static void dsiPublishIRQLive();

// The FB mutex serializes prepare/discard/publication. Native allocation also
// publishes GPU-pipe references before this record becomes the FB scanout.
// Keep both owners retained, including on partial failure, until proven free.
struct DSIPendingBackingOwner {
    IOService *framebuffer {},*accelerator {};
    OSObject *pipe {},*pinnedMap {},*pinnedMemory {};
    XELP::DSI::NativeBacking::Record *record {};
    uintptr_t thread {};
    bool allocating {},freeing {},allocated {},freed {},armed {},published {},modeReady {};
    uint32_t nativeResult {};
    Display13FBMemory::SurfaceReadout proof;
    bool initialized {};
};
static DSIPendingBackingOwner dsiPendingBacking;
static bool dsiPendingTarget(IOService *fb) {
    return fb && __atomic_load_n(&dsiPendingBacking.framebuffer,__ATOMIC_ACQUIRE)==fb;
}

static bool dsiPublishedTarget(IOService *fb) {
    return dsiPendingTarget(fb) && dsiPendingBacking.published && dsiPendingBacking.record &&
        Display13FBMemory::field<void *>(fb,0x4348)==dsiPendingBacking.record;
}


// One DSI0 panel. Publish only after native path/pipe association; the FB and
// immutable timing array remain retained until a quiesced DSI stop can detach
// them. A donor property failure must never leave its raw array pointer dangling.
struct DSIFixedModeOwner {
    IOService *framebuffer {};
    OSArray *array {};
    OSData *data {};
    XELP::DSI::Mode mode;
    XELP::DSI::AppleAdapter::Timing timing;
    XELP::DSI::AppleAdapter::Timing presentation,requested;
    OSData *offeredData {};
    const XELP::DSI::AppleAdapter::Timing *offered {};
    unsigned offerCount {};
    uint32_t activeMode {XELP::DSI::AppleAdapter::FixedModeID};
    uintptr_t changingThread {},logical {};
    bool presentationReady {},presentationFault {};
    uint32_t clientMode {XELP::DSI::AppleAdapter::FixedModeID};
    bool ready {};
};
static DSIFixedModeOwner dsiFixedMode;
static bool dsiModeTarget(IOService *fb) {
    return fb && __atomic_load_n(&dsiFixedMode.framebuffer,__ATOMIC_ACQUIRE)==fb;
}
static uintptr_t dsiLogicalSurface(const void *fb,size_t fbBytes=0x4B90) {
    const auto &o=dsiFixedMode;
    if(!fb)return 0;
    if(__atomic_load_n(&o.framebuffer,__ATOMIC_ACQUIRE)==fb)
        return __atomic_load_n(&o.logical,__ATOMIC_ACQUIRE);
#ifdef KERNEL
    // On external framebuffers (FB1/FB2), Apple's native GPU-scaled HiDPI path
    // (allocateLogicalBuffer when FB+0x4338 & 0x30 is set) stores the logical
    // render surface record at FB+0x4340. Allow Display13FBMemory::associations
    // to recognize that native logical buffer instead of rejecting FB1 as
    // Status::Association and poisoning c.watermarkFaulted at adlnWMSetup.
    if(display13FBPower.transcoders.dsi(0) && fbBytes>=0x4B90 &&
       Display13FBMemory::field<uint32_t>(fb,0x1DC)>0 &&
       (Display13FBMemory::field<uint32_t>(fb,0x4338)&0x30)) {
        return Display13FBMemory::field<uintptr_t>(fb,0x4340);
    }
#endif
    return 0;
}
static const XELP::DSI::AppleAdapter::Timing *dsiPresentation(uint32_t mode) {
    auto &o=dsiFixedMode;
    if(o.changingThread && o.presentationReady && mode==o.activeMode)return &o.presentation;
    const XELP::DSI::AppleAdapter::Timing *selected=nullptr;
    for(unsigned i=0;i<o.offerCount;++i)if(o.offered[i].reservedA[0]==mode){selected=&o.offered[i];break;}
    if(!selected && XELP::DSI::AppleAdapter::acceptsMode(mode,o.clientMode))selected=&o.timing;
    if(!selected && o.presentationReady && mode==o.activeMode)selected=&o.presentation;
    if(!selected)return nullptr;
    // UI orientation is not a request for driver-side scaling/rotation.
    // Preserve the timing actually supplied by CoreDisplay. Fabricating a
    // landscape logical buffer here changes the compositor's target geometry.
    return selected;
}
// The DSI adapter now accepts actual OS quarter-turn timings and allocates
// their scaled GPU source. Expose that support when CoreDisplay builds modes.
static void dsiAdvertisePresentation(IOService *fb) {
    auto data=OSDynamicCast(OSData,fb->getProperty("IOFBScalerInfo"));
    if(!data || data->getLength()!=48)return;
    uint32_t scaler[12];memcpy(scaler,data->getBytesNoCopy(),sizeof(scaler));
    if(!(scaler[4]&0x20)){scaler[4]|=0x20;fb->setProperty("IOFBScalerInfo",scaler,sizeof(scaler));}
}
struct DSIModeScope {
    IORecursiveLock *lock;
    explicit DSIModeScope(IOService *fb):lock(Display13FBMemory::field<IORecursiveLock *>(fb,0x4220)) {
        if(lock)IORecursiveLockLock(lock);
    }
    ~DSIModeScope(){if(lock)IORecursiveLockUnlock(lock);}
};
static bool dsiModeCoherent(IOService *fb) {
    const auto &o=dsiFixedMode;
    return o.ready && o.array && o.data && o.array->getCount()==1 && o.array->getObject(0)==o.data &&
        o.data->getLength()==sizeof(o.timing) && !memcmp(o.data->getBytesNoCopy(),&o.timing,sizeof(o.timing)) &&
        Display13FBMemory::field<OSArray *>(fb,0x4260)==o.array && fb->getProperty("IOFBDetailedTimings")==o.array;
}
