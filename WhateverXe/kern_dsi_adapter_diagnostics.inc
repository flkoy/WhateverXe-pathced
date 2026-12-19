// Opt-in command/panel experiments and read-only IRQ diagnostics.
// Included only by kern_xe.cpp; retains its private owners and lock ordering.

// One optional bootstrap NOP/drain trial before native engine and IRQ users.
// This exercises the same packet engine used by panel sequences, without
// changing panel power/reset, timing, brightness, or any framebuffer state.
bool XE::probeDSICommands(IOService *controller) {
    auto &c=display13FBPower;auto &clock=comboClockTransaction;
    if(!controller || !c.lock || !clock.lock)return false;
    IORecursiveLockLock(clock.lock);IOLockLock(c.lock);
    const auto owned=[&]() {
        return controller==c.controller && controller==adlnTopologyController &&
            dsiResourcesReady && !dsiStopAttempted && adlnOutputWiring.dsi==1 &&
            !c.engineEnabled && !c.memoryFaulted && !c.clockFaulted &&
            !c.bridge.state.faulted && !c.bridge.state.suspended && !clock.thread &&
            clock.allocation.external[0]==reinterpret_cast<uintptr_t>(controller) &&
            clock.allocation.binding[0]==dsiBoot.source.identity.pll+1;
    };
    struct IO : Display13FBBootIO {
        decltype(owned) &owns;
        IO(IOMemoryMap *m,decltype(owned) &q):Display13FBBootIO{m},owns(q) {}
        bool ready() {
            if(!owns() || !readable(0x45404))return false;
            const auto wells=read(0x45404);return wells!=UINT32_MAX && (wells&0x403)==0x403;
        }
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x6B100 || reg==0x6B104)
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
        void delayUs(unsigned us){IODelay(us);}
    } io{c.map,owned};
    XELP::DSI::CommandPort<IO> port{io};uint64_t record[20] {2};
    // Active video can defer an LP packet until its blanking interval. The
    // cold panel-sequence engine keeps its Linux 100 us default. Bound this
    // running-link trial to three frames per credit wait, rounded to 10 us.
    const auto &mode=dsiProfile.mode;
    const uint64_t period=mode.clockKHz ? (uint64_t(mode.htotal())*mode.vtotal()*1000+mode.clockKHz-1)/mode.clockKHz : 0;
    record[16]=period ? ((3*period+9)/10)*10 : 0;
    uint32_t credits=0,lp=0;
    record[1]=io.ready() && !dsiCommandHost.enabled && record[16]>=100 && record[16]<=100000 && dsiProfile.valid() &&
        c.bridge.outputHeld(io,0,0) && XELP::DSI::bootUnchanged(io,dsiBoot,xelpMemory);
    if(record[1]) {
        const bool empty=port.credits(credits) && port.read(0x6B0D8,lp) &&
            (credits&0x1FFF)==0x1040 && !(lp&((1U<<17)|(1U<<16)|1U));
        record[2]=credits;record[3]=lp;record[4]=empty;
        if(empty) {
            record[17]=io.read(0x70040);
            dsiCommandHost.enabled=true;const uint8_t nop=0;
            record[5]=dsiCommandHost.send(port,0x05,{&nop,1});
            record[6]=record[5] && dsiCommandHost.drain(port,static_cast<unsigned>(record[16]));
            record[18]=io.read(0x70040);
        }
        record[7]=port.credits(credits)?credits:UINT32_MAX;
        record[8]=port.read(0x6B0D8,lp)?lp:UINT32_MAX;
        record[9]=io.ready() && XELP::DSI::bootUnchanged(io,dsiBoot,xelpMemory);
    }
    record[10]=static_cast<uint32_t>(dsiCommandHost.error);record[11]=dsiCommandHost.pending;
    record[12]=dsiCommandHost.headers;record[13]=dsiCommandHost.payloadWords;
    record[14]=dsiCommandHost.waitedUs;record[15]=port.writes;record[19]=dsiBoot.source.conf;
    const bool complete=record[1] && record[4] && record[6] && record[9] &&
        !record[10] && !record[11] && !port.failed && (record[7]&0x1FFF)==0x1040 &&
        record[8]!=UINT32_MAX && !(record[8]&((1U<<17)|(1U<<16)|1U));
    IOLockUnlock(c.lock);IORecursiveLockUnlock(clock.lock);
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSICommandTrial",record,sizeof(record));
    return complete;
}

// Bootstrap-only panel sequence experiment. By default retain host/PHY/PLL;
// the optional host trial rebuilds them before panel INIT_OTP. Neither path
// releases shared resources or enables runtime power transitions.
bool XE::probeDSIPanel(IOService *controller,bool prepareExternalClock) {
    const bool restart=dsiHostTest || prepareExternalClock || dsi60HzClockKHz;
    auto &c=display13FBPower;auto &clock=comboClockTransaction;auto &irq=display13FBIRQ;
    if(!controller || !c.lock || !clock.lock || !irq.lock)return false;
    IORecursiveLockLock(clock.lock);IOLockLock(c.lock);
    const auto owned=[&]() {
        return controller==c.controller && controller==adlnTopologyController &&
            dsiResourcesReady && !dsiStopAttempted && adlnOutputWiring.dsi==1 &&
            !c.engineEnabled && !c.memoryFaulted && !c.clockFaulted &&
            !c.bridge.state.faulted && !c.bridge.state.suspended && !clock.thread &&
            clock.allocation.external[0]==reinterpret_cast<uintptr_t>(controller) &&
            clock.allocation.binding[0]==dsiBoot.source.identity.pll+1 &&
            irq.controller==controller && !irq.state.begun && !irq.state.enabled &&
            !irq.quiescing && !irq.handlers && !irq.softwareHandlers;
    };
    struct IO : Display13FBBootIO {
        decltype(owned) &owns;IOSimpleLock *irqLock;
        bool restart {};unsigned pll {};uint32_t writes {},gpios {};XELP::DSI::Panel::GPIOResult lastGPIO;
        IO(IOMemoryMap *m,decltype(owned) &q,IOSimpleLock *l,bool cold,unsigned id):Display13FBBootIO{m},owns(q),irqLock(l),restart(cold),pll(id) {}
        bool ready() {
            if(!owns() || !readable(0x45404))return false;
            const auto wells=read(0x45404);return wells!=UINT32_MAX && (wells&0x403)==0x403;
        }
        void write(uint32_t reg,uint32_t value) {
            if(restart && XELP::DSI::Restart::writable(reg,pll)) {
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;++writes;return;
            }
            switch(reg) {
                case 0x6B100:case 0x6B104:case 0xC4030:case 0xC7204:case 0xC7304:
                case 0x70180:case 0x7019C:case 0x7B008:
                    *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;++writes;break;
            }
        }
        bool gpio(unsigned role,unsigned value) {
            // Only this short RMW is under the IRQ lock. All VBT delays and
            // FIFO/frame polling execute with interrupts enabled.
            const auto saved=IOSimpleLockLockDisableInterrupt(irqLock);
            lastGPIO=XELP::DSI::Panel::gpio(*this,role,value);
            IOSimpleLockUnlockEnableInterrupt(irqLock,saved);
            if(lastGPIO.complete)++gpios;
            return lastGPIO.complete;
        }
        void delayUs(unsigned us){IODelay(us);}
    } io{c.map,owned,irq.lock,restart,dsiBoot.source.identity.pll};
    Display13Clock::Change bootCDClock;
    // Adopt and stop the firmware's original link first. Only the restart
    // uses the new clock; panel commands and blanking stay firmware-derived.
    auto target=dsiProfile;
    if(dsi60HzClockKHz)target.mode.clockKHz=dsi60HzClockKHz;
    const auto targetPlan=XELP::DSI::Restart::plan(target,dsiBoot.source.referenceKHz);
    struct Lifecycle {
        const XELP::DSI::Restart::Plan &targetPlan;
        bool enabled,prepareExternal;XELPComboClock::ClockAllocation &allocation;uintptr_t owner;
        XELP::DSI::Restart::State &state;Display13Clock::Change &cdclk;
        bool stop(IO &io,const XELP::DSI::Readout &source,const XELP::DSI::Profile &profile) {
            return !enabled || XELP::DSI::Restart::stop(io,source,profile,allocation,owner,state);
        }
        bool start(IO &io,XELP::DSI::Readout &source) {
            if(!enabled)return true;
            // Native external modes request the maximum CDCLK. Prepare that
            // shared clock while the bootstrap cycle has stopped DSI and all
            // other consumers, before native mode setting/IRQ users start.
            // The DSI link PLL remains a separate retained allocation.
            if(prepareExternal) {
                auto &c=display13FBPower;
                Display13FBClockIO clockIO {c.map};
                const auto current=Display13Clock::read(clockIO,display13ClockVariant());
                cdclk.before=current;cdclk.requestedHz=current.nativeMaxHz();
                const bool stopped=io.ready() && state.stopped && !state.started &&
                    !c.engineEnabled && Display13FBIRQ::consumersStopped(io,7,c.transcoders);
                if(!stopped || current.status!=Display13Clock::Status::Complete)return false;
                cdclk=Display13Clock::set(clockIO,current.nativeMaxHz(),{true,true,0},display13ClockVariant());
                if(cdclk.status!=Display13Clock::ChangeStatus::Complete) {
                    adlnFault(c.clockFaulted,__LINE__);return false;
                }
                c.clock=cdclk.after;c.clockStopped=false;c.resumeClockHz=cdclk.after.nativeHz();
                auto controller=reinterpret_cast<IOService *>(owner);
                *reinterpret_cast<uint64_t *>(reinterpret_cast<uint8_t *>(controller)+0xE98)=cdclk.after.nativeHz();
                *reinterpret_cast<uint64_t *>(reinterpret_cast<uint8_t *>(controller)+0xEA0)=cdclk.after.nativeHz();
            }
            state.config=targetPlan;
            if(!XELP::DSI::Restart::start(io,allocation,owner,state))return false;
            source=XELP::DSI::Restart::expected(source,state);return source.complete();
        }
    } lifecycle{targetPlan,restart,!dsiPanelOnly,clock.allocation,reinterpret_cast<uintptr_t>(controller),dsiHostRestart,bootCDClock};
    uint64_t record[32] {1};
    record[1]=(!restart || targetPlan.valid) && io.ready() && !dsiPanelTrial.attempted && dsiProfile.valid() &&
        !dsiCommandHost.faulted && !dsiCommandHost.pending &&
        c.bridge.outputHeld(io,0,0) && XELP::DSI::bootUnchanged(io,dsiBoot,xelpMemory);
    if(record[1]) {
        record[20]=io.read(0xC7204);record[22]=io.read(0xC4030);
        record[24]=io.read(0xC7200);record[28]=io.read(0x70040);
        XELP::DSI::Panel::cycle(io,dsiBoot.source,dsiProfile,dsiBoot.control,dsiBoot.surface,dsiPanelTrial,lifecycle);
        record[21]=io.ready()?io.read(0xC7204):UINT32_MAX;
        record[23]=io.ready()?io.read(0xC4030):UINT32_MAX;
        record[25]=io.ready()?io.read(0xC7200):UINT32_MAX;
        record[26]=io.ready()?io.read(0x6B0D0):UINT32_MAX;
        record[27]=io.ready()?io.read(0x6B0D8):UINT32_MAX;
        record[29]=io.ready()?io.read(0x70040):UINT32_MAX;
        // Publish the new clock/transport witness only after the complete
        // cycle and old backing/geometry have been revalidated together.
        auto nextBoot=dsiBoot;
        if(dsiPanelTrial.complete())nextBoot.source=dsiPanelTrial.source;
        record[30]=io.ready() && dsiPanelTrial.complete() && XELP::DSI::bootUnchanged(io,nextBoot,xelpMemory);
        if(record[30] && !nextBoot.source.matches(target))record[30]=0;
        if(record[30]){dsiBoot=nextBoot;c.bootDSI=nextBoot.source;dsiProfile.mode.clockKHz=target.mode.clockKHz;}
    }
    const auto &r=dsiPanelTrial;const auto &h=r.host;
    record[2]=static_cast<uint32_t>(r.stage);record[3]=static_cast<uint32_t>(r.error);
    record[4]=r.reg;record[5]=r.value;record[6]=io.writes;record[7]=r.waitUs;
    record[8]=static_cast<uint32_t>(h.error);record[9]=h.pending;record[10]=h.sequenceId;
    record[11]=h.operationOffset;record[12]=h.headers;record[13]=h.payloadWords;
    record[14]=h.waitedUs;record[15]=h.completedOperations;record[16]=io.gpios;
    record[17]=io.lastGPIO.role;record[18]=io.lastGPIO.value;record[19]=io.lastGPIO.complete;
    const bool complete=record[1] && r.complete() && record[30];record[31]=complete;
    const auto &host=dsiHostRestart;const auto &p=host.config;
    uint64_t hostRecord[20] {1,restart,static_cast<uint32_t>(host.stage),static_cast<uint32_t>(host.error),
        host.reg,host.value,host.writes,host.waitUs,host.stopped,host.started,host.pll,
        p.pll.cfg0(),p.pll.cfg1(),p.link.clockTiming,p.link.dataTiming,p.hsTimeout,p.lpTimeout,p.taTimeout,
        record[30],complete};
    uint64_t scan[6] {};
    if(dsi60HzClockKHz && complete && checkKernelArgument("-wex-dsi-audit")) {
        // Count physical pipe-A frame boundaries, even before WindowServer starts.
        scan[0]=1;scan[1]=dsiBoot.source.afeKHz;scan[2]=dsiProfile.mode.clockKHz;
        uint32_t first=io.read(0x70040),edge=first;uint64_t start=0;
        for(unsigned us=0;us<140000 && io.ready();us+=100) {
            const auto frame=io.read(0x70040);
            if(frame==UINT32_MAX || first==UINT32_MAX)break;
            if(!start && frame!=first){start=mach_absolute_time();edge=frame;}
            if(start && uint32_t(frame-edge)>=5) {
                scan[3]=uint32_t(frame-edge);
                absolutetime_to_nanoseconds(mach_absolute_time()-start,&scan[4]);
                scan[5]=XELP::DSI::sourceUnchanged(io,dsiBoot.source);
                break;
            }
            io.delayUs(100);
        }
    }
    IOLockUnlock(c.lock);IORecursiveLockUnlock(clock.lock);
    if(scan[0])IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIScanTiming",scan,sizeof(scan));
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIPanelTrial",record,sizeof(record));
    if(restart)IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIHostRestart",hostRecord,sizeof(hostRecord));
    if(restart && !dsiPanelOnly)
        IORegistryEntry::getRegistryRoot()->setProperty("N97FBDSIBootCDClock",&bootCDClock,sizeof(bootCDClock));
    return complete;
}

namespace {
// PowerInit retains the native controller (including its IRQ lock) until reboot.
// Read only the counters already collected by the IRQ handler. Never refresh
// the register cache, power a well, or call a native driver from this serializer.
static bool dsiIRQLiveSerialize(void *,void *,OSSerialize *serializer) {
    auto &c=display13FBIRQ;
    if(!__atomic_load_n(&c.controller,__ATOMIC_ACQUIRE) || !c.lock)return false;
    uint64_t record[32] {};
    const auto saved=IOSimpleLockLockDisableInterrupt(c.lock);
    adlnIRQRecord(record,3);
    IOSimpleLockUnlockEnableInterrupt(c.lock,saved);
    auto data=OSData::withBytes(record,sizeof(record));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}

static bool dsiLiveMMIOSerialize(void *,void *,OSSerialize *serializer) {
    auto &c=display13FBPower;
    if(!c.lock)return false;
    uint32_t record[52] {1};
    IOLockLock(c.lock);
    if(c.map && c.map->getVirtualAddress() && c.map->getLength()==0x1000000 &&
       c.engineEnabled && !c.bridge.state.suspended) {
        auto base=reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
        auto rd=[base](uint32_t reg) -> uint32_t {
            return *reinterpret_cast<volatile uint32_t *>(base+reg);
        };
        const auto wells=rd(0x45404);
        record[1]=1;record[2]=wells;
        if(Display13FBIRQ::powered(wells,0)) {
            record[1]=2;
            static constexpr uint32_t regs[48] {
                0x46000,0x45004,0x45270,0x4438C,0x45008,0x44FE8,0x70028,0x70008,
                0x70040,0x70180,0x70188,0x70190,0x7019C,0x701AC,0x701CC,0x7027C,
                0x7017C,0x70080,0x70084,0x700AC,
                0x70240,0x70244,0x70248,0x7024C,0x70250,0x70254,0x70258,0x7025C,0x70268,
                0x70140,0x70158,0x7015C,0x70168,
                0x6B000,0x6B800,0x6B034,0x6B834,0x6B070,0x6B870,0x6B074,0x6B874,
                0x7B008,0x7B808,0x78000,0x78004,
                0x44400,0x44404,0x44408
            };
            for(unsigned i=0;i<48;++i)record[4+i]=rd(regs[i]);
            record[3]=rd(0x4440C);
        }
    }
    IOLockUnlock(c.lock);
    auto data=OSData::withBytes(record,sizeof(record));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}

#ifdef KERNEL
static bool dsiPAT5Serialize(void *,void *,OSSerialize *serializer) {
    uint32_t copy[24] {};
    for(unsigned i=0;i<24;++i)copy[i]=__atomic_load_n(&wexDSIPatRecord[i],__ATOMIC_ACQUIRE);
    auto data=OSData::withBytes(copy,sizeof(copy));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}
static bool dsiFlipDiagSerialize(void *,void *,OSSerialize *serializer) {
    uint32_t copy[16] {};
    for(unsigned i=0;i<16;++i)copy[i]=__atomic_load_n(&wexDSIFlipDiag[i],__ATOMIC_ACQUIRE);
    auto &c=display13FBPower;
    if(c.lock) {
        IOLockLock(c.lock);
        if(c.map && c.map->getVirtualAddress() && c.map->getLength()==0x1000000 &&
           c.engineEnabled && !c.bridge.state.suspended) {
            auto base=reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
            const auto wells=*reinterpret_cast<volatile uint32_t *>(base+0x45404);
            if(Display13FBIRQ::powered(wells,0)) {
                copy[12]=*reinterpret_cast<volatile uint32_t *>(base+0x43208);
                copy[13]=*reinterpret_cast<volatile uint32_t *>(base+0x42080);
                copy[14]=*reinterpret_cast<volatile uint32_t *>(base+0x42084);
                copy[15]=*reinterpret_cast<volatile uint32_t *>(base+0x7019C);
            }
        }
        IOLockUnlock(c.lock);
    }
    auto data=OSData::withBytes(copy,sizeof(copy));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}
static bool dsiDCSBacklightSerialize(void *,void *,OSSerialize *serializer) {
    uint32_t copy[24] {};
    for(unsigned i=0;i<24;++i)copy[i]=__atomic_load_n(&wexDSIDCSDiag[i],__ATOMIC_ACQUIRE);
    auto &c=display13FBPower;
    if(c.lock) {
        IOLockLock(c.lock);
        if(c.engineEnabled && !c.bridge.state.suspended && c.map &&
           c.map->getVirtualAddress() && c.map->getLength()==0x1000000) {
            auto base=reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
            const auto wells=*reinterpret_cast<volatile uint32_t *>(base+0x45404);
            if(Display13FBIRQ::powered(wells,0)) {
                copy[23]=*reinterpret_cast<volatile uint32_t *>(base+0x6B034);
            }
        }
        IOLockUnlock(c.lock);
    }
    auto data=OSData::withBytes(copy,sizeof(copy));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}
static bool dsiDisplay13AudioSerialize(void *,void *,OSSerialize *serializer) {
    uint32_t copy[24] {};
    copy[0]=1;
    auto &c=display13FBPower;
    if(c.lock) {
        IOLockLock(c.lock);
        if(c.engineEnabled && !c.bridge.state.suspended && c.map &&
           c.map->getVirtualAddress() && c.map->getLength()==0x1000000) {
            auto base=reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
            auto rd=[base](uint32_t r)->uint32_t{return *reinterpret_cast<volatile uint32_t *>(base+r);};
            const uint32_t wells=rd(0x45404);
            copy[1]=wells;
            copy[2]=rd(0x42000);
            copy[3]=rd(0x46000);
            const bool pw2=(wells!=UINT32_MAX) && ((wells&0x000FU)==0x000FU);
            const bool pipeB=(wells!=UINT32_MAX) && Display13FBIRQ::powered(wells,1);
            copy[4]=pw2 ? 1U : 0U;
            copy[5]=pipeB ? 1U : 0U;
            if(pw2) {
                copy[6]=rd(0x65900);  // AUD_FREQ_CNTRL
                copy[7]=rd(0x650C0);  // AUD_PIN_ELD_CP_VLD
                copy[8]=rd(0x65000);  // AUD_CONFIG_A
                copy[9]=rd(0x65100);  // AUD_CONFIG_B
                copy[10]=rd(0x65110); // AUD_MISC_CTRL_B
                copy[11]=rd(0x65160); // AUD_M_CTS_ENABLE_B
                copy[12]=rd(0x651B4); // AUD_DIP_ELD_CTRL_ST_B
                copy[13]=rd(0x650B4); // AUD_DIP_ELD_CTRL_ST_A
                copy[14]=rd(0x65F10); // AUD_CHICKENBIT_REG
                copy[15]=rd(0x65F14); // AUD_CHICKENBIT_REG2
                copy[16]=rd(0x65F18); // AUD_CHICKENBIT_REG3
                copy[17]=rd(0x65F1C); // AUD_CHICKENBIT_REG4
                copy[18]=rd(0x48414); // AUDIO_PIN_BUF_CTL (bit31=AUD_PIN_BUF_ENABLE)
            }
            if(pipeB) {
                copy[19]=rd(0x61400); // TRANS_DDI_FUNC_CTL_B
                copy[20]=rd(0x61200); // TGL_VIDEO_DIP_CTL_B
                copy[21]=rd(0x71008); // TRANSCONF_B
                copy[22]=rd(0x61000); // HTOTAL_B
                copy[23]=rd(0x6100C); // VTOTAL_B
            }
        }
        IOLockUnlock(c.lock);
    }
    auto data=OSData::withBytes(copy,sizeof(copy));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}
static bool dsiPipeBLiveSerialize(void *,void *,OSSerialize *serializer) {
    uint32_t copy[24] {};
    copy[0]=1;
    auto &c=display13FBPower;
    if(c.lock) {
        IOLockLock(c.lock);
        if(c.engineEnabled && !c.bridge.state.suspended && c.map &&
           c.map->getVirtualAddress() && c.map->getLength()==0x1000000) {
            auto base=reinterpret_cast<volatile uint8_t *>(c.map->getVirtualAddress());
            auto rd=[base](uint32_t r)->uint32_t{return *reinterpret_cast<volatile uint32_t *>(base+r);};
            const uint32_t wells=rd(0x45404);
            copy[1]=wells;
            copy[2]=rd(0x45454);  // PWR_WELL_CTL_DDI
            copy[3]=rd(0x45444);  // PWR_WELL_CTL_AUX
            const bool pw2=(wells!=UINT32_MAX) && ((wells&0x000FU)==0x000FU);
            const bool pipeB=(wells!=UINT32_MAX) && Display13FBIRQ::powered(wells,1);
            if(pipeB) {
                copy[4]=rd(0x71008);  // TRANSCONF_B
                copy[5]=rd(0x71040);  // PIPE_FRMCOUNT_B
                copy[6]=rd(0x71180);  // PLANE_CTL_1_B
                copy[7]=rd(0x71188);  // PLANE_STRIDE_1_B
                copy[8]=rd(0x71190);  // PLANE_SIZE_1_B
                copy[9]=rd(0x7119C);  // PLANE_SURF_1_B
                copy[10]=rd(0x711AC); // PLANE_SURFLIVE_1_B
                copy[11]=rd(0x61400); // TRANS_DDI_FUNC_CTL_B
                copy[12]=rd(0x61540); // DP_TP_CTL_B
                copy[13]=rd(0x61544); // DP_TP_STATUS_B
                copy[14]=rd(0x46144); // TRANS_CLK_SEL_B
            }
            if(pw2) {
                copy[15]=rd(0x64300);  // DDI_BUF_CTL_TC1
                copy[16]=rd(0x64400);  // DDI_BUF_CTL_TC2
                copy[17]=rd(0x4610C);  // PORT_CLK_SEL_TC1
                copy[18]=rd(0x46110);  // PORT_CLK_SEL_TC2
                copy[19]=rd(0x46038);  // TC1_PLL_ENABLE
                copy[20]=rd(0x46040);  // TC2_PLL_ENABLE
                copy[21]=rd(0x164280); // DPCLKA_CFGCR0
                copy[22]=rd(0x161504); // TC2_READY
                copy[23]=rd(0x1638C0); // FIA_LANES
            }
        }
        IOLockUnlock(c.lock);
    }
    auto data=OSData::withBytes(copy,sizeof(copy));if(!data)return false;
    const bool ok=data->serialize(serializer);data->release();return ok;
}
#endif

static void dsiPublishIRQLive() {
    auto property=OSSerializer::forTarget(nullptr,dsiIRQLiveSerialize);
    if(property) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIIRQLive",property);
        property->release();
    }
    auto mmio=OSSerializer::forTarget(nullptr,dsiLiveMMIOSerialize);
    if(mmio) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSILiveMMIO",mmio);
        mmio->release();
    }
#ifdef KERNEL
    auto pat=OSSerializer::forTarget(nullptr,dsiPAT5Serialize);
    if(pat) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIPAT5",pat);
        pat->release();
    }
    auto flip=OSSerializer::forTarget(nullptr,dsiFlipDiagSerialize);
    if(flip) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIFlipDiag",flip);
        flip->release();
    }
    auto audio=OSSerializer::forTarget(nullptr,dsiDisplay13AudioSerialize);
    if(audio) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDisplay13AudioLive",audio);
        audio->release();
    }
    auto pipeBLive=OSSerializer::forTarget(nullptr,dsiPipeBLiveSerialize);
    if(pipeBLive) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXPipeBLive",pipeBLive);
        pipeBLive->release();
    }
    auto dcs=OSSerializer::forTarget(nullptr,dsiDCSBacklightSerialize);
    if(dcs) {
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIDCSBacklight",dcs);
        dcs->release();
    }
#endif
}
}
