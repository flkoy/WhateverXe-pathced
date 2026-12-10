// Decode a caller-owned, cached Display13 DSI0 snapshot. This does not acquire
// power, read MMIO, prove snapshot stability, or grant resource ownership.
// Registers: Intel i915_reg.h v6.12 and icl_dsi_regs.h/icl_dsi.c v7.0.
#ifndef KERN_DSI_READOUT_HPP
#define KERN_DSI_READOUT_HPP
#include "kern_dsi_math.hpp"
namespace XELP { namespace DSI {
struct Identity {
    uint32_t pipe {UINT32_MAX},transcoder {UINT32_MAX},phy {UINT32_MAX},pll {UINT32_MAX};
    bool valid() const {return pipe<3 && transcoder==0 && phy==0 && pll<2;}
    bool same(const Identity &b) const {return pipe==b.pipe && transcoder==b.transcoder && phy==b.phy && pll==b.pll;}
};
enum class ReadoutStatus : uint32_t {Missing, Disabled, Transition, Routing, Power, Transport, Clock, Timing, Complete};
struct Readout {
    uint32_t version {1};ReadoutStatus status {ReadoutStatus::Missing};
    Identity identity;
    uint32_t conf {},function {},transport {},link {},mux {},pllEnable {},cfg0 {},cfg1 {},referenceKHz {},afeKHz {};
    uint32_t normalConf {},wells {},buffer {},htotal {},hsync {},vtotal {},vsync {};
    uint32_t secondary {},command {},conf1 {},function1 {},link1 {},buffer1 {},dss1 {},dss2 {};
    bool complete() const {return status==ReadoutStatus::Complete;}
    uint32_t activePipes() const {return complete()?1U<<identity.pipe:0;}
    bool ddiClockGated() const {return mux&(1U<<10);}
    bool commandMode() const {return (transport&0x30000000U)==0x10000000U;}
    bool dualLink() const {return commandMode() && secondary==0x10U;}
    bool dscCompressed() const {return ((transport>>16)&7U)==6U;}
    uint32_t effectiveHtotal() const {
        if(!dualLink())return htotal;
        const uint32_t ha=((htotal&65535U)+1U)*2U-1U;
        const uint32_t ht=(((htotal>>16)&65535U)+1U)*2U-1U;
        return (ht<<16)|ha;
    }
    bool sameSource(const Readout &b) const {
        // Peer PHY muxes and power requests may change independently. Only
        // compare this DSI link's routing/PLL/timing; both decodes prove power.
        const uint32_t muxMask=dualLink()?0xC0FU:0x403U;
        return complete() && b.complete() && identity.same(b.identity) &&
            conf==b.conf && function==b.function && transport==b.transport && link==b.link &&
            // Bit 0 of DSI_CMD_FRMCTL (0x6B034) is hardware RO DSI_FRAME_IN_PROGRESS,
            // toggling at 60 Hz during periodic Command-Mode refresh.
            secondary==b.secondary && (command&~1U)==(b.command&~1U) && conf1==b.conf1 &&
            function1==b.function1 && link1==b.link1 && buffer1==b.buffer1 &&
            dss1==b.dss1 && dss2==b.dss2 &&
            ((mux^b.mux)&muxMask)==0 && cfg0==b.cfg0 && cfg1==b.cfg1 &&
            referenceKHz==b.referenceKHz && buffer==b.buffer &&
            htotal==b.htotal && hsync==b.hsync && vtotal==b.vtotal && vsync==b.vsync;
    }
    bool matches(const Profile &profile,uint32_t tolerancePpm=100) const {
        if(!complete() || !profile.valid())return false;
        if(profile.commandMode || profile.dualLink) {
            if(!profile.commandMode || !profile.dualLink || !commandMode() || !dualLink())return false;
            const auto &m=profile.mode;
            const uint32_t expectedVsync=((uint32_t(m.height)+m.vfront+m.vsync-1)<<16)|(uint32_t(m.height)+m.vfront-1);
            if(((htotal&65535U)+1U)*2U!=m.width || (vtotal&65535U)+1U!=m.height ||
               ((vtotal>>16)+1U)<m.vtotal() || vsync!=expectedVsync)return false;
            const uint64_t baseClock=profile.linkClockKHz ? profile.linkClockKHz : m.clockKHz;
            const uint64_t expectedAfe=dscCompressed() ? baseClock : baseClock*3ULL;
            if(!expectedAfe || expectedAfe>UINT32_MAX)return false;
            const auto difference=afeKHz>expectedAfe?afeKHz-uint32_t(expectedAfe):uint32_t(expectedAfe)-afeKHz;
            return uint64_t(difference)*1000000<=expectedAfe*tolerancePpm;
        }
        if(commandMode() || dualLink())return false;
        const auto p=linkPlan(profile);
        if(!p.valid || htotal!=p.htotal || hsync!=p.hsync || vtotal!=p.vtotal || vsync!=p.vsync)return false;
        const auto difference=afeKHz>p.afeKHz?afeKHz-p.afeKHz:p.afeKHz-afeKHz;
        return uint64_t(difference)*1000000<=uint64_t(p.afeKHz)*tolerancePpm;
    }
};
// Derive the live pipe scanout timing from a verified dual-link Command-Mode
// DSI readout while preserving the VBT linkClockKHz for AFE validation.
inline bool syncDualLinkMode(Profile &profile,const Readout &source) {
    if(!profile.valid() || !profile.commandMode || !profile.dualLink || !source.matches(profile))return false;
    const uint32_t effW=((source.htotal&65535U)+1U)*2U;
    const uint32_t effHT=((source.htotal>>16)+1U)*2U;
    const uint32_t effH=(source.vtotal&65535U)+1U;
    const uint32_t effVT=(source.vtotal>>16)+1U;
    if(effHT<=effW || effVT<=effH)return false;
    const uint32_t hblank=effHT-effW,vblank=effVT-effH;
    const uint32_t hfront=hblank>80?48U:hblank/4U;
    const uint32_t hsync=hblank>80?32U:hblank/4U;
    if(!hfront || !hsync || hfront+hsync>=hblank || uint32_t(profile.mode.vfront)+profile.mode.vsync>=vblank)return false;
    const uint64_t origClock=profile.linkClockKHz ? profile.linkClockKHz : profile.mode.clockKHz;
    const uint64_t origDen=uint64_t(profile.mode.htotal())*profile.mode.vtotal();
    if(!origClock || !origDen)return false;
    const uint64_t rawKHz=(uint64_t(effHT)*effVT*origClock+origDen/2)/origDen;
    const uint64_t roundedKHz=((rawKHz+5)/10)*10;
    if(!roundedKHz || roundedKHz>UINT32_MAX)return false;
    profile.mode.hblank=static_cast<uint16_t>(hblank);
    profile.mode.hfront=static_cast<uint16_t>(hfront);
    profile.mode.hsync=static_cast<uint16_t>(hsync);
    profile.mode.vblank=static_cast<uint16_t>(vblank);
    profile.mode.clockKHz=static_cast<uint32_t>(roundedKHz);
    return profile.mode.valid() && source.matches(profile);
}
// get(reg,value) must inspect immutable cached words only. DSI timing belongs
// to transcoder0; frame/IRQ/planes belong to the separately decoded pipe.
template<class Get> Readout decodeReadout(Get get,uint32_t referenceKHz) {
    Readout r;r.referenceKHz=referenceKHz;
    const auto value=[&](uint32_t reg,uint32_t &out){return get(reg,out) && out!=UINT32_MAX;};
    if(!value(0x7B008,r.conf))return r;
    if(!(r.conf&0xC0000000U)){r.status=ReadoutStatus::Disabled;return r;}
    if((r.conf&0xC0000000U)!=0xC0000000U){r.status=ReadoutStatus::Transition;return r;}
    if(!value(0x6B400,r.function))return r;
    r.status=ReadoutStatus::Routing;
    const auto input=(r.function>>12)&7;
    const auto pipe=input==0?0U:input==5?1U:input==6?2U:UINT32_MAX;
    if(pipe==UINT32_MAX || !(r.function&0x80000000U))return r;
    r.identity.pipe=pipe;r.identity.transcoder=0;r.identity.phy=0;
    r.status=ReadoutStatus::Missing;
    if(!value(0x45404,r.wells) || !value(0x70008+0x1000*pipe,r.normalConf))return r;
    r.status=ReadoutStatus::Power;
    if(!(r.wells&1) || !(r.wells&(1U<<(10+2*pipe))) || (pipe && !(r.wells&4)))return r;
    r.status=ReadoutStatus::Routing;
    if(r.normalConf&0xC0000000U)return r; // two timing consumers for one pipe
    r.status=ReadoutStatus::Missing;
    if(!value(0x6B030,r.transport) || !value(0x6B094,r.link) ||
       !value(0x6B404,r.secondary) || !value(0x6B034,r.command) || !value(0x64000,r.buffer))return r;
    r.status=ReadoutStatus::Transport;
    const bool videoMode=!r.secondary && !r.command && (r.transport&0x303F0000U)==0x20130000U;
    const uint32_t commandCfg=r.command&~1U;
    const bool dualCmdMode=r.secondary==0x10U && (commandCfg==0x20000000U || commandCfg==0U) &&
        ((r.transport&0x303F0000U)==0x10160000U || (r.transport&0x303F0000U)==0x10130000U);
    if((r.function&0x70000E)!=6 || (!videoMode && !dualCmdMode) ||
       !(r.link&1) || (r.buffer&0x80000080U)!=0x80000000U)return r;
    if(dualCmdMode) {
        r.status=ReadoutStatus::Missing;
        if(!value(0x7B808,r.conf1) || !value(0x6BC00,r.function1) || !value(0x6B894,r.link1) ||
           !value(0x64100,r.buffer1) || !value(0x78000+0x200*pipe,r.dss1) ||
           !value(0x78004+0x200*pipe,r.dss2))return r;
        r.status=ReadoutStatus::Transport;
        if(r.conf1!=0xC0000000U || r.function1!=r.function || !(r.link1&1) ||
           (r.buffer1&0x80000080U)!=0x80000000U)return r;
        if(r.dscCompressed() && ((r.dss1&0xF0300000U)!=0x80000000U || (r.dss2&0x80008000U)!=0x80008000U))return r;
    }
    r.status=ReadoutStatus::Missing;
    if(!value(0x164280,r.mux))return r;
    r.identity.pll=r.mux&3;r.status=ReadoutStatus::Clock;
    // DSI deliberately gates the DDI clock after enabling its PHY/buffer
    // (gen11_dsi_enable_port_and_phy). This bit does NOT make its PLL free.
    if(r.identity.pll>=2 || (dualCmdMode && ((r.mux>>2)&3)!=r.identity.pll))return r;
    r.status=ReadoutStatus::Missing;
    const auto pll=r.identity.pll;
    if(!value(0x46010+4*pll,r.pllEnable) || !value(0x164284+8*pll,r.cfg0) ||
       !value(0x164288+8*pll,r.cfg1))return r;
    r.status=ReadoutStatus::Clock;
    if((r.pllEnable&0xCC000000U)!=0xCC000000U)return r;
    r.afeKHz=pllAFE(r.cfg0,r.cfg1,referenceKHz);if(!r.afeKHz)return r;
    r.status=ReadoutStatus::Missing;
    if(!value(0x6B000,r.htotal) || !value(0x6B008,r.hsync) ||
       !value(0x6B00C,r.vtotal) || !value(0x6B014,r.vsync))return r;
    r.status=ReadoutStatus::Timing;
    const auto ordered=[](uint32_t total,uint32_t sync) {
        return (total&65535)<(sync&65535) && (sync&65535)<(sync>>16) && (sync>>16)<(total>>16);
    };
    if(dualCmdMode) {
        if((r.htotal&65535U)>=(r.htotal>>16) || !ordered(r.vtotal,r.vsync))return r;
    } else {
        if(!ordered(r.htotal,r.hsync) || !ordered(r.vtotal,r.vsync))return r;
    }
    r.status=ReadoutStatus::Complete;return r;
}
// Revalidate an already owned source before/after a slow backing proof. The
// caller holds the DSI/pipe power leases and serializes mode changes. Checking
// the wells first avoids a DSI read after a visible power loss; this does not
// itself acquire leases or make unsynchronized firmware MMIO atomic.
template<class IO> bool sourceUnchanged(IO &io,const Readout &expected) {
    if(!expected.complete() || !expected.identity.valid() || !io.readable(0x45404) || !io.readable(0x51004))return false;
    const auto powered=[&]() {
        const auto wells=io.read(0x45404);const auto pipe=expected.identity.pipe;
        return wells!=UINT32_MAX && (wells&1) && (wells&(1U<<(10+2*pipe))) && (!pipe || (wells&4));
    };
    if(!powered())return false;
    const auto dssm=io.read(0x51004);const auto index=(dssm>>29)&7;
    const uint32_t reference[]={24000,19200,38400};
    if(index>=3 || reference[index]!=expected.referenceKHz)return false;
    const auto current=decodeReadout([&](uint32_t reg,uint32_t &v) {
        if(!io.readable(reg))return false;v=io.read(reg);return true;
    },reference[index]);
    return expected.sameSource(current) && powered();
}
}}
#endif
