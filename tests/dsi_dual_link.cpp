#include "kern_dsi_boot.hpp"
#include "kern_dsi_backlight.hpp"
#include "kern_dsi_dcs_backlight.hpp"
#include "kern_display13_wm.hpp"
#include "kern_xelp_combo_clock.hpp"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <map>
#include <vector>

namespace {
struct MockIO {
    std::map<uint32_t, uint32_t> regs;
    std::vector<std::pair<uint32_t, uint32_t>> writes;
    uint32_t delayedUs {};
    uint32_t barriers {};
    // Optional scripted read sequences for polling registers.
    std::map<uint32_t, std::vector<uint32_t>> readSeq;
    std::map<uint32_t, size_t> readIdx;

    bool readable(uint32_t reg) const { return regs.find(reg) != regs.end() || readSeq.find(reg) != readSeq.end(); }
    uint32_t read(uint32_t reg) {
        auto sit = readSeq.find(reg);
        if (sit != readSeq.end() && !sit->second.empty()) {
            auto &idx = readIdx[reg];
            const auto v = sit->second[idx < sit->second.size() ? idx : sit->second.size() - 1];
            ++idx;
            return v;
        }
        auto it = regs.find(reg);
        return it == regs.end() ? 0xFFFFFFFFU : it->second;
    }
    void write(uint32_t reg, uint32_t value) {
        regs[reg] = value;
        writes.push_back({reg, value});
    }
    void delayUs(unsigned us) { delayedUs += us; }
    void barrier() { ++barriers; }
};

std::map<uint32_t, uint32_t> observedDualLinkRegs() {
    // Hardware register snapshot matching Huawei MateBook E 2023 (DRR-WXX)
    // 2560x1600 Dual-Link Command-Mode VESA-DSC 3:1 MIPI DSI OLED on Pipe A.
    return {
        {0x7B008, 0xC0000000U}, {0x7B808, 0xC0000000U},
        {0x6B400, 0x80030006U}, {0x6BC00, 0x80030006U},
        {0x6B404, 0x00000010U}, {0x6B030, 0x18160300U},
        {0x6B034, 0x20000000U}, {0x6B834, 0x00000000U},
        {0x6B094, 0x00000001U}, {0x6B894, 0x00000001U},
        {0x64000, 0x80000000U}, {0x64100, 0x80000000U},
        {0x78000, 0x80000500U}, {0x78004, 0x80008500U},
        {0x45404, 0x0000FC0FU}, {0x70008, 0x00000000U},
        {0x60400, 0x00000000U}, {0x70080, 0x00000000U},
        {0x164280, 0x01E07005U}, {0x46014, 0xCC000000U},
        {0x16428C, 0x00F001F0U}, {0x164290, 0x00001A84U},
        {0x6B000, 0x059F04FFU}, {0x6B008, 0x02530251U},
        {0x6B00C, 0x0681063FU}, {0x6B014, 0x06570653U},
        {0x6B0D0, 0x00001040U}, {0x6B8D0, 0x00001040U},
    };
}

XELP::DSI::Profile dualLinkProfile() {
    XELP::DSI::Profile p;
    p.status = XELP::DSI::ProfileStatus::Valid;
    p.version = 248;
    p.panel = 0;
    p.commandMode = true;
    p.dualLink = true;
    p.dcsBacklight = true;
    p.precision = 12;
    p.brightness = 255;
    p.minimum = 6;
    p.linkClockKHz = 397550;
    p.mode.clockKHz = 397550;
    p.mode.width = 2560;
    p.mode.hblank = 1500;
    p.mode.hfront = 48;
    p.mode.hsync = 32;
    p.mode.height = 1600;
    p.mode.vblank = 32;
    p.mode.vfront = 20;
    p.mode.vsync = 4;
    p.mode.widthMM = 271;
    p.mode.heightMM = 170;
    p.sequences.status = XELP::DSI::SequenceStatus::Valid;
    return p;
}

void testReadoutAndSync() {
    auto regs = observedDualLinkRegs();
    auto getter = [&](uint32_t reg, uint32_t &out) -> bool {
        auto it = regs.find(reg);
        if (it == regs.end()) return false;
        out = it->second;
        return true;
    };

    const auto r0 = XELP::DSI::decodeReadout(getter, 38400);
    assert(r0.complete());
    assert(r0.commandMode() && r0.dualLink() && r0.dscCompressed());
    assert(r0.identity.pipe == 0 && r0.identity.pll == 1);
    assert(r0.afeKHz == 397550U);
    assert(r0.effectiveHtotal() == 0x0B3F09FFU); // 2880 total / 2560 active

    // Bit 0 (DSI_FRAME_IN_PROGRESS) toggles at 60 Hz during periodic refresh.
    regs[0x6B034] = 0x20000001U;
    const auto r1 = XELP::DSI::decodeReadout(getter, 38400);
    assert(r1.complete());
    assert(r0.sameSource(r1));
    assert(r1.sameSource(r0));

    // Illegal Bit 31 in 0x6B034 must still be rejected.
    regs[0x6B034] = 0xA0000000U;
    assert(!XELP::DSI::decodeReadout(getter, 38400).complete());
    regs[0x6B034] = 0x20000000U;

    // Profile match + syncDualLinkMode aligns pipe scanout timing while preserving linkClockKHz.
    auto prof = dualLinkProfile();
    assert(r0.matches(prof));
    assert(XELP::DSI::syncDualLinkMode(prof, r0));
    assert(prof.linkClockKHz == 397550U);
    assert(prof.mode.width == 2560U && prof.mode.htotal() == 2880U);
    assert(prof.mode.height == 1600U && prof.mode.vtotal() == 1666U);
    assert(prof.mode.clockKHz == 287880U);
    assert(r0.matches(prof));

    // Single-link profile must reject a dual-link readout.
    auto single = prof;
    single.commandMode = false;
    single.dualLink = false;
    assert(!r0.matches(single));
}

void testBootPeersAndWMAndClock() {
    MockIO io;
    io.regs = observedDualLinkRegs();
    // Powered pipe A only (bit 10 set in 0x45404), no other planes/scalers/DBUF consumers.
    io.regs[0x45404] = 0x00000403U;
    for (unsigned plane = 1; plane < 7; ++plane) io.regs[0x70180 + 0x100 * plane] = 0;
    for (unsigned scaler = 0; scaler < 2; ++scaler) io.regs[0x68180 + 0x100 * scaler] = 0;
    io.regs[0x70B08] = 0;
    io.regs[0x70C08] = 0;
    io.regs[0x70D08] = 0;

    // Dual-link mode accepts DSI1 + Splitter + Dual VDSC.
    assert(XELP::DSI::bootPeers(io, 1U, true));
    // Single-link mode must reject active DSI1 / Splitter / VDSC.
    assert(!XELP::DSI::bootPeers(io, 1U, false));

    // Display13WM::scaleLatency scales LPDDR5 latencies by burst/nominal ratio.
    Display13WM::Latency lat;
    lat.status = Display13WM::Status::Complete;
    lat.sagvUs = 35;
    const uint32_t raw[6] {3, 54, 83, 106, 168, 168};
    for (unsigned i = 0; i < 6; ++i) lat.us[i] = raw[i];
    const auto scaled = Display13WM::scaleLatency(lat, 397550, 287880);
    assert(scaled.sagvUs == 49U);
    assert(scaled.us[0] == 5U && scaled.us[5] == 233U);
    // No-op when burst <= nominal.
    const auto same = Display13WM::scaleLatency(lat, 287880, 287880);
    assert(same.sagvUs == 35U && same.us[0] == 3U);

    // XELPComboClock::ClockAllocation::retainDual retains DDI A+B on shared PLL1.
    XELPComboClock::ClockSnapshot snap;
    snap.layout = XELPComboClock::Layout::Display13;
    snap.mux[0] = 0x01E07005U; // DDI A=PLL1, DDI B=PLL1
    snap.enable[1] = 0xCC000000U;
    XELPComboClock::ClockAllocation alloc;
    assert(alloc.retainDual(0, 1, 1, 0x1234U, snap));
    // Idempotent for same owner, rejected for foreign owner.
    assert(alloc.retainDual(0, 1, 1, 0x1234U, snap));
    assert(!alloc.retainDual(0, 1, 1, 0x5678U, snap));
}

void testDCSBacklightProtocol() {
    using namespace XELP::DSI::DCSBacklight;
    // 1. Slider mapping enforces anti-blackout floor 0x0040..0x0FFF.
    assert(mapSlider16ToLevel12(0) == 0x0040U);
    assert(mapSlider16ToLevel12(65535) == 0x0FFFU);
    assert(mapSlider16ToLevel12(99999) == 0x0FFFU);
    assert(payloadWord(0x0000U) == 0x00000051U);
    assert(payloadWord(0x0800U) == 0x00000851U);
    assert(payloadWord(0x0FFFU) == 0x00FF0F51U);

    // 2. Normal dual-link send after brief HS busy -> idle transition.
    {
        MockIO io;
        io.regs = observedDualLinkRegs();
        io.readSeq[CmdFrmCtl0] = {0x20000001U, 0x20000001U, 0x20000000U};
        const auto st = sendDualLink(io, 0x07FFU, 10U);
        assert(st == Status::Sent);
        assert(io.writes.size() == 4);
        assert(io.writes[0].first == CmdTxPyld0 && io.writes[0].second == 0x00FF0751U);
        assert(io.writes[1].first == CmdTxHdr0  && io.writes[1].second == 0xC0000339U);
        assert(io.writes[2].first == CmdTxPyld1 && io.writes[2].second == 0x00FF0751U);
        assert(io.writes[3].first == CmdTxHdr1  && io.writes[3].second == 0xC0000339U);
        assert(io.barriers == 1U && io.delayedUs == 40U + 150U);
    }

    // 3. 0-nit display sleep sends level 0x0000 to both links.
    {
        MockIO io;
        io.regs = observedDualLinkRegs();
        assert(sendDualLink(io, 0x0000U, 10U) == Status::Sent);
        assert(io.writes.size() == 4);
        assert(io.writes[0].second == 0x00000051U && io.writes[2].second == 0x00000051U);
    }

    // 4. HS frame busy timeout aborts safely with zero TX writes.
    {
        MockIO io;
        io.regs = observedDualLinkRegs();
        io.regs[CmdFrmCtl0] = 0x20000001U;
        assert(sendDualLink(io, 0x0800U, 5U) == Status::FrameBusyTimeout);
        assert(io.writes.empty());
    }

    // 5. TX FIFO credit timeout aborts safely with zero TX writes.
    {
        MockIO io;
        io.regs = observedDualLinkRegs();
        io.regs[CmdTxFree1] = 0x00000240U; // header credits = 2 < 4
        assert(sendDualLink(io, 0x0800U, 5U) == Status::CreditTimeout);
        assert(io.writes.empty());
    }

    // 6. Inactive DSI1 or unpowered Pipe A refuses with zero TX writes.
    {
        MockIO io;
        io.regs = observedDualLinkRegs();
        io.regs[TransConf1] = 0x00000000U;
        assert(sendDualLink(io, 0x0800U, 5U) == Status::Inactive);
        assert(io.writes.empty());
    }

    // 7. Out-of-range level (> 12-bit) rejected before reading MMIO.
    {
        MockIO io;
        assert(sendDualLink(io, 0x1000U, 5U) == Status::Invalid);
        assert(io.writes.empty());
    }

    // 8. Backlight::capture admits 12-bit DCS backlight profile without PWM registers.
    {
        XELP::DSI::Backlight bl;
        assert(bl.capture(dualLinkProfile(), 0x80000000U, 0U, 0U));
        assert(bl.initialized && bl.dcsMode && bl.pwm.period == 4095U);
        assert(bl.request(32768U));
    }
}
}

int main() {
    testReadoutAndSync();
    testBootPeersAndWMAndClock();
    testDCSBacklightProtocol();
    std::puts("PASS dsi_dual_link: dual-link command-mode DSC readout, WM scaling, retainDual and 12-bit DCS backlight");
    return 0;
}
