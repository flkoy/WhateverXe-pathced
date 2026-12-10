// Dual-link 12-bit MIPI DCS 0x51 OLED brightness transmission helper.
// Pure register protocol; the owning adapter serializes callers and retains
// the MMIO mapping outside its main display lock.
#ifndef KERN_DSI_DCS_BACKLIGHT_HPP
#define KERN_DSI_DCS_BACKLIGHT_HPP
#include "kern_display13_fb_irq.hpp"
#include <stdint.h>
namespace XELP { namespace DSI { namespace DCSBacklight {
static constexpr uint32_t PowerWellDriver = 0x45404U;
static constexpr uint32_t TransConf0 = 0x7B008U;
static constexpr uint32_t TransConf1 = 0x7B808U;
static constexpr uint32_t CmdFrmCtl0 = 0x6B034U;
static constexpr uint32_t CmdFrmCtl1 = 0x6B834U;
static constexpr uint32_t CmdTxFree0 = 0x6B0D0U;
static constexpr uint32_t CmdTxFree1 = 0x6B8D0U;
static constexpr uint32_t CmdTxHdr0  = 0x6B100U;
static constexpr uint32_t CmdTxPyld0 = 0x6B104U;
static constexpr uint32_t CmdTxHdr1  = 0x6B900U;
static constexpr uint32_t CmdTxPyld1 = 0x6B904U;
static constexpr uint32_t MaxLevel12 = 0x0FFFU;
static constexpr uint32_t MinActiveLevel12 = 0x0040U;
static constexpr uint32_t DefaultRestoreLevel12 = 0x0800U;
static constexpr uint32_t HeaderDCSLong3LP = 0xC0000339U;

enum class Status : uint32_t {
    Sent,
    Invalid,
    Inactive,
    FrameBusyTimeout,
    CreditTimeout
};

inline uint32_t mapSlider16ToLevel12(uint32_t value16) {
    const uint32_t clamped = value16 > 65535U ? 65535U : value16;
    return MinActiveLevel12 + (clamped * (MaxLevel12 - MinActiveLevel12)) / 65535U;
}

inline uint32_t payloadWord(uint32_t level12) {
    return 0x51U | (((level12 >> 8) & 0x0FU) << 8) | ((level12 & 0xFFU) << 16);
}

template<class IO>
inline Status sendDualLink(IO &io, uint32_t level12, unsigned maxIdleLoops = 1250U) {
    if (level12 > MaxLevel12 || !maxIdleLoops) return Status::Invalid;
    const auto wells = io.read(PowerWellDriver);
    const auto conf0 = io.read(TransConf0);
    const auto conf1 = io.read(TransConf1);
    if (!Display13FBIRQ::powered(wells, 0) ||
        (conf0 & 0xC0000000U) != 0xC0000000U ||
        (conf1 & 0xC0000000U) != 0xC0000000U) {
        return Status::Inactive;
    }
    // Wait for both DSI0 and DSI1 HS frame transfers to go idle before
    // injecting LP DCS commands. Abort safely on timeout.
    bool idle = false;
    for (unsigned i = 0; i < maxIdleLoops; ++i) {
        const uint32_t frm = io.read(CmdFrmCtl0) | io.read(CmdFrmCtl1);
        if ((frm & 0x80000001U) == 0U) {
            idle = true;
            break;
        }
        io.delayUs(20U);
    }
    if (!idle) return Status::FrameBusyTimeout;
    // Display 12/13 DSI_CMD_TX_FREE: bits 7:0 = payload credits, bits 15:8 = header credits.
    bool creditsOk = false;
    for (unsigned i = 0; i < 100U; ++i) {
        const uint32_t c0 = io.read(CmdTxFree0);
        const uint32_t c1 = io.read(CmdTxFree1);
        if (c0 != UINT32_MAX && c1 != UINT32_MAX &&
            (c0 & 0xFFU) >= 4U && ((c0 >> 8) & 0x1FU) >= 4U &&
            (c1 & 0xFFU) >= 4U && ((c1 >> 8) & 0x1FU) >= 4U) {
            creditsOk = true;
            break;
        }
        io.delayUs(20U);
    }
    if (!creditsOk) return Status::CreditTimeout;
    const uint32_t pyld = payloadWord(level12);
    io.write(CmdTxPyld0, pyld);
    io.write(CmdTxHdr0, HeaderDCSLong3LP);
    io.write(CmdTxPyld1, pyld);
    io.write(CmdTxHdr1, HeaderDCSLong3LP);
    io.barrier();
    io.delayUs(150U);
    return Status::Sent;
}
}}}
#endif
