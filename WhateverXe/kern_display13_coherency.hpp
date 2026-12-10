// Gen12 Display 13 scanout LLC-to-DRAM coherency configuration.
// On Alder Lake / Raptor Lake (Display 13), hardware reset leaves PAT2..7
// (0x4808..0x481C) at WB (3) and native MOCS2..7 (0x4008..0x401C) hardcode
// LE_3_WB, trapping GPU-rendered scanout writes in LLC while the Display Engine
// reads DRAM non-coherently. Preserve PAT0=WB(3) for private GPU buffers and
// PAT1=UC(0); configure PAT2..7 to WT(2)/UC(0) (matching Linux Gen12 PPAT for
// PAT2=WT, PAT3=UC and Apple's scanout PAT5) and route WB MOCS2..7 entries
// through page-table PAT (0x50 = LE_0_PAGETABLE, matching MOCS1).
// Caller must already own an acquired GT forcewake domain for 0x4000..0x481C.
#ifndef KERN_DISPLAY13_COHERENCY_HPP
#define KERN_DISPLAY13_COHERENCY_HPP
#include <stdint.h>
namespace Display13Coherency {
static constexpr uint32_t PATBase = 0x4800U;
static constexpr uint32_t MOCSBase = 0x4000U;
static constexpr uint32_t MOCSPageTable = 0x50U;
static constexpr uint32_t DesiredPAT[8] {3U, 0U, 2U, 0U, 2U, 2U, 2U, 0U};

struct Result {
    bool qualified {};
    uint32_t patWrites {};
    uint32_t mocsWrites {};
};

template<class IO>
inline Result apply(IO &io) {
    Result r;
    const auto pat0 = io.read(PATBase);
    const auto pat1 = io.read(PATBase + 4U);
    const auto mocs1 = io.read(MOCSBase + 4U);
    if (pat0 != 3U || pat1 != 0U || mocs1 != MOCSPageTable) return r;
    r.qualified = true;
    for (unsigned i = 2; i < 8; ++i) {
        const auto reg = PATBase + 4U * i;
        if (io.read(reg) != DesiredPAT[i]) {
            io.write(reg, DesiredPAT[i]);
            ++r.patWrites;
        }
    }
    for (unsigned i = 2; i < 8; ++i) {
        const auto reg = MOCSBase + 4U * i;
        const auto cur = io.read(reg);
        if (cur != UINT32_MAX && (cur & 3U) == 3U) {
            io.write(reg, MOCSPageTable);
            ++r.mocsWrites;
        }
    }
    return r;
}
}
#endif
