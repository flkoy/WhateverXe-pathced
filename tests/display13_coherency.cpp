#include "kern_display13_coherency.hpp"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <map>
#include <vector>

namespace {
struct MockIO {
    std::map<uint32_t, uint32_t> regs;
    std::vector<std::pair<uint32_t, uint32_t>> writes;
    uint32_t read(uint32_t reg) const {
        auto it = regs.find(reg);
        return it == regs.end() ? 0xFFFFFFFFU : it->second;
    }
    void write(uint32_t reg, uint32_t value) {
        regs[reg] = value;
        writes.push_back({reg, value});
    }
};

MockIO observedADLHardware() {
    MockIO io;
    // Observed Alder Lake-U (8086:46AA) Display 13 hardware PAT0..7 & MOCS0..8.
    const uint32_t pat[8] {3, 0, 3, 3, 3, 3, 3, 3};
    const uint32_t mocs[9] {0x51, 0x50, 0x57, 0x17, 0x77, 0x37, 0x5B, 0x1B, 0x7B};
    for (unsigned i = 0; i < 8; ++i) io.regs[0x4800U + 4U * i] = pat[i];
    for (unsigned i = 0; i < 9; ++i) io.regs[0x4000U + 4U * i] = mocs[i];
    return io;
}
}

int main() {
    // 1. Standard observed ADL-P/U state: updates PAT2..7 and MOCS2..7 only.
    {
        auto io = observedADLHardware();
        const auto r = Display13Coherency::apply(io);
        assert(r.qualified);
        assert(r.patWrites == 6);
        assert(r.mocsWrites == 6);
        assert(io.writes.size() == 12);
        // PAT0=WB, PAT1=UC untouched; PAT2..7 set to WT/UC.
        assert(io.read(0x4800) == 3U);
        assert(io.read(0x4804) == 0U);
        assert(io.read(0x4808) == 2U);
        assert(io.read(0x480C) == 0U);
        assert(io.read(0x4810) == 2U);
        assert(io.read(0x4814) == 2U);
        assert(io.read(0x4818) == 2U);
        assert(io.read(0x481C) == 0U);
        // MOCS0=UC, MOCS1=0x50, MOCS8 untouched; MOCS2..7 set to 0x50.
        assert(io.read(0x4000) == 0x51U);
        assert(io.read(0x4004) == 0x50U);
        for (unsigned i = 2; i < 8; ++i) assert(io.read(0x4000U + 4U * i) == 0x50U);
        assert(io.read(0x4020) == 0x7BU);
        for (const auto &w : io.writes) {
            assert(w.first != 0x4800U && w.first != 0x4804U);
            assert(w.first != 0x4000U && w.first != 0x4004U && w.first != 0x4020U);
        }

        // 2. Idempotent second pass performs zero writes.
        io.writes.clear();
        const auto r2 = Display13Coherency::apply(io);
        assert(r2.qualified && r2.patWrites == 0 && r2.mocsWrites == 0 && io.writes.empty());

        // 3. After an RC6 / GT reset restores defaults, re-applies cleanly.
        io.regs[0x4814] = 3U;
        io.regs[0x4008] = 0x57U;
        const auto r3 = Display13Coherency::apply(io);
        assert(r3.qualified && r3.patWrites == 1 && r3.mocsWrites == 1 && io.writes.size() == 2);
        assert(io.read(0x4814) == 2U && io.read(0x4008) == 0x50U);
    }

    // 4. Refuses without any writes when GT is asleep (0xFFFFFFFF) or mismatched.
    for (uint32_t bad : {0x00000000U, 0xFFFFFFFFU, 0x00000002U}) {
        auto io = observedADLHardware();
        io.regs[0x4800] = bad;
        const auto r = Display13Coherency::apply(io);
        assert(!r.qualified && r.patWrites == 0 && r.mocsWrites == 0 && io.writes.empty());
    }
    {
        auto io = observedADLHardware();
        io.regs[0x4804] = 1U;
        const auto r = Display13Coherency::apply(io);
        assert(!r.qualified && io.writes.empty());
    }
    {
        auto io = observedADLHardware();
        io.regs[0x4004] = 0x57U;
        const auto r = Display13Coherency::apply(io);
        assert(!r.qualified && io.writes.empty());
    }

    // 5. Preserves non-WB MOCS2..7 entries (UC=0x51, WT=0x52, PTE=0x50, 0xFFFFFFFF).
    {
        auto io = observedADLHardware();
        io.regs[0x4008] = 0x51U; // UC
        io.regs[0x400C] = 0x52U; // WT
        io.regs[0x4010] = 0x50U; // already PTE
        io.regs[0x4014] = 0xFFFFFFFFU;
        const auto r = Display13Coherency::apply(io);
        assert(r.qualified && r.patWrites == 6 && r.mocsWrites == 2);
        assert(io.read(0x4008) == 0x51U);
        assert(io.read(0x400C) == 0x52U);
        assert(io.read(0x4010) == 0x50U);
        assert(io.read(0x4014) == 0xFFFFFFFFU);
        assert(io.read(0x4018) == 0x50U);
        assert(io.read(0x401C) == 0x50U);
    }

    std::puts("PASS display13_coherency: PAT2..7/MOCS2..7 write-through routing, idempotency and wake guards");
    return 0;
}
