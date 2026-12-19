#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "kern_display13_audio.hpp"

namespace {

struct FakeAudioIO {
    uint32_t wells {0x0000FC0FU};
    uint32_t vld {0x00000040U}; // CP_READY_B=1
    uint32_t dipCtrl {0x00005400U}; // 21 dwords, addr=0
    uint32_t audCfg {0x20800000U};
    uint32_t audFreq {0x00008010U};
    uint32_t pinBuf {0x80000000U};
    uint32_t chickenBit {0x000C0000U};
    uint32_t eldFifo[32] {};
    uint32_t eldWriteIdx {};
    uint32_t vldWrites[8] {};
    unsigned vldWriteCount {};
    uint32_t chickenWrites[8] {};
    unsigned chickenWriteCount {};
    unsigned delayCalls {};

    uint32_t read(uint32_t reg) const {
        if (reg == Display13Audio::kRegPwrWellCtlDrv) return wells;
        if (reg == Display13Audio::kRegAudPinBufCtl) return pinBuf;
        if (reg == Display13Audio::kRegAudPinEldCpVld) return vld;
        if (reg == Display13Audio::kRegAudDipEldCtrlBase + 0x100U) return dipCtrl;
        if (reg == Display13Audio::kRegAudConfigBase + 0x100U) return audCfg;
        if (reg == Display13Audio::kRegAudFreqCntrl) return audFreq;
        if (reg == Display13Audio::kRegAudChickenBit) return chickenBit;
        return 0;
    }
    void write(uint32_t reg, uint32_t val) {
        if (reg == Display13Audio::kRegAudPinBufCtl) {
            pinBuf = val;
        } else if (reg == Display13Audio::kRegAudPinEldCpVld) {
            vld = val;
            if (vldWriteCount < 8) vldWrites[vldWriteCount++] = val;
        } else if (reg == Display13Audio::kRegAudDipEldCtrlBase + 0x100U) {
            eldWriteIdx = (val & Display13Audio::kEldAccessAddrMask) >> 5;
            dipCtrl = (dipCtrl & ~Display13Audio::kEldAccessAddrMask) | (val & Display13Audio::kEldAccessAddrMask);
        } else if (reg == Display13Audio::kRegAudEdidDataBase + 0x100U) {
            if (eldWriteIdx < 32) eldFifo[eldWriteIdx] = val;
            eldWriteIdx = (eldWriteIdx + 1U) & 0x1FU;
            dipCtrl = (dipCtrl & ~Display13Audio::kEldAccessAddrMask) | (eldWriteIdx << 5);
        } else if (reg == Display13Audio::kRegAudConfigBase + 0x100U) {
            audCfg = val;
        } else if (reg == Display13Audio::kRegAudFreqCntrl) {
            audFreq = val;
        } else if (reg == Display13Audio::kRegAudChickenBit) {
            chickenBit = val;
            if (chickenWriteCount < 8) chickenWrites[chickenWriteCount++] = val;
        }
    }
    void delayUs(unsigned) { ++delayCalls; }
};

void finalizeChecksum(uint8_t block[128]) {
    uint8_t sum = 0;
    for (unsigned i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + block[i]);
    block[127] = static_cast<uint8_t>(0 - sum);
}

void makeSampleBaseEDID(uint8_t base[128]) {
    memset(base, 0, 128);
    static constexpr uint8_t magic[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    memcpy(base, magic, 8);
    base[8] = 0x22; base[9] = 0xA9; // HUA
    base[10] = 0x27; base[11] = 0x10;
    // Monitor name descriptor at slot 1 (offset 54 + 18 = 72)
    uint8_t *d = base + 72;
    d[3] = 0xFC;
    memcpy(d + 5, "MateView GT\n ", 13);
    finalizeChecksum(base);
}

void makeSampleCTA(uint8_t cta[128]) {
    memset(cta, 0, 128);
    cta[0] = 0x02; // CTA-861 tag
    cta[1] = 0x03; // rev 3
    cta[2] = 16;   // DTD start
    // Byte 4: Audio Data Block (tag=1, len=6 -> 2 SADs)
    cta[4] = (1U << 5) | 6U;
    cta[5] = 0x09; cta[6] = 0x07; cta[7] = 0x07; // 2ch LPCM 32/44.1/48 16/20/24
    cta[8] = 0x09; cta[9] = 0x7F; cta[10] = 0x07; // 2ch LPCM up to 192kHz
    // Byte 11: Speaker Allocation (tag=4, len=3)
    cta[11] = (4U << 5) | 3U;
    cta[12] = 0x01; // FL/FR
    cta[13] = 0x00;
    cta[14] = 0x00;
    finalizeChecksum(cta);
}

} // namespace

int main() {
    // 1. Verify ADL-P codec-info encoding for TC1 (ddi=3) -> 0x000a0102.
    assert(Display13Audio::codecInfoForADLP(3) == 0x000A0102U);
    assert(Display13Audio::codecInfoForADLP(4) == 0x000B0102U);
    assert(Display13Audio::codecInfoForADLP(7) == 0U);

    // 2. Build ELD with real Base + CTA-861 EDID.
    uint8_t base[128], cta[128];
    makeSampleBaseEDID(base);
    makeSampleCTA(cta);
    assert(Display13Audio::isBaseEDID(base));
    assert(Display13Audio::isCTAExtension(cta));

    Display13Audio::ELDBuildResult eld;
    Display13Audio::buildELD(base, cta, true, 0x0301ULL, eld);
    assert((eld.flags & 0x0FU) == 0x0FU);
    assert(eld.bytes[0] == 0x10); // ELD_Ver=2
    assert(eld.length == 40);     // 20 + 11 ("MateView GT") + 6 (2 SADs) = 37 -> aligned 40
    assert(eld.bytes[2] == (40 - 4) / 4);
    assert(eld.bytes[4] == ((3U << 5) | 11U));
    assert(eld.bytes[5] == ((2U << 4) | 0x04U)); // 2 SADs, DP conn_type=1
    assert(eld.bytes[7] == 0x01); // FL/FR
    assert(eld.bytes[16] == 0x22 && eld.bytes[17] == 0xA9);
    assert(memcmp(eld.bytes + 20, "MateView GT", 11) == 0);
    assert(eld.bytes[31] == 0x09 && eld.bytes[34] == 0x09 && eld.bytes[35] == 0x7F);

    // 3. Fallback ELD when neither EDID block is present yet.
    Display13Audio::ELDBuildResult fallback;
    Display13Audio::buildELD(nullptr, nullptr, true, 0x0301ULL, fallback);
    assert(fallback.flags == 0);
    assert(fallback.length >= 24 && fallback.length <= Display13Audio::kMaxEldBytes);
    assert((fallback.length & 3U) == 0);
    assert((fallback.bytes[5] & 0xF4U) == 0x14U); // 1 SAD + DP

    // 4. Enable Pipe B audio on live-like Display 13 state (0x650C0=0x40 -> 0x70).
    FakeAudioIO io;
    Display13Audio::ProgramResult prog;
    assert(Display13Audio::enable(io, 1, true, eld.bytes, eld.length, prog));
    assert(prog.ok);
    assert(prog.vldBefore == 0x00000040U);
    assert(prog.vldAfter == 0x00000070U); // CP_READY_B | ELD_VALID_B | OUTPUT_ENABLE_B
    assert(prog.dwordsWritten == 10U);
    assert(io.eldFifo[0] == (0x10U | (9U << 16)));
    assert((prog.audCfgAfter & Display13Audio::kAudConfigNValueIndex) != 0);
    assert((prog.audCfgAfter & Display13Audio::kAudConfigNProgEnable) == 0);

    // 5. Re-enable (refresh) must first clear ELD_VALID_B before writing and re-asserting.
    io.vldWriteCount = 0;
    assert(Display13Audio::enable(io, 1, true, eld.bytes, eld.length, prog));
    assert(io.vldWriteCount == 2);
    assert(io.vldWrites[0] == 0x00000050U); // ELD_VALID cleared, OUTPUT_ENABLE+CP_READY kept
    assert(io.vldWrites[1] == 0x00000070U); // restored

    // 6. Simulate post-LightUp hwSetMode/HDCP setting CP_READY_B (0x40) while clearing ELD_VALID_B (0x20) -> 0x50.
    //    ensureValid() must restore 0x70 without rewriting the intact ELD FIFO, and be a no-op once 0x70.
    io.vld = 0x00000050U;
    io.vldWriteCount = 0;
    assert(Display13Audio::ensureValid(io, 1, true, eld.bytes, eld.length, prog));
    assert(prog.ok && prog.vldBefore == 0x00000050U && prog.vldAfter == 0x00000070U);
    assert(io.vldWriteCount == 1 && io.vldWrites[0] == 0x00000070U);
    io.vldWriteCount = 0;
    assert(!Display13Audio::ensureValid(io, 1, true, eld.bytes, eld.length, prog));
    assert(io.vldWriteCount == 0);

    // 7. If ELD FIFO pointer was reset to 0, ensureValid() must re-stream ELD and assert 0x70.
    io.dipCtrl = 0x00005400U;
    io.eldWriteIdx = 0;
    io.vld = 0x00000040U;
    assert(Display13Audio::ensureValid(io, 1, true, eld.bytes, eld.length, prog));
    assert(prog.ok && prog.vldAfter == 0x00000070U && prog.dwordsWritten == 10U);

    // 8. Simulate PW2 power-cycle resetting 0x65900 (AUD_FREQ_CNTRL) to 0x0 on Type-C port switch:
    //    ensureAudFreq() and enable() must restore 0x00008010 and wait for BCLK lock.
    io.audFreq = 0x00000000U;
    io.delayCalls = 0;
    uint32_t fbBefore = 0, fbAfter = 0;
    bool fbRestored = false;
    assert(Display13Audio::ensureAudFreq(io, Display13Audio::kDefaultAdlpAudFreq, fbBefore, fbAfter, fbRestored));
    assert(fbRestored && fbBefore == 0x00000000U && fbAfter == 0x00008010U && io.delayCalls == 1);

    io.audFreq = 0x00000000U;
    io.delayCalls = 0;
    assert(Display13Audio::ensureValid(io, 1, true, eld.bytes, eld.length, prog));
    assert(prog.ok && prog.audFreqBefore == 0x00000000U && prog.audFreqAfter == 0x00008010U && io.delayCalls == 1);

    // 8b. AUDIO_PIN_BUF_CTL (0x48414) bit 31 and AUD_CHICKENBIT_REG (0x65F10) bit 15 wake pulse.
    io.pinBuf = 0x00000123U;
    io.chickenBit = 0x000C0000U;
    io.chickenWriteCount = 0;
    io.delayCalls = 0;
    uint32_t pbBefore = 0, pbAfter = 0;
    bool pbEnabled = false;
    assert(Display13Audio::ensureAudPinBuf(io, pbBefore, pbAfter, pbEnabled));
    assert(pbEnabled && pbBefore == 0x00000123U && pbAfter == 0x80000123U && io.delayCalls == 1);
    assert(Display13Audio::ensureAudPinBuf(io, pbBefore, pbAfter, pbEnabled));
    assert(!pbEnabled && pbBefore == 0x80000123U && pbAfter == 0x80000123U);

    uint32_t wkBefore = 0, wkAfter = 0;
    io.chickenWriteCount = 0;
    io.delayCalls = 0;
    assert(Display13Audio::pulseCodecWake(io, wkBefore, wkAfter));
    assert(wkBefore == 0x000C0000U && wkAfter == 0x000C0000U && io.delayCalls == 3);
    assert(io.chickenWriteCount == 3);
    assert(io.chickenWrites[0] == 0x000C0000U);
    assert(io.chickenWrites[1] == 0x000C8000U);
    assert(io.chickenWrites[2] == 0x000C0000U);

    // enable(..., pulseWake=true) pulses 0x65F10 bit 15 even when 0x48414 bit 31 is already set.
    io.chickenWriteCount = 0;
    assert(Display13Audio::enable(io, 1, true, eld.bytes, eld.length, prog, Display13Audio::kDefaultAdlpAudFreq, true));
    assert(prog.ok && io.chickenWriteCount == 3 && prog.wakeAfter == 0x000C0000U);

    // ensureValid() restores 0x48414 bit 31 and pulses wake if it had been cleared.
    io.pinBuf = 0x00000000U;
    io.chickenWriteCount = 0;
    assert(Display13Audio::ensureValid(io, 1, true, eld.bytes, eld.length, prog));
    assert(prog.ok && prog.pinBufBefore == 0x00000000U && prog.pinBufAfter == 0x80000000U && io.chickenWriteCount == 3);

    // 9. Disable cleanly clears OUTPUT_ENABLE_B | ELD_VALID_B while preserving CP_READY_B.
    assert(Display13Audio::disable(io, 1, prog));
    assert(prog.ok && prog.vldAfter == 0x00000040U);

    // 10. Fail-closed on Pipe A (DSI) or powered-down PW2.
    assert(!Display13Audio::enable(io, 0, true, eld.bytes, eld.length, prog));
    io.wells = 0x00000C00U; // PW2 off
    assert(!Display13Audio::enable(io, 1, true, eld.bytes, eld.length, prog));
    return 0;
}
