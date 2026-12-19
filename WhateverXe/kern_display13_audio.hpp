// Intel Display 13 (XE_LPD / ADL-P) external DP/HDMI audio ELD and enable helpers.
#ifndef KERN_DISPLAY13_AUDIO_HPP
#define KERN_DISPLAY13_AUDIO_HPP
#include <stddef.h>
#include <stdint.h>

namespace Display13Audio {

static constexpr uint32_t kRegPwrWellCtlDrv      = 0x45404U;
static constexpr uint32_t kRegAudPinBufCtl       = 0x48414U; // AUDIO_PIN_BUF_CTL (bit 31 = AUD_PIN_BUF_ENABLE)
static constexpr uint32_t kRegAudConfigBase      = 0x65000U; // +0x100 * pipe
static constexpr uint32_t kRegAudEdidDataBase    = 0x65050U; // +0x100 * pipe (_HSW_AUD_EDID_DATA)
static constexpr uint32_t kRegAudDipEldCtrlBase  = 0x650B4U; // +0x100 * pipe (HSW_AUD_DIP_ELD_CTRL)
static constexpr uint32_t kRegAudPinEldCpVld     = 0x650C0U; // HSW_AUD_PIN_ELD_CP_VLD
static constexpr uint32_t kRegAudFreqCntrl       = 0x65900U; // AUD_FREQ_CNTRL (BCLK 96 MHz + 2T)
static constexpr uint32_t kRegAudChickenBit      = 0x65F10U; // AUD_CHICKENBIT_REG
static constexpr uint32_t kDefaultAdlpAudFreq    = 0x00008010U; // ADL-P 96 MHz + 2T mode

static constexpr uint32_t kAudPinBufEnable       = 1U << 31; // AUD_PIN_BUF_ENABLE
static constexpr uint32_t kAudCodecWakeSignal    = 1U << 15; // SKL_AUD_CODEC_WAKE_SIGNAL

static constexpr uint32_t kAudConfigNValueIndex  = 1U << 29; // 1 = DP, 0 = HDMI
static constexpr uint32_t kAudConfigNProgEnable  = 1U << 28; // 0 = HW automatic N/CTS
static constexpr uint32_t kEldAccessAddrMask     = 0x000003E0U; // bits [9:5] (IBX_ELD_ADDRESS_MASK)
static constexpr uint32_t kMaxEldBytes           = 84U;      // 21 dwords

// Intel TGL/ADL-P iDisp codec (0x8086:0x281c) DDI -> Pin Widget NID mapping
// matching Linux sound/pci/hda/patch_hdmi.c patch_i915_tgl_hdmi map[].
// Encodes AppleHDAController's "audio-codec-info" property:
//   bits [23:16] = Pin Widget NID, bits [15:8] = AFG NID (1), bits [7:0] = HDA Codec Address (2).
inline uint32_t codecInfoForADLP(unsigned ddi, uint8_t codecAddress = 2, uint8_t afgNid = 1) {
    static constexpr uint8_t kDdiToPinNid[7] = {0x04, 0x06, 0x08, 0x0a, 0x0b, 0x0c, 0x0d};
    if (ddi >= 7) return 0;
    return (static_cast<uint32_t>(kDdiToPinNid[ddi]) << 16) |
           (static_cast<uint32_t>(afgNid) << 8) |
           static_cast<uint32_t>(codecAddress);
}

inline bool edidChecksumValid(const uint8_t *block) {
    if (!block) return false;
    uint8_t sum = 0;
    for (unsigned i = 0; i < 128; ++i) sum = static_cast<uint8_t>(sum + block[i]);
    return sum == 0;
}

inline bool isBaseEDID(const uint8_t *block) {
    static constexpr uint8_t kMagic[8] = {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    if (!block) return false;
    for (unsigned i = 0; i < 8; ++i) {
        if (block[i] != kMagic[i]) return false;
    }
    return edidChecksumValid(block);
}

inline bool isCTAExtension(const uint8_t *block) {
    if (!block) return false;
    return block[0] == 0x02 && block[2] >= 4 && block[2] <= 127 && edidChecksumValid(block);
}

struct ELDBuildResult {
    uint8_t bytes[kMaxEldBytes] {};
    uint32_t length {};
    uint32_t flags {}; // bit0=base, bit1=cta, bit2=realSAD, bit3=realName
};

// Build an HDA 1.0a / CEA-861D Baseline ELD (version 2) from optional real EDID
// base + CTA-861 extension blocks. Always produces a valid, 4-byte-aligned ELD
// within kMaxEldBytes (84 bytes).
inline void buildELD(const uint8_t *baseEDID, const uint8_t *ctaEDID,
                     bool isDP, uint64_t portID, ELDBuildResult &out) {
    out = {};

    uint8_t mfg0 = 0x22, mfg1 = 0xF0; // fallback generic ID if base EDID absent
    uint8_t prod0 = 0x01, prod1 = 0x00;
    char nameBuf[16] {};
    uint32_t mnl = 0;

    if (isBaseEDID(baseEDID)) {
        out.flags |= 1U;
        mfg0 = baseEDID[8];
        mfg1 = baseEDID[9];
        prod0 = baseEDID[10];
        prod1 = baseEDID[11];
        for (unsigned d = 0; d < 4; ++d) {
            const uint8_t *desc = baseEDID + 54 + d * 18;
            if (desc[0] == 0 && desc[1] == 0 && desc[2] == 0 && desc[3] == 0xFC && desc[4] == 0) {
                unsigned len = 13;
                while (len > 0 && (desc[5 + len - 1] == 0x0A || desc[5 + len - 1] == 0x0D ||
                                   desc[5 + len - 1] == ' ' || desc[5 + len - 1] == 0x00)) {
                    --len;
                }
                if (len > 0) {
                    for (unsigned i = 0; i < len; ++i) {
                        const uint8_t ch = desc[5 + i];
                        nameBuf[i] = (ch >= 0x20 && ch <= 0x7E) ? static_cast<char>(ch) : ' ';
                    }
                    mnl = len;
                    out.flags |= 8U;
                    break;
                }
            }
        }
    }
    if (mnl == 0) {
        const char *fallback = isDP ? "DisplayPort" : "HDMI Audio";
        while (fallback[mnl] && mnl < 16) {
            nameBuf[mnl] = fallback[mnl];
            ++mnl;
        }
    }

    uint8_t ceaVer = 3; // CEA-861-D / Rev 3
    uint8_t speakerAlloc = 0x01; // FL/FR stereo default
    uint8_t sads[45] {}; // max 15 * 3 bytes
    uint32_t sadCount = 0;
    const uint32_t maxSads = (kMaxEldBytes - 20U - mnl) / 3U;

    if (isCTAExtension(ctaEDID)) {
        out.flags |= 2U;
        if (ctaEDID[1] >= 1 && ctaEDID[1] <= 7) ceaVer = ctaEDID[1];
        const unsigned dtdStart = ctaEDID[2];
        unsigned pos = 4;
        while (pos < dtdStart) {
            const uint8_t hdr = ctaEDID[pos];
            const unsigned tag = (hdr >> 5) & 0x07U;
            const unsigned len = hdr & 0x1FU;
            if (pos + 1 + len > dtdStart) break;
            const uint8_t *payload = ctaEDID + pos + 1;
            if (tag == 1 && len >= 3) {
                // CTA-861 Audio Data Block: sequence of 3-byte Short Audio Descriptors.
                for (unsigned off = 0; off + 3 <= len && sadCount < 15 && sadCount < maxSads; off += 3) {
                    sads[sadCount * 3 + 0] = payload[off + 0];
                    sads[sadCount * 3 + 1] = payload[off + 1];
                    sads[sadCount * 3 + 2] = payload[off + 2];
                    ++sadCount;
                }
                if (sadCount > 0) out.flags |= 4U;
            } else if (tag == 4 && len >= 1) {
                // CTA-861 Speaker Allocation Data Block.
                speakerAlloc = static_cast<uint8_t>(payload[0] & 0x7FU);
                if (speakerAlloc == 0) speakerAlloc = 0x01;
            }
            pos += 1 + len;
        }
    }

    if (sadCount == 0 && maxSads >= 1) {
        // Standard 2ch LPCM, 32/44.1/48 kHz, 16/20/24-bit fallback SAD.
        sads[0] = 0x09; // format=1 (LPCM), channels=2 (1+1)
        sads[1] = 0x07; // 32 kHz | 44.1 kHz | 48 kHz
        sads[2] = 0x07; // 16-bit | 20-bit | 24-bit
        sadCount = 1;
    }

    const uint32_t rawBytes = 20U + mnl + sadCount * 3U;
    const uint32_t alignedBytes = (rawBytes + 3U) & ~3U;
    const uint32_t totalBytes = alignedBytes <= kMaxEldBytes ? alignedBytes : kMaxEldBytes;

    out.bytes[0] = static_cast<uint8_t>(2U << 3); // ELD_Ver = 2 (CEA-861D or below)
    out.bytes[1] = 0;
    out.bytes[2] = static_cast<uint8_t>((totalBytes - 4U) / 4U); // Baseline_ELD_Len in dwords
    out.bytes[3] = 0;
    out.bytes[4] = static_cast<uint8_t>(((ceaVer & 0x07U) << 5) | (mnl & 0x1FU));
    out.bytes[5] = static_cast<uint8_t>(((sadCount & 0x0FU) << 4) | ((isDP ? 1U : 0U) << 2));
    out.bytes[6] = 0; // Aud_Synch_Delay
    out.bytes[7] = speakerAlloc;
    for (unsigned i = 0; i < 8; ++i) {
        out.bytes[8 + i] = static_cast<uint8_t>((portID >> (8U * i)) & 0xFFU);
    }
    out.bytes[16] = mfg0;
    out.bytes[17] = mfg1;
    out.bytes[18] = prod0;
    out.bytes[19] = prod1;
    for (unsigned i = 0; i < mnl; ++i) {
        out.bytes[20 + i] = static_cast<uint8_t>(nameBuf[i]);
    }
    for (unsigned i = 0; i < sadCount * 3U && 20U + mnl + i < totalBytes; ++i) {
        out.bytes[20 + mnl + i] = sads[i];
    }
    out.length = totalBytes;
}

struct ProgramResult {
    bool ok {};
    uint32_t vldBefore {};
    uint32_t vldAfter {};
    uint32_t dipCtrlBefore {};
    uint32_t dipCtrlAfter {};
    uint32_t audCfgBefore {};
    uint32_t audCfgAfter {};
    uint32_t audFreqBefore {};
    uint32_t audFreqAfter {};
    uint32_t pinBufBefore {};
    uint32_t pinBufAfter {};
    uint32_t wakeBefore {};
    uint32_t wakeAfter {};
    uint32_t dwordsWritten {};
};

// Keep AUDIO_PIN_BUF_CTL (0x48414) bit 31 (AUD_PIN_BUF_ENABLE) asserted so the
// Display 13 iDisp codec (0x8086:0x281c) stays electrically attached to SDI2 on
// unplugged cold boots and across Type-C unplug/replug cycles.
template<class IO>
inline bool ensureAudPinBuf(IO &io, uint32_t &before, uint32_t &after, bool &enabled) {
    before = 0;
    after = 0;
    enabled = false;
    const uint32_t wells = io.read(kRegPwrWellCtlDrv);
    if (wells == UINT32_MAX || (wells & 0x000FU) != 0x000FU) return false;
    before = io.read(kRegAudPinBufCtl);
    if (before == UINT32_MAX) return false;
    if (!(before & kAudPinBufEnable)) {
        io.write(kRegAudPinBufCtl, before | kAudPinBufEnable);
        after = io.read(kRegAudPinBufCtl);
        io.delayUs(100);
        enabled = (after != UINT32_MAX) && ((after & kAudPinBufEnable) != 0);
    } else {
        after = before;
    }
    return after != UINT32_MAX && ((after & kAudPinBufEnable) != 0);
}

// Exact Linux i915 intel_audio_codec_wake_override sequence on AUD_CHICKENBIT_REG
// (0x65F10 bit 15 = SKL_AUD_CODEC_WAKE_SIGNAL): clear -> 1 ms -> set -> 1 ms -> clear
// while preserving all other chicken bits.
template<class IO>
inline bool pulseCodecWake(IO &io, uint32_t &before, uint32_t &after) {
    before = 0;
    after = 0;
    const uint32_t wells = io.read(kRegPwrWellCtlDrv);
    if (wells == UINT32_MAX || (wells & 0x000FU) != 0x000FU) return false;
    before = io.read(kRegAudChickenBit);
    if (before == UINT32_MAX) return false;
    const uint32_t cleared = before & ~kAudCodecWakeSignal;
    io.write(kRegAudChickenBit, cleared);
    (void)io.read(kRegAudChickenBit);
    io.delayUs(1000);
    io.write(kRegAudChickenBit, cleared | kAudCodecWakeSignal);
    (void)io.read(kRegAudChickenBit);
    io.delayUs(1000);
    io.write(kRegAudChickenBit, cleared);
    after = io.read(kRegAudChickenBit);
    io.delayUs(1000);
    return after != UINT32_MAX && !(after & kAudCodecWakeSignal);
}

// Restore AUD_FREQ_CNTRL (0x65900, 96 MHz + 2T) after PW2 power-off/on cycles
// (e.g. unplugged cold boot or Type-C port switch) so iDisp BCLK stays locked
// to HDEF Multi-Link #1 SCF=4 (96 MHz).
template<class IO>
inline bool ensureAudFreq(IO &io, uint32_t targetFreq, uint32_t &before, uint32_t &after, bool &restored) {
    before = 0;
    after = 0;
    restored = false;
    const uint32_t wells = io.read(kRegPwrWellCtlDrv);
    if (wells == UINT32_MAX || (wells & 0x000FU) != 0x000FU) return false;
    const uint32_t want = targetFreq ? targetFreq : kDefaultAdlpAudFreq;
    before = io.read(kRegAudFreqCntrl);
    if (before == UINT32_MAX) return false;
    if (before != want) {
        io.write(kRegAudFreqCntrl, want);
        after = io.read(kRegAudFreqCntrl);
        io.delayUs(100);
        restored = (after == want);
    } else {
        after = before;
    }
    return after == want;
}

// Exact Linux i915 hsw_audio_codec_enable sequence for Display 13 external pipes (B/C).
// Never touches Pipe A (pipe == 0) and fails closed if PW2 or the pipe power well is off.
template<class IO>
inline bool enable(IO &io, unsigned pipe, bool isDP,
                   const uint8_t *eld, uint32_t eldBytes, ProgramResult &res,
                   uint32_t targetAudFreq = kDefaultAdlpAudFreq,
                   bool pulseWake = false) {
    res = {};
    if (pipe < 1 || pipe >= 3 || !eld || eldBytes < 20 || eldBytes > kMaxEldBytes) return false;

    const uint32_t wells = io.read(kRegPwrWellCtlDrv);
    const uint32_t pipeWellBit = 1U << (10U + 2U * pipe);
    if (wells == UINT32_MAX || (wells & 0x000FU) != 0x000FU || !(wells & pipeWellBit)) return false;

    bool freqRestored = false;
    (void)ensureAudFreq(io, targetAudFreq, res.audFreqBefore, res.audFreqAfter, freqRestored);

    bool pinBufEnabled = false;
    (void)ensureAudPinBuf(io, res.pinBufBefore, res.pinBufAfter, pinBufEnabled);
    if (pinBufEnabled || pulseWake) {
        (void)pulseCodecWake(io, res.wakeBefore, res.wakeAfter);
    }

    const uint32_t shift = 4U * pipe;
    const uint32_t outEnBit = 1U << shift;
    const uint32_t eldVldBit = 2U << shift;
    const uint32_t inactiveBit = 8U << shift;

    const uint32_t vldBefore = io.read(kRegAudPinEldCpVld);
    if (vldBefore == UINT32_MAX) return false;
    res.vldBefore = vldBefore;

    // 1. Invalidate ELD for this pipe while updating the ELD buffer.
    if (vldBefore & eldVldBit) {
        io.write(kRegAudPinEldCpVld, vldBefore & ~eldVldBit);
        (void)io.read(kRegAudPinEldCpVld);
    }

    // 2. Reset ELD write pointer (ELD_Access_Address bits [9:5]) to 0.
    const uint32_t dipCtrlReg = kRegAudDipEldCtrlBase + 0x100U * pipe;
    const uint32_t edidDataReg = kRegAudEdidDataBase + 0x100U * pipe;
    const uint32_t dipCtrlBefore = io.read(dipCtrlReg);
    if (dipCtrlBefore == UINT32_MAX) return false;
    res.dipCtrlBefore = dipCtrlBefore;

    uint32_t hwDwords = (dipCtrlBefore >> 10) & 0x1FU;
    if (hwDwords == 0) hwDwords = 21U;
    uint32_t dwords = (eldBytes + 3U) / 4U;
    if (dwords > hwDwords) dwords = hwDwords;

    io.write(dipCtrlReg, dipCtrlBefore & ~kEldAccessAddrMask);
    (void)io.read(dipCtrlReg);

    // 3. Stream ELD dwords (little-endian) into _HSW_AUD_EDID_DATA(pipe).
    for (uint32_t i = 0; i < dwords; ++i) {
        uint32_t word = 0;
        for (uint32_t b = 0; b < 4; ++b) {
            const uint32_t idx = i * 4U + b;
            if (idx < eldBytes) word |= static_cast<uint32_t>(eld[idx]) << (8U * b);
        }
        io.write(edidDataReg, word);
    }
    res.dwordsWritten = dwords;
    res.dipCtrlAfter = io.read(dipCtrlReg);

    // 4. Ensure AUD_CONFIG(pipe) selects DP vs HDMI mode with HW automatic N/CTS.
    const uint32_t audCfgReg = kRegAudConfigBase + 0x100U * pipe;
    const uint32_t audCfgBefore = io.read(audCfgReg);
    if (audCfgBefore == UINT32_MAX) return false;
    res.audCfgBefore = audCfgBefore;
    uint32_t audCfgTarget = audCfgBefore & ~kAudConfigNProgEnable;
    if (isDP) audCfgTarget |= kAudConfigNValueIndex;
    else audCfgTarget &= ~kAudConfigNValueIndex;
    if (audCfgTarget != audCfgBefore) {
        io.write(audCfgReg, audCfgTarget);
    }
    res.audCfgAfter = io.read(audCfgReg);

    // 5. Enable audio output and assert ELD valid (preserving CP_READY and other pipes).
    const uint32_t vldCur = io.read(kRegAudPinEldCpVld);
    if (vldCur == UINT32_MAX) return false;
    const uint32_t vldTarget = (vldCur & ~inactiveBit) | outEnBit | eldVldBit;
    io.write(kRegAudPinEldCpVld, vldTarget);
    res.vldAfter = io.read(kRegAudPinEldCpVld);
    res.ok = res.vldAfter != UINT32_MAX && ((res.vldAfter & (outEnBit | eldVldBit)) == (outEnBit | eldVldBit));
    return res.ok;
}

// Re-assert ELD_VALID and AUDIO_OUTPUT_ENABLE if post-LightUp hwSetMode or HDCP
// cleared ELD_VALID while setting CP_READY (e.g. 0x30 -> 0x50 -> 0x70).
// Returns true if a repair write was performed, false if already valid or unavailable.
template<class IO>
inline bool ensureValid(IO &io, unsigned pipe, bool isDP,
                        const uint8_t *eld, uint32_t eldBytes, ProgramResult &res,
                        uint32_t targetAudFreq = kDefaultAdlpAudFreq) {
    res = {};
    if (pipe < 1 || pipe >= 3 || !eld || eldBytes < 20 || eldBytes > kMaxEldBytes) return false;

    const uint32_t wells = io.read(kRegPwrWellCtlDrv);
    const uint32_t pipeWellBit = 1U << (10U + 2U * pipe);
    if (wells == UINT32_MAX || (wells & 0x000FU) != 0x000FU || !(wells & pipeWellBit)) return false;

    bool freqRestored = false;
    (void)ensureAudFreq(io, targetAudFreq, res.audFreqBefore, res.audFreqAfter, freqRestored);

    bool pinBufEnabled = false;
    (void)ensureAudPinBuf(io, res.pinBufBefore, res.pinBufAfter, pinBufEnabled);
    if (pinBufEnabled) {
        (void)pulseCodecWake(io, res.wakeBefore, res.wakeAfter);
    }

    const uint32_t shift = 4U * pipe;
    const uint32_t outEnBit = 1U << shift;
    const uint32_t eldVldBit = 2U << shift;
    const uint32_t inactiveBit = 8U << shift;

    const uint32_t vldCur = io.read(kRegAudPinEldCpVld);
    if (vldCur == UINT32_MAX) return false;

    const uint32_t dipCtrlReg = kRegAudDipEldCtrlBase + 0x100U * pipe;
    const uint32_t dipCtrlCur = io.read(dipCtrlReg);
    if (dipCtrlCur == UINT32_MAX) return false;

    const uint32_t expectedDwords = (eldBytes + 3U) / 4U;
    const uint32_t curAddr = (dipCtrlCur & kEldAccessAddrMask) >> 5;
    const bool eldInFifo = (curAddr == expectedDwords) && (expectedDwords > 0);
    const bool bitsValid = ((vldCur & (outEnBit | eldVldBit)) == (outEnBit | eldVldBit)) && !(vldCur & inactiveBit);

    if (bitsValid && eldInFifo) {
        if (!freqRestored && !pinBufEnabled) return false;
        res.vldBefore = vldCur;
        res.vldAfter = vldCur;
        res.dipCtrlBefore = dipCtrlCur;
        res.dipCtrlAfter = dipCtrlCur;
        res.ok = true;
        return true;
    }

    if (!eldInFifo) {
        return enable(io, pipe, isDP, eld, eldBytes, res, targetAudFreq);
    }

    res.vldBefore = vldCur;
    res.dipCtrlBefore = dipCtrlCur;
    res.dipCtrlAfter = dipCtrlCur;
    const uint32_t audCfgReg = kRegAudConfigBase + 0x100U * pipe;
    res.audCfgBefore = io.read(audCfgReg);
    res.audCfgAfter = res.audCfgBefore;

    const uint32_t vldTarget = (vldCur & ~inactiveBit) | outEnBit | eldVldBit;
    io.write(kRegAudPinEldCpVld, vldTarget);
    res.vldAfter = io.read(kRegAudPinEldCpVld);
    res.ok = res.vldAfter != UINT32_MAX && ((res.vldAfter & (outEnBit | eldVldBit)) == (outEnBit | eldVldBit));
    return res.ok;
}

// Cleanly clear AUDIO_OUTPUT_ENABLE and AUDIO_ELD_VALID before transcoder teardown.
template<class IO>
inline bool disable(IO &io, unsigned pipe, ProgramResult &res) {
    res = {};
    if (pipe < 1 || pipe >= 3) return false;

    const uint32_t wells = io.read(kRegPwrWellCtlDrv);
    if (wells == UINT32_MAX || (wells & 0x000FU) != 0x000FU) return false;

    const uint32_t shift = 4U * pipe;
    const uint32_t mask = (1U << shift) | (2U << shift);
    const uint32_t vldBefore = io.read(kRegAudPinEldCpVld);
    if (vldBefore == UINT32_MAX) return false;
    res.vldBefore = vldBefore;

    if (vldBefore & mask) {
        io.write(kRegAudPinEldCpVld, vldBefore & ~mask);
    }
    res.vldAfter = io.read(kRegAudPinEldCpVld);
    res.ok = res.vldAfter != UINT32_MAX && ((res.vldAfter & mask) == 0);
    return res.ok;
}

} // namespace Display13Audio

#endif // KERN_DISPLAY13_AUDIO_HPP
