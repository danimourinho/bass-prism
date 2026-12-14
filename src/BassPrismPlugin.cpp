// Bass Prism: three bands in parallel for bass. A clean, levelled low band keeps the bottom end
// big and tight, while the mid and high bands are driven hard into a smooth clipper for body and
// bite. The Feed switch (DI / PRE-DRIVEN) eases the push into the mid and high distortion when the
// input is already distorted. The DSP is original, written for this plugin from standard audio
// techniques (biquad filters, 2x oversampling, a rational soft clipper, FFT convolution for the cabinet)
// and tuned by measurement.
// No code from other projects is used.
#include "DistrhoPlugin.hpp"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>

// Bass Prism DSP engine: three bands in parallel.
//   Low  : clean, with a levelling compressor you can really squash
//   Mid  : high-passed, driven into a soft clipper (2x oversampled), then a gentle high-pass
//   High : high-passed, driven harder into a soft clipper (2x oversampled), then a steep low-pass
// Optional cabinet IR on the mid and high bands (and the low band with Low thru Cab).
// Real-time safe: no allocation, no I/O and no locks in the audio thread. Per sample it only calls pow
// (compressor, when above threshold) and tanh (output ceiling, when above -6 dBFS); everything else is
// plain arithmetic. The cabinet IR file is read and prepared on a background thread.
namespace BassPrism {

// ---- voicing constants (tuned by measurement)
// Build 12 high band, designed from measurements of a reference multiband distortion:
// 12 dB/oct high-pass -> big gain -> smooth clipper -> steep low-pass. The gain swings 32.8 .. 77.5 dB over the knob,
// and the loudness after the clipper falls a little as Drive goes up (measured curve).
static const float kHighPreDb0 = 32.8f, kHighPreDbSpan = 44.7f;
static const float kHighPostA = -12.9f, kHighPostB = 5.8f, kHighPostRefDb = 5.0f;  // post gain in dB = A*d + B*d*d + 5.0 (so Drive 50% keeps the old loudness)
static const float kHighLp4Hz = 4300.0f;
static const float kHighPost = 0.125f;                         // base loudness of the high band after the clipper
// Build 13: the high band's low end gains less than its highs as Drive rises (measured). A 6 dB/oct high-pass whose corner moves
// from ~0 Hz at Drive 0% to 180 Hz at 100% trims the low thump that followed the pick click.
static const float kHighLoCutHz = 180.0f, kHighLoCutPow = 2.5f;
// Build 14: mid and low bands designed from measurements of the reference.
// Mid: two parallel 4th-order high-passes (0.905 x Low/Mid split at -16.4 dB, and 1.27 x Mid/High split), gain 42 .. 94 dB over the knob,
//      smooth clipper, then a 2nd-order high-pass at 418 Hz.
static const float kMidFbRatio = 0.905f, kMidFaRatio = 1.27f, kMidGbLin = 0.1514f;
static const float kMidPreDb0 = 42.2f, kMidPreDbSpan = 51.4f;
static const float kMidPostBase = 0.1420f, kMidPostA = -13.6f, kMidPostB = 6.4f, kMidPostHpHz = 418.0f;
// Low: 2nd-order high-pass 41 Hz, bass bump (+15 dB, 103 Hz, Q 0.58), 2nd-order low-pass at 0.96 x split; compressor with the
//      detector before the low-pass; Low Comp sets ratio 1 .. 5.5, threshold +1 .. -28 dB, makeup up to +12 dB, faster attack and release.
static const float kLowHpHz = 41.0f, kLowBellHz = 103.0f, kLowBellDb = 15.0f, kLowBellQ = 0.58f, kLowLpRatio = 0.96f;
static const float kLowBase = 0.295000f;
static const float kCompThrCalDb = 5.000000f;
// PRE-DRIVEN feed: input to the mid and high distortion is cut by kPreTrim, then raised by kPreMakeup
static const float kPreTrim = 0.25f;      // 12 dB down
static const float kPreMakeup = 1.9f;     // measured: DI and PRE-DRIVEN within about 1 dB on driven test signals

// Cabinet IR. Only the mid and high bands go through the cabinet; the low band stays clean
// (unless Low thru Cab is on). The IR is cut to 2048 samples (about 43 ms at 48 kHz, plenty for a
// speaker cabinet) and its level is set so that 200 Hz .. 5 kHz passes at 0 dB on average, so a new IR
// does not jump in volume. No IR loaded, or Cab off: the cabinet is skipped entirely, so the sound is
// exactly the standard Bass Prism.
static const int kCabPart = 128;                    // partition size: the first 128 taps run directly (no delay)
static const int kCabFft = 2 * kCabPart;            // FFT size for the remaining partitions
static const int kCabBins = kCabPart + 1;
static const int kCabMaxLen = 2048;                 // longest IR used, in samples
static const int kCabParts = kCabMaxLen / kCabPart;
static const float kCabFadeS = 0.010f;              // on/off and IR-change fades

struct Settings {
    float lowComp;    // 0..100 %
    float lowLevel;   // 0..100 %
    float midDrive;   // 0..100 %
    float midLevel;   // 0..100 %
    float highDrive;  // 0..100 %
    float highLevel;  // 0..100 %
    float lowMid;     // Hz
    float midHigh;    // Hz
    float output;     // 0..100 %
    bool  preDriven;  // Feed: false = DI, true = already-distorted input
    bool  bypass;
    bool  muteLow;    // band mute switches (settings screen)
    bool  muteMid;
    bool  muteHigh;
    bool  cabOn;      // cabinet IR on/off
    bool  cabLow;     // Low band through the cabinet too
};

// Build 21: soft ceiling on the summed wet signal. Below 0.5 (-6 dBFS) the signal passes untouched; above it the
// peaks are rounded smoothly towards 0.98, so a hot bass can never hit the hard 0 dBFS wall (digital clipping).
static inline float softCeiling(float x)
{
    const float a = x < 0.0f ? -x : x;
    if (a <= 0.5f) return x;
    const float y = 0.5f + 0.48f * std::tanh((a - 0.5f) * (1.0f / 0.48f));
    return x < 0.0f ? -y : y;
}

struct Coef { float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0; };

struct Biquad {
    float z1 = 0, z2 = 0;
    inline float run(const Coef& c, float x)
    {
        const float y = c.b0 * x + z1;
        z1 = c.b1 * x - c.a1 * y + z2;
        z2 = c.b2 * x - c.a2 * y;
        return y;
    }
    void reset() { z1 = z2 = 0; }
};

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// rational tanh: smooth, flat beyond |x| = 3, no libm call per sample
static inline float softClip(float x)
{
    if (x > 3.0f) return 1.0f;
    if (x < -3.0f) return -1.0f;
    const float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

static inline Coef makeLP(float fc, float q, float sr)
{
    const float w = 6.2831853f * fc / sr;
    const float cw = std::cos(w), alpha = std::sin(w) / (2.0f * q);
    const float a0 = 1.0f + alpha;
    Coef c;
    c.b0 = (1.0f - cw) * 0.5f / a0;
    c.b1 = (1.0f - cw) / a0;
    c.b2 = c.b0;
    c.a1 = -2.0f * cw / a0;
    c.a2 = (1.0f - alpha) / a0;
    return c;
}

// RBJ peaking filter
static inline Coef makePeak(float fc, float gainDb, float q, float sr)
{
    const float A = std::pow(10.0f, gainDb / 40.0f);
    const float w = 6.2831853f * fc / sr;
    const float cw = std::cos(w), alpha = std::sin(w) / (2.0f * q);
    const float a0 = 1.0f + alpha / A;
    Coef c;
    c.b0 = (1.0f + alpha * A) / a0;
    c.b1 = -2.0f * cw / a0;
    c.b2 = (1.0f - alpha * A) / a0;
    c.a1 = c.b1;
    c.a2 = (1.0f - alpha / A) / a0;
    return c;
}

static inline Coef makeHP(float fc, float q, float sr)
{
    const float w = 6.2831853f * fc / sr;
    const float cw = std::cos(w), alpha = std::sin(w) / (2.0f * q);
    const float a0 = 1.0f + alpha;
    Coef c;
    c.b0 = (1.0f + cw) * 0.5f / a0;
    c.b1 = -(1.0f + cw) / a0;
    c.b2 = c.b0;
    c.a1 = -2.0f * cw / a0;
    c.a2 = (1.0f - alpha) / a0;
    return c;
}

// 6th-order Butterworth low-pass (three biquads) for the 2x oversampling
struct Butter6 {
    Biquad s1, s2, s3;
    inline float run(const Coef* c, float x) { return s3.run(c[2], s2.run(c[1], s1.run(c[0], x))); }
    void reset() { s1.reset(); s2.reset(); s3.reset(); }
};

// 2x oversampler around one nonlinear stage (zero-stuff, filter, process, filter, drop one)
struct OS2 {
    Butter6 up, down;
    void reset() { up.reset(); down.reset(); }
};

// ---- cabinet IR (zero-delay partitioned convolution: the first 128 taps directly, the rest by FFT)

// small radix-2 FFT of kCabFft points, twiddles computed once
struct CabFft {
    float cs[kCabFft / 2], sn[kCabFft / 2];
    int rev[kCabFft];
    CabFft()
    {
        for (int i = 0; i < kCabFft / 2; ++i) {
            cs[i] = (float)std::cos(6.283185307179586 * i / kCabFft);
            sn[i] = (float)std::sin(6.283185307179586 * i / kCabFft);
        }
        int bits = 0;
        while ((1 << bits) < kCabFft) ++bits;
        for (int i = 0; i < kCabFft; ++i) {
            int r = 0;
            for (int b = 0; b < bits; ++b) if (i & (1 << b)) r |= 1 << (bits - 1 - b);
            rev[i] = r;
        }
    }
    // in place; inverse = true uses the conjugate twiddles (no 1/N scaling)
    void run(float* re, float* im, bool inverse) const
    {
        for (int i = 0; i < kCabFft; ++i) {
            const int j = rev[i];
            if (j > i) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
        }
        for (int len = 2; len <= kCabFft; len <<= 1) {
            const int half = len >> 1, step = kCabFft / len;
            for (int i = 0; i < kCabFft; i += len) {
                for (int k = 0; k < half; ++k) {
                    const float wr = cs[k * step], wi = inverse ? sn[k * step] : -sn[k * step];
                    const int a = i + k, b = a + half;
                    const float tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
                    re[b] = re[a] - tr; im[b] = im[a] - ti;
                    re[a] += tr; im[a] += ti;
                }
            }
        }
    }
};

// a prepared IR: built on a background thread, only read by the audio thread
struct CabIR {
    int headLen = 0;                 // taps in the direct part (0 = no IR)
    int parts = 0;                   // FFT partitions after the direct part
    float head[kCabPart];
    float re[kCabParts][kCabBins], im[kCabParts][kCabBins];
};

// the running convolution (audio thread only)
struct CabConv {
    float hist[2 * kCabPart];        // last 128 inputs, stored twice so a window is always contiguous
    int hpos = 0;
    float seg[kCabFft];              // previous block + current block
    float xre[kCabParts][kCabBins], xim[kCabParts][kCabBins];   // spectra of past input blocks
    int newest = 0;
    float tail[kCabPart];            // FFT part of the output for the current block
    float wre[kCabFft], wim[kCabFft];
    int pos = 0;

    void reset()
    {
        std::memset(hist, 0, sizeof(hist)); std::memset(seg, 0, sizeof(seg));
        std::memset(xre, 0, sizeof(xre)); std::memset(xim, 0, sizeof(xim));
        std::memset(tail, 0, sizeof(tail));
        hpos = 0; newest = 0; pos = 0;
    }

    inline float run(const CabIR& ir, const CabFft& fft, float x)
    {
        hist[hpos] = x; hist[hpos + kCabPart] = x;
        const float* w = hist + hpos + kCabPart;     // w[0] = newest, w[-j] = j samples ago
        float y = 0.0f;
        for (int j = 0; j < ir.headLen; ++j) y += ir.head[j] * w[-j];
        hpos = hpos + 1 == kCabPart ? 0 : hpos + 1;
        y += tail[pos];
        seg[kCabPart + pos] = x;
        if (++pos == kCabPart) { pos = 0; block(ir, fft); }
        return y;
    }

private:
    void block(const CabIR& ir, const CabFft& fft)
    {
        if (ir.parts == 0) { std::memmove(seg, seg + kCabPart, kCabPart * sizeof(float)); return; }
        // spectrum of the last two blocks
        for (int i = 0; i < kCabFft; ++i) { wre[i] = seg[i]; wim[i] = 0.0f; }
        fft.run(wre, wim, false);
        newest = newest + 1 == kCabParts ? 0 : newest + 1;
        for (int k = 0; k < kCabBins; ++k) { xre[newest][k] = wre[k]; xim[newest][k] = wim[k]; }
        std::memmove(seg, seg + kCabPart, kCabPart * sizeof(float));
        // next block's output from partitions 1.. : partition p meets the input block p-1 blocks back
        for (int k = 0; k < kCabBins; ++k) { wre[k] = 0.0f; wim[k] = 0.0f; }
        int slot = newest;
        for (int p = 0; p < ir.parts; ++p) {
            const float* ar = xre[slot]; const float* ai = xim[slot];
            const float* br = ir.re[p]; const float* bi = ir.im[p];
            for (int k = 0; k < kCabBins; ++k) {
                wre[k] += ar[k] * br[k] - ai[k] * bi[k];
                wim[k] += ar[k] * bi[k] + ai[k] * br[k];
            }
            slot = slot == 0 ? kCabParts - 1 : slot - 1;
        }
        for (int k = 1; k < kCabPart; ++k) { wre[kCabFft - k] = wre[k]; wim[kCabFft - k] = -wim[k]; }
        fft.run(wre, wim, true);
        for (int i = 0; i < kCabPart; ++i) tail[i] = wre[kCabPart + i] * (1.0f / kCabFft);
    }
};

// Turns raw IR samples (already at the plugin's sample rate) into a CabIR. Not real-time: background thread.
static void prepareCabIR(CabIR& ir, const CabFft& fft, const float* h, int len, float sr)
{
    if (len > kCabMaxLen) len = kCabMaxLen;
    if (len <= 0) { ir.headLen = 0; ir.parts = 0; return; }
    // level: average power gain over 200 Hz .. 5 kHz (48 points, evenly spaced on a log scale) set to 0 dB
    double acc = 0.0;
    const int nf = 48;
    for (int f = 0; f < nf; ++f) {
        const double hz = 200.0 * std::pow(25.0, (double)f / (nf - 1));
        const double w = 6.283185307179586 * hz / sr;
        double r = 0.0, i = 0.0;
        for (int n = 0; n < len; ++n) { r += h[n] * std::cos(w * n); i -= h[n] * std::sin(w * n); }
        acc += r * r + i * i;
    }
    const double pw = acc / nf;
    if (!(pw > 1e-12)) { ir.headLen = 0; ir.parts = 0; return; }   // silent or broken file: no cab
    const float g = (float)(1.0 / std::sqrt(pw));
    ir.headLen = len < kCabPart ? len : kCabPart;
    for (int j = 0; j < kCabPart; ++j) ir.head[j] = j < ir.headLen ? h[j] * g : 0.0f;
    ir.parts = (len - 1) / kCabPart;   // partitions after the first
    float re[kCabFft], im[kCabFft];
    for (int p = 0; p < ir.parts; ++p) {
        for (int i = 0; i < kCabFft; ++i) {
            const int n = (p + 1) * kCabPart + i;
            re[i] = (i < kCabPart && n < len) ? h[n] * g : 0.0f;
            im[i] = 0.0f;
        }
        fft.run(re, im, false);
        for (int k = 0; k < kCabBins; ++k) { ir.re[p][k] = re[k]; ir.im[p][k] = im[k]; }
    }
}

// Reads a WAV file (PCM 8/16/24/32-bit or 32/64-bit float, any channel count: the first channel is used),
// resamples it to sr and cuts it to kCabMaxLen samples. Returns the number of samples, 0 if it cannot be read.
static int readCabWav(const char* path, float sr, float* out)
{
    FILE* f = std::fopen(path, "rb");
    if (f == nullptr) return 0;
    unsigned char hdr[12];
    int result = 0;
    uint16_t fmtTag = 0, channels = 0, bits = 0;
    uint32_t fileSr = 0;
    bool haveFmt = false;
    if (std::fread(hdr, 1, 12, f) == 12 && std::memcmp(hdr, "RIFF", 4) == 0 && std::memcmp(hdr + 8, "WAVE", 4) == 0) {
        unsigned char ch[8];
        while (std::fread(ch, 1, 8, f) == 8) {
            const uint32_t size = ch[4] | (ch[5] << 8) | (ch[6] << 16) | ((uint32_t)ch[7] << 24);
            const long next = std::ftell(f) + (long)size + (long)(size & 1);
            if (std::memcmp(ch, "fmt ", 4) == 0 && size >= 16) {
                unsigned char fm[40] = {};
                if (std::fread(fm, 1, size < 40 ? size : 40, f) < 16) break;
                fmtTag = fm[0] | (fm[1] << 8);
                channels = fm[2] | (fm[3] << 8);
                fileSr = fm[4] | (fm[5] << 8) | (fm[6] << 16) | ((uint32_t)fm[7] << 24);
                bits = fm[14] | (fm[15] << 8);
                if (fmtTag == 0xFFFE && size >= 26) fmtTag = fm[24] | (fm[25] << 8);   // WAVE_FORMAT_EXTENSIBLE
                haveFmt = true;
            } else if (std::memcmp(ch, "data", 4) == 0 && haveFmt) {
                const bool isFloat = fmtTag == 3 && (bits == 32 || bits == 64);
                const bool isPcm = fmtTag == 1 && (bits == 8 || bits == 16 || bits == 24 || bits == 32);
                if (!(isFloat || isPcm) || channels == 0 || fileSr < 8000 || fileSr > 384000) break;
                const int bps = bits / 8, frameBytes = bps * channels;
                const double ratio = (double)fileSr / sr;
                const int want = (int)std::ceil(kCabMaxLen * ratio) + 32;
                int frames = (int)(size / (uint32_t)frameBytes);
                if (frames > want) frames = want;
                float* raw = new float[frames > 0 ? frames : 1];
                unsigned char* buf = new unsigned char[frameBytes];
                int n = 0;
                for (; n < frames; ++n) {
                    if (std::fread(buf, 1, frameBytes, f) != (size_t)frameBytes) break;
                    float v = 0.0f;
                    if (isFloat && bits == 32) { std::memcpy(&v, buf, 4); }
                    else if (isFloat) { double d; std::memcpy(&d, buf, 8); v = (float)d; }
                    else if (bits == 8) v = (buf[0] - 128) * (1.0f / 128.0f);
                    else if (bits == 16) v = (int16_t)(buf[0] | (buf[1] << 8)) * (1.0f / 32768.0f);
                    else if (bits == 24) v = (int32_t)(((uint32_t)buf[0] << 8) | ((uint32_t)buf[1] << 16) | ((uint32_t)buf[2] << 24)) * (1.0f / 2147483648.0f);
                    else v = (int32_t)(buf[0] | (buf[1] << 8) | (buf[2] << 16) | ((uint32_t)buf[3] << 24)) * (1.0f / 2147483648.0f);
                    raw[n] = std::isfinite(v) ? v : 0.0f;
                }
                if (fileSr == (uint32_t)(sr + 0.5f)) {
                    result = n < kCabMaxLen ? n : kCabMaxLen;
                    for (int i = 0; i < result; ++i) out[i] = raw[i];
                } else if (n > 0) {
                    // windowed-sinc resampling (16 zero crossings each side, cut off below both Nyquists)
                    const double cut = ratio > 1.0 ? 1.0 / ratio : 1.0;
                    const int half = (int)std::ceil(16.0 / cut);
                    result = (int)std::floor(n / ratio);
                    if (result > kCabMaxLen) result = kCabMaxLen;
                    for (int i = 0; i < result; ++i) {
                        const double t = i * ratio;
                        const int c = (int)std::floor(t);
                        double acc = 0.0;
                        for (int k = c - half + 1; k <= c + half; ++k) {
                            if (k < 0 || k >= n) continue;
                            const double d = t - k, x = d * cut;
                            const double sinc = std::fabs(x) < 1e-9 ? 1.0 : std::sin(3.141592653589793 * x) / (3.141592653589793 * x);
                            const double win = 0.5 + 0.5 * std::cos(3.141592653589793 * d / half);
                            acc += raw[k] * sinc * win * cut;
                        }
                        out[i] = (float)acc;
                    }
                }
                delete[] buf;
                delete[] raw;
                break;
            }
            if (std::fseek(f, next, SEEK_SET) != 0) break;
        }
    }
    std::fclose(f);
    // a gentle 64-sample fade at the end of an IR that was cut short, so it does not end with a step
    if (result >= kCabMaxLen)
        for (int i = 0; i < 64; ++i) out[result - 64 + i] *= 0.5f + 0.5f * (float)std::cos(3.141592653589793 * (i + 1) / 65.0);
    return result;
}

class Engine {
public:
    void activate(float sampleRate)
    {
        fSr = sampleRate;
        fSmooth = 1.0f - std::exp(-1.0f / (0.010f * fSr));   // 10 ms
        static const float q6[3] = { 0.5176381f, 0.7071068f, 1.9318517f };
        for (int i = 0; i < 3; ++i)
            fOsCoef[i] = makeLP(0.40f * fSr, q6[i], 2.0f * fSr);
        {
            static const float q4[2] = { 0.5411961f, 1.3065630f };   // 4th-order Butterworth
            for (int i = 0; i < 2; ++i) fCHLp[i] = makeLP(clampf(kHighLp4Hz, 1000.0f, 0.45f * fSr), q4[i], 2.0f * fSr);
        }
        fCMidPost = makeHP(clampf(kMidPostHpHz, 50.0f, 0.45f * fSr), 0.7071068f, fSr);
        fCLowHp = makeHP(kLowHpHz, 0.7071068f, fSr);
        fCLowBell = makePeak(kLowBellHz, kLowBellDb, kLowBellQ, fSr);
        fCabStep = 1.0f / (kCabFadeS * fSr);
        resetState();
        fFirst = true;
    }

    void process(const Settings& s, const float* in, float* out, uint32_t frames)
    {
        // Cabinet. A new IR is swapped in while the cab part is silent (a quick fade down and up),
        // so there is no click. When the cab is off and fully faded out it is skipped entirely.
        {
            const int pend = fCabPending.load(std::memory_order_acquire);
            if (pend >= 0 && (fCabMix == 0.0f || fCabSwapG == 0.0f)) {
                const int got = fCabPending.exchange(-1, std::memory_order_acq_rel);
                if (got >= 0) { fCabActive = got; fCabInUse.store(got, std::memory_order_release); fCabConv.reset(); }
            }
        }
        const CabIR& cabIr = fCabSlots[fCabActive];
        fCabMixT = (s.cabOn && cabIr.headLen > 0) ? 1.0f : 0.0f;
        fCabSwapT = (fCabPending.load(std::memory_order_acquire) >= 0 && fCabMix > 0.0f) ? 0.0f : 1.0f;
        fCabLowT = s.cabLow ? 1.0f : 0.0f;
        const bool cabRun = fCabMixT > 0.0f || fCabMix > 0.0f || fCabSwapG < 1.0f;
        if (!cabRun) { fCabLow = fCabLowT; fCabWasRunning = false; }
        else if (!fCabWasRunning) { fCabConv.reset(); fCabWasRunning = true; }

        // The cab-free path is its own copy of the loop with the original's exact shape, so the compiler
        // builds it just like the original Bass Prism: with no IR (or Cab off) the output is the same to
        // the last bit. (Even an unused extra argument can change how the compiler orders the sums.)
        if (cabRun) runBands<true>(s, in, out, frames);
        else        runBands<false>(s, in, out, frames);
    }

    template <bool kCab>
    void runBands(const Settings& s, const float* in, float* out, uint32_t frames)
    {
        const float f1T = clampf(s.lowMid, 40.0f, 0.2f * fSr);
        const float f2T = clampf(s.midHigh, 100.0f, 0.4f * fSr);
        const float compT = clampf(s.lowComp * 0.01f, 0.0f, 1.0f);
        const float lowT = s.muteLow ? 0.0f : clampf(s.lowLevel, 0.0f, 3000.0f) * 0.0125f;
        const float midT = s.muteMid ? 0.0f : clampf(s.midLevel, 0.0f, 3000.0f) * 0.0125f;
        const float highT = s.muteHigh ? 0.0f : clampf(s.highLevel, 0.0f, 3000.0f) * 0.0125f;
        const float mdT = clampf(s.midDrive * 0.01f, 0.0f, 1.0f);
        const float hdT = clampf(s.highDrive * 0.01f, 0.0f, 1.0f);
        const float outT = clampf(s.output, 0.0f, 100.0f) * 0.0142857f;
        const float bypT = s.bypass ? 1.0f : 0.0f;
        const float feedT = s.preDriven ? 1.0f : 0.0f;

        // block-rate targets for the things that need exp(): drive gains, compressor threshold, makeup
        const float loCutT = kHighLoCutHz * (1.0f - std::pow(1.0f - hdT, kHighLoCutPow));
        if (fFirst) fLoCut = loCutT; else fLoCut += (1.0f - std::exp(-(float)frames / (0.050f * fSr))) * (loCutT - fLoCut);
        {
            const float fc = fLoCut < 5.0f ? 5.0f : fLoCut;
            const float w = std::tan(3.14159265f * fc / fSr), b0 = 1.0f / (1.0f + w);
            fCLoCut.b0 = b0; fCLoCut.b1 = -b0; fCLoCut.b2 = 0.0f; fCLoCut.a1 = (w - 1.0f) / (1.0f + w); fCLoCut.a2 = 0.0f;
        }
        const float preMT = std::exp(0.11512925f * (kMidPreDb0 + kMidPreDbSpan * mdT));
        const float preHT = std::exp(0.11512925f * (kHighPreDb0 + kHighPreDbSpan * hdT));
        const float postMT = kMidPostBase * std::exp(0.11512925f * (kMidPostA * mdT + kMidPostB * mdT * mdT)), postHT = kHighPost * std::exp(0.11512925f * (kHighPostA * hdT + kHighPostB * hdT * hdT + kHighPostRefDb));
        // Low Comp (measured): ratio 1 .. 5.5, threshold +1 .. -28 dB, makeup +12 dB, attack 35 .. 15 ms, release 680 .. 180 ms
        const float ratioT = 1.0f + 4.5f * compT;
        const float invRm1T = 1.0f / ratioT - 1.0f;
        const float thrT = std::exp(0.11512925f * (1.0f - 29.0f * compT + kCompThrCalDb));
        const float mk = std::exp(0.11512925f * (12.0f * compT));
        fAtk = 1.0f - std::exp(-1.0f / ((0.035f - 0.020f * compT) * fSr));
        fRel = 1.0f - std::exp(-1.0f / ((0.680f - 0.500f * compT) * fSr));

        if (fFirst) {
            fFirst = false;
            fF1 = f1T; fF2 = f2T;
            fLow = lowT; fMid = midT; fHigh = highT; fOut = outT; fByp = bypT; fFeed = feedT;
            fPreM = preMT; fPreH = preHT;
            fPostM = postMT; fPostH = postHT; fRatio = invRm1T; fThr = thrT; fMk = mk;
            updateCrossovers();
        } else {
            const float k = 1.0f - std::exp(-(float)frames / (0.050f * fSr));
            fF1 += k * (f1T - fF1);
            fF2 += k * (f2T - fF2);
            if (std::fabs(fF1 - fCoefF1) > 0.002f * fCoefF1 || std::fabs(fF2 - fCoefF2) > 0.002f * fCoefF2)
                updateCrossovers();
        }

        for (uint32_t i = 0; i < frames; ++i) {
            fLow += fSmooth * (lowT - fLow);
            fMid += fSmooth * (midT - fMid);
            fHigh += fSmooth * (highT - fHigh);
            fOut += fSmooth * (outT - fOut);
            fByp += fSmooth * (bypT - fByp);
            fFeed += fSmooth * (feedT - fFeed);
            fPreM += fSmooth * (preMT - fPreM);   fPreH += fSmooth * (preHT - fPreH);
            fPostM += fSmooth * (postMT - fPostM); fPostH += fSmooth * (postHT - fPostH);
            fRatio += fSmooth * (invRm1T - fRatio); fThr += fSmooth * (thrT - fThr); fMk += fSmooth * (mk - fMk);
            // Feed = PRE-DRIVEN: less signal into the mid and high drive, made up afterwards
            const float trim = 1.0f + (kPreTrim - 1.0f) * fFeed;
            const float makeup = 1.0f + (kPreMakeup - 1.0f) * fFeed;

            const float x = in[i] + 1e-18f;   // denormal guard

            // --- low band (build 14): 2nd-order high-pass, bass bump, compressor (detector before the low-pass), 2nd-order low-pass ---
            const float lb = fLowBell.run(fCLowBell, fLowHp.run(fCLowHp, x));
            const float a = std::fabs(lb);
            fEnv += (a > fEnv ? fAtk : fRel) * (a - fEnv);
            float gain = 1.0f;
            if (fEnv > fThr) gain = std::pow(fEnv / fThr, fRatio);    // fRatio holds 1/ratio - 1
            const float lowOut = fLowLp.run(fCLowLp, lb) * (gain * fMk * kLowBase);

            // --- mid band (build 14): two parallel 4th-order high-passes, huge gain, smooth clipper (oversampled), 2nd-order high-pass ---
            float mid;
            {
                const float mA = fMidHpA[1].run(fCMidA[1], fMidHpA[0].run(fCMidA[0], x));
                const float mB = fMidHpB[1].run(fCMidB[1], fMidHpB[0].run(fCMidB[0], x));
                const float m = mA + kMidGbLin * mB;
                const float u0 = fMidOS.up.run(fOsCoef, 2.0f * m);
                const float u1 = fMidOS.up.run(fOsCoef, 0.0f);
                const float n0 = softClip(u0 * trim * fPreM);
                const float n1 = softClip(u1 * trim * fPreM);
                mid = fMidOS.down.run(fOsCoef, n0);
                fMidOS.down.run(fOsCoef, n1);
                mid = fMidPost.run(fCMidPost, mid * fPostM * makeup);
            }

            // --- high band (build 12): 12 dB/oct high-pass, huge gain, smooth clipper (oversampled), steep low-pass ---
            float high;
            {
                const float h = fHighLoCut.run(fCLoCut, fHighHP2.run(fCHPh, x));
                const float u0 = fHighOS.up.run(fOsCoef, 2.0f * h);
                const float u1 = fHighOS.up.run(fOsCoef, 0.0f);
                float n0 = softClip(u0 * trim * fPreH);
                float n1 = softClip(u1 * trim * fPreH);
                n0 = fHLp[1].run(fCHLp[1], fHLp[0].run(fCHLp[0], n0));
                n1 = fHLp[1].run(fCHLp[1], fHLp[0].run(fCHLp[0], n1));
                high = fHighOS.down.run(fOsCoef, n0);
                fHighOS.down.run(fOsCoef, n1);
                high *= fPostH * makeup;
            }

            if (!kCab) {
                // exactly the standard Bass Prism (same code, same order, so the same output to the last bit)
                const float wet = softCeiling((fLow * lowOut + fMid * mid + fHigh * high) * fOut);
                out[i] = fByp * in[i] + (1.0f - fByp) * wet;
            } else {
                fCabMix = rampTo(fCabMix, fCabMixT, fCabStep);
                fCabSwapG = rampTo(fCabSwapG, fCabSwapT, fCabStep);
                fCabLow = rampTo(fCabLow, fCabLowT, fCabStep);
                const float lo = fLow * lowOut;
                const float cabIn = fMid * mid + fHigh * high + fCabLow * lo;
                const float cw = fCabConv.run(fCabSlots[fCabActive], fCabFft, cabIn);
                const float sum = lo * (1.0f - fCabLow) + (cabIn + fCabMix * (cw - cabIn)) * fCabSwapG;
                const float wet = softCeiling(sum * fOut);
                out[i] = fByp * in[i] + (1.0f - fByp) * wet;
            }
        }
    }

    // Hand a new IR to the audio thread (background thread only; len 0 = no cab).
    // Three slots: the one playing, the one waiting to be picked up, and a free one to fill.
    // sr: the sample rate the IR was resampled to (the host may load the file before activate()).
    void postCab(const float* h, int len, float sr)
    {
        fCabPending.exchange(-1, std::memory_order_acq_rel);   // drop a waiting IR the audio thread has not taken yet
        const int inUse = fCabInUse.load(std::memory_order_acquire);
        int slot = 0;
        while (slot == fCabLastPosted || slot == inUse) ++slot;
        prepareCabIR(fCabSlots[slot], fCabFft, h, len, sr);
        fCabLastPosted = slot;
        fCabPending.store(slot, std::memory_order_release);
    }

private:
    static inline float rampTo(float v, float t, float step)
    {
        if (v < t) { v += step; if (v > t) v = t; }
        else if (v > t) { v -= step; if (v < t) v = t; }
        return v;
    }

    void updateCrossovers()
    {
        fCoefF1 = fF1; fCoefF2 = fF2;
        const float q = 0.7071068f;
        fCHPh = makeHP(fF2, q, fSr);   // the high band's own 12 dB/oct high-pass
        {
            static const float q4[2] = { 0.5411961f, 1.3065630f };   // 4th-order Butterworth
            const float fA = clampf(kMidFaRatio * fF2, 150.0f, 0.45f * fSr), fB = clampf(kMidFbRatio * fF1, 40.0f, 0.45f * fSr);
            for (int k = 0; k < 2; ++k) { fCMidA[k] = makeHP(fA, q4[k], fSr); fCMidB[k] = makeHP(fB, q4[k], fSr); }
            fCLowLp = makeLP(clampf(kLowLpRatio * fF1, 30.0f, 0.45f * fSr), q, fSr);
        }
    }

    void resetState()
    {
        fMidOS.reset(); fHighOS.reset();
        fHighHP2.reset(); fHLp[0].reset(); fHLp[1].reset(); fHighLoCut.reset();
        fLowHp.reset(); fLowBell.reset(); fLowLp.reset(); fMidPost.reset();
        for (int k = 0; k < 2; ++k) { fMidHpA[k].reset(); fMidHpB[k].reset(); }
        fEnv = 0.0f;
        fCabConv.reset(); fCabMix = 0.0f; fCabSwapG = 1.0f; fCabWasRunning = false;
    }

    float fSr = 48000.0f, fSmooth = 0.0f, fAtk = 0.0f, fRel = 0.0f;
    bool fFirst = true;

    float fF1 = 150.0f, fF2 = 1200.0f, fCoefF1 = 150.0f, fCoefF2 = 1200.0f;
    float fLow = 0, fMid = 0, fHigh = 0, fOut = 0, fByp = 0, fFeed = 0;
    float fPreM = 1, fPreH = 1, fPostM = 1, fPostH = 1;
    float fRatio = 1, fThr = 0.2f, fMk = 1;

    Coef fCHPh, fCHLp[2], fOsCoef[3];
    Biquad fHighHP2, fHLp[2], fHighLoCut;
    Biquad fLowHp, fLowBell, fLowLp, fMidPost, fMidHpA[2], fMidHpB[2];
    Coef fCLowHp, fCLowBell, fCLowLp, fCMidPost, fCMidA[2], fCMidB[2];
    Coef fCLoCut;
    float fLoCut = 5.0f;
    OS2 fMidOS, fHighOS;
    float fEnv = 0.0f;

    CabFft fCabFft;
    CabIR fCabSlots[3];
    CabConv fCabConv;
    std::atomic<int> fCabPending{-1}, fCabInUse{0};
    int fCabActive = 0, fCabLastPosted = 0;
    float fCabMix = 0.0f, fCabSwapG = 1.0f, fCabLow = 0.0f, fCabStep = 0.002f;
    float fCabMixT = 0.0f, fCabSwapT = 1.0f, fCabLowT = 0.0f;   // this block's targets
    bool fCabWasRunning = false;
};

} // namespace BassPrism


START_NAMESPACE_DISTRHO

class BassPrismPlugin : public Plugin
{
public:
    BassPrismPlugin()
        : Plugin(kParameterCount, 0, 1)   // 1 state: the cabinet IR file
    {
        fParams[kLowComp] = 50.0f;
        fParams[kLowLevel] = -12.0f;
        fParams[kMidDrive] = 50.0f;
        fParams[kMidLevel] = -12.0f;
        fParams[kHighDrive] = 50.0f;
        fParams[kHighLevel] = -12.0f;
        fParams[kLowMidSplit] = 200.0f;
        fParams[kMidHighSplit] = 800.0f;
        fParams[kOutput] = 70.0f;
        fParams[kFeed] = 0.0f;
        fParams[kLowMute] = 0.0f;
        fParams[kMidMute] = 0.0f;
        fParams[kHighMute] = 0.0f;
        fParams[kCabOn] = 1.0f;
        fParams[kCabLow] = 0.0f;
        fParams[kBypass] = 0.0f;
    }

protected:
    const char* getLabel() const override { return "BassPrism"; }
    const char* getDescription() const override { return "Three-band parallel distortion for bass."; }
    const char* getMaker() const override { return DISTRHO_PLUGIN_BRAND; }
    const char* getLicense() const override { return "MIT"; }
    uint32_t getVersion() const override { return d_version(1, 2, 0); } // = lv2:minorVersion 1, microVersion 2 (shown as 1.2)
    int64_t getUniqueId() const override { return d_cconst('B', 'P', 'r', 'm'); }

    void initParameter(uint32_t index, Parameter& p) override
    {
        p.hints = kParameterIsAutomatable;
        switch (index) {
        case kLowComp:
            p.name = "Low Comp"; p.symbol = "lowcomp"; p.unit = "%";
            p.ranges.min = 0.0f; p.ranges.max = 100.0f; p.ranges.def = 50.0f;
            break;
        case kLowLevel:
            p.name = "Low Level"; p.symbol = "lowleveldb"; p.unit = "dB";
            p.ranges.min = -48.0f; p.ranges.max = 0.0f; p.ranges.def = -12.0f;
            break;
        case kMidDrive:
            p.name = "Mid Drive"; p.symbol = "middrive"; p.unit = "%";
            p.ranges.min = 0.0f; p.ranges.max = 100.0f; p.ranges.def = 50.0f;
            break;
        case kMidLevel:
            p.name = "Mid Level"; p.symbol = "midleveldb"; p.unit = "dB";
            p.ranges.min = -48.0f; p.ranges.max = 0.0f; p.ranges.def = -12.0f;
            break;
        case kHighDrive:
            p.name = "High Drive"; p.symbol = "highdrive"; p.unit = "%";
            p.ranges.min = 0.0f; p.ranges.max = 100.0f; p.ranges.def = 50.0f;
            break;
        case kHighLevel:
            p.name = "High Level"; p.symbol = "highleveldb"; p.unit = "dB";
            p.ranges.min = -48.0f; p.ranges.max = 0.0f; p.ranges.def = -12.0f;
            break;
        case kLowMidSplit:
            p.hints |= kParameterIsLogarithmic;
            p.name = "Low/Mid Split"; p.symbol = "lowmid"; p.unit = "Hz";
            p.ranges.min = 70.0f; p.ranges.max = 400.0f; p.ranges.def = 200.0f;
            break;
        case kMidHighSplit:
            p.hints |= kParameterIsLogarithmic;
            p.name = "Mid/High Split"; p.symbol = "midhigh"; p.unit = "Hz";
            p.ranges.min = 100.0f; p.ranges.max = 2000.0f; p.ranges.def = 800.0f;
            break;
        case kOutput:
            p.name = "Output"; p.symbol = "output"; p.unit = "%";
            p.ranges.min = 0.0f; p.ranges.max = 100.0f; p.ranges.def = 70.0f;
            break;
        case kFeed:
            p.hints |= kParameterIsInteger;
            p.name = "Feed"; p.symbol = "feed";
            p.ranges.min = 0.0f; p.ranges.max = 1.0f; p.ranges.def = 0.0f;   // 0 = DI, 1 = PRE-DRIVEN
            break;
        case kLowMute:
            p.hints |= kParameterIsInteger | kParameterIsBoolean;
            p.name = "Low Mute"; p.symbol = "lowmute";
            p.ranges.min = 0.0f; p.ranges.max = 1.0f; p.ranges.def = 0.0f;
            break;
        case kMidMute:
            p.hints |= kParameterIsInteger | kParameterIsBoolean;
            p.name = "Mid Mute"; p.symbol = "midmute";
            p.ranges.min = 0.0f; p.ranges.max = 1.0f; p.ranges.def = 0.0f;
            break;
        case kHighMute:
            p.hints |= kParameterIsInteger | kParameterIsBoolean;
            p.name = "High Mute"; p.symbol = "highmute";
            p.ranges.min = 0.0f; p.ranges.max = 1.0f; p.ranges.def = 0.0f;
            break;
        case kCabOn:
            p.hints |= kParameterIsInteger | kParameterIsBoolean;
            p.name = "Cab"; p.symbol = "cabon";
            p.ranges.min = 0.0f; p.ranges.max = 1.0f; p.ranges.def = 1.0f;
            break;
        case kCabLow:
            p.hints |= kParameterIsInteger | kParameterIsBoolean;
            p.name = "Low thru Cab"; p.symbol = "cablow";
            p.ranges.min = 0.0f; p.ranges.max = 1.0f; p.ranges.def = 0.0f;
            break;
        case kBypass:
            p.initDesignation(kParameterDesignationBypass); // TTL: lv2_enabled, lv2:designation lv2:enabled
            break;
        }
    }

    float getParameterValue(uint32_t i) const override { return i < kParameterCount ? fParams[i] : 0.0f; }
    void setParameterValue(uint32_t i, float v) override { if (i < kParameterCount) fParams[i] = v; }

    // The cabinet IR file (MOD lists the files in the "Speaker Cabinets IRs" folder)
    void initState(uint32_t, State& st) override
    {
        st.hints = kStateIsFilenamePath;
        st.key = "irfile";
        st.defaultValue = "";
        st.label = "Cab IR";
        st.description = "Speaker cabinet impulse response (.wav). The Mid and High bands go through it (and Low too with Low thru Cab).";
       #ifdef __MOD_DEVICES__
        st.fileTypes = "cabsim";
       #endif
    }

    // called on a background thread, never the audio thread
    void setState(const char* key, const char* value) override
    {
        if (std::strcmp(key, "irfile") != 0) return;
        std::lock_guard<std::mutex> lock(fCabMutex);
        fCabPath = value != nullptr ? value : "";
        loadCab();
    }

    void activate() override
    {
        fEngine.activate((float)getSampleRate());
        std::lock_guard<std::mutex> lock(fCabMutex);
        if (fCabSr != (float)getSampleRate() && fCabPath.isNotEmpty()) loadCab();   // IR was prepared for another rate
    }

    void run(const float** inputs, float** outputs, uint32_t frames) override
    {
        BassPrism::Settings s;
        s.lowComp = fParams[kLowComp];
        s.lowLevel = 100.0f * std::pow(10.0f, (fParams[kLowLevel] + 12.0f) * 0.05f);
        s.midDrive = fParams[kMidDrive];
        s.midLevel = 100.0f * std::pow(10.0f, (fParams[kMidLevel] - 15.0f) * 0.05f);
        s.highDrive = fParams[kHighDrive];
        s.highLevel = 100.0f * std::pow(10.0f, (fParams[kHighLevel] - 15.0f) * 0.05f);
        s.lowMid = fParams[kLowMidSplit];
        s.midHigh = fParams[kMidHighSplit];
        s.output = fParams[kOutput];
        s.preDriven = fParams[kFeed] > 0.5f;
        s.bypass = fParams[kBypass] > 0.5f;
        s.muteLow = fParams[kLowMute] > 0.5f;
        s.muteMid = fParams[kMidMute] > 0.5f;
        s.muteHigh = fParams[kHighMute] > 0.5f;
        s.cabOn = fParams[kCabOn] > 0.5f;
        s.cabLow = fParams[kCabLow] > 0.5f;
        fEngine.process(s, inputs[0], outputs[0], frames);
    }

private:
    float fParams[kParameterCount];
    BassPrism::Engine fEngine;
    std::mutex fCabMutex;
    String fCabPath;
    float fCabSr = 0.0f;

    void loadCab()
    {
        fCabSr = (float)getSampleRate();
        float* h = new float[BassPrism::kCabMaxLen];
        const int len = fCabPath.isNotEmpty() ? BassPrism::readCabWav(fCabPath.buffer(), fCabSr, h) : 0;
        fEngine.postCab(h, len, fCabSr);
        delete[] h;
    }

    DISTRHO_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(BassPrismPlugin)
};

Plugin* createPlugin() { return new BassPrismPlugin(); }

END_NAMESPACE_DISTRHO

