// Scope One - a stereo goniometer (phase scope) and stereo utility for the MPC, by Sun of a Pitch.
//
// Signal flow (per sample, every stage click-free with short smoothers):
//
//   in L/R -> DC filter (5 Hz high-pass, optional)
//          -> polarity flip L / R
//          -> channel mode: Stereo, Left (L on both), Right (R on both), Swap (L<->R)
//          -> mid/side: side x Width (0..200 %), Mono = side off
//          -> Bass Mono: the side signal is high-passed (Linkwitz-Riley, 24 dB/oct) at Bass Freq,
//             so everything below that frequency is mono and the highs keep their width
//          -> Pan (balance, 0 dB in the centre)
//          -> Gain (-35..+35 dB) and Mute
//          -> out, and into the meters below.
//
// Display (what you hear, measured after all stages above):
//   * Goniometer: vertical = mid (L+R), horizontal = side (R-L), left channel alone draws the
//     line to the upper left, right alone to the upper right, mono a vertical line, out of phase
//     a horizontal one. The MPC cannot draw freely, so the screen is a grid of 21 x 21 tiles.
//     The trace (smoothed a little and taken at about 15 kHz) is followed through the grid; for
//     every tile the plugin notes where the line last entered and left it (5 points per edge + corners)
//     and shows the film-strip frame with that thin line piece. Neighbouring tiles share their
//     edge points, so the pieces join into one continuous line. Afterglow keeps a piece on the
//     screen for a while after the trace has moved on. Auto Gain keeps it at a readable size;
//     with Auto Gain off, Zoom sets the size (0 dB = full scale on the diamond).
//   * Correlation meter (-1 .. +1), peak meters L/R, an out-of-phase warning lamp.
//   * Colour: neon green, neon yellow, neon blue or white (the skin shows the matching layer).
//   The display values are hidden parameters that the plugin sets and reports to the host about
//   20 times a second, only when they change.

#include "mpc_plugin.h"
#include "dsp/biquad.h"
#include "dsp/onepole.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace {

constexpr int kGrid = 21;            // scope tiles per side (odd, so mono runs through the centre column)
constexpr int kTiles = kGrid * kGrid;
constexpr int kEdgePts = 6;          // line end points inside each tile edge (at 1/12, 3/12 .. 11/12), plus the 4 corners
constexpr int kPerim = 4 * kEdgePts + 4;   // 0-5 top, 6-11 right, 12-17 bottom, 18-23 left (rising x / y),
                                           // 24 top left, 25 top right, 26 bottom right, 27 bottom left
constexpr int kPairs = kPerim * (kPerim - 1) / 2;
constexpr int kDotFrame = 1 + kPairs;                          // frame 0 empty, 1..378 pieces, 379 the resting dot
constexpr int kCapFrame = kDotFrame + 1;                       // 380..383: the line's edge in one corner (TL, TR, BR, BL)
constexpr int kLedOff = kCapFrame + 4, kLedOn = kLedOff + 1, kLedPeak = kLedOff + 2;   // 384..386: LED Bars style
constexpr int kTileFrames = kLedPeak + 1;
constexpr int kDecim = 3;            // trace points: every 3rd sample
constexpr int kCorrFrames = 42;      // 0 = no signal, 1..41 = -1 .. +1
constexpr int kMeterFrames = 24;     // number of lit LEDs: LED i (1..23) lights from -63 + 3 i dB (-60 .. +6 dB)
constexpr float kPi = 3.14159265358979f;

enum ParamIndex
{
    kGain = 0,      // dB, -35..+35 (parameter 0: harmless when the host nudges it)
    kMute,          // bool
    kPan,           // -100 (L) .. +100 (R)
    kWidth,         // 0..200 %
    kMono,          // bool, quick mono check
    kBassMono,      // bool
    kBassFreq,      // Hz, 20..500
    kChannels,      // Stereo / Left / Right / Swap
    kPhaseL,        // bool, polarity flip left
    kPhaseR,        // bool, polarity flip right
    kDcFilter,      // bool
    kColour,        // scope colour
    kAutoGain,      // bool (display)
    kAfterglow,     // 0..100 % (display persistence)
    kZoom,          // dB (display size with Auto Gain off)
    kScopeOnly,     // bool: hide every control, show only the display (the skin reads it)
    kScope0,        // hidden: kTiles scope tile frames, row by row from the top left
    kCorr = kScope0 + kTiles,      // hidden: correlation meter frame
    kMeterL,        // hidden: peak meter frames
    kMeterR,
    kWarn,          // hidden: out-of-phase lamp
    kStyle,         // Smooth | LED Bars: a line, or per column an LED bar over the trace's vertical extent
    kNumParams
};

constexpr int kTL = 4 * kEdgePts, kTR = kTL + 1, kBR = kTL + 2, kBL = kTL + 3;

// The edge point nearest to position t (0..1, rising x or y) on an edge: e = 0 top, 1 right, 2 bottom, 3 left.
// Never a corner: a line that only grazes a corner is drawn through the nearest inner point, as a
// piece ending in a corner would leave a notch where the line's width reaches into the tiles beside.
int edgePoint(int e, float t)
{
    const int slot = mpc::clamp((int)(t * kEdgePts), 0, kEdgePts - 1);     // points at the middle of kEdgePts equal parts
    return e * kEdgePts + slot;
}

// position of edge point i in tile units
void pointPos(int i, float& x, float& y)
{
    if (i >= 4 * kEdgePts) { static const float cx[4] = {0, 1, 1, 0}, cy[4] = {0, 0, 1, 1}; x = cx[i - kTL]; y = cy[i - kTL]; return; }
    const int e = i / kEdgePts;
    const float t = ((float)(i % kEdgePts) + 0.5f) / kEdgePts;
    x = e == 1 ? 1.0f : (e == 3 ? 0.0f : t);
    y = e == 0 ? 0.0f : (e == 2 ? 1.0f : t);
}

struct Ramp      // one-pole smoother for gains and switches
{
    float v = 0.0f, k = 0.0f;
    void setTime(float ms, float sr) { k = 1.0f - std::exp(-1.0f / (ms * 0.001f * sr)); }
    float next(float target) { v += k * (target - v); return v; }
};

} // namespace

class ScopeOne : public mpc::Plugin
{
public:
    ScopeOne() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam("gain", "Gain", -35.0f, 35.0f, 0.0f, "dB", 1));
        addParam(mpc::boolParam("mute", "Mute", false));
        addParam(mpc::floatParam("pan", "Pan", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(mpc::floatParam("width", "Width", 0.0f, 200.0f, 100.0f, "%", 0));
        addParam(mpc::boolParam("mono", "Mono", false));
        addParam(mpc::boolParam("bassmono", "Bass Mono", false));
        addParam(mpc::logParam("bassfreq", "Bass Freq", 20.0f, 500.0f, 120.0f, "Hz", 0));
        addParam(mpc::choiceParam("channels", "Channels", {"Stereo", "Left", "Right", "Swap"}, 0));
        addParam(mpc::boolParam("phasel", "Phase L", false));
        addParam(mpc::boolParam("phaser", "Phase R", false));
        addParam(mpc::boolParam("dcfilter", "DC Filter", false));
        addParam(mpc::choiceParam("colour", "Colour", {"Green", "Yellow", "Blue", "White"}, 0));
        addParam(mpc::boolParam("autogain", "Auto Gain", true));
        addParam(mpc::floatParam("afterglow", "Afterglow", 0.0f, 100.0f, 30.0f, "%", 0));
        addParam(mpc::floatParam("zoom", "Zoom", -12.0f, 24.0f, 0.0f, "dB", 1));
        addParam(mpc::boolParam("scopeonly", "Scope Only", false));
        // hidden display parameters (set by the plugin, never automated)
        for (int t = 0; t < kTiles; ++t)
        {
            const std::string id = "tile" + std::to_string(t);
            hiddenNames_[t] = "Scope " + std::to_string(t + 1);
            mpc::Param p = mpc::intParam(id.c_str(), hiddenNames_[t].c_str(), 0, kTileFrames - 1, 0);
            p.automatable = false; addParam(p);
        }
        int k = 1;
        for (int a = 0; a < kPerim; ++a)
            for (int b = a + 1; b < kPerim; ++b)
            {
                pairFrame_[a][b] = pairFrame_[b][a] = k++;
                float ax, ay, bx, by;
                pointPos(a, ax, ay); pointPos(b, bx, by);
                pairLen_[a][b] = pairLen_[b][a] = std::hypot(bx - ax, by - ay);
            }
        mpc::Param pc = mpc::intParam("corr", "Correlation", 0, kCorrFrames - 1, 0);   pc.automatable = false; addParam(pc);
        mpc::Param ml = mpc::intParam("meterl", "Meter L", 0, kMeterFrames - 1, 0);    ml.automatable = false; addParam(ml);
        mpc::Param mr = mpc::intParam("meterr", "Meter R", 0, kMeterFrames - 1, 0);    mr.automatable = false; addParam(mr);
        mpc::Param pw = mpc::boolParam("warn", "Phase Warn", false);                    pw.automatable = false; addParam(pw);
        addParam(mpc::choiceParam("linestyle", "Line Style", {"Smooth", "LED Bars"}, 0));

        //          gain mute pan width mono bassm bassf chan phL phR dc
        addProgram("Neutral",       {0, 0, 0, 100, 0, 0, 120, 0, 0, 0, 0});
        addProgram("Mono Check",    {0, 0, 0, 100, 1, 0, 120, 0, 0, 0, 0});
        addProgram("Bass Mono 120", {0, 0, 0, 100, 0, 1, 120, 0, 0, 0, 1});
        addProgram("Wide Master",   {0, 0, 0, 130, 0, 1, 150, 0, 0, 0, 1});
        addProgram("Left Only",     {0, 0, 0, 100, 0, 0, 120, 1, 0, 0, 0});
        addProgram("Right Only",    {0, 0, 0, 100, 0, 0, 120, 2, 0, 0, 0});
        addProgram("Swap L/R",      {0, 0, 0, 100, 0, 0, 120, 3, 0, 0, 0});
        addProgram("Fix Phase R",   {0, 0, 0, 100, 0, 0, 120, 0, 0, 1, 0});
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        sr_ = (float)sampleRate;
        for (auto& d : dc_) d.setCutoff(5.0f, sampleRate);
        for (Ramp* r : {&gain_, &mute_, &panL_, &panR_, &width_, &bass_, &dcMix_, &polL_, &polR_, &mLL_, &mLR_, &mRL_, &mRR_}) r->setTime(8.0f, sr_);
        gain_.setTime(20.0f, sr_);
        lastBassFreq_ = -1.0f;
        winLen_ = (int)(sr_ / 20.0f);           // display update: 20 per second (Afterglow assumes this rate)
        recLen_ = (int)(sr_ / 125.0f);          // the last 8 ms of each update are drawn
        smoothK_ = 1.0f - std::exp(-2.0f * kPi * 3000.0f / sr_);  // trace smoothing (2 x one-pole, 3 kHz)
        relPeak_ = std::exp(-1.0f / (2.0f * sr_));               // auto gain release ~2 s
        corrK_ = 1.0f - std::exp(-1.0f / (0.3f * sr_));          // correlation ~300 ms
        meterFall_ = std::pow(10.0f, -24.0f / 20.0f / sr_);       // meters fall 24 dB/s
        reset();
    }

    void reset() override
    {
        for (auto& d : dc_) d.reset();
        for (auto& b : hp_) b.reset();
        const Targets t = targets();
        gain_.v = t.gain; mute_.v = t.mute; panL_.v = t.panL; panR_.v = t.panR; width_.v = t.width;
        bass_.v = t.bass; dcMix_.v = t.dc; polL_.v = t.polL; polR_.v = t.polR;
        mLL_.v = t.m[0]; mLR_.v = t.m[1]; mRL_.v = t.m[2]; mRR_.v = t.m[3];
        for (int t = 0; t < kTiles; ++t) { piece_[t] = 0; newPiece_[t] = -1; age_[t] = 0; }
        for (int& v : shown_) v = -1;          // report every display value again (also after a state load)
        sx1_ = sy1_ = sx2_ = sy2_ = 0.0f; decim_ = 0; penDown_ = false; entry_ = -1;
        for (int c = 0; c < kGrid; ++c) { colLo_[c] = 1e9f; colHi_[c] = -1e9f; barLo_[c] = 1e9f; barHi_[c] = -1e9f; }
        winPos_ = 0; peak_ = 0.0f; cLR_ = cLL_ = cRR_ = 0.0f; pkL_ = pkR_ = 0.0f; warnHold_ = 0;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int n = ctx.numFrames;
        const bool haveIn = ctx.inputs != nullptr && ctx.numInputs >= 1;
        const Targets t = targets();
        const float bf = get(kBassFreq);
        if (bf != lastBassFreq_)
        {
            lastBassFreq_ = bf;
            const auto c = mpc::dsp::BiquadCoeffs::highpass(sr_, mpc::clamp(bf, 20.0f, 0.45f * sr_), 0.7071f);
            for (auto& b : hp_) b.setCoeffs(c);
        }
        const bool autoGain = getBool(kAutoGain);
        const float zoom = std::pow(10.0f, get(kZoom) / 20.0f);

        for (int i = 0; i < n; ++i)
        {
            float l = haveIn && ctx.inputs[0] ? ctx.inputs[0][i] : 0.0f;
            float r = haveIn && ctx.numInputs > 1 && ctx.inputs[1] ? ctx.inputs[1][i] : l;

            const float dm = dcMix_.next(t.dc);                       // DC filter (always running, faded in/out)
            const float fl = dc_[0].process(l), fr = dc_[1].process(r);
            l += dm * (fl - l); r += dm * (fr - r);

            l *= polL_.next(t.polL); r *= polR_.next(t.polR);          // polarity

            const float a = mLL_.next(t.m[0]), b = mLR_.next(t.m[1]);  // channel mode
            const float c = mRL_.next(t.m[2]), d = mRR_.next(t.m[3]);
            const float l2 = a * l + b * r, r2 = c * l + d * r;

            const float mid = 0.5f * (l2 + r2);                        // width / mono
            float side = 0.5f * (l2 - r2) * width_.next(t.width);
            const float shp = hp_[1].process(hp_[0].process(side));    // bass mono: side without lows
            side += bass_.next(t.bass) * (shp - side);

            float ol = (mid + side) * panL_.next(t.panL);              // pan, gain, mute
            float orr = (mid - side) * panR_.next(t.panR);
            const float g = gain_.next(t.gain) * mute_.next(t.mute);
            ol *= g; orr *= g;

            ctx.outputs[0][i] = ol;
            if (ctx.numOutputs > 1) ctx.outputs[1][i] = orr;

            analyse(ol, orr, autoGain, zoom);
        }
    }

    bool formatValue(int index, float v, std::string& out) override
    {
        if (index == kPan)
        {
            const int p = (int)std::lround(v);
            out = p == 0 ? "C" : (p < 0 ? "L " + std::to_string(-p) : "R " + std::to_string(p));
            return true;
        }
        if (index == kPhaseL || index == kPhaseR) { out = v >= 0.5f ? "Invert" : "Normal"; return true; }
        if (index == kCorr)
        {
            const int f = (int)std::lround(v);
            if (f <= 0) { out = "--"; return true; }
            const float c = -1.0f + 2.0f * (float)(f - 1) / (float)(kCorrFrames - 2);
            char buf[16]; std::snprintf(buf, sizeof buf, "%+.2f", (double)c); out = buf;
            return true;
        }
        return false;
    }

private:
    struct Targets { float gain, mute, panL, panR, width, bass, dc, polL, polR, m[4]; };

    Targets targets() const
    {
        Targets t;
        t.gain = std::pow(10.0f, get(kGain) / 20.0f);
        t.mute = getBool(kMute) ? 0.0f : 1.0f;
        const float p = mpc::clamp(get(kPan) * 0.01f, -1.0f, 1.0f);   // balance: the far side stays at 0 dB
        t.panL = p > 0.0f ? std::cos(p * kPi * 0.5f) : 1.0f;
        t.panR = p < 0.0f ? std::cos(-p * kPi * 0.5f) : 1.0f;
        t.width = getBool(kMono) ? 0.0f : get(kWidth) * 0.01f;
        t.bass = getBool(kBassMono) ? 1.0f : 0.0f;
        t.dc = getBool(kDcFilter) ? 1.0f : 0.0f;
        t.polL = getBool(kPhaseL) ? -1.0f : 1.0f;
        t.polR = getBool(kPhaseR) ? -1.0f : 1.0f;
        static const float M[4][4] = {{1, 0, 0, 1}, {1, 0, 1, 0}, {0, 1, 0, 1}, {0, 1, 1, 0}};
        const int ch = mpc::clamp(getInt(kChannels), 0, 3);
        for (int k = 0; k < 4; ++k) t.m[k] = M[ch][k];
        return t;
    }

    // ---------------------------------------------------------------- display
    void analyse(float l, float r, bool autoGain, float zoom)
    {
        // goniometer coordinates: x = side (right is +), y = mid; a full-scale mono signal reaches the top
        const float x = (r - l) * 0.5f, y = (l + r) * 0.5f;
        const float m = std::fabs(x) + std::fabs(y);   // the diamond on the screen is full scale
        peak_ = m > peak_ ? m : peak_ * relPeak_;
        const float sc = autoGain ? mpc::clamp(0.95f / std::fmax(peak_, 1e-5f), 0.25f, 100.0f) : zoom;
        sx1_ += smoothK_ * (x * sc - sx1_); sx2_ += smoothK_ * (sx1_ - sx2_);
        sy1_ += smoothK_ * (y * sc - sy1_); sy2_ += smoothK_ * (sy1_ - sy2_);
        // only the last 8 ms before each display update are drawn: one connected stretch of the trace,
        // like a snapshot of a real scope (Afterglow keeps earlier snapshots for a while)
        recording_ = winPos_ >= winLen_ - recLen_;
        if (++decim_ >= kDecim)
        {
            decim_ = 0;
            if (peak_ > 1e-4f)
            {
                // grid coordinates: u to the right, v downwards, 0 .. kGrid (the centre is a tile centre, so
                // M and S run through edge midpoints and the L / R diagonals through tile corners)
                const float g = (float)kGrid, hiEdge = g - 1e-3f;
                const float u = mpc::clamp((sx2_ + 1.0f) * 0.5f * g, 1e-3f, hiEdge);
                const float v = mpc::clamp((1.0f - sy2_) * 0.5f * g, 1e-3f, hiEdge);
                if (penDown_) trace(pu_, pv_, u, v); else { entry_ = -1; penDown_ = true; }
                const int col = (int)u;                      // LED Bars: vertical extent per column
                if (v < colLo_[col]) colLo_[col] = v;
                if (v > colHi_[col]) colHi_[col] = v;
                pu_ = u; pv_ = v;
            }
            else penDown_ = false;
        }
        // correlation and peak meters
        cLR_ += corrK_ * (l * r - cLR_); cLL_ += corrK_ * (l * l - cLL_); cRR_ += corrK_ * (r * r - cRR_);
        const float al = std::fabs(l), ar = std::fabs(r);
        pkL_ = al > pkL_ ? al : pkL_ * meterFall_;
        pkR_ = ar > pkR_ ? ar : pkR_ * meterFall_;

        if (++winPos_ >= winLen_) { winPos_ = 0; updateDisplay(); }
    }

    // Follow the line from (u0, v0) to (u1, v1) through the tiles it crosses. Each crossing ends the
    // piece of the tile being left (entry -> this edge point) and starts the next tile's piece.
    void trace(float u0, float v0, float u1, float v1)
    {
        int cx = (int)u0, cy = (int)v0;
        const int tx = (int)u1, ty = (int)v1;
        const float du = u1 - u0, dv = v1 - v0;
        for (int guard = 0; guard < 2 * kGrid + 2 && (cx != tx || cy != ty); ++guard)
        {
            // parameter along the segment to the next vertical and horizontal grid line
            const float tU = du > 0.0f ? ((float)(cx + 1) - u0) / du : (du < 0.0f ? ((float)cx - u0) / du : 2.0f);
            const float tV = dv > 0.0f ? ((float)(cy + 1) - v0) / dv : (dv < 0.0f ? ((float)cy - v0) / dv : 2.0f);
            int exitPt, enterPt, nx = cx, ny = cy;
            if (std::fabs(tU - tV) * (std::fabs(du) + std::fabs(dv)) < 1e-3f && tU <= 1.0f)
            {
                // through a corner: straight on to the diagonal neighbour
                nx += du > 0.0f ? 1 : -1; ny += dv > 0.0f ? 1 : -1;
                if (du > 0.0f) { exitPt = dv > 0.0f ? kBR : kTR; enterPt = dv > 0.0f ? kTL : kBL; }
                else           { exitPt = dv > 0.0f ? kBL : kTL; enterPt = dv > 0.0f ? kTR : kBR; }
            }
            else if (tU < tV)
            {
                const float t = v0 + tU * dv - (float)cy;
                if (du > 0.0f) { exitPt = edgePoint(1, t); enterPt = edgePoint(3, t); ++nx; }
                else           { exitPt = edgePoint(3, t); enterPt = edgePoint(1, t); --nx; }
            }
            else
            {
                const float t = u0 + tV * du - (float)cx;
                if (dv > 0.0f) { exitPt = edgePoint(2, t); enterPt = edgePoint(0, t); ++ny; }
                else           { exitPt = edgePoint(0, t); enterPt = edgePoint(2, t); --ny; }
            }
            if (entry_ >= 0 && entry_ != exitPt && recording_)
            {
                // a tile shows one piece: a long one (the trace passing through) wins over the short
                // wiggles noise makes near an edge
                const int tile = cy * kGrid + cx;
                const float len = pairLen_[entry_][exitPt];
                if (newPiece_[tile] < 0 || len >= 0.8f * newLen_[tile]) { newPiece_[tile] = pairFrame_[entry_][exitPt]; newLen_[tile] = len; }
            }
            if (exitPt >= kTL && recording_)
            {
                // the line passes through a grid corner: its width reaches into all four tiles there
                const int gx = cx + (exitPt == kTR || exitPt == kBR), gy = cy + (exitPt == kBR || exitPt == kBL);
                capCorner(gx, gy);
            }
            if (nx < 0 || ny < 0 || nx >= kGrid || ny >= kGrid) { entry_ = -1; return; }
            cx = nx; cy = ny; entry_ = enterPt;
        }
    }

    // tiles around grid corner (gx, gy) that have no piece yet show the corner of the line
    void capCorner(int gx, int gy)
    {
        for (int ty = gy - 1; ty <= gy; ++ty)
            for (int tx = gx - 1; tx <= gx; ++tx)
            {
                if (tx < 0 || ty < 0 || tx >= kGrid || ty >= kGrid) continue;
                const int tile = ty * kGrid + tx;
                if (newPiece_[tile] >= 0) continue;
                const int corner = (gy > ty) ? (gx > tx ? 2 : 3) : (gx > tx ? 1 : 0);   // TL, TR, BR, BL
                newPiece_[tile] = kCapFrame + corner;
                newLen_[tile] = 0.0f;
            }
    }

    void updateDisplay()
    {
        // afterglow: a piece stays up to 10 updates (0.5 s) after the trace last drew it
        const int hold = (int)std::lround(mpc::clamp(get(kAfterglow) * 0.01f, 0.0f, 1.0f) * 10.0f);
        const bool silent = peak_ <= 1e-4f;
        const bool bars = get(kStyle) >= 0.5f;
        for (int t = 0; t < kTiles; ++t)
        {
            if (newPiece_[t] >= 0) { piece_[t] = newPiece_[t]; age_[t] = 0; }
            else if (piece_[t] != 0 && ++age_[t] > hold) piece_[t] = 0;
            newPiece_[t] = -1;
            int f = piece_[t];
            if (silent) f = (t == kTiles / 2) ? kDotFrame : 0;     // the resting beam
            if (!bars) show(kScope0 + t, f);
        }
        if (bars) updateBars(silent);
        for (int c = 0; c < kGrid; ++c) { colLo_[c] = 1e9f; colHi_[c] = -1e9f; }
        // correlation: -1 .. +1; no marker in silence
        const float e = cLL_ * cRR_;
        int cf = 0;
        float corr = 1.0f;
        if (e > 1e-12f)
        {
            corr = mpc::clamp(cLR_ / std::sqrt(e), -1.0f, 1.0f);
            cf = 1 + (int)std::lround((corr + 1.0f) * 0.5f * (float)(kCorrFrames - 2));
        }
        show(kCorr, cf);
        show(kMeterL, meterFrame(pkL_));
        show(kMeterR, meterFrame(pkR_));
        if (e > 1e-12f && corr < -0.1f) warnHold_ = 10; else if (warnHold_ > 0) --warnHold_;   // hold ~0.5 s
        show(kWarn, warnHold_ > 0 ? 1 : 0);
    }

    // LED Bars: each column lights the LEDs over the trace's vertical extent in the last update; when it
    // shrinks, the ends fall back at a rate set by Afterglow. The outermost LEDs of a bar are brighter.
    void updateBars(bool silent)
    {
        const float ag = mpc::clamp(get(kAfterglow) * 0.01f, 0.0f, 1.0f);
        const float fall = 4.0f - 3.6f * ag;                  // rows per update
        for (int c = 0; c < kGrid; ++c)
        {
            float lo = barLo_[c], hi = barHi_[c];
            const bool had = lo <= hi;
            if (colHi_[c] >= colLo_[c])
            {
                if (!had) { lo = colLo_[c]; hi = colHi_[c]; }
                else
                {
                    lo = std::fmin(colLo_[c], lo + fall);
                    hi = std::fmax(colHi_[c], hi - fall);
                    if (hi < lo) { lo = colLo_[c]; hi = colHi_[c]; }
                }
            }
            else if (lo <= hi)
            {
                const float mid = 0.5f * (lo + hi);
                lo = std::fmin(lo + fall, mid); hi = std::fmax(hi - fall, mid);
                if (hi - lo < 0.5f) { lo = 1e9f; hi = -1e9f; }
            }
            if (silent) { lo = 1e9f; hi = -1e9f; }
            barLo_[c] = lo; barHi_[c] = hi;
            const int r0 = lo <= hi ? (int)lo : kGrid, r1 = lo <= hi ? (int)hi : -1;
            for (int r = 0; r < kGrid; ++r)
            {
                int f = kLedOff;
                if (r >= r0 && r <= r1) f = (r == r0 || r == r1) ? kLedPeak : kLedOn;
                show(kScope0 + r * kGrid + c, f);
            }
        }
    }

    static int meterFrame(float pk)
    {
        if (pk <= 1e-3f) return 0;
        const float db = 20.0f * std::log10(pk);
        return mpc::clamp((int)std::floor((db + 63.0f) / 3.0f), 0, kMeterFrames - 1);
    }

    void show(int index, int frame)
    {
        if (shown_[index - kScope0] == frame) return;
        shown_[index - kScope0] = frame;
        set(index, (float)frame);
        notifyHostParameterChanged(index);     // the MPC redraws film strips from the values it knows
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "Scope One";
        info.vendor       = "Sun of a Pitch";
        info.uniqueId     = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);
        info.version      = 1001;
        info.isInstrument = false;
        info.numInputs    = 2;
        info.numOutputs   = 2;
        info.tailSamples  = 1;
        return info;
    }

    static constexpr char kUid[5] = "S3i0";

    std::string hiddenNames_[kTiles];
    int pairFrame_[kPerim][kPerim] = {};
    float pairLen_[kPerim][kPerim] = {};
    float newLen_[kTiles] = {};
    float colLo_[kGrid] = {}, colHi_[kGrid] = {}, barLo_[kGrid] = {}, barHi_[kGrid] = {};
    float sr_ = 44100.0f;
    mpc::dsp::OnePoleHP dc_[2];
    mpc::dsp::Biquad hp_[2];
    float lastBassFreq_ = -1.0f;
    Ramp gain_, mute_, panL_, panR_, width_, bass_, dcMix_, polL_, polR_, mLL_, mLR_, mRL_, mRR_;

    // display state
    int piece_[kTiles] = {}, newPiece_[kTiles] = {}, age_[kTiles] = {};
    float sx1_ = 0.0f, sy1_ = 0.0f, sx2_ = 0.0f, sy2_ = 0.0f, smoothK_ = 0.5f, pu_ = 0.0f, pv_ = 0.0f;
    int decim_ = 0, entry_ = -1;
    bool penDown_ = false, recording_ = false;
    int recLen_ = 882;
    int winPos_ = 0, winLen_ = 2205;
    float peak_ = 0.0f, relPeak_ = 0.9999f;
    float cLR_ = 0.0f, cLL_ = 0.0f, cRR_ = 0.0f, corrK_ = 0.0001f;
    float pkL_ = 0.0f, pkR_ = 0.0f, meterFall_ = 0.9999f;
    int warnHold_ = 0;
    int shown_[kNumParams - kScope0] = {};
};

MPC_PLUGIN_ENTRY(ScopeOne)
