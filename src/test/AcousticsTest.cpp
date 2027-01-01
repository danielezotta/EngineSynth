// Checks the acoustic building blocks (src\core\Acoustics.h) against the acoustics they model:
//   open pipe end  - Silva et al. 2009 (Levine & Schwinger): |R(ka)|, the end correction as a delay
//   pipe tuning    - first resonance of a closed-open pipe, c / 4 (L + 0.6133 a)
//   wall loss      - |H(f)| of one pass against e^(-alpha L), alpha ~ sqrt(f)
//   random numbers - Rng::Gauss has unit standard deviation (the *Variance preset keys are sigmas)
//   loudness       - ISO 226:2003 contours (40 and 80 phon table values), the fitted shelves against the
//                    contour-difference boost, and an exact pass-through when it is off or at the tuned level
//   receiver paths - (src\synth\Spatial.h's Emitter) a fractional direct-path delay lands where it should, 1 / r once,
//                    the air-absorption one-pole by distance against ISO 9613-1, direct / ground-image arrival times,
//                    a filter retuned on every control block stays bounded
//   absorber       - an absorb directive's insertion loss: hiDb above ~300 Hz, ~0.4 dB below
// Prints one line per check and exits 1 if any fails.
#include "../core/Acoustics.h"
#include "../synth/Spatial.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>

using namespace es::ac;
using cd = std::complex<double>;

namespace {

constexpr float kFs = 48000;
int g_fail = 0;

void Check(bool ok, const char* fmt, double got, double want)
{
    printf("%s  ", ok ? "PASS" : "FAIL");
    printf(fmt, got, want);
    printf("\n");
    if (!ok) ++g_fail;
}

// Spectrum of an impulse response at f (Hz).
cd Dft(const std::vector<float>& h, double f)
{
    cd s = 0;
    double w = 2 * 3.14159265358979 * f / kFs;
    for (size_t n = 0; n < h.size(); ++n) s += (double)h[n] * std::polar(1.0, -w * n);
    return s;
}

template <class F> std::vector<float> Impulse(F& f, int n)
{
    std::vector<float> h(n);
    for (int i = 0; i < n; ++i) h[i] = f.Run(i == 0 ? 1.0f : 0.0f);
    return h;
}

void OpenEnd()
{
    const float a = 0.03f, c = 500.0f;
    TailRadiation t;
    t.Set(a, c, kFs);
    std::vector<float> h = Impulse(t, 8192);
    // Silva et al. 2009 Table 1 fit of Levine-Schwinger; the causal Pade (their eq. 16) is within ~5% to ka = 2.
    const double ka[] = {0.2, 0.5, 1.0, 2.0}, want[] = {0.981, 0.894, 0.694, 0.346}, tol[] = {0.02, 0.03, 0.04, 0.07};
    for (int i = 0; i < 4; ++i) {
        double f = ka[i] * c / (2 * 3.14159265358979 * a);
        double got = std::abs(Dft(h, f));
        char fmt[96];
        snprintf(fmt, sizeof(fmt), "open end |R| at ka = %.1f: %%.3f (Levine-Schwinger %%.3f)", ka[i]);
        Check(std::fabs(got - want[i]) <= tol[i] * want[i], fmt, got, want[i]);
    }
    double dc = 0, m1 = 0;
    for (size_t n = 0; n < h.size(); ++n) { dc += h[n]; m1 += n * (double)h[n]; }
    Check(std::fabs(dc + 1.0) < 0.01, "open end DC gain: %.4f (want %.0f)", dc, -1.0);
    double delta = (m1 / dc) / kFs * c / 2.0 / a;   // group delay -> end correction in radii
    Check(std::fabs(delta - 0.6133) < 0.02 * 0.6133, "open end correction from its delay: %.4f a (Levine-Schwinger %.4f a)", delta, 0.6133);
}

// Closed (rigid, R = +1) at the left, open at the right: f1 = c / (4 (L + delta)).
double PipeResonance(float len, float a, float c, float wallScale)
{
    const float delay = len / c * kFs;
    const int n = 2 * ((int)delay + 8);
    VarDelay fwd, bwd;
    WallLoss lf, lb;
    TailRadiation tail;
    lf.Set(len, a, wallScale, kFs); lb.Set(len, a, wallScale, kFs);
    fwd.Init(n, delay - lf.delay, true); bwd.Init(n, delay - lb.delay, true);   // the loss filters' delay is part of the pipe
    tail.Set(a, c, kFs);
    std::vector<float> h(1 << 15);
    for (size_t i = 0; i < h.size(); ++i) {
        const float out = lf.Run(fwd.Out()), back = lb.Run(bwd.Out()), refl = tail.Run(out);
        fwd.Push((i == 0 ? 1.0f : 0.0f) + back);
        bwd.Push(refl);
        h[i] = out - refl;
    }
    // Peak of |U(f)| near the expected f1: a grid of 0.025% steps, then a parabola through the top three.
    double f0 = c / (4.0 * (len + 0.6133 * a)), step = f0 * 2.5e-4;
    std::vector<double> m;
    for (int k = -200; k <= 200; ++k) m.push_back(std::abs(Dft(h, f0 + k * step)));
    int b = 1;
    for (int k = 1; k + 1 < (int)m.size(); ++k) if (m[k] > m[b]) b = k;
    double den = m[b - 1] - 2 * m[b] + m[b + 1];
    double off = den != 0 ? 0.5 * (m[b - 1] - m[b + 1]) / den : 0;
    return f0 + (b - 200 + off) * step;
}

// The viscothermal boundary layer lags each pass by alpha L = k1 sqrt(f) rad; a quarter-wave pipe then
// resonates where its round trip lags pi: f1 ~ f0 (1 - 2 k1 sqrt(f1) / pi). The extra loss of the scale
// factor is resistive and does not move the tuning (checked on the filter's phase in Wall()).
void Tuning()
{
    const float len = 0.5f, a = 0.03f, c = 343.0f;
    double f0 = c / (4.0 * (len + 0.6133 * a)), k1 = 4.2e-5 / a * len, want = f0;
    for (int i = 0; i < 4; ++i) want = f0 * (1 - 2 * k1 * std::sqrt(want) / 3.14159265358979);
    double got = PipeResonance(len, a, c, 1.0f);
    Check(std::fabs(got / want - 1) < 0.002, "closed-open pipe f1, wall loss x1: %.3f Hz (want %.3f Hz)", got, want);
}

void Wall()
{
    struct Case { float len, r, scale; } cases[] = {{0.4f, 0.03f, 12}, {1.14f, 0.021f, 12}, {0.3f, 0.0235f, 8.4f}, {2.0f, 0.03f, 1}};
    for (const Case& k : cases) {
        WallLoss w;
        w.Set(k.len, k.r, k.scale, kFs);
        std::vector<float> h = Impulse(w, 8192);
        double kk = k.scale * 4.2e-5 / k.r * k.len, worst = 0, fw = 0, lagErr = 0, lagOut = 0;
        double k1 = kk * std::fmin(k.scale, 1.0) / k.scale;
        for (double f = 50; f <= 8000; f *= 1.12) {
            cd H = Dft(h, f);
            double got = 20 * std::log10(std::abs(H)), want = -kk * std::sqrt(f) * 8.6859;
            if (std::fabs(got - want) > worst) { worst = std::fabs(got - want); fw = f; }
            // Phase lag left after the line takes delay() off, up to 2 kHz: the viscothermal k1 sqrt(f) at
            // scale 1; with more loss, between that and the full causal lag k sqrt(f).
            if (f <= 2000) {
                double lag = -std::arg(H) - 2 * 3.14159265358979 * f / kFs * w.delay;
                lagErr = std::fmax(lagErr, std::fabs(lag - k1 * std::sqrt(f)));
                lagOut = std::fmax(lagOut, std::fmax(k1 * std::sqrt(f) - 0.02 - lag, lag - kk * std::sqrt(f) - 0.02));
            }
        }
        char fmt[160];
        snprintf(fmt, sizeof(fmt), "wall loss L %.2f m r %.1f mm x%.0f: worst error %%.2f dB at %.0f Hz, 50 Hz - 8 kHz (limit %%.1f)",
                 k.len, k.r * 1000, k.scale, fw);
        Check(worst < 0.5, fmt, worst, 0.5);
        if (k.scale <= 1) {
            snprintf(fmt, sizeof(fmt), "wall loss L %.2f m r %.1f mm x%.0f: phase lag error %%.3f rad, 50 Hz - 2 kHz (limit %%.2f)",
                     k.len, k.r * 1000, k.scale);
            Check(lagErr < 0.03, fmt, lagErr, 0.03);
        } else {
            snprintf(fmt, sizeof(fmt), "wall loss L %.2f m r %.1f mm x%.0f: lag outside [viscothermal, causal] by %%.3f rad (limit %%.0f)",
                     k.len, k.r * 1000, k.scale);
            Check(lagOut <= 0, fmt, std::fmax(lagOut, 0.0), 0.0);
        }
    }
}

void Gauss()
{
    Rng r;
    double s = 0, s2 = 0;
    const int n = 400000;
    for (int i = 0; i < n; ++i) { double x = r.Gauss(); s += x; s2 += x * x; }
    double sd = std::sqrt(s2 / n - (s / n) * (s / n));
    Check(std::fabs(sd - 1) < 0.01, "Rng::Gauss standard deviation: %.4f (want %.0f)", sd, 1.0);
}

}

void LoudnessComp()
{
    // The 40-phon contour of ISO 226:2003 (its tabulated values).
    const int idx[] = {1, 4, 7};   // 63, 250, 1000 Hz
    const double c40[] = {73.08, 50.40, 40.01};
    for (int k = 0; k < 3; ++k) {
        double a = Loudness::ContourSpl(idx[k], 40);
        char fmt[96];
        snprintf(fmt, sizeof fmt, "ISO 226 40 phon at %g Hz: %%.2f dB (table %%.2f)", Loudness::kF[idx[k]]);
        Check(std::fabs(a - c40[k]) < 0.1, fmt, a, c40[k]);
    }
    // The fitted cascade against the target, 130 dB tuned (in-car), played 10..50 dB quieter.
    double worst = 0;
    for (float d : {-10.0f, -20.0f, -30.0f, -40.0f, -50.0f}) {
        Loudness l;
        l.Set(kFs);
        l.Fit(130, d);
        for (int i = 0; i < Loudness::kN; ++i) worst = std::fmax(worst, std::fabs(l.Db(Loudness::kF[i]) - Loudness::Target(i, 130, d)));
    }
    Check(worst < 1.0, "loudness shelves vs ISO 226 target, 40 Hz - 1 kHz, D -10..-50 dB: worst %.2f dB (want < %.0f)", worst, 1.0);
    {
        Loudness l;
        l.Set(kFs);
        l.Fit(130, -30);
        Check(l.Db(63) > 8 && l.Db(63) < 13, "loudness 30 dB under 130 dB tuned: %+.1f dB at 63 Hz (want %.0f..13)", l.Db(63), 8.0);
        Check(std::fabs(l.Db(4000)) < 0.3, "loudness 30 dB under: %+.2f dB at 4 kHz (want |x| < %.1f)", l.Db(4000), 0.3);
    }
    // Pass-through, bit for bit: off, and at the tuned level.
    for (float play : {0.0f, 130.0f}) {
        Loudness l;
        l.Set(kFs);
        Rng r;
        double diff = 0;
        for (int b = 0; b < 100; ++b) {
            l.Update(130, play, 480);
            for (int i = 0; i < 480; ++i) { float x = r.Bi(), y = x, z = x; l.Run(y, z); diff = std::fmax(diff, std::fabs(y - x)); }
        }
        Check(diff == 0, play > 0 ? "loudness at the tuned level is a pass-through: max diff %g (want %.0f)"
                                  : "loudness off is a pass-through: max diff %g (want %.0f)", diff, 0.0);
    }
    // The volume moving 0 -> -30 dB under: the boost follows within ~0.2 s, without a jump.
    {
        Loudness l;
        l.Set(kFs);
        l.Update(130, 130, 480);
        for (int b = 0; b < 25; ++b) l.Update(130, 100, 480);   // 0.25 s at 10 ms blocks
        Check(std::fabs(l.cur + 30) < 0.5, "loudness follows the volume in 0.25 s: D %+.2f dB (want %.0f)", l.cur, -30.0);
    }
}

// An Emitter tap aimed at a fractional delay: a band-limited pulse comes out centred there, scaled by the gain.
void ReceiverPaths()
{
    const double c = 343.0;
    for (double r : {3.37, 21.9, 147.3}) {
        syn::Emitter e;
        e.Init(kFs, 400.0f, 1);
        const float d = (float)(r / c * kFs);
        e.Aim(0, d, (float)(1.0 / r), 0, true);
        std::vector<float> y;
        const int n0 = 50, len = (int)d + 400;
        for (int k = 0; k < len; ++k) {
            double x = k >= n0 && k < n0 + 32 ? 0.5 * (1 - std::cos(2 * 3.14159265358979 * (k - n0) / 32.0)) : 0.0;   // Hann, centre n0 + 16
            e.Push((float)x);
            y.push_back(e.Read(0));
        }
        double m1 = 0, m0 = 0, peak = 0;
        for (int k = 0; k < len; ++k) { m0 += y[k]; m1 += k * (double)y[k]; peak = std::max(peak, (double)y[k]); }
        double centre = m1 / m0 - (n0 + 16);
        Check(std::fabs(centre - d) < 0.05 && std::fabs(peak * r - 1) < 0.01, "path delay: arrives at %.3f samples (want %.3f), gain x r within 1%%", centre, d);
    }
    // Air absorption as the receiver paths model it: a one-pole at 49100 / sqrt(r) Hz, against
    // ISO 9613-1 at 20 C, 70% RH (4 kHz 0.0228 dB/m, 8 kHz 0.0757 dB/m). Within 0.6 dB while the loss is a few dB (out to
    // ~50 m at 8 kHz); past that a one-pole's 20 dB/decade falls short of the f^2 law (8 kHz at 200 m: ~8 of 15 dB).
    {
        const double fq[2] = {4000, 8000}, iso[2] = {0.0228, 0.0757};
        double worst = 0;
        for (double r : {10.0, 25.0, 50.0})
            for (int i = 0; i < 2; ++i) {
                LowPass lp; lp.Set((float)(49100.0 / std::sqrt(r)), kFs);
                std::vector<float> h;
                for (int k = 0; k < 4096; ++k) h.push_back(lp.Run(k == 0 ? 1.0f : 0.0f));
                double got = -20 * std::log10(std::abs(Dft(h, fq[i])));
                worst = std::max(worst, std::fabs(got - iso[i] * r));
            }
        Check(worst < 0.6, "air absorption one-pole vs ISO 9613-1 (4 / 8 kHz, 10-50 m): worst %.2f dB (want < %.1f)", worst, 0.6);
    }
    // Direct and ground image: a source 1 m up, a mic 1.5 m up, 10 m apart: the image arrives (ri - r) / c later.
    {
        const double r = std::sqrt(100.0 + 0.25), ri = std::sqrt(100.0 + 6.25);
        syn::Emitter e;
        e.Init(kFs, 50.0f, 2);
        e.Aim(0, (float)(r / c * kFs), (float)(1 / r), 0, true);
        e.Aim(1, (float)(ri / c * kFs), (float)(0.7 / ri), 0, true);
        int at[2] = {-1, -1};
        double best[2] = {0, 0};
        for (int k = 0; k < 4000; ++k) {
            e.Push(k == 10 ? 1.0f : 0.0f);
            for (int t = 0; t < 2; ++t) { float v = e.Read(t); if (v > best[t]) { best[t] = v; at[t] = k; } }
        }
        double gap = at[1] - at[0], want = (ri - r) / c * kFs;
        Check(std::fabs(gap - want) <= 1.0, "ground image: %.0f samples after the direct sound (want %.1f)", gap, want);
    }
    // A filter retuned every control block (a path sweeping from 1 to 400 m) stays bounded and finite.
    {
        syn::Emitter e;
        e.Init(kFs, 400.0f, 1);
        Rng rng;
        double worst = 0;
        bool finite = true;
        for (int b = 0; b < 3000; ++b) {
            double r = 1 + 399.0 * b / 3000;
            e.Aim(0, (float)(r / c * kFs), (float)(1 / r), 64, false);
            e.Filter(0, 0, (float)(49100.0 / std::sqrt(r)));
            e.Filter(0, 1, b % 2 ? 3000.0f : 0.0f);   // switched on and off every block
            for (int k = 0; k < 64; ++k) {
                e.Push(rng.Bi());
                float y = e.Read(0);
                finite = finite && std::isfinite(y);
                worst = std::max(worst, (double)std::fabs(y));
            }
        }
        Check(finite && worst < 1.5, "retuned filters: peak %.3f (want < %.1f), finite", worst, 1.5);
    }
}

// The receiver's fractional travel time alone must not dull bright sources as
// the listener moves. Exercise table interpolation, integer delays and ring wrap.
void ReceiverBandwidth()
{
    syn::Emitter e;
    e.Init(kFs, 0.1f, 1);
    double worst = 0, half16 = 0;
    for (int p = 0; p <= 30; ++p) {
        const float delay = e.MaxDelay() - 1 + p / 30.0f;
        e.Aim(0, delay, 1, 0, true);
        std::vector<float> h(64);
        for (int k = 0; k < 64; ++k) {
            e.Push(k == 0 ? 1.0f : 0.0f);
            h[k] = e.Read(0);
        }
        for (int f = 0; f <= 16000; f += 250) {
            double db = 20 * std::log10(std::abs(Dft(h, f)));
            worst = std::max(worst, std::fabs(db));
            if (p == 15 && f == 16000) half16 = db;
        }
    }
    Check(worst < 0.2, "receiver passband through 16 kHz: worst %.3f dB (half-sample at 16 kHz %+.3f dB)", worst, half16);
}

// The absorb directive's element: little loss at 100 Hz, hiDb at 3 kHz.
void AbsorberLoss()
{
    Absorber a;
    a.Set(12.0f, kFs);
    std::vector<float> h;
    for (int k = 0; k < 8192; ++k) h.push_back(a.Run(k == 0 ? 1.0f : 0.0f));
    double lo = 20 * std::log10(std::abs(Dft(h, 100))), hi = 20 * std::log10(std::abs(Dft(h, 3000)));
    Check(lo > -1.0 && std::fabs(hi + 12) < 1.5, "absorber: %.2f dB at 100 Hz, %.2f dB at 3 kHz (want ~-12)", lo, hi);
}

void CameraAgcCheck()
{
    // Amount 0 is a bit-for-bit pass-through.
    {
        CameraAgc agc;
        agc.Set(kFs);
        Rng r;
        double maxDiff = 0;
        for (int k = 0; k < 4800; ++k) {
            float x = 0.1f * r.Bi(), l = x, rr = x;
            agc.Run(l, rr, 0.0f);
            maxDiff = std::max(maxDiff, (double)std::fabs(l - x));
        }
        Check(maxDiff == 0, "camera AGC off: max diff %g (want %.0f)", maxDiff, 0.0);
    }
    // A distant (-44 dBFS) engine tone is lifted substantially, while a close (-20 dBFS) pass stays near 0 dB.
    auto measureGainDb = [](float inRms) {
        CameraAgc agc;
        agc.Set(kFs);
        const float amp = inRms * 1.41421356f;
        double inSq = 0, outSq = 0;
        for (int k = 0; k < 48000; ++k) {
            float s = amp * std::sin(2.0f * kPi * 600.0f * k / kFs);
            float l = s, r = s;
            agc.Run(l, r, 1.0f);
            if (k >= 24000) { inSq += (double)s * s; outSq += (double)l * l; }
        }
        return 10.0 * std::log10(outSq / inSq);
    };
    double farGain = measureGainDb(std::pow(10.0f, -44.0f / 20.0f));
    double nearGain = measureGainDb(std::pow(10.0f, -18.0f / 20.0f));
    Check(farGain > 12.0 && farGain <= 15.5, "camera AGC at -44 dBFS: %+.2f dB (want +12..+15.5, cap %.0f)", farGain, 15.0);
    Check(std::fabs(nearGain) < 1.0, "camera AGC at -18 dBFS: %+.2f dB (want near %.0f)", nearGain, 0.0);
}

int main()
{
    OpenEnd();
    Tuning();
    Wall();
    Gauss();
    LoudnessComp();
    ReceiverPaths();
    ReceiverBandwidth();
    AbsorberLoss();
    CameraAgcCheck();
    printf(g_fail ? "%d check(s) FAILED\n" : "all checks passed\n", g_fail);
    return g_fail ? 1 : 0;
}
