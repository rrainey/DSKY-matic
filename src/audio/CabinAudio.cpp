#include "CabinAudio.h"
#include "SoundManager.h"

#include <AL/al.h>
#include <AL/alc.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace dso {

namespace {

constexpr double kPi        = 3.14159265358979323846;
constexpr double kTwoPi     = 2.0 * kPi;
constexpr int    kSampleRate = 44100;
constexpr int    kBufSamples = 1024;   // ~23.2 ms per streaming buffer
constexpr int    kNumBuffers = 4;      // ~93 ms total ring headroom

static inline double clampd(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}
static inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}
static inline double smoothstep(double e0, double e1, double x) {
    double t = clampd((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

static double eval_table(const double *xs, const double *ys, int n, double x) {
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    for (int i = 0; i + 1 < n; ++i) {
        if (x <= xs[i + 1]) {
            double u = (x - xs[i]) / (xs[i + 1] - xs[i]);
            return ys[i] + u * (ys[i + 1] - ys[i]);
        }
    }
    return ys[n - 1];
}

// 1976 U.S. Standard Atmosphere density & speed of sound for dynamic pressure q
struct AtmoState {
    double density_kgm3;
    double sound_speed_mps;
};

static AtmoState standard_atmosphere(double alt_m) {
    if (alt_m < 0.0) alt_m = 0.0;
    constexpr double g0 = 9.80665;
    constexpr double R  = 287.05287;
    struct Layer { double h_b, T_b, L, P_b; };
    static constexpr Layer kLayers[] = {
        {     0.0, 288.15, -0.0065, 101325.0      },
        { 11000.0, 216.65,  0.0,     22632.06     },
        { 20000.0, 216.65,  0.0010,   5474.889    },
        { 32000.0, 228.65,  0.0028,    868.0187   },
        { 47000.0, 270.65,  0.0,       110.9063   },
        { 51000.0, 270.65, -0.0028,     66.93887  },
        { 71000.0, 214.65, -0.0020,      3.95642  },
        { 86000.0, 186.95,  0.0,         0.37338  },
    };
    constexpr int N = sizeof(kLayers) / sizeof(kLayers[0]);
    int idx = 0;
    for (int i = N - 1; i >= 0; --i) {
        if (alt_m >= kLayers[i].h_b) { idx = i; break; }
    }
    const Layer &ly = kLayers[idx];
    double dh = alt_m - ly.h_b;
    double T  = std::max(140.0, ly.T_b + ly.L * dh);
    double P  = (std::abs(ly.L) < 1e-12)
                ? ly.P_b * std::exp(-g0 * dh / (R * ly.T_b))
                : ly.P_b * std::pow(T / ly.T_b, -g0 / (R * ly.L));
    double rho = P / (R * T);
    double a   = std::sqrt(1.4 * R * T);
    return {rho, a};
}

// Exact propulsion curves from saturn_ib_stack.c
static double h1_cutoff_throttle(double dt_sec) {
    static constexpr double xs[4] = {0.0, 0.2, 0.3, 0.5};
    static constexpr double ys[4] = {1.0, 0.05, 0.03, 0.0};
    return eval_table(xs, ys, 4, dt_sec);
}

static double retro_throttle(double dt_sec) {
    static constexpr double xs[12] = {
        0.0, 0.02, 0.1, 0.7, 1.0, 1.1, 1.2, 1.4, 1.46, 1.6, 1.8, 2.7
    };
    static constexpr double ys[12] = {
        0.0, 170e3, 180e3, 172e3, 167e3, 160e3, 158e3, 157e3, 157e3, 75e3, 25e3, 0.0
    };
    if (dt_sec < 0.0 || dt_sec > 2.7) return 0.0;
    return clampd(eval_table(xs, ys, 12, dt_sec) / 180e3, 0.0, 1.0);
}

static double ullage_throttle(double dt_sec) {
    static constexpr double xs[11] = {
        0.0, 0.2, 0.25, 0.7, 1.7, 2.7, 3.7, 4.0, 5.2, 6.0, 9.7
    };
    static constexpr double ys[11] = {
        0.0, 15500.0, 17000.0, 16500.0, 16300.0, 16200.0, 14500.0, 9000.0, 2500.0, 1800.0, 0.0
    };
    if (dt_sec < 0.0 || dt_sec > 9.7) return 0.0;
    return clampd(eval_table(xs, ys, 11, dt_sec) / 17000.0, 0.0, 1.0);
}

static double j2_throttle(double ign_dt, bool cutoff, double cutoff_dt) {
    if (ign_dt < 0.0) return 0.0;
    constexpr double kPeak = 1005382.6012595629;
    static constexpr double t_in[10] = {
        147.26, 148.58, 151.50, 151.98, 155.00, 159.18,
        440.00, 460.00, 477.00, 480.00
    };
    static constexpr double f_out[10] = {
        0.0, 0.0, 748098.2, 866037.2, 880691.4, kPeak,
        kPeak, 959550.7, 809715.5, 783274.0
    };
    static constexpr double dec_t[10] = {0.0, 0.15, 0.20, 0.24, 0.30, 0.50, 0.75, 1.0, 1.5, 2.0};
    static constexpr double dec_y[10] = {1.0, 1.00, 0.85, 0.30, 0.07, 0.033, 0.02, 0.013, 0.007, 0.0};
    double nom = eval_table(t_in, f_out, 10, ign_dt + 147.26) / kPeak;
    double dec = (cutoff && cutoff_dt >= 0.0) ? eval_table(dec_t, dec_y, 10, cutoff_dt) : 1.0;
    return clampd(nom * dec, 0.0, 1.0);
}

// Fast deterministic PRNG + white/pink/brown noise generator
struct NoiseGen {
    std::uint32_t state = 0x19681011u;
    double b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
    double brown = 0.0;

    inline double white() {
        std::uint32_t x = state;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        state = x;
        return static_cast<double>(static_cast<std::int32_t>(x)) * (1.0 / 2147483648.0);
    }

    // Paul Kellet's refined 7-stage pink noise (-3 dB/oct)
    inline double pink() {
        double w = white();
        b0 = 0.99886 * b0 + w * 0.0555179;
        b1 = 0.99332 * b1 + w * 0.0750759;
        b2 = 0.96900 * b2 + w * 0.1538520;
        b3 = 0.86650 * b3 + w * 0.3104856;
        b4 = 0.55000 * b4 + w * 0.5329522;
        b5 = -0.7616 * b5 - w * 0.0168980;
        double out = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362) * 0.14;
        b6 = w * 0.115926;
        return out;
    }

    inline double next_brown(double w) {
        brown = (brown + 0.022 * w) / 1.022;
        return brown * 3.6;
    }
};

// Direct Form II Transposed Biquad Filter (Audio EQ Cookbook)
struct Biquad {
    double b0 = 1.0, b1 = 0.0, b2 = 0.0;
    double a1 = 0.0, a2 = 0.0;
    double z1 = 0.0, z2 = 0.0;

    void set_lowpass(double fc, double q, double sr = kSampleRate) {
        fc = clampd(fc, 16.0, sr * 0.42);
        q  = clampd(q, 0.35, 10.0);
        double w0 = kTwoPi * fc / sr;
        double cw = std::cos(w0), sw = std::sin(w0);
        double alpha = sw / (2.0 * q);
        double inv_a0 = 1.0 / (1.0 + alpha);
        b0 = ((1.0 - cw) * 0.5) * inv_a0;
        b1 = (1.0 - cw) * inv_a0;
        b2 = b0;
        a1 = (-2.0 * cw) * inv_a0;
        a2 = (1.0 - alpha) * inv_a0;
    }

    // Constant 0 dB peak gain bandpass
    void set_bandpass(double fc, double q, double sr = kSampleRate) {
        fc = clampd(fc, 18.0, sr * 0.42);
        q  = clampd(q, 0.35, 12.0);
        double w0 = kTwoPi * fc / sr;
        double cw = std::cos(w0), sw = std::sin(w0);
        double alpha = sw / (2.0 * q);
        double inv_a0 = 1.0 / (1.0 + alpha);
        b0 = alpha * inv_a0;
        b1 = 0.0;
        b2 = -alpha * inv_a0;
        a1 = (-2.0 * cw) * inv_a0;
        a2 = (1.0 - alpha) * inv_a0;
    }

    void set_highpass(double fc, double q, double sr = kSampleRate) {
        fc = clampd(fc, 12.0, sr * 0.42);
        q  = clampd(q, 0.35, 10.0);
        double w0 = kTwoPi * fc / sr;
        double cw = std::cos(w0), sw = std::sin(w0);
        double alpha = sw / (2.0 * q);
        double inv_a0 = 1.0 / (1.0 + alpha);
        b0 = ((1.0 + cw) * 0.5) * inv_a0;
        b1 = -(1.0 + cw) * inv_a0;
        b2 = b0;
        a1 = (-2.0 * cw) * inv_a0;
        a2 = (1.0 - alpha) * inv_a0;
    }

    inline double process(double x) {
        double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// Damped low-frequency structural thump/clunk voice (for valves, ignition pairs,
// hold-down release, pyros, and muffled APS solenoid thuds).
struct ThumpVoice {
    bool   active = false;
    double t      = 0.0;
    double dur    = 0.15;
    double f0     = 80.0;
    double f1     = 30.0;
    double amp    = 0.0;
    double phase  = 0.0;
    double noise_mix = 0.25;

    void trigger(double start_hz, double end_hz, double duration_s,
                 double amplitude, double n_mix = 0.25) {
        active    = true;
        t         = 0.0;
        dur       = std::max(0.015, duration_s);
        f0        = start_hz;
        f1        = end_hz;
        amp       = amplitude;
        phase     = 0.0;
        noise_mix = n_mix;
    }

    inline double step(double dt, double pink_n) {
        if (!active) return 0.0;
        double u = t / dur;
        if (u >= 1.0) { active = false; return 0.0; }
        double freq = f0 * std::pow(f1 / f0, u);
        phase += kTwoPi * freq * dt;
        double att = (t < 0.004) ? (t / 0.004) : 1.0;
        double env = att * std::exp(-5.0 * u);
        t += dt;
        return amp * env * (std::sin(phase) + noise_mix * pink_n);
    }
};

}  // namespace

struct CabinAudio::Impl {
    bool   ready = false;
    bool   muted = false;
    ALuint source = 0;
    ALuint buffers[kNumBuffers] = {0, 0, 0, 0};

    CabinAudioGains gains;
    CabinAudioGains smooth_gains;
    std::array<float, static_cast<int>(CabinChannel::Count)> activity{};

    // Test/audition states
    double test_deluge_rem   = 0.0;
    double test_h1_start_t   = -1.0;  // runs 0..3.6 s
    bool   test_h1_burn      = false;
    bool   test_aero         = false;
    double test_retro_t      = -1.0;  // runs 0..3.4 s
    bool   test_j2_burn      = false;
    double test_aps_rem      = 0.0;

    // Telemetry for mixer UI readout
    double q_pa = 0.0;
    double mach = 0.0;

    // DSP oscillators & filters
    NoiseGen rng;
    double ph_400     = 0.0;
    double ph_fan     = 0.0;
    double ph_h1_b1   = 0.0, ph_h1_b2 = 0.0, ph_h1_b3 = 0.0;
    double ph_j2_1    = 0.0, ph_j2_2  = 0.0;
    double ph_del_lfo = 0.0;
    double crackle_env = 0.0;

    // Filter bank
    Biquad lp_fan, bp_fan;
    Biquad lp_deluge, bp_deluge;
    Biquad bp_start_flow, bp_start_turbo;
    Biquad lp_h1_sub, bp_h1_lowmid, bp_h1_mid, hp_dc;
    Biquad bp_aero_main, bp_aero_transonic;
    Biquad lp_solid, bp_solid;
    Biquad lp_j2_hum, bp_j2_bleed;
    Biquad bp_aps, lp_aps;

    // Smoothed continuous envelopes (in synthesis domain)
    double env_deluge     = 0.0;
    double env_h1         = 0.0;
    double env_h1_mid_fac = 1.0;
    double env_h1_crackle = 1.0;
    double env_aero       = 0.0;
    double env_transonic  = 0.0;
    double env_solid      = 0.0;
    double env_j2         = 0.0;
    double env_j2_bleed   = 0.0;
    double env_aps        = 0.0;
    double env_start_flow = 0.0;
    double env_start_turb = 0.0;

    // Dynamic filter target frequencies
    double cur_aero_fc    = 140.0;
    double cur_turbo_fc   = 110.0;

    // Transient thump voices (pool of 6 so overlapping clunks/pyros never cut off)
    ThumpVoice thumps[6];
    int next_thump = 0;

    void fire_thump(double f0, double f1, double dur, double amp, double nmix = 0.25) {
        thumps[next_thump].trigger(f0, f1, dur, amp, nmix);
        next_thump = (next_thump + 1) % 6;
    }

    // Edge-detection memory for sim events
    bool         prev_inited   = false;
    double       prev_met      = -100.0;
    bool         prev_liftoff  = false;
    bool         prev_ull_st   = false;
    bool         prev_sep      = false;
    bool         prev_ull_jett = false;
    bool         prev_les_jett = false;
    bool         prev_sivb_ign = false;
    bool         prev_seco     = false;
    std::uint8_t prev_aps_mask = 0;

    // Latest targets computed from sim + audition state
    double tgt_deluge      = 0.0;
    double tgt_h1          = 0.0;
    double tgt_h1_mid_fac  = 1.0;
    double tgt_h1_crackle  = 1.0;
    double tgt_aero        = 0.0;
    double tgt_aero_fc     = 140.0;
    double tgt_transonic   = 0.0;
    double tgt_solid       = 0.0;
    double tgt_j2          = 0.0;
    double tgt_j2_bleed    = 0.0;
    double tgt_aps         = 0.0;
    double tgt_start_flow  = 0.0;
    double tgt_start_turb  = 0.0;
    double tgt_turbo_fc    = 110.0;

    void init_filters() {
        lp_fan.set_lowpass(330.0, 0.707);
        bp_fan.set_bandpass(210.0, 1.4);
        lp_deluge.set_lowpass(165.0, 0.75);
        bp_deluge.set_bandpass(360.0, 0.9);
        bp_start_flow.set_bandpass(310.0, 1.3);
        bp_start_turbo.set_bandpass(120.0, 4.2);
        // H-1 spectral bands calibrated from Apollo-7-33.mp4 (muffled for CM cabin)
        lp_h1_sub.set_lowpass(68.0, 0.85);
        bp_h1_lowmid.set_bandpass(105.0, 0.85);
        bp_h1_mid.set_bandpass(230.0, 0.95);
        hp_dc.set_highpass(20.0, 0.707);
        bp_aero_main.set_bandpass(150.0, 1.2);
        bp_aero_transonic.set_bandpass(72.0, 1.5);
        lp_solid.set_lowpass(195.0, 0.80);
        bp_solid.set_bandpass(125.0, 1.25);
        lp_j2_hum.set_lowpass(165.0, 0.85);
        bp_j2_bleed.set_bandpass(260.0, 1.3);
        // Muffled, lower-frequency APS (significantly deeper than sound.html's 1800 Hz)
        bp_aps.set_bandpass(235.0, 1.05);
        lp_aps.set_lowpass(360.0, 0.75);
    }

    void update_targets(const CabinAudioSimState &st, double dt_frame) {
        // Detect rising edges for one-shot structural clunks & pyros
        if (!prev_inited) {
            prev_inited   = true;
            prev_met      = st.met_sec;
            prev_liftoff  = st.liftoff;
            prev_ull_st   = st.ullage_start;
            prev_sep      = st.stage_sep;
            prev_ull_jett = st.ullage_jettison;
            prev_les_jett = st.les_jettison;
            prev_sivb_ign = st.sivb_ign;
            prev_seco     = st.sivb_cutoff;
            prev_aps_mask = st.aps_mask;
        }

        const double met = st.met_sec;
        auto crossed = [&](double t_ev) {
            return (prev_met < t_ev && met >= t_ev && (met - prev_met) < 1.0);
        };

        // H-1 engine start sequence transient clunks (T-3.05 .. T+0.0 s)
        if (crossed(-3.05)) fire_thump(68.0, 28.0, 0.14, 0.55 * gains[CabinChannel::H1Start], 0.30);
        if (crossed(-2.82)) fire_thump(62.0, 26.0, 0.14, 0.50 * gains[CabinChannel::H1Start], 0.30);
        if (crossed(-2.55)) fire_thump(46.0, 22.0, 0.28, 0.72 * gains[CabinChannel::H1Start], 0.45);
        if (crossed(-2.35)) fire_thump(44.0, 21.0, 0.28, 0.76 * gains[CabinChannel::H1Start], 0.45);
        if (crossed(-2.15)) fire_thump(42.0, 20.0, 0.30, 0.80 * gains[CabinChannel::H1Start], 0.45);
        if (crossed(-1.95)) fire_thump(40.0, 20.0, 0.32, 0.84 * gains[CabinChannel::H1Start], 0.45);
        if (!prev_liftoff && st.liftoff) {
            // Hold-down arm release structural clunk
            fire_thump(95.0, 34.0, 0.16, 0.68 * gains[CabinChannel::H1Start], 0.35);
        }

        // Pyro / staging / jettison structural shock thumps
        if (!prev_ull_st && st.ullage_start) {
            fire_thump(78.0, 28.0, 0.22, 0.75 * gains[CabinChannel::RetroUllage], 0.40);
        }
        if (!prev_sep && st.stage_sep) {
            fire_thump(92.0, 30.0, 0.26, 0.90 * gains[CabinChannel::RetroUllage], 0.45);
        }
        if (!prev_ull_jett && st.ullage_jettison) {
            fire_thump(108.0, 38.0, 0.14, 0.65 * gains[CabinChannel::RetroUllage], 0.35);
        }
        if (!prev_les_jett && st.les_jettison) {
            // LES tower release: 4 frangible bolts (2 squibs each) right above CM
            fire_thump(115.0, 40.0, 0.18, 2.25 * gains[CabinChannel::RetroUllage], 0.35);
        }
        if (!prev_sivb_ign && st.sivb_ign) {
            fire_thump(66.0, 32.0, 0.12, 0.42 * gains[CabinChannel::J2Burn], 0.25);
        }
        if (!prev_seco && st.sivb_cutoff) {
            fire_thump(74.0, 28.0, 0.16, 0.55 * gains[CabinChannel::J2Burn], 0.30);
        }

        // Muffled APS solenoid/ignition thud on any thruster turning ON or OFF
        std::uint8_t aps_on_edge  = static_cast<std::uint8_t>(st.aps_mask & ~prev_aps_mask);
        std::uint8_t aps_off_edge = static_cast<std::uint8_t>(~st.aps_mask & prev_aps_mask);
        if (aps_on_edge != 0) {
            fire_thump(74.0, 34.0, 0.055, 0.62 * gains[CabinChannel::Aps], 0.22);
        }
        if (aps_off_edge != 0) {
            fire_thump(58.0, 28.0, 0.045, 0.42 * gains[CabinChannel::Aps], 0.18);
        }

        prev_met      = met;
        prev_liftoff  = st.liftoff;
        prev_ull_st   = st.ullage_start;
        prev_sep      = st.stage_sep;
        prev_ull_jett = st.ullage_jettison;
        prev_les_jett = st.les_jettison;
        prev_sivb_ign = st.sivb_ign;
        prev_seco     = st.sivb_cutoff;
        prev_aps_mask = st.aps_mask;

        // --- Advance audition timers ---
        if (test_deluge_rem > 0.0) test_deluge_rem = std::max(0.0, test_deluge_rem - dt_frame);
        if (test_aps_rem > 0.0) {
            double prev_rem = test_aps_rem;
            test_aps_rem = std::max(0.0, test_aps_rem - dt_frame);
            if (prev_rem > 0.0 && test_aps_rem == 0.0) {
                fire_thump(58.0, 28.0, 0.045, 0.42 * gains[CabinChannel::Aps], 0.18);
            }
        }
        if (test_h1_start_t >= 0.0) {
            double p = test_h1_start_t;
            test_h1_start_t += dt_frame;
            auto tcross = [&](double ev) { return p < ev && test_h1_start_t >= ev; };
            if (tcross(0.05)) fire_thump(68.0, 28.0, 0.14, 0.55 * gains[CabinChannel::H1Start], 0.30);
            if (tcross(0.28)) fire_thump(62.0, 26.0, 0.14, 0.50 * gains[CabinChannel::H1Start], 0.30);
            if (tcross(0.55)) fire_thump(46.0, 22.0, 0.28, 0.72 * gains[CabinChannel::H1Start], 0.45);
            if (tcross(0.75)) fire_thump(44.0, 21.0, 0.28, 0.76 * gains[CabinChannel::H1Start], 0.45);
            if (tcross(0.95)) fire_thump(42.0, 20.0, 0.30, 0.80 * gains[CabinChannel::H1Start], 0.45);
            if (tcross(1.15)) fire_thump(40.0, 20.0, 0.32, 0.84 * gains[CabinChannel::H1Start], 0.45);
            if (tcross(3.05)) fire_thump(95.0, 34.0, 0.16, 0.68 * gains[CabinChannel::H1Start], 0.35);
            if (test_h1_start_t > 3.6) test_h1_start_t = -1.0;
        }
        if (test_retro_t >= 0.0) {
            test_retro_t += dt_frame;
            if (test_retro_t > 3.4) test_retro_t = -1.0;
        }

        // --- 1. Water Deluge (starts T-5 s, tails off quickly as vehicle rises) ---
        double del = 0.0;
        if (met >= -5.2 && met < 25.0) {
            double ramp = smoothstep(-5.0, -3.4, met);
            double alt_atten = std::exp(-std::max(0.0, st.altitude_m) / 28.0);
            del = ramp * alt_atten;
        }
        if (test_deluge_rem > 0.0) {
            del = std::max(del, std::min(1.0, test_deluge_rem * 1.5));
        }
        tgt_deluge = del;

        // --- 2. H-1 Engine Start Sequence (T-3.1 .. T+0.2 s) ---
        double s_flow = 0.0, s_turb = 0.0, s_tfc = 110.0;
        auto eval_h1_start = [&](double tau) {
            // tau in [0..3.4] corresponding to MET [-3.1..+0.3]
            if (tau >= 0.0 && tau < 3.4) {
                s_flow = std::max(s_flow, smoothstep(0.0, 0.45, tau) * (1.0 - smoothstep(1.2, 2.2, tau)));
                s_turb = std::max(s_turb, smoothstep(0.35, 0.85, tau) * (1.0 - smoothstep(1.8, 3.0, tau)));
                double spin_u = clampd((tau - 0.35) / 1.4, 0.0, 1.0);
                s_tfc = 105.0 + 165.0 * spin_u;
            }
        };
        if (met >= -3.1 && met < 0.4) eval_h1_start(met + 3.1);
        if (test_h1_start_t >= 0.0)   eval_h1_start(test_h1_start_t);
        tgt_start_flow = s_flow;
        tgt_start_turb = s_turb;
        tgt_turbo_fc   = s_tfc;

        // --- 3. H-1 Mainstage 8-Engine Rumble ---
        double th_in = 0.0, th_out = 0.0;
        if (st.liftoff) {
            th_in  = st.ieco ? ((st.ieco_dt_sec >= 0.0) ? h1_cutoff_throttle(st.ieco_dt_sec) : 0.0) : 1.0;
            th_out = st.oeco ? ((st.oeco_dt_sec >= 0.0) ? h1_cutoff_throttle(st.oeco_dt_sec) : 0.0) : 1.0;
        } else if (met >= -2.55) {
            // Staggered hold-down buildup before T-0 liftoff
            double ramp = smoothstep(-2.55, -0.75, met);
            th_in = ramp; th_out = ramp;
        }
        double h1_drive = 0.5 * th_in + 0.5 * th_out;
        // Pad ground-reflection boost near LC-34 + atmospheric mid-frequency coupling
        AtmoState at = standard_atmosphere(st.altitude_m);
        double pad_boost = 1.0 + 0.22 * std::exp(-std::max(0.0, st.altitude_m) / 45.0);
        double mid_fac   = 0.62 + 0.38 * std::pow(clampd(at.density_kgm3 / 1.225, 0.0, 1.0), 0.45);
        double crackle_f = 0.55 + 0.45 * h1_drive; // 8 engines crackle richer than 4 (IECO)

        if (test_h1_start_t >= 0.55) {
            double tr = smoothstep(0.55, 2.35, test_h1_start_t) * (1.0 - smoothstep(3.1, 3.6, test_h1_start_t));
            h1_drive = std::max(h1_drive, tr);
        }
        if (test_h1_burn) {
            h1_drive = 1.0;
            mid_fac  = 0.92;
            crackle_f = 1.0;
        }
        tgt_h1         = clampd(h1_drive * (test_h1_burn ? 1.0 : pad_boost), 0.0, 1.22);
        tgt_h1_mid_fac = mid_fac;
        tgt_h1_crackle = crackle_f;

        // --- 4. Aerodynamic Dynamic Pressure (Max-Q) Rumble ---
        double v_air = (st.liftoff && std::isfinite(st.airspeed_mps)) ? std::max(0.0, st.airspeed_mps) : 0.0;
        q_pa = 0.5 * at.density_kgm3 * v_air * v_air;
        mach = (at.sound_speed_mps > 1.0) ? (v_air / at.sound_speed_mps) : 0.0;
        // AS-205 Max-Q is ~31-34 kPa (~650-710 psf) around MET ~65-75 s
        double q_norm = clampd(q_pa / 32000.0, 0.0, 1.25);
        double aero_drv = std::pow(clampd(q_norm, 0.0, 1.0), 0.72);
        double transonic = std::exp(-std::pow((mach - 1.02) / 0.24, 2.0)) * smoothstep(0.05, 0.35, q_norm);
        if (test_aero) {
            aero_drv  = 0.95;
            transonic = 0.65;
        }
        tgt_aero      = aero_drv;
        tgt_aero_fc   = 115.0 + 460.0 * clampd(aero_drv, 0.0, 1.0);
        tgt_transonic = transonic;

        // --- 5. Muffled Retrorocket & Ullage Solid Motors ---
        double solid_drv = 0.0;
        if (st.ullage_dt_sec >= 0.0 && st.ullage_dt_sec < 9.7) {
            solid_drv = std::max(solid_drv, ullage_throttle(st.ullage_dt_sec));
        }
        if (st.stage_sep && st.sep_dt_sec >= 0.0 && st.sep_dt_sec < 2.7) {
            // S-IB retrorockets attenuate rapidly as S-IB recedes in vacuum
            double rt = retro_throttle(st.sep_dt_sec) * 0.50 * std::exp(-st.sep_dt_sec * 1.15);
            solid_drv = std::max(solid_drv, rt);
        }
        if (test_retro_t >= 0.0) {
            double tt = smoothstep(0.0, 0.15, test_retro_t) * (1.0 - smoothstep(2.1, 3.3, test_retro_t));
            solid_drv = std::max(solid_drv, tt);
        }
        tgt_solid = solid_drv;

        // --- 6. S-IVB J-2 Cryogenic Engine ---
        double j2_drv = 0.0, j2_bld = 0.0;
        if (st.sivb_ign && st.sivb_ign_dt_sec >= 0.0) {
            j2_drv = j2_throttle(st.sivb_ign_dt_sec, st.sivb_cutoff, st.sivb_cutoff_dt_sec);
            j2_bld = smoothstep(0.02, 0.20, st.sivb_ign_dt_sec)
                   * (1.0 - smoothstep(1.25, 1.90, st.sivb_ign_dt_sec));
        }
        if (test_j2_burn) j2_drv = 1.0;
        tgt_j2       = j2_drv;
        tgt_j2_bleed = j2_bld;

        // --- 7. Muffled S-IVB APS Thrusters ---
        int n_aps = 0;
        for (int k = 0; k < 6; ++k) {
            if ((st.aps_mask & (1u << k)) != 0) n_aps++;
        }
        double aps_drv = (n_aps > 0) ? std::min(1.0, 0.78 + 0.14 * (n_aps - 1)) : 0.0;
        if (test_aps_rem > 0.0) aps_drv = 1.0;
        tgt_aps = aps_drv;

        // Update UI activity indicators
        activity[static_cast<int>(CabinChannel::Master)]      = muted ? 0.0f : gains[CabinChannel::Master];
        activity[static_cast<int>(CabinChannel::Fans)]        = 1.0f;
        activity[static_cast<int>(CabinChannel::Bus400)]      = 1.0f;
        activity[static_cast<int>(CabinChannel::Deluge)]      = static_cast<float>(clampd(tgt_deluge, 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::H1Start)]     = static_cast<float>(clampd(std::max(tgt_start_flow, tgt_start_turb), 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::H1Burn)]      = static_cast<float>(clampd(tgt_h1, 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::Aero)]        = static_cast<float>(clampd(tgt_aero, 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::RetroUllage)] = static_cast<float>(clampd(tgt_solid, 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::J2Burn)]      = static_cast<float>(clampd(std::max(tgt_j2, tgt_j2_bleed * 0.5), 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::Aps)]         = static_cast<float>(clampd(tgt_aps, 0.0, 1.0));
        activity[static_cast<int>(CabinChannel::DskyRelays)]  = clampf(st.dsky_relay_activity, 0.0f, 1.0f);
    }

    void synthesize_block(std::int16_t *out, int n_samples) {
        constexpr double dt = 1.0 / static_cast<double>(kSampleRate);
        // Per-sample smoothing coefficients (zipper-free!)
        constexpr double kGainSlew = 0.0018;
        constexpr double kEnvFast  = 0.0035;
        constexpr double kEnvSlow  = 0.0006;

        // Update swept biquad filters once per 23 ms buffer (completely smooth)
        cur_aero_fc  += 0.18 * (tgt_aero_fc  - cur_aero_fc);
        cur_turbo_fc += 0.22 * (tgt_turbo_fc - cur_turbo_fc);
        bp_aero_main.set_bandpass(cur_aero_fc, 1.15);
        bp_start_turbo.set_bandpass(cur_turbo_fc, 4.2);

        for (int i = 0; i < n_samples; ++i) {
            // Smooth slider gains
            for (int c = 0; c < static_cast<int>(CabinChannel::Count); ++c) {
                smooth_gains.v[c] += static_cast<float>(kGainSlew * (gains.v[c] - smooth_gains.v[c]));
            }

            // Smooth physical envelopes
            env_deluge     += kEnvSlow * (tgt_deluge     - env_deluge);
            env_h1         += kEnvFast * (tgt_h1         - env_h1);
            env_h1_mid_fac += kEnvSlow * (tgt_h1_mid_fac - env_h1_mid_fac);
            env_h1_crackle += kEnvSlow * (tgt_h1_crackle - env_h1_crackle);
            env_aero       += kEnvSlow * (tgt_aero       - env_aero);
            env_transonic  += kEnvSlow * (tgt_transonic  - env_transonic);
            env_solid      += kEnvFast * (tgt_solid      - env_solid);
            env_j2         += kEnvFast * (tgt_j2         - env_j2);
            env_j2_bleed   += kEnvFast * (tgt_j2_bleed   - env_j2_bleed);
            env_start_flow += kEnvFast * (tgt_start_flow - env_start_flow);
            env_start_turb += kEnvFast * (tgt_start_turb - env_start_turb);
            // Crisp APS attack (~8 ms) and slightly slower muffled release (~26 ms)
            double aps_k = (tgt_aps > env_aps) ? 0.0085 : 0.0022;
            env_aps += aps_k * (tgt_aps - env_aps);

            // Base noise sources
            const double w     = rng.white();
            const double p     = rng.pink();
            const double br    = rng.next_brown(w);

            // 1. Cabin & ECS Fans (filtered brown duct air + soft 180/360 Hz blade hum)
            ph_fan += kTwoPi * 180.0 * dt;
            if (ph_fan > kTwoPi) ph_fan -= kTwoPi;
            double s_fan = (lp_fan.process(br * 0.85 + p * 0.25)
                            + 0.22 * bp_fan.process(p)
                            + 0.032 * std::sin(ph_fan)
                            + 0.012 * std::sin(2.0 * ph_fan))
                           * smooth_gains[CabinChannel::Fans];

            // 2. 400 Hz Static-Inverter AC Power Bus Hum (warm band-limited harmonics)
            ph_400 += kTwoPi * 400.0 * dt;
            if (ph_400 > kTwoPi) ph_400 -= kTwoPi;
            double s_400 = (0.58 * std::sin(ph_400)
                            + 0.24 * std::sin(2.0 * ph_400)
                            + 0.11 * std::sin(3.0 * ph_400)
                            + 0.04 * std::sin(4.0 * ph_400))
                           * smooth_gains[CabinChannel::Bus400];

            // 3. Pad Water Deluge System (T-5 s, muffled thundering cascade + spray)
            double s_deluge = 0.0;
            if (env_deluge > 1e-4) {
                ph_del_lfo += kTwoPi * 2.3 * dt;
                if (ph_del_lfo > kTwoPi) ph_del_lfo -= kTwoPi;
                double surge = 0.88 + 0.12 * std::sin(ph_del_lfo);
                s_deluge = (0.65 * lp_deluge.process(br) + 0.55 * bp_deluge.process(p))
                           * surge * env_deluge * smooth_gains[CabinChannel::Deluge];
            }

            // 4. H-1 Engine Start Sequence (propellant rush + muffled turbopump spin-up)
            double s_h1_start = 0.0;
            if (env_start_flow > 1e-4 || env_start_turb > 1e-4) {
                double flow_s  = bp_start_flow.process(p) * 0.70 * env_start_flow;
                double turbo_s = bp_start_turbo.process(w) * 1.45 * env_start_turb;
                s_h1_start = (flow_s + turbo_s) * smooth_gains[CabinChannel::H1Start];
            }

            // 5. H-1 8-Engine Cluster Rumble (sub-bass 30-70 Hz + low-mid thunder
            //    + 8-engine shock-cell acoustic beating & crackle, muffled for cabin)
            double s_h1 = 0.0;
            if (env_h1 > 1e-4) {
                ph_h1_b1 += kTwoPi * 6.2  * dt; if (ph_h1_b1 > kTwoPi) ph_h1_b1 -= kTwoPi;
                ph_h1_b2 += kTwoPi * 11.4 * dt; if (ph_h1_b2 > kTwoPi) ph_h1_b2 -= kTwoPi;
                ph_h1_b3 += kTwoPi * 17.3 * dt; if (ph_h1_b3 > kTwoPi) ph_h1_b3 -= kTwoPi;
                double beat = 0.82
                            + 0.11 * std::sin(ph_h1_b1)
                            + 0.08 * std::sin(ph_h1_b2)
                            + 0.06 * std::sin(ph_h1_b3);

                // Irregular supersonic shock-cell "crackle" burst modulator
                double burst_in = (std::abs(w) > 0.86) ? (std::abs(w) - 0.86) * 7.0 : 0.0;
                crackle_env = crackle_env * 0.993 + burst_in * 0.16;
                double crackle_mod = 0.78 + 0.55 * env_h1_crackle * std::min(1.4, crackle_env);

                double sub    = lp_h1_sub.process(br * 1.35) * 1.45 * beat;
                double lowmid = bp_h1_lowmid.process(p * 1.45 + br * 0.55) * 1.15 * crackle_mod;
                double mid    = bp_h1_mid.process(p) * 0.55 * env_h1_mid_fac * crackle_mod;
                s_h1 = (sub + lowmid + mid) * env_h1 * smooth_gains[CabinChannel::H1Burn];
            }

            // 6. Aerodynamic Airflow & Transonic Max-Q Buffet Rumble
            double s_aero = 0.0;
            if (env_aero > 1e-4 || env_transonic > 1e-4) {
                double main_a = bp_aero_main.process(p * 1.25 + w * 0.35) * 0.95 * env_aero;
                double trans  = bp_aero_transonic.process(br * 1.2) * 0.85 * env_transonic;
                s_aero = (main_a + trans) * smooth_gains[CabinChannel::Aero];
            }

            // 7. Muffled Retrorocket & Ullage Solid Motors
            double s_solid = 0.0;
            if (env_solid > 1e-4) {
                double sol = 0.72 * lp_solid.process(br) + 0.65 * bp_solid.process(p);
                s_solid = sol * env_solid * smooth_gains[CabinChannel::RetroUllage];
            }

            // 8. S-IVB J-2 Cryogenic LH2/LOX Engine (bleed whisper + smooth vacuum hum)
            double s_j2 = 0.0;
            if (env_j2 > 1e-4 || env_j2_bleed > 1e-4) {
                ph_j2_1 += kTwoPi * 92.0  * dt; if (ph_j2_1 > kTwoPi) ph_j2_1 -= kTwoPi;
                ph_j2_2 += kTwoPi * 142.0 * dt; if (ph_j2_2 > kTwoPi) ph_j2_2 -= kTwoPi;
                double hum = lp_j2_hum.process(p * 0.85 + br * 0.45) * 0.92
                           + (0.075 * std::sin(ph_j2_1) + 0.045 * std::sin(ph_j2_2));
                double bld = bp_j2_bleed.process(p) * 0.45 * env_j2_bleed;
                s_j2 = (hum * env_j2 + bld) * smooth_gains[CabinChannel::J2Burn];
            }

            // 9. Muffled Low-Frequency S-IVB APS Thrusters
            double s_aps = 0.0;
            if (env_aps > 1e-4) {
                double puff = lp_aps.process(bp_aps.process(p * 1.4 + br * 0.45)) * 1.35;
                s_aps = puff * env_aps * smooth_gains[CabinChannel::Aps];
            }

            // 10. Active transient structural thump / clunk / pyro voices
            double s_thumps = 0.0;
            for (int t_i = 0; t_i < 6; ++t_i) {
                if (thumps[t_i].active) s_thumps += thumps[t_i].step(dt, p);
            }

            double mix = s_fan + s_400 + s_deluge + s_h1_start + s_h1
                       + s_aero + s_solid + s_j2 + s_aps + s_thumps;
            mix = hp_dc.process(mix);
            mix *= muted ? 0.0 : static_cast<double>(smooth_gains[CabinChannel::Master]);

            // Gentle analog-style tanh soft limiter (prevents harsh digital clipping)
            double limited = std::tanh(mix * 0.92);
            out[i] = static_cast<std::int16_t>(clampd(limited * 32000.0, -32767.0, 32767.0));
        }
    }
};

CabinAudio::CabinAudio() : m_impl(std::make_unique<Impl>()) {}
CabinAudio::~CabinAudio() { shutdown(); }

bool CabinAudio::init() {
    if (m_impl->ready) return true;
    SoundManager *sm = GetSoundManager();
    if (!sm || !sm->IsReady()) {
        std::fprintf(stderr, "cabin_audio: SoundManager not ready — running silent\n");
        return false;
    }

    m_impl->init_filters();

    alGetError();
    alGenSources(1, &m_impl->source);
    alGenBuffers(kNumBuffers, m_impl->buffers);
    if (alGetError() != AL_NO_ERROR || m_impl->source == 0) {
        std::fprintf(stderr, "cabin_audio: failed to allocate OpenAL streaming source\n");
        shutdown();
        return false;
    }

    alSourcef(m_impl->source, AL_PITCH, 1.0f);
    alSourcef(m_impl->source, AL_GAIN,  1.0f);
    alSourcei(m_impl->source, AL_SOURCE_RELATIVE, AL_TRUE);
    alSource3f(m_impl->source, AL_POSITION, 0.0f, 0.0f, 0.0f);

    // Prime all ring buffers with initial cabin ambiance and start playback
    std::int16_t pcm[kBufSamples];
    for (int i = 0; i < kNumBuffers; ++i) {
        m_impl->synthesize_block(pcm, kBufSamples);
        alBufferData(m_impl->buffers[i], AL_FORMAT_MONO16,
                     pcm, static_cast<ALsizei>(sizeof(pcm)), kSampleRate);
    }
    alSourceQueueBuffers(m_impl->source, kNumBuffers, m_impl->buffers);
    alSourcePlay(m_impl->source);

    m_impl->ready = true;
    std::fprintf(stderr, "cabin_audio: OpenAL procedural CM cabin synthesizer active (%d Hz)\n",
                 kSampleRate);
    return true;
}

void CabinAudio::shutdown() {
    if (!m_impl) return;
    if (m_impl->source) {
        alSourceStop(m_impl->source);
        ALint queued = 0;
        alGetSourcei(m_impl->source, AL_BUFFERS_QUEUED, &queued);
        while (queued-- > 0) {
            ALuint b = 0;
            alSourceUnqueueBuffers(m_impl->source, 1, &b);
        }
        alDeleteSources(1, &m_impl->source);
        m_impl->source = 0;
    }
    if (m_impl->buffers[0]) {
        alDeleteBuffers(kNumBuffers, m_impl->buffers);
        for (int i = 0; i < kNumBuffers; ++i) m_impl->buffers[i] = 0;
    }
    m_impl->ready = false;
}

bool CabinAudio::is_ready() const { return m_impl && m_impl->ready; }

void CabinAudio::update(const CabinAudioSimState &st) {
    if (!m_impl) return;
    // Update targets & activity even when OpenAL is silent (so UI meters work)
    m_impl->update_targets(st, 1.0 / 60.0);
    if (!m_impl->ready) return;

    ALint processed = 0;
    alGetSourcei(m_impl->source, AL_BUFFERS_PROCESSED, &processed);
    std::int16_t pcm[kBufSamples];
    while (processed-- > 0) {
        ALuint buf = 0;
        alSourceUnqueueBuffers(m_impl->source, 1, &buf);
        m_impl->synthesize_block(pcm, kBufSamples);
        alBufferData(buf, AL_FORMAT_MONO16,
                     pcm, static_cast<ALsizei>(sizeof(pcm)), kSampleRate);
        alSourceQueueBuffers(m_impl->source, 1, &buf);
    }

    // Recover gracefully if an OS stall caused the ring buffer to underrun
    ALint state = 0;
    alGetSourcei(m_impl->source, AL_SOURCE_STATE, &state);
    if (state != AL_PLAYING) {
        alSourcePlay(m_impl->source);
    }
}

CabinAudioGains       &CabinAudio::gains()       { return m_impl->gains; }
const CabinAudioGains &CabinAudio::gains() const { return m_impl->gains; }

void CabinAudio::set_muted(bool muted) { m_impl->muted = muted; }
bool CabinAudio::is_muted() const      { return m_impl->muted; }

void CabinAudio::trigger_test(CabinChannel ch) {
    switch (ch) {
        case CabinChannel::Deluge:
            m_impl->test_deluge_rem = (m_impl->test_deluge_rem > 0.0) ? 0.0 : 3.5;
            break;
        case CabinChannel::H1Start:
            m_impl->test_h1_start_t = (m_impl->test_h1_start_t >= 0.0) ? -1.0 : 0.0;
            break;
        case CabinChannel::H1Burn:
            m_impl->test_h1_burn = !m_impl->test_h1_burn;
            break;
        case CabinChannel::Aero:
            m_impl->test_aero = !m_impl->test_aero;
            break;
        case CabinChannel::RetroUllage:
            if (m_impl->test_retro_t >= 0.0) {
                m_impl->test_retro_t = -1.0;
            } else {
                m_impl->test_retro_t = 0.0;
                m_impl->fire_thump(92.0, 30.0, 0.26,
                                   0.90 * m_impl->gains[CabinChannel::RetroUllage], 0.45);
            }
            break;
        case CabinChannel::J2Burn:
            m_impl->test_j2_burn = !m_impl->test_j2_burn;
            break;
        case CabinChannel::Aps:
            m_impl->test_aps_rem = 0.26;
            m_impl->fire_thump(74.0, 34.0, 0.055,
                               0.62 * m_impl->gains[CabinChannel::Aps], 0.22);
            break;
        default:
            break;
    }
}

bool CabinAudio::is_test_active(CabinChannel ch) const {
    switch (ch) {
        case CabinChannel::Deluge:      return m_impl->test_deluge_rem > 0.0;
        case CabinChannel::H1Start:     return m_impl->test_h1_start_t >= 0.0;
        case CabinChannel::H1Burn:      return m_impl->test_h1_burn;
        case CabinChannel::Aero:        return m_impl->test_aero;
        case CabinChannel::RetroUllage: return m_impl->test_retro_t >= 0.0;
        case CabinChannel::J2Burn:      return m_impl->test_j2_burn;
        case CabinChannel::Aps:         return m_impl->test_aps_rem > 0.0;
        default:                        return false;
    }
}

void CabinAudio::stop_all_tests() {
    m_impl->test_deluge_rem = 0.0;
    m_impl->test_h1_start_t = -1.0;
    m_impl->test_h1_burn    = false;
    m_impl->test_aero       = false;
    m_impl->test_retro_t    = -1.0;
    m_impl->test_j2_burn    = false;
    m_impl->test_aps_rem    = 0.0;
}

float CabinAudio::channel_activity(CabinChannel ch) const {
    return m_impl->activity[static_cast<int>(ch)];
}

double CabinAudio::dynamic_pressure_pa() const { return m_impl->q_pa; }
double CabinAudio::mach_number() const         { return m_impl->mach; }

const char *CabinAudio::channel_name(CabinChannel ch) {
    switch (ch) {
        case CabinChannel::Master:      return "MASTER GAIN";
        case CabinChannel::Fans:        return "CABIN & ECS FANS";
        case CabinChannel::Bus400:      return "400 HZ INVERTER";
        case CabinChannel::Deluge:      return "PAD WATER DELUGE";
        case CabinChannel::H1Start:     return "H-1 START SEQ";
        case CabinChannel::H1Burn:      return "H-1 8-ENG RUMBLE";
        case CabinChannel::Aero:        return "AERO / MAX-Q";
        case CabinChannel::RetroUllage: return "RETRO & ULLAGE";
        case CabinChannel::J2Burn:      return "S-IVB J-2 ENGINE";
        case CabinChannel::Aps:         return "S-IVB APS JETS";
        case CabinChannel::DskyRelays:  return "DSKY RELAYS";
        default:                        return "";
    }
}

float CabinAudio::channel_max(CabinChannel ch) {
    switch (ch) {
        case CabinChannel::Bus400:     return 0.15f;
        case CabinChannel::Fans:       return 0.60f;
        case CabinChannel::DskyRelays: return 1.00f;
        default:                       return 1.25f;
    }
}

bool CabinAudio::channel_has_test(CabinChannel ch) {
    switch (ch) {
        case CabinChannel::Deluge:
        case CabinChannel::H1Start:
        case CabinChannel::H1Burn:
        case CabinChannel::Aero:
        case CabinChannel::RetroUllage:
        case CabinChannel::J2Burn:
        case CabinChannel::Aps:
        case CabinChannel::DskyRelays:
            return true;
        default:
            return false;
    }
}

void CabinAudio::log_gains() const {
    std::fprintf(stderr, "\n=== CabinAudioGains (current mixer values) ===\n");
    for (int i = 0; i < static_cast<int>(CabinChannel::Count); ++i) {
        auto ch = static_cast<CabinChannel>(i);
        std::fprintf(stderr, "  %-18s = %.3ff\n", channel_name(ch), m_impl->gains.v[i]);
    }
    std::fprintf(stderr, "==============================================\n");
}

}  // namespace dso
