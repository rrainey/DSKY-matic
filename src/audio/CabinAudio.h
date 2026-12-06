#pragma once

/*
 * Procedural Apollo Command Module cabin ambient audio synthesizer.
 *
 * Streams real-time 44.1 kHz PCM buffers through OpenAL (using the active
 * dso::SoundManager context; gracefully runs silent if OpenAL is unavailable).
 * Models the undistorted CM interior acoustic environment across the full
 * AS-205 Saturn IB ascent and orbital insertion:
 *   - Cabin & ECS fans / glycol pumps
 *   - 400 Hz static-inverter AC power bus hum
 *   - LC-34 pad water deluge system (T-5 s, tailing off with altitude)
 *   - H-1 engine start sequence (T-3 s valves, propellant flow, turbopump
 *     spin-up, staggered ignition thumps, hold-down release clunk)
 *   - H-1 8-engine cluster low/mid-frequency rumble & acoustic beating
 *     (calibrated from Apollo-7-33.mp4 spectral analysis, muffled through
 *     the Command Module hull; drops to 4 engines at IECO, off at MECO)
 *   - Aerodynamic boundary-layer & transonic Max-Q airflow rumble driven by
 *     physical dynamic pressure q = 0.5 * rho(h) * v_air^2
 *   - Muffled S-IB retrorockets, S-IVB solid ullage motors, & pyro shock
 *     thumps (stage sep, ullage jettison, LES jettison)
 *   - S-IVB J-2 cryogenic chilldown bleed, smooth mainstage structural hum,
 *     PU mixture-ratio shift, and SECO shutdown
 *   - Muffled, low-frequency S-IVB APS hypergolic thruster thuds & puffs
 */

#include <cstdint>
#include <memory>

namespace dso {

enum class CabinChannel : int {
    Master = 0,
    Fans,
    Bus400,
    Deluge,
    H1Start,
    H1Burn,
    Aero,
    RetroUllage,
    J2Burn,
    Aps,
    DskyRelays,
    Count
};

struct CabinAudioGains {
    float v[static_cast<int>(CabinChannel::Count)];

    CabinAudioGains() { reset_defaults(); }

    void reset_defaults() {
        v[static_cast<int>(CabinChannel::Master)]      = 0.850f;
        v[static_cast<int>(CabinChannel::Fans)]        = 0.158f;
        v[static_cast<int>(CabinChannel::Bus400)]      = 0.016f;
        v[static_cast<int>(CabinChannel::Deluge)]      = 0.350f;
        v[static_cast<int>(CabinChannel::H1Start)]     = 0.550f;
        v[static_cast<int>(CabinChannel::H1Burn)]      = 0.737f;
        v[static_cast<int>(CabinChannel::Aero)]        = 1.073f;
        v[static_cast<int>(CabinChannel::RetroUllage)] = 0.871f;
        v[static_cast<int>(CabinChannel::J2Burn)]      = 0.989f;
        v[static_cast<int>(CabinChannel::Aps)]         = 0.580f;
        v[static_cast<int>(CabinChannel::DskyRelays)]  = 0.097f;
    }

    float &operator[](CabinChannel ch)       { return v[static_cast<int>(ch)]; }
    float  operator[](CabinChannel ch) const { return v[static_cast<int>(ch)]; }
};

struct CabinAudioSimState {
    double met_sec            = -30.0;
    double altitude_m         = 0.0;
    double airspeed_mps       = 0.0;

    bool   liftoff            = false;
    bool   ieco               = false;
    bool   oeco               = false;
    bool   stage_sep          = false;
    bool   ullage_start       = false;
    bool   ullage_jettison    = false;
    bool   les_jettison       = false;
    bool   sivb_ign           = false;
    bool   sivb_cutoff        = false;

    double ieco_dt_sec        = -1.0;
    double oeco_dt_sec        = -1.0;
    double sep_dt_sec         = -1.0;
    double ullage_dt_sec      = -1.0;
    double sivb_ign_dt_sec    = -1.0;
    double sivb_cutoff_dt_sec = -1.0;

    // 6-bit latched APS thruster mask (Mod I: bits 0-2, Mod III: bits 3-5)
    std::uint8_t aps_mask     = 0;

    // External DSKY relay click activity [0..1] for mixer UI LED indicator
    float dsky_relay_activity = 0.0f;
};

class CabinAudio {
public:
    CabinAudio();
    ~CabinAudio();

    CabinAudio(const CabinAudio &) = delete;
    CabinAudio &operator=(const CabinAudio &) = delete;

    /** Allocate OpenAL streaming source & ring buffers (requires an active
     *  SoundManager OpenAL context).  Safe no-op when audio is unavailable. */
    bool init();

    /** Stop and release OpenAL streaming resources. */
    void shutdown();

    bool is_ready() const;

    /** Pump OpenAL streaming buffers using the latest simulation state.
     *  Call once per display / idle frame (~60 Hz). */
    void update(const CabinAudioSimState &st);

    CabinAudioGains       &gains();
    const CabinAudioGains &gains() const;

    void set_muted(bool muted);
    bool is_muted() const;

    /** Trigger or toggle an audition preview for a channel (for interactive
     *  mixer tuning on the pad or at any mission time). */
    void trigger_test(CabinChannel ch);
    bool is_test_active(CabinChannel ch) const;
    void stop_all_tests();

    /** Live [0..1] activity / drive level for UI meters. */
    float channel_activity(CabinChannel ch) const;

    /** Latest computed dynamic pressure q [Pa] and Mach number (for UI readout). */
    double dynamic_pressure_pa() const;
    double mach_number() const;

    /** Human-readable channel name and slider maximum. */
    static const char *channel_name(CabinChannel ch);
    static float       channel_max(CabinChannel ch);
    static bool        channel_has_test(CabinChannel ch);

    /** Print current slider settings to stderr as C++ defaults. */
    void log_gains() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

}  // namespace dso
