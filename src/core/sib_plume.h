#pragma once

/*
 * Physics-based GLSL volumetric raymarched Saturn IB propulsion plume,
 * venting, retrorocket, ullage, J-2, and LES jettison renderer for
 * dskymatic-studio's 3D Saturn IB vehicle view.
 *
 * S-IB stage (in S-IB body frame):
 *   - Eight Rocketdyne H-1 RP-1/LOX engines (4 inboard @ 3 deg cant
 *     coalescing into a 2x-length central plume; 4 outboard @ 6 deg cant
 *     with distinct outward-angled plumes) from dense troposphere through
 *     near-vacuum staging (1976 US Standard Atmosphere, Prandtl-Meyer lip
 *     expansion, Ashkenas-Sherman barrel shock + Mach disk, physical
 *     exhaust velocity v_e = T/m_dot = 2439-2832 m/s, tropospheric smoke
 *     wake, post-MECO venting).
 *   - Four interstage solid-propellant retrorockets aligned to the physical
 *     steel nozzles on asm_sib.obj (X=28.8036m, R=3.5624m, 9.5 deg cant)
 *     + expanding sunlit Al2O3 clouds.
 *
 * S-IVB upper stage (in S-IVB body frame):
 *   - Three aft-skirt solid-propellant ullage motors aligned to the physical
 *     steel nozzles on asm_upper.obj (X=30.057m, R=3.503m, 8.2 deg cant),
 *     igniting at T3 = 1.10 s (0.28 s before stage sep) through 9.7 s burnout.
 *   - Rocketdyne J-2 cryogenic LH2/LOX vacuum engine (27.5:1 bell exit at
 *     X=25.190m, R=1.022m): pre-start cryogenic bleed/chilldown white mist
 *     cloud (0..1.32 s), collimated incandescent white / pale blue-white
 *     supersonic core (v_e = 4129 m/s mainstage -> 3281 m/s post-PU shift),
 *     subtle sunlit H2O vapor expansion fan, and fast SECO cutoff + fading
 *     cryogenic tailoff.
 *
 * BPC/LES assembly (in departing LES body frame):
 *   - Two Tower Jettison Motor (TE-395) solid-propellant nozzles aligned to
 *     asm_bpc_les.obj (X=65.278m, Z=+/-0.3683m, 20.54 deg outward cant) +
 *     sunlit Al2O3 smoke trail during LES jettison (MET >= 163.11 s).
 */

#include <memory>

namespace dskymatic {

struct SibPlumeState {
    double met_sec        = 0.0;
    double altitude_m     = 0.0;
    double airspeed_mps   = 0.0;
    double h_above_pad_m  = 1e6;   // vertical rise above LC-34 hold-down plane [m]

    bool   liftoff        = false;
    bool   ieco           = false;
    bool   oeco           = false;
    bool   stage_sep      = false;

    // Seconds elapsed since rising edges (<0 before the event)
    double ieco_dt_sec    = -1.0;
    double oeco_dt_sec    = -1.0;
    double sep_dt_sec     = -1.0;

    // Camera position and sun direction expressed in S-IB body coordinates
    // (meters / unit vector).
    double cam_pos_body[3]  = {0.0, 190.0, 0.0};
    double sun_dir_body[3]  = {1.0, 0.0, 0.0};
    // Local geodetic vertical (+up) and geographic East unit vectors in S-IB
    // body coordinates (for 82 F / 70 F dewpoint ambient condensation, 20 kt
    // easterly surface wind drift, negative cold-air buoyancy, and ballistic
    // tumbling ice chunks shedding from the S-IB LOX & S-IVB tanks).
    double up_dir_body[3]   = {1.0, 0.0, 0.0};
    double east_dir_body[3] = {0.0, 1.0, 0.0};
    float  sun_vis          = 1.0f;
};

struct PadPlumeState {
    double met_sec         = -30.0;
    double h_above_pad_m   = 0.0;   // S-IB rise above hold-down plane [m]
    bool   liftoff         = false;

    // Camera position and sun direction expressed in LC-34 pedestal coords
    // (meters / unit vector; Z=0 is ground, +/-X are SE/NW deflector exits).
    double cam_pos_ped[3]  = {0.0, 190.0, 30.0};
    double sun_dir_ped[3]  = {1.0, 0.0, 0.5};
    float  sun_vis         = 1.0f;
};

struct UpperPlumeState {
    double met_sec            = 0.0;
    bool   liftoff            = false;
    bool   stage_sep          = false;
    bool   sivb_ign           = false;
    bool   sivb_cutoff        = false;

    // Seconds elapsed since rising edges (<0 before the event)
    double ullage_dt_sec      = -1.0;  // T3 = 1.10 s after OECO (0.28 s before sep)
    double sivb_ign_dt_sec    = -1.0;  // bS_IVB_EngineStart rising edge
    double sivb_cutoff_dt_sec = -1.0;  // bSIVCutoff / SECO rising edge

    // S-IVB APS 6 hypergolic attitude-control thruster visual intensity [0..1]:
    //   [0]=Mod I P (+Z), [1]=Mod I II (-Y), [2]=Mod I IV (+Y),
    //   [3]=Mod III P (-Z), [4]=Mod III II (-Y), [5]=Mod III IV (+Y)
    float  aps_level[6]       = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    // Camera position and sun direction expressed in S-IVB (upper stage) body coords
    double cam_pos_body[3]    = {0.0, 190.0, 0.0};
    double sun_dir_body[3]    = {1.0, 0.0, 0.0};
    float  sun_vis            = 1.0f;
};

struct LesPlumeState {
    double met_sec         = 0.0;
    double les_dt_sec      = -1.0;  // seconds since LES_Jettison (<0 while attached)

    // Camera position and sun direction expressed in departing LES body coords
    double cam_pos_body[3] = {0.0, 190.0, 0.0};
    double sun_dir_body[3] = {1.0, 0.0, 0.0};
    float  sun_vis         = 1.0f;
};

struct PlumeBounceLight {
    bool  active       = false;
    float pos_body[3]  = {0.0f, 0.0f, 0.0f};
    float color[3]     = {0.0f, 0.0f, 0.0f};
    float radius_m     = 10.0f;
};

class SibPlume {
public:
    SibPlume();
    ~SibPlume();

    SibPlume(const SibPlume &) = delete;
    SibPlume &operator=(const SibPlume &) = delete;

    /** Compile the GLSL volumetric raymarching shader and allocate depth
     *  occlusion texture.  Must be called with an active OpenGL context. */
    void init();

    /** Compute dynamic S-IB engine/retrorocket bounce light in S-IB body coords. */
    static PlumeBounceLight compute_bounce_light(const SibPlumeState &st);

    /** Compute dynamic S-IVB ullage/J-2 bounce light in S-IVB body coords. */
    static PlumeBounceLight compute_upper_bounce_light(const UpperPlumeState &st);

    /** Compute altitude-dependent daytime sky backdrop RGB (deep Florida
     *  tracking-camera navy at sea level fading smoothly to space black
     *  above ~25-30 km). */
    static void compute_sky_color(double altitude_m, float sun_elev_sin,
                                  float out_rgb[3]);

    /** Render all active S-IB plumes, smoke/venting, and retrorockets
     *  (caller must have S-IB body ModelView matrix active). */
    void render(int vp_x, int vp_y, int vp_w, int vp_h,
                const SibPlumeState &st) const;

    /** Render humid ambient-air cryogenic condensation clouds (82 F / 70 F
     *  dewpoint, 20 kt easterly surface wind -> ascent boundary-layer &
     *  trailing condensation veil) and 3D tumbling shedding ice sheets from
     *  the S-IB white LOX tanks and S-IVB stage (caller must have S-IB body
     *  ModelView matrix active). */
    void render_cryo_effects(int vp_x, int vp_y, int vp_w, int vp_h,
                             const SibPlumeState &st) const;

    /** Render active S-IVB ullage motors and J-2 cryogenic startup/mainstage/
     *  SECO plume (caller must have S-IVB upper-stage ModelView matrix active). */
    void render_upper(int vp_x, int vp_y, int vp_w, int vp_h,
                      const UpperPlumeState &st) const;

    /** Render active LES Tower Jettison Motor dual plumes + Al2O3 trail
     *  (caller must have departing LES ModelView matrix active). */
    void render_les(int vp_x, int vp_y, int vp_w, int vp_h,
                    const LesPlumeState &st) const;

    /** Render LC-34 launch pad water deluge mist, flame-deflector exhaust
     *  jets (+/-X = SE/NW), and billowing sunlit/fire-lit ground steam cloud
     *  (caller must have LC-34 pedestal ModelView matrix M_ped active). */
    void render_pad_plume(int vp_x, int vp_y, int vp_w, int vp_h,
                          const PadPlumeState &st) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace dskymatic
