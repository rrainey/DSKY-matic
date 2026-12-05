#pragma once

/*
 * Physics-based GLSL volumetric raymarched S-IB propulsion plume, venting,
 * and retrorocket renderer for dskymatic-studio's 3D Saturn IB inset view.
 *
 * Models the visual evolution of the eight Rocketdyne H-1 RP-1/LOX engines
 * (4 inboard @ 3 deg cant coalescing into a 2x-length central plume; 4
 * outboard @ 6 deg cant with distinct outward-angled plumes) and four
 * interstage solid-propellant retrorockets from dense troposphere through
 * near-vacuum staging:
 *   - 1976 US Standard Atmosphere P_a(h), rho_a(h)
 *   - Prandtl-Meyer nozzle-lip expansion angle from P_e / P_eff(h, q_inf)
 *   - Ashkenas-Sherman underexpanded barrel-shock & Mach-disk scaling
 *   - Radiative transfer volumetric raymarching with hardware depth-buffer
 *     occlusion (pixel-perfect sorting against fins, bells, interstage, pad)
 *   - RP-1/LOX soot continuum + oxygen-limited afterburning blackbody color
 *     evolution (white-yellow -> orange-gold barrel/Mach disk -> amber-red
 *     vacuum bell -> ghostly crimson 4-engine IECO)
 *   - Tropospheric sunlit soot/condensation wake & post-MECO residual venting
 *   - 4 interstage retrorocket solid-motor jets + expanding sunlit Al2O3 clouds
 */

#include <memory>

namespace dskymatic {

struct SibPlumeState {
    double met_sec        = 0.0;
    double altitude_m     = 0.0;
    double airspeed_mps   = 0.0;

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

    /** Compute dynamic engine/retrorocket bounce light in S-IB body coords
     *  so the main vehicle renderer illuminates the fins, skirt, and
     *  interstage with warm flame light. */
    static PlumeBounceLight compute_bounce_light(const SibPlumeState &st);

    /** Compute altitude-dependent daytime sky backdrop RGB (deep Florida
     *  tracking-camera navy at sea level fading smoothly to space black
     *  above ~25-30 km). */
    static void compute_sky_color(double altitude_m, float sun_elev_sin,
                                  float out_rgb[3]);

    /** Render all active S-IB plumes, smoke/venting, and retrorocket effects
     *  using volumetric raymarching clipped against the inset depth buffer.
     *  Caller must have the S-IB body modelview matrix and perspective
     *  projection matrix active, and (vp_x, vp_y, vp_w, vp_h) set as the
     *  active inset viewport. */
    void render(int vp_x, int vp_y, int vp_w, int vp_h,
                const SibPlumeState &st) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace dskymatic
