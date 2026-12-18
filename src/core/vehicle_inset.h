#pragma once

/*
 * Monochrome 3D Saturn IB vehicle inset renderer for dskymatic-studio.
 *
 * Loads the three Saturn IB SA-205 OBJ assemblies (S-IB, Upper Stage
 * S-IVB/IU/SLA/CSM, and BPC/LES) together with their MTL materials and
 * optional UV textures, converting all surface colors and textures to
 * monochrome luminance so the inset matches the stylized monochrome
 * aesthetic of MapView.
 *
 * Rendering geometry & camera:
 *   - Origin at the geometric center of the S-IVB stage (STA 1186.8 ..
 *     1662.9 in -> X = 36.19 m in the Saturn IB structural body frame).
 *   - Co-altitude camera in the vehicle's instantaneous LVLH frame:
 *       * Screen UP    = Local Vertical (+r_ECI)
 *       * Screen RIGHT = Local Horizontal downrange (t_LVLH)
 *       * Camera pos   = -h_LVLH * D (co-altitude, broadside to the
 *                        orbital plane), pulled back far enough to keep
 *                        the entire Saturn IB stack in view at any pitch.
 *   - Lighting: monochrome ambient fill + datetime-accurate directional
 *     sun source computed in true ECI from UTC date/time (with Earth
 *     shadow occlusion check).
 *   - Staging & LES jettison:
 *       * Pre-staging: all three assemblies render rigidly mated using
 *         the vehicle's ECI->Body attitude quaternion.
 *       * Post-staging (stage_sep): camera remains centered on S-IVB;
 *         the spent S-IB stage separates and tumbles using its real
 *         6-DoF ECI position and attitude relative to S-IVB.
 *       * LES jettison (MET >= 163.11 s, matching the plant's
 *         LES_Jettison trigger): the BPC/LES assembly pulls away
 *         forward along +X and clears the frame while the camera stays
 *         centered on S-IVB.
 */

#include <memory>
#include <string>

namespace dskymatic {

struct VehicleInsetState {
    double sim_elapsed_sec    = 0.0;
    double liftoff_offset_sec = 300.0;   // T_L_prime_sec
    bool   liftoff            = false;
    bool   stage_sep          = false;
    bool   ieco               = false;
    bool   oeco               = false;
    bool   sivb_ign           = false;
    bool   sivb_cutoff        = false;
    bool   ullage_jettison    = false;
    bool   les_jettison       = false;

    // Active stage atmospheric / flight scalars (for physics-based plumes)
    double altitude_m         = 0.0;
    double airspeed_mps       = 0.0;

    // Seconds elapsed since rising edges (<0 before the event)
    double ieco_dt_sec        = -1.0;
    double oeco_dt_sec        = -1.0;
    double sep_dt_sec         = -1.0;
    double ullage_dt_sec      = -1.0;
    double ullage_jett_dt_sec = -1.0;
    double les_jett_dt_sec    = -1.0;
    double sivb_ign_dt_sec    = -1.0;
    double sivb_cutoff_dt_sec = -1.0;

    // S-IVB APS 6 thruster visual levels [0..1] (Mod I: P,II,IV; Mod III: P,II,IV)
    float  aps_level[6]       = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    // Active stage state in ECI (mated stack pre-sep; S-IVB+CSM post-sep)
    double pos_eci_m[3]       = {0.0, 0.0, 0.0};
    double vel_eci_mps[3]     = {0.0, 0.0, 0.0};
    double q_eci[4]           = {1.0, 0.0, 0.0, 0.0};  // ECI->Body, scalar-first

    // Spent S-IB stage state in ECI (valid when stage_sep == true)
    double sib_pos_eci_m[3]   = {0.0, 0.0, 0.0};
    double sib_q_eci[4]       = {1.0, 0.0, 0.0, 0.0};  // ECI->Body, scalar-first

    // Earth-fixed LC-34 pad reference position in ECI (from OUT22, rotating
    // with Earth; represents liftoff CG position on the pad).
    double pad_pos_eci_m[3]   = {0.0, 0.0, 0.0};

    // Current UTC date/time for sun ephemeris
    int    year   = 1968;
    int    month  = 10;
    int    day    = 11;
    int    hour   = 14;
    int    minute = 57;
    double second = 45.0;
};

class VehicleInset {
public:
    VehicleInset();
    ~VehicleInset();

    VehicleInset(const VehicleInset &) = delete;
    VehicleInset &operator=(const VehicleInset &) = delete;

    /** Load asm_sib.obj, asm_upper.obj, asm_bpc_les.obj, and
     *  saturn_ib_sa205.mtl (+ textures) from model_dir, and optionally the
     *  Launch Complex 34 environment (LC-34-pedestal.obj, LC-34-tower.obj,
     *  LC-34-arm-*.obj, LC-34-ecs.obj, LC-34-pad.obj, LC-34.mtl) from
     *  pedestal_dir (auto-discovered if empty).
     *  Must be called with an active OpenGL context.
     *  Returns true if at least the upper stage loaded successfully. */
    bool init(const std::string &model_dir,
              const std::string &pedestal_dir = std::string());

    bool loaded() const;

    /** Render the 3D vehicle view into the specified pixel viewport
     *  rectangle (vp_x, vp_y, vp_w, vp_h).  Set draw_border=false when
     *  rendering as the full overview main view.  Saves and restores
     *  all GL state it modifies. */
    void render(int vp_x, int vp_y, int vp_w, int vp_h,
                const VehicleInsetState &state,
                bool draw_border = true) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace dskymatic
