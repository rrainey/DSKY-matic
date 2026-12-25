// Interactive panel: loads the panel scene, drives SaturnStartupHelper +
// SaturnIBStack on the GLUT idle loop, feeds FDAI attitude into the
// FDAI sub-scene's rotations, dispatches DSKY button clicks into the
// AGC input channel queue.

#include "panel_pick.h"
#include "panel_render.h"
#include "panel_scene.h"
#include "panel_texture.h"
#include "dsky_click.h"
#include "dsky_dispatch.h"
#include "dsky_display_sink.h"

#include <SaturnStartupHelper.h>
#include <SaturnIBStack.h>
#include <SaturnIBPlantObliq.h>
#include <SaturnIBAgcBridge.h>
#include <ChannelQueue.h>
#include <SimClock.h>
#include <save_state.h>
#include <agc_engine.h>

#include "map_view.h"
#include "audio_mixer_ui.h"
#include "runtime_paths.h"
#include "tmx_as205_config.h"
#ifdef DSKYMATIC_AUDIO
#  include "CabinAudio.h"
#endif

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#endif
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glut.h>
#ifndef GL_MULTISAMPLE
#  define GL_MULTISAMPLE 0x809D
#endif

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>

static std::shared_ptr<panel::Scene> g_scene;
static SaturnStartupHelper g_start_helper;
static SaturnIBAgcBridge *g_lv = nullptr;
static int g_win_w = 1200;
static int g_win_h = 800;
static std::chrono::steady_clock::time_point g_last_tick;

// --save-state-time / --resume / --no-resume plumbing.  g_save_target_sec < 0
// means no save is scheduled.  g_save_resume_file defaults to "saved-state"
// (T-30 s in P02); pass --no-resume to start cold at SIM_T = 0.0.
static double g_save_target_sec = -1.0;
static bool   g_save_force      = false;      // ignore CDU-idle gate (testing)
static std::string g_save_resume_file = "saved-state";
static std::chrono::steady_clock::time_point g_save_last_defer_log;

// Overview panel view mode, cycled by 'v'/'V' and selectable via
// `--view [map|visual|downlink]`:
//   Map      — main panel: Earth map view,  inset: 3D visual view
//   Visual   — main panel: 3D visual view,  inset: Earth map view
//   Downlink — main panel: AGC downlink data view (no inset displayed)
enum class StudioView { Map = 0, Visual = 1, Downlink = 2 };
static StudioView          g_view = StudioView::Map;
static dskymatic::MapView  g_map;
static double              g_last_map_sample_sec = -1.0;
static bool                g_sib_separated       = false;

static void apply_studio_view(StudioView v, bool log = true) {
    g_view = v;
    g_map.set_views_swapped(v == StudioView::Visual);
    if (log) {
        switch (v) {
            case StudioView::Map:
                std::fprintf(stderr, "view: main=map inset=%s\n",
                             g_map.inset_visible() ? "visual" : "hidden");
                break;
            case StudioView::Visual:
                std::fprintf(stderr, "view: main=visual inset=%s\n",
                             g_map.inset_visible() ? "map" : "hidden");
                break;
            case StudioView::Downlink:
                std::fprintf(stderr, "view: main=downlink inset=none\n");
                break;
        }
    }
}
#ifdef DSKYMATIC_AUDIO
static dso::CabinAudio          g_cabin_audio;
static dskymatic::AudioMixerUI  g_audio_mixer;
#endif

// Apollo 7 mission patch (NASA photo S68-26668, background removed).
// Drawn as a textured quad in the top-right of the scene — a region
// left intentionally empty by the panel layout.
static unsigned int        g_patch_tex = 0;
static int                 g_patch_w   = 0;
static int                 g_patch_h   = 0;
constexpr float            kPatchCenterX   = 1200.0f;  // scene coords
constexpr float            kPatchCenterYTD = 119.0f;   // from top of scene
constexpr float            kPatchHeightPx  = 210.0f;   // at default (native) window size

// Known launch-site lat/lon used for pre-liftoff camera framing (the
// plant's ECI_to_LLA chain returns NaN until bLiftoff goes true).
constexpr double kKSCLatDeg = 28.5229;
constexpr double kKSCLonDeg = -80.5614;

// Find a scene node by Name across the tree (including into components).
static panel::SceneNode *find_node(panel::SceneNode *n, const std::string &name) {
    if (!n) return nullptr;
    if (n->name == name) return n;
    for (auto &c : n->children) {
        if (auto r = find_node(c.get(), name)) return r;
    }
    if (n->component_scene && n->component_scene->root) {
        if (auto r = find_node(n->component_scene->root.get(), name)) return r;
    }
    return nullptr;
}

static panel::SceneNode *g_attitude_ball    = nullptr;
static panel::SceneNode *g_roll_indexer     = nullptr;
static panel::SceneNode *g_roll_rate_arrow  = nullptr;
static panel::SceneNode *g_pitch_rate_arrow = nullptr;
static panel::SceneNode *g_yaw_rate_arrow   = nullptr;
static panel::SceneNode *g_roll_err_wiper   = nullptr;
static panel::SceneNode *g_pitch_err_wiper  = nullptr;
static panel::SceneNode *g_yaw_err_wiper    = nullptr;
static panel::SceneNode *g_status_window    = nullptr;
static panel::SceneNode *g_debug_window     = nullptr;

static void update_text_from_sim() {
    if (!g_lv) return;
    if (!g_status_window && g_scene && g_scene->root)
        g_status_window = find_node(g_scene->root.get(), "StatusWindow");
    if (!g_debug_window && g_scene && g_scene->root)
        g_debug_window  = find_node(g_scene->root.get(), "DebugWindow");
    if (g_status_window) {
        const char *t = g_lv->GetDownlinkText();
        if (t) g_status_window->text = t;
    }
    if (g_debug_window) {
        const char *t = g_lv->GetDebugText();
        if (t) g_debug_window->text = t;
    }
}

static void update_fdai_from_sim() {
    if (!g_lv) return;
    sim::Vector3d angles_deg, rates_dps, err_deg;
    g_lv->GetFDAIState(&angles_deg, &rates_dps, &err_deg);

    // Cache node pointers on first pass.
    if (!g_attitude_ball && g_scene && g_scene->root) {
        auto *r = g_scene->root.get();
        g_attitude_ball    = find_node(r, "AttitudeBall");
        g_roll_indexer     = find_node(r, "RollIndexerArrow");
        g_roll_rate_arrow  = find_node(r, "RollRateArrow");
        g_pitch_rate_arrow = find_node(r, "PitchRateArrow");
        g_yaw_rate_arrow   = find_node(r, "YawRateArrow");
        g_roll_err_wiper   = find_node(r, "RollErrorWiper");
        g_pitch_err_wiper  = find_node(r, "PitchErrorWiper");
        g_yaw_err_wiper    = find_node(r, "YawErrorWiper");
        std::fprintf(stderr,
            "sim FDAI nodes: ball=%p indexer=%p rates=(%p,%p,%p) errs=(%p,%p,%p)\n",
            (void*)g_attitude_ball, (void*)g_roll_indexer,
            (void*)g_roll_rate_arrow, (void*)g_pitch_rate_arrow, (void*)g_yaw_rate_arrow,
            (void*)g_roll_err_wiper, (void*)g_pitch_err_wiper, (void*)g_yaw_err_wiper);
    }

    // AttitudeBall axis mapping.
    //
    // The historical FDAIClass::Roll/Pitch/Yaw setters in the original FDAI code
    // do DynamicRotate(-_yaw, Y_AXIS), DynamicRotate(_pitch, X_AXIS),
    // DynamicRotate(_roll, Z_AXIS) -- and the AttitudeBall's Radii matrix
    // (see fdai.json) reorients the sphere so its local +Y axis (the
    // sphere's pole) points to world -X, local +X to world +Y, and
    // local +Z stays at world +Z.
    //
    // The port's draw_sphere applies rotation.z around the original Y_AXIS,
    // rotation.y around X_AXIS, rotation.x around Z_AXIS -- IN
    // gluSphere-local coords, then Radii+Rx(-90) reorients.  Working
    // out where each axis ends up visually:
    //     rotation.x (around gluSphere +Z) -> world -X   -> visual PITCH (negated)
    //     rotation.y (around gluSphere +X) -> world +Y   -> visual YAW
    //     rotation.z (around gluSphere +Y) -> world +Z   -> visual ROLL
    // (the render's -rotation.z on Y_AXIS and Radii+Rx(-90) combine to
    // give positive roll for positive rotation.z).
    //
    // GetFDAIState returns angles as (Roll=OGA, Pitch=IGA, Yaw=MGA) in
    // .x/.y/.z.  To get each value on its correct visual axis:
    //     visual ROLL  <- rotation.z  <-  Roll value  (angles_deg.x)
    //     visual YAW   <- rotation.y  <-  Yaw value   (angles_deg.z)
    //     visual PITCH <- -rotation.x <-  Pitch value (angles_deg.y)   (negated to undo axis sign flip)
    if (g_attitude_ball) {
        g_attitude_ball->rotation.x = -static_cast<float>(angles_deg.y);  // Pitch
        g_attitude_ball->rotation.y =  static_cast<float>(angles_deg.z);  // Yaw
        g_attitude_ball->rotation.z =  static_cast<float>(angles_deg.x);  // Roll
    }

    // RollIndexerArrow rotates around Z with the roll angle (matches
    // FDAIClass::Roll in FDAI.cpp).
    if (g_roll_indexer) {
        g_roll_indexer->rotation.z = static_cast<float>(angles_deg.x);
    }

    // Rate arrows: linear translate proportional to rate value.
    // Constants pulled from FDAI.cpp: X-axis for roll/yaw,
    // Y-axis for pitch, full-scale span matches the arrow's Location
    // to the edge of its channel.
    constexpr float kRateXSpan = 336.65f - 250.0f;
    constexpr float kRateYSpan = 359.312f - 247.44f;
    if (g_roll_rate_arrow)
        g_roll_rate_arrow->dynamic_translate.x  = kRateXSpan * static_cast<float>(rates_dps.x);
    if (g_pitch_rate_arrow)
        g_pitch_rate_arrow->dynamic_translate.y = kRateYSpan * static_cast<float>(rates_dps.y);
    if (g_yaw_rate_arrow)
        g_yaw_rate_arrow->dynamic_translate.x   = kRateXSpan * static_cast<float>(rates_dps.z);

    // Error wipers: similar linear translate, different span (constants
    // from FDAI.cpp {Roll,Pitch,Yaw}Error).  Error values are in
    // normalized units (-1..+1 = full deflection), clamped so wipers
    // never leave the FDAI face.
    constexpr float kErrXSpan = 319.22f - 250.34f;
    constexpr float kErrYSpan = 317.41f - 247.44f;
    auto clamp_err = [](double v) {
        return static_cast<float>(std::max(-1.0, std::min(1.0, v)));
    };
    if (g_roll_err_wiper)
        g_roll_err_wiper->dynamic_translate.x  = kErrXSpan * clamp_err(err_deg.x);
    if (g_pitch_err_wiper)
        g_pitch_err_wiper->dynamic_translate.y = kErrYSpan * clamp_err(err_deg.y);
    if (g_yaw_err_wiper)
        g_yaw_err_wiper->dynamic_translate.x   = kErrXSpan * clamp_err(err_deg.z);

#if 0
    static int frame = 0;
    if ((frame++ % 60) == 0) {
        std::fprintf(stderr,
            "FDAI RPY=(%.2f,%.2f,%.2f) rates=(%.2f,%.2f,%.2f) err=(%.2f,%.2f,%.2f)\n",
            angles_deg.x, angles_deg.y, angles_deg.z,
            rates_dps.x,  rates_dps.y,  rates_dps.z,
            err_deg.x,    err_deg.y,    err_deg.z);
    }
#endif
}

// -----------------------------------------------------------------------
// DSKY helpers: set digit / sign / lamp state on scene nodes.  Ported
// from the panel scene Process010Command / Process011Command.  The
// segment layout is standard 7-segment, tabulated from the
// DSKYELSegmentClass::DisplayValue body in the generated source.
// -----------------------------------------------------------------------

// 7-segment truth table for digits -1..9.  Segment order matches the
// dsky_segment.json polygon names: UC UR LR LC LL UL C.
static const bool k_seg_table[11][7] = {
    // UC   UR    LR    LC    LL    UL    C     value
    { false,false,false,false,false,false,false }, // -1 (blank)
    { true, true, true, true, true, true, false }, //  0
    { false,true, true, false,false,false,false }, //  1
    { true, true, false,true, true, false,true  }, //  2
    { true, true, true, true, false,false,true  }, //  3
    { false,true, true, false,false,true, true  }, //  4
    { true, false,true, true, false,true, true  }, //  5
    { true, false,true, true, true, true, true  }, //  6
    { true, true, true, false,false,false,false }, //  7
    { true, true, true, true, true, true, true  }, //  8
    { true, true, true, true, false,true, true  }, //  9
};

static const char *k_seg_names[7] = {"UC","UR","LR","LC","LL","UL","C"};

static void dsky_set_digit(const std::string &comp_name, int value) {
    panel::SceneNode *comp = find_node(g_scene->root.get(), comp_name);
    if (!comp || !comp->component_scene || !comp->component_scene->root) return;
    if (value < -1 || value > 9) value = -1;
    const bool *seg = k_seg_table[value + 1];
    for (int i = 0; i < 7; ++i) {
        panel::SceneNode *s = find_node(comp->component_scene->root.get(), k_seg_names[i]);
        if (s) s->visible = seg[i];
    }
}

static void dsky_set_sign(const std::string &comp_name, int value) {
    panel::SceneNode *comp = find_node(g_scene->root.get(), comp_name);
    if (!comp || !comp->component_scene || !comp->component_scene->root) return;
    panel::SceneNode *minus = find_node(comp->component_scene->root.get(), "MINUS");
    panel::SceneNode *tp    = find_node(comp->component_scene->root.get(), "TP");
    panel::SceneNode *bp    = find_node(comp->component_scene->root.get(), "BP");
    if (minus) minus->visible = (value != 0);
    if (tp)    tp->visible    = (value > 0);
    if (bp)    bp->visible    = (value > 0);
}

static void dsky_set_light(const std::string &name, bool visible) {
    panel::SceneNode *n = find_node(g_scene->root.get(), name);
    if (n) n->visible = visible;
}

// Toggle "flashing" on every segment inside a DSKYELSegment component.
// Matches DSKYELSegmentClass::DisplayFlash which sets Segments->Blinking.
static void dsky_set_flash_one(const std::string &comp_name, bool on) {
    panel::SceneNode *comp = find_node(g_scene->root.get(), comp_name);
    if (!comp || !comp->component_scene || !comp->component_scene->root) return;
    for (const char *seg : k_seg_names) {
        if (panel::SceneNode *s = find_node(comp->component_scene->root.get(), seg))
            s->flashing = on;
    }
}

// Scene-sink adapter: translates DskyDispatch field updates into
// updates on the GL panel scene (dsky_set_digit / _sign / _light /
// dsky_set_flash_one).
class SceneSink : public dskymatic::IDskyDisplaySink {
public:
    void set_digit(const std::string &field, int value) override {
        dsky_set_digit(field, value);
    }
    void set_sign(const std::string &field, int value) override {
        dsky_set_sign(field, value);
    }
    void set_light(const std::string &name, bool on) override {
        dsky_set_light(name, on);
    }
    void set_flashing(const std::string &group, bool flashing) override {
        // The dispatch emits one flashing call per group.  V/N digit
        // groups blink their underlying segments; status lamps blink
        // the lamp node directly (panel_render skips a frame when the
        // node's `flashing` flag is set and the shared flasher is in
        // its off-phase).
        if (group == "VERB") {
            dsky_set_flash_one("VD1", flashing);
            dsky_set_flash_one("VD2", flashing);
        } else if (group == "NOUN") {
            dsky_set_flash_one("ND1", flashing);
            dsky_set_flash_one("ND2", flashing);
        } else if (panel::SceneNode *n = find_node(g_scene->root.get(), group)) {
            n->flashing = flashing;
        }
    }
};

static SceneSink               g_scene_sink;
static dskymatic::DskyDispatch g_dispatch;


// --save-state-time: save the full sim state at the first tick on or
// after the requested time where the AGC is not driving the IMU CDUs.
// Writes saved-state-<ISO8601> and exits cleanly.
//
// Deferral is unbounded by design (per user: pick a valid save point);
// we log one line per second while we're waiting on CDU-idle so the
// user can see why.
static void maybe_save_state() {
    if (g_save_target_sec < 0.0 || !g_lv) return;

    sim::SimClock *clock = sim::GetSimClock();
    if (!clock) return;
    const double elapsed = clock->GetElapsedTime();
    if (elapsed < g_save_target_sec) return;

    // CDU-idle gate.  The AGC cycles the CDU error counter via ch012
    // BIT4 (CoarseAlignEnable) and drives fine-align pulses while the
    // IMU is in FINE_ALIGN mode.  Outside those two states the AGC is
    // not touching the stack-side CDU accumulators, which is what we
    // actually care about for a clean save point.  The IMU mode by
    // itself (INERTIAL_REFERENCE vs ATTITUDE_ERROR_DISPLAY etc.) says
    // nothing about pending CDU pulses — don't gate on it.
    const bool coarse_active = g_lv->GetCoarseAlignEnable();
    const ISS_IMU_Mode mode  = g_lv->GetIMUMode();
    const bool fine_active   = (mode == ISS_IMU_FINE_ALIGN);
    const bool cdu_idle      = !coarse_active && !fine_active;

    if (!cdu_idle && !g_save_force) {
        auto now = std::chrono::steady_clock::now();
        if (now - g_save_last_defer_log >= std::chrono::seconds(1)) {
            g_save_last_defer_log = now;
            std::fprintf(stderr,
                "save-state: deferred at t=%.3f (coarse=%d fine=%d imu_mode=%d)\n",
                elapsed, coarse_active ? 1 : 0, fine_active ? 1 : 0, (int)mode);
        }
        return;
    }

    dskymatic::SaveFile sf;
    sf.iso_timestamp   = dskymatic::make_iso_timestamp_local();
    sf.sim_elapsed_sec = elapsed;

    {
        dskymatic::BinaryWriter w;
        sim::GetSimClock()->SerializeState(w);
        sf.sections.push_back({ "sim_clock", std::move(w.bytes()) });
    }
    {
        dskymatic::BinaryWriter w;
        g_lv->SerializeState(w);
        sf.sections.push_back({ "sat_bridge", std::move(w.bytes()) });
    }

    std::string path = dskymatic::make_save_filename();
    if (!sf.write(path)) {
        std::fprintf(stderr, "save-state: write failed (%s)\n", path.c_str());
        std::exit(1);
    }
    std::fprintf(stderr,
        "save-state: wrote %s at sim-elapsed=%.3f s (%zu sections)\n",
        path.c_str(), elapsed, sf.sections.size());
    std::exit(0);
}

static void drain_agc_channel_output() {
    static int total = 0, seen_010 = 0, seen_011 = 0, seen_other = 0;
    while (!g_AGCChannelOutputQueue.empty()) {
        ChannelIOOperation op = g_AGCChannelOutputQueue.front();
        g_AGCChannelOutputQueue.pop_front();
        ++total;
        if (op.m_usChannel == 010) {
            ++seen_010;
            int cmd = (op.m_usValue >> 11) & 037;
#if 0
            if (cmd != 0) {
                std::fprintf(stderr,
                    "  agc ch010 cmd=%02d val=%05o w1=%02o w2=%02o flag=%d\n",
                    cmd, op.m_usValue,
                    (op.m_usValue >> 5) & 037,
                     op.m_usValue       & 037,
                    (op.m_usValue >> 10) & 1);
            }
#endif
            g_dispatch.on_ch010(op.m_usValue, g_scene_sink);
            dsky_click::on_ch010(op.m_usValue);
        }
        else if (op.m_usChannel == 011) {
            g_dispatch.on_ch011(op.m_usValue, g_scene_sink);
            dsky_click::on_ch011(op.m_usValue);
            ++seen_011;
        }
        else {
            ++seen_other;
#if 0
            // Log ALL non-010/011 channel writes.  V37 alarms (FAILREG) and
            // various ROM diagnostics land here; without this we go blind
            // whenever the AGC signals through anything but the DSKY.
            std::fprintf(stderr, "  agc ch%03o val=%05o mask=%05o\n",
                         op.m_usChannel, op.m_usValue, op.m_usMask);
#endif

        }
    }
#ifdef debug
    if ((total / 500) > ((total - 1) / 500)) {
        std::fprintf(stderr, "agc_out totals: ch010=%d ch011=%d other=%d\n",
                     seen_010, seen_011, seen_other);
    }
#endif
}

static void display() {
    glClearColor(0.10f, 0.10f, 0.12f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    panel::begin_frame(*g_scene, g_win_w, g_win_h);
    panel::render_scene(*g_scene);

    // Apollo 7 mission patch overlay (top-right of scene).  Panel
    // renderer already set up a scene-coords ortho, so we just draw
    // a textured quad at the specified scene location.  Aspect is
    // preserved from the loaded PNG; height is held at kPatchHeightPx
    // of scene-y units (so it scales with window size automatically
    // via the scene→viewport mapping).
    if (g_patch_tex != 0 && g_patch_w > 0 && g_patch_h > 0) {
        float h  = kPatchHeightPx;
        float w  = h * ((float)g_patch_w / (float)g_patch_h);
        float cx = kPatchCenterX;
        float cy = (float)g_scene->height - kPatchCenterYTD;  // Y-down → GL Y-up
        float x0 = cx - 0.5f * w, x1 = cx + 0.5f * w;
        float y0 = cy - 0.5f * h, y1 = cy + 0.5f * h;
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, g_patch_tex);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDisable(GL_DEPTH_TEST);
        glColor4f(1, 1, 1, 1);
        glBegin(GL_QUADS);
          glTexCoord2f(0, 0); glVertex2f(x0, y0);
          glTexCoord2f(1, 0); glVertex2f(x1, y0);
          glTexCoord2f(1, 1); glVertex2f(x1, y1);
          glTexCoord2f(0, 1); glVertex2f(x0, y1);
        glEnd();
        glDisable(GL_TEXTURE_2D);
        glDisable(GL_BLEND);
    }

    // Overlay the stylized launch map on the StatusWindow rect when the
    // map toggle is on, and keep propulsion timers & CabinAudio running
    // continuously even when the map is toggled off.
    if (g_status_window && g_lv) {
        // Compute the StatusWindow rect in scene-ortho coords from its
        // vertex box + Location.
        float min_x = 1e30f, min_y = 1e30f, max_x = -1e30f, max_y = -1e30f;
        for (const auto &v : g_status_window->vertices) {
            if (v.x < min_x) min_x = v.x;
            if (v.y < min_y) min_y = v.y;
            if (v.x > max_x) max_x = v.x;
            if (v.y > max_y) max_y = v.y;
        }
        float rx = g_status_window->location.x + min_x;
        float ry = g_status_window->location.y + min_y;
        float rw = max_x - min_x;
        float rh = max_y - min_y;

        const auto *o = g_lv->GetModelOutputs();
        // Camera target: KSC hardcoded pre-liftoff (plant's ECI_to_LLA
        // returns NaN until bLiftoff).  Post-liftoff we track OUT11
        // (then OUT12) — both in native plant ECEF lat/lon.  There's
        // a one-tick (0,0,0) transient on the first tick that bLiftoff
        // goes true: the S-IB integrator's Out11 register is still
        // zero before the first integrator stride populates it from
        // Xe_0_m.  Treat that single tick as still-pre-liftoff for
        // display purposes so the camera doesn't jump to null-island.
        auto stage_valid = [](double lat, double lon) {
            return !(std::abs(lat) < 0.01 && std::abs(lon) < 0.01);
        };
        double vlat, vlon, valt, alt_display, vmag;
        if (!o->bLiftoff ||
            (!o->bStageSep && !stage_valid(o->OUT11[0], o->OUT11[1])) ||
            ( o->bStageSep && !stage_valid(o->OUT12[0], o->OUT12[1])))
        {
            vlat = kKSCLatDeg; vlon = kKSCLonDeg; valt = 0.0;
            alt_display = 0.0;
            vmag        = 0.0;
        } else if (!o->bStageSep) {
            vlat = o->OUT11[0]; vlon = o->OUT11[1]; valt = o->OUT11[2];
            alt_display = valt;
            double vx = o->OUT11[6], vy = o->OUT11[7], vz = o->OUT11[8];
            vmag = std::sqrt(vx*vx + vy*vy + vz*vz);
        } else {
            vlat = o->OUT12[0]; vlon = o->OUT12[1]; valt = o->OUT12[2];
            alt_display = valt;
            double vx = o->OUT12[6], vy = o->OUT12[7], vz = o->OUT12[8];
            vmag = std::sqrt(vx*vx + vy*vy + vz*vz);
        }

        sim::Date now = sim::GetSimClock()->GetCurrentSimulationTime();
        int y, mo, d, h, mi;  double se;
        now.GetDate(&y, &mo, &d, &h, &mi, &se);

        double t_sim = sim::GetSimClock()->GetElapsedTime();

        // Populate ECI pose / staging / propulsion state for the Saturn IB inset.
        static double s_ieco_t        = -1.0;
        static double s_oeco_t        = -1.0;
        static double s_sep_t         = -1.0;
        static double s_ull_start_t   = -1.0;
        static double s_ull_jett_t    = -1.0;
        static double s_les_jett_t    = -1.0;
        static double s_sivb_ign_t    = -1.0;
        static double s_sivb_cutoff_t = -1.0;
        static double s_last_aps_t    = -1.0;
        static float  s_aps_level[6]  = {0, 0, 0, 0, 0, 0};
        const double t_lo = g_lv->GetModelInputs()
                                ? g_lv->GetModelInputs()->T_L_prime_sec
                                : 300.0;
        SaturnIBVisualTelemetry vtel{};
        g_lv->FillVisualTelemetry(&vtel, true);
        const bool sivb_cutoff = (vtel.bSIVCutoff != 0);
        const bool ull_start   = (vtel.bUllageMotorStart != 0);
        const bool ull_jett    = (vtel.bUllageJettison != 0);
        const bool les_jett    = (vtel.bLesJettison != 0);

        if (o->bIECO && s_ieco_t < 0.0) {
            s_ieco_t = (t_sim - t_lo > 143.0) ? (t_lo + 140.80) : t_sim;
        }
        if (o->bOECO && s_oeco_t < 0.0) {
            s_oeco_t = (t_sim - t_lo > 146.0) ? (t_lo + 143.80) : t_sim;
        }
        if (ull_start && s_ull_start_t < 0.0) {
            s_ull_start_t = (t_sim - t_lo > 148.0) ? (t_lo + 144.90) : t_sim;
        }
        if (o->bStageSep && s_sep_t < 0.0) {
            s_sep_t = (t_sim - t_lo > 148.0) ? (t_lo + 145.15) : t_sim;
        }
        if (o->bS_IVB_EngineStart && s_sivb_ign_t < 0.0) {
            s_sivb_ign_t = (t_sim - t_lo > 150.0) ? (t_lo + 146.50) : t_sim;
        }
        if (ull_jett && s_ull_jett_t < 0.0) {
            s_ull_jett_t = (t_sim - t_lo > 160.0) ? (t_lo + 156.41) : t_sim;
        }
        if (les_jett && s_les_jett_t < 0.0) {
            s_les_jett_t = (t_sim - t_lo > 168.0) ? (t_lo + 163.11) : t_sim;
        }
        if (sivb_cutoff && s_sivb_cutoff_t < 0.0) {
            s_sivb_cutoff_t = (t_sim - t_lo > 620.0) ? (t_lo + 614.02) : t_sim;
        }

        // Smooth 60 ms tailoff on latched 200 Hz APS DRM pulses so brief
        // 15-30 ms attitude-control firings read crisply at 60 FPS.
        const double dt_aps = (s_last_aps_t >= 0.0)
                              ? std::max(0.0, std::min(0.25, t_sim - s_last_aps_t))
                              : 0.016;
        s_last_aps_t = t_sim;
        const float aps_decay = static_cast<float>(dt_aps / 0.065);
        for (int k = 0; k < 6; ++k) {
            if ((vtel.aps_latched_mask & (1u << k)) != 0) {
                s_aps_level[k] = 1.0f;
            } else {
                s_aps_level[k] = std::max(0.0f, s_aps_level[k] - aps_decay);
            }
        }

        dskymatic::VehicleInsetState vst;
        vst.sim_elapsed_sec    = t_sim;
        vst.liftoff_offset_sec = t_lo;
        vst.liftoff            = (o->bLiftoff != 0);
        vst.ieco               = (o->bIECO != 0);
        vst.oeco               = (o->bOECO != 0);
        vst.sivb_ign           = (o->bS_IVB_EngineStart != 0);
        vst.sivb_cutoff        = sivb_cutoff;
        vst.ullage_jettison    = ull_jett;
        vst.les_jettison       = les_jett;
        vst.altitude_m         = valt;
        vst.airspeed_mps       = (o->bStageSep ? o->OUT12[13] : o->OUT11[13]);
        if (!std::isfinite(vst.airspeed_mps) || !o->bLiftoff) vst.airspeed_mps = 0.0;
        vst.ieco_dt_sec        = (s_ieco_t        >= 0.0) ? std::max(0.0, t_sim - s_ieco_t)        : -1.0;
        vst.oeco_dt_sec        = (s_oeco_t        >= 0.0) ? std::max(0.0, t_sim - s_oeco_t)        : -1.0;
        vst.sep_dt_sec         = (s_sep_t         >= 0.0) ? std::max(0.0, t_sim - s_sep_t)         : -1.0;
        vst.ullage_dt_sec      = (s_ull_start_t   >= 0.0) ? std::max(0.0, t_sim - s_ull_start_t)   : -1.0;
        vst.ullage_jett_dt_sec = (s_ull_jett_t    >= 0.0) ? std::max(0.0, t_sim - s_ull_jett_t)    : -1.0;
        vst.les_jett_dt_sec    = (s_les_jett_t    >= 0.0) ? std::max(0.0, t_sim - s_les_jett_t)    : -1.0;
        vst.sivb_ign_dt_sec    = (s_sivb_ign_t    >= 0.0) ? std::max(0.0, t_sim - s_sivb_ign_t)    : -1.0;
        vst.sivb_cutoff_dt_sec = (s_sivb_cutoff_t >= 0.0) ? std::max(0.0, t_sim - s_sivb_cutoff_t) : -1.0;
        for (int k = 0; k < 6; ++k) vst.aps_level[k] = s_aps_level[k];
        vst.year = y; vst.month = mo; vst.day = d;
        vst.hour = h; vst.minute = mi; vst.second = se;

        auto eci_valid = [](const double p[3]) {
            return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) &&
                   (p[0]*p[0] + p[1]*p[1] + p[2]*p[2]) > 1e10;
        };
        auto quat_valid = [](const double q[4]) {
            return std::isfinite(q[0]) && std::isfinite(q[1]) &&
                   std::isfinite(q[2]) && std::isfinite(q[3]) &&
                   (q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]) > 0.25;
        };

        const double *src_pos = nullptr;
        const double *src_vel = nullptr;
        const double *src_q   = quat_valid(o->veh_q_ECI) ? o->veh_q_ECI : nullptr;

        if (o->bStageSep && eci_valid(o->OUT12 + 3)) {
            vst.stage_sep = true;
            src_pos = o->OUT12 + 3;
            src_vel = o->OUT12 + 6;
            if (quat_valid(o->OUT12 + 14)) src_q = o->OUT12 + 14;
            if (eci_valid(o->OUT11 + 3)) {
                for (int k = 0; k < 3; ++k) vst.sib_pos_eci_m[k] = o->OUT11[3 + k];
            }
            if (quat_valid(o->OUT11 + 14)) {
                for (int k = 0; k < 4; ++k) vst.sib_q_eci[k] = o->OUT11[14 + k];
            }
        } else if (o->bLiftoff && eci_valid(o->OUT11 + 3)) {
            vst.stage_sep = false;
            src_pos = o->OUT11 + 3;
            src_vel = o->OUT11 + 6;
            if (quat_valid(o->OUT11 + 14)) src_q = o->OUT11 + 14;
        } else if (eci_valid(o->OUT22 + 3)) {
            vst.stage_sep = false;
            src_pos = o->OUT22 + 3;
            src_vel = o->OUT22 + 6;
        }

        if (src_pos && src_vel) {
            for (int k = 0; k < 3; ++k) {
                vst.pos_eci_m[k]   = src_pos[k];
                vst.vel_eci_mps[k] = src_vel[k];
            }
        }
        if (src_q) {
            for (int k = 0; k < 4; ++k) vst.q_eci[k] = src_q[k];
        }
        if (eci_valid(o->OUT22 + 3)) {
            for (int k = 0; k < 3; ++k) vst.pad_pos_eci_m[k] = o->OUT22[3 + k];
        }

        if (g_view != StudioView::Downlink) {
            g_map.render(rx, ry, rw, rh,
                         g_scene->width, g_scene->height,
                         t_sim,
                         vlat, vlon, valt,
                         alt_display, vmag,
                         y, mo, d, h, mi, se,
                         &vst);
        }

#ifdef DSKYMATIC_AUDIO
        {
            dso::CabinAudioSimState ast;
            ast.met_sec            = t_sim - t_lo;
            ast.altitude_m         = valt;
            ast.airspeed_mps       = vst.airspeed_mps;
            ast.liftoff            = vst.liftoff;
            ast.ieco               = vst.ieco;
            ast.oeco               = vst.oeco;
            ast.stage_sep          = vst.stage_sep;
            ast.ullage_start       = ull_start;
            ast.ullage_jettison    = ull_jett;
            ast.les_jettison       = les_jett;
            ast.sivb_ign           = vst.sivb_ign;
            ast.sivb_cutoff        = vst.sivb_cutoff;
            ast.ieco_dt_sec        = vst.ieco_dt_sec;
            ast.oeco_dt_sec        = vst.oeco_dt_sec;
            ast.sep_dt_sec         = vst.sep_dt_sec;
            ast.ullage_dt_sec      = vst.ullage_dt_sec;
            ast.sivb_ign_dt_sec    = vst.sivb_ign_dt_sec;
            ast.sivb_cutoff_dt_sec = vst.sivb_cutoff_dt_sec;
            ast.aps_mask            = vtel.aps_latched_mask;
            ast.dsky_relay_activity = dsky_click::activity();
            g_cabin_audio.update(ast);

            const float relay_g = g_cabin_audio.is_muted()
                ? 0.0f
                : g_cabin_audio.gains()[dso::CabinChannel::DskyRelays]
                  * g_cabin_audio.gains()[dso::CabinChannel::Master];
            dsky_click::set_gain(relay_g);

            if (g_audio_mixer.visible()) {
                GLint vp[4];
                glGetIntegerv(GL_VIEWPORT, vp);
                const int m_px_x = vp[0] + static_cast<int>((rx / static_cast<float>(g_scene->width))  * vp[2]);
                const int m_px_y = vp[1] + static_cast<int>((ry / static_cast<float>(g_scene->height)) * vp[3]);
                const int m_px_w = static_cast<int>((rw / static_cast<float>(g_scene->width))  * vp[2]);
                const int m_px_h = static_cast<int>((rh / static_cast<float>(g_scene->height)) * vp[3]);
                g_audio_mixer.render(m_px_x, m_px_y, m_px_w, m_px_h,
                                     g_win_w, g_win_h, ast.met_sec, g_cabin_audio);
            }
        }
#endif
    }

    glutSwapBuffers();
}

static void idle() {
    // Rate-limit to ~60 Hz to match the original the original panel Calculate()
    // cadence (FrameRate: 60 in the panel scene).  GLUT's idle func fires
    // as fast as possible otherwise, and while the sim residual chunker
    // handles small dt correctly, wasted CPU per tick can starve the
    // AGC of real-time throughput on marginal machines and calls
    // ClockTimeUpdate() may get skipped when two ticks land in the
    // same microsecond.
    using clock = std::chrono::steady_clock;
    static auto last_tick = clock::now();
    static int tick_count = 0;
    static auto stat_epoch = clock::now();
    auto now = clock::now();
    if (now - last_tick < std::chrono::microseconds(16000)) return;
    last_tick = now;

    if (sim::SimClock *app = sim::GetSimClock()) {
        app->ClockTimeUpdate();
        ++tick_count;
        // Every 5 seconds print the observed tick rate + sim elapsed
        // time so we can see if the sim is keeping up with real time.
#if 0
        if (now - stat_epoch >= std::chrono::seconds(5)) {
            double wall = std::chrono::duration<double>(now - stat_epoch).count();
            std::fprintf(stderr,
                "sim tick: %.1f Hz, elapsed sim time = %.3f s (wall %.3f s)\n",
                tick_count / wall, app->GetElapsedTime(), wall);
            tick_count = 0;
            stat_epoch = now;
        }
#endif
    }
    drain_agc_channel_output();
    // One coalesced relay-click per shared-flasher edge (V/N FLASH +
    // TEMP/KEY REL/OPR ERR cycle together under one hardware clock).
    dsky_click::pump_flash();
    update_fdai_from_sim();
    update_text_from_sim();
    maybe_save_state();

    // Trajectory sampler for the map view.  Only push samples once the
    // vehicle has lifted off — the plant's ECI_to_LLA chain returns
    // NaN pre-liftoff, and for one tick after bLiftoff goes true the
    // stage integrator's Out11 register is still (0,0,0) before the
    // first integrator stride populates it from Xe_0_m.  Reject that
    // transient (lat ≈ 0, lon ≈ 0 near null-island) — otherwise the
    // first trajectory sample lands in the Gulf of Guinea and draws a
    // long chord from KSC across the Atlantic.
    if (g_lv) {
        sim::SimClock *ck = sim::GetSimClock();
        double t = ck ? ck->GetElapsedTime() : 0.0;
        const auto *o = g_lv->GetModelOutputs();
        if (o->bLiftoff &&
            (t - g_last_map_sample_sec >= 1.0 || g_last_map_sample_sec < 0))
        {
            double lat, lon, alt;
            if (!o->bStageSep) {
                lat = o->OUT11[0]; lon = o->OUT11[1]; alt = o->OUT11[2];
            } else {
                lat = o->OUT12[0]; lon = o->OUT12[1]; alt = o->OUT12[2];
            }
            const bool valid =
                std::isfinite(lat) && std::isfinite(lon) && std::isfinite(alt) &&
                !(std::abs(lat) < 0.01 && std::abs(lon) < 0.01);
            if (valid) {
                g_map.push_sample(t, lat, lon, alt, /*is_sib_spent=*/false);
                if (o->bStageSep) {
                    g_map.push_sample(t, o->OUT11[0], o->OUT11[1],
                                      o->OUT11[2], /*is_sib_spent=*/true);
                    g_sib_separated = true;
                }
                g_last_map_sample_sec = t;
            }
        }
    }

    // Poll AGC input channels 030-033 (sim -> AGC discretes).  Log
    // whenever any change with per-bit decode so we can see exactly
    // what discretes the AGC is being fed.  Most bits are active-low
    // ("0 = TRUE"); the decode below prints the *asserted* signal.
    if (g_lv) {
        agc_t *pAGC = g_lv->DebugGetAGC();
        if (pAGC) {
            static unsigned short prev[4] = {0xFFFFu, 0xFFFFu, 0xFFFFu, 0xFFFFu};
            auto B = [](unsigned short v, int bit) -> int {
                return (v >> (bit - 1)) & 1;
            };
            for (int i = 0; i < 4; ++i) {
                int ch = 030 + i;
                unsigned short v = static_cast<unsigned short>(pAGC->InputChannel[ch]);
                if (v == prev[i]) continue;
                prev[i] = v;
                std::fprintf(stderr, "  sim ch%03o = %05o", ch, v);
                switch (ch) {
                case 030:
                    // All bits active-low: 0 = asserted.
                    std::fprintf(stderr,
                        "  [TEMP_OK=%d TURN_ON_REQ=%d IMU_FAIL=%d ICDU_FAIL=%d"
                        " IMU_CAGE=%d SC_CTL=%d IMU_OPER=%d GRR=%d"
                        " LIFTOFF=%d SIVB_ABORT=%d]",
                        !B(v, 15), !B(v, 14), !B(v, 13), !B(v, 12),
                        !B(v, 11),  B(v, 10), !B(v,  9), !B(v,  6),
                        !B(v,  5), !B(v,  4));
                    break;
                case 031:
                    // BIT15 active-low: 0 = IMU power on.  BIT14/13 are
                    // FREE/HOLD DAP mode discretes.  BIT1..12 rot/trans
                    // (active-high jet commands from THC/RHC).
                    std::fprintf(stderr,
                        "  [IMU_PWR=%d FREE=%d HOLD=%d THC/RHC=%04o]",
                        !B(v, 15), B(v, 14), B(v, 13), v & 07777);
                    break;
                case 032:
                    // BIT14 active-low: 0 = PROCEED pushbutton pressed.
                    std::fprintf(stderr, "  [PROCEED=%d]", !B(v, 14));
                    break;
                case 033:
                    // BIT11 UPTMFAST, BIT12 DNTMFAST, BIT13 PIPA_FAIL
                    // are latched flip-flops; 0 = fault asserted.
                    // BIT10 AGC_WARNING (0 = warning).
                    std::fprintf(stderr,
                        "  [PIPA_FAIL=%d DNTM_FAST=%d UPTM_FAST=%d"
                        " AGC_WARN=%d OSCILLATOR_FAIL=%d]",
                        !B(v, 13), !B(v, 12), !B(v, 11),
                        !B(v, 10), !B(v,  9));
                    break;
                }
                std::fprintf(stderr, "\n");
            }
        }
    }

    glutPostRedisplay();
}

static void reshape(int w, int h) { g_win_w = w; g_win_h = h; }

// AGC keycodes lifted verbatim from the ObjectCallback bodies in the
// the original panel application.  The DSKY keyboard writes into channel
// 015 with a 5-bit code (mask 037); the STBY button is a channel-032
// bit-toggle.
struct KeyBinding {
    const char *name;
    unsigned short channel;
    unsigned short down_value;   // value pushed on mouse-down
    unsigned short up_value;     // value pushed on mouse-up (0xFFFF = no-op)
    unsigned short mask;
};
static constexpr unsigned short K_NO_UP = 0xFFFFu;
static const KeyBinding g_key_bindings[] = {
    { "Key0",      015, 020,     K_NO_UP, 037 },
    { "Key1",      015, 001,     K_NO_UP, 037 },
    { "Key2",      015, 002,     K_NO_UP, 037 },
    { "Key3",      015, 003,     K_NO_UP, 037 },
    { "Key4",      015, 004,     K_NO_UP, 037 },
    { "Key5",      015, 005,     K_NO_UP, 037 },
    { "Key6",      015, 006,     K_NO_UP, 037 },
    { "Key7",      015, 007,     K_NO_UP, 037 },
    { "Key8",      015, 010,     K_NO_UP, 037 },
    { "Key9",      015, 011,     K_NO_UP, 037 },
    { "KeyPlus",   015, 032,     K_NO_UP, 037 },
    { "KeyMinus",  015, 033,     K_NO_UP, 037 },
    { "KeyCLR",    015, 036,     K_NO_UP, 037 },
    { "KeyKEYREL", 015, 031,     K_NO_UP, 037 },
    { "KeyENTR",   015, 034,     K_NO_UP, 037 },
    { "KeyRSET",   015, 022,     K_NO_UP, 037 },
    { "KeyVerb",   015, 021,     K_NO_UP, 037 },
    { "KeyNoun",   015, 037,     K_NO_UP, 037 },
    // STBY is a momentary contact: press = clear bit 020000 on ch 032,
    // release = set it.  Both events are required or the AGC sees STBY
    // as latched.  Values match Key{STBY}_ObjectCallback in the scene.
    { "KeySTBY",   032, 000000,  020000,  020000 },
};

static const KeyBinding *find_binding(const std::string &name) {
    for (const auto &b : g_key_bindings) {
        if (name == b.name) return &b;
    }
    return nullptr;
}

// Track which node was hit on mouse-down so we can fire the matching
// mouse-up event even if the cursor moved off-object before release.
// Also lets us implement the SaveButton (which acts on click, not on
// AGC input queue).
static panel::SceneNode *g_hit_down = nullptr;

static void mouse(int button, int state, int mx, int my) {
#ifdef DSKYMATIC_AUDIO
    if (g_audio_mixer.on_mouse(button, state, mx, my, g_cabin_audio)) {
        glutPostRedisplay();
        return;
    }
#endif
    if (button != GLUT_LEFT_BUTTON) return;
    if (!g_scene) return;

    if (state == GLUT_DOWN) {
        float wx, wy;
        panel::screen_to_world(*g_scene, g_win_w, g_win_h, mx, my, &wx, &wy);
        g_hit_down = panel::pick_at(*g_scene, wx, wy);
        if (!g_hit_down) return;

        // SaveButton: special-case, calls SaturnIBStack::SaveState.
        if (g_hit_down->name == "SaveButton") {
            if (g_lv) {
                g_lv->SaveState("StateSave");
                std::fprintf(stderr, "pick: SaveButton -> SaveState(\"StateSave\")\n");
            }
            return;
        }

        const KeyBinding *b = find_binding(g_hit_down->name);
        if (!b) {
            std::fprintf(stderr, "pick: %s (no keycode binding)\n",
                         g_hit_down->name.c_str());
            return;
        }
        ChannelIOOperation op(b->channel, b->down_value, b->mask);
        g_AGCChannelInputQueue.push_back(op);
        //std::fprintf(stderr, "pick DOWN: %s -> ch=%o val=%o mask=%o\n",
        //             g_hit_down->name.c_str(),
        //             b->channel, b->down_value, b->mask);
    } else if (state == GLUT_UP) {
        if (!g_hit_down) return;
        const KeyBinding *b = find_binding(g_hit_down->name);
        if (b && b->up_value != K_NO_UP) {
            ChannelIOOperation op(b->channel, b->up_value, b->mask);
            g_AGCChannelInputQueue.push_back(op);
            //std::fprintf(stderr, "pick UP:   %s -> ch=%o val=%o mask=%o\n",
            //            g_hit_down->name.c_str(),
            //           b->channel, b->up_value, b->mask);
        }
        g_hit_down = nullptr;
    }
}

static void motion(int mx, int my) {
#ifdef DSKYMATIC_AUDIO
    if (g_audio_mixer.on_motion(mx, my, g_cabin_audio)) {
        glutPostRedisplay();
    }
#else
    (void)mx; (void)my;
#endif
}

static void key(unsigned char c, int, int) {
    if (c == 27 || c == 'q' || c == 'Q') std::exit(0);
    if (c == 's' || c == 'S') { panel::g_render_spheres_only = !panel::g_render_spheres_only; }
    if (c == 'v' || c == 'V') {
        const StudioView next =
            (g_view == StudioView::Map)    ? StudioView::Visual   :
            (g_view == StudioView::Visual) ? StudioView::Downlink :
                                             StudioView::Map;
        apply_studio_view(next, true);
        glutPostRedisplay();
    }
    if (c == 'i' || c == 'I') {
        g_map.toggle_inset_visible();
        std::fprintf(stderr, "inset: %s\n", g_map.inset_visible() ? "visible" : "hidden");
        glutPostRedisplay();
    }
#ifdef DSKYMATIC_AUDIO
    if (c == 'a' || c == 'A') {
        g_audio_mixer.toggle();
        std::fprintf(stderr, "cabin-audio-mixer: %s\n", g_audio_mixer.visible() ? "open" : "closed");
    }
#endif
}

static void print_usage(const char *argv0) {
    std::fprintf(stderr,
        "usage: %s [SCENE_PATH]\n"
        "           [--view map|visual|downlink]\n"
        "           [--resume [FILE] | --no-resume]\n"
        "           [--save-state-time SEC] [--max-window]\n"
        "\n"
        "  --view MODE             Set starting overview panel view:\n"
        "                            map      - Earth map main, 3D visual inset (default)\n"
        "                            visual   - 3D visual main, Earth map inset\n"
        "                            downlink - AGC downlink data view (no inset)\n"
        "                          Press 'V' in-app to cycle map -> visual -> downlink.\n"
        "                          Press 'I' in-app to show/hide the inset subwindow.\n"
        "  --resume [FILE]         Load a saved state and continue from it.\n"
        "                          (Enabled by default; FILE defaults to\n"
        "                          \"saved-state\" at T-30 s in P02.)\n"
        "                          The ISS turn-on choreography is skipped.\n"
        "  --no-resume             Start cold at SIM_T = 0.0 (T-5:00) with the\n"
        "                          full ISS turn-on and prelaunch alignment\n"
        "                          sequence instead of loading saved-state.\n"
        "  --save-state-time SEC   Save full sim state the first tick on or\n"
        "                          after sim-elapsed SEC seconds when the\n"
        "                          AGC is not driving the IMU CDUs (coarse\n"
        "                          align off, no fine-align axis, inertial\n"
        "                          reference).  Writes saved-state-<ISO8601>\n"
        "                          and exits cleanly.\n"
        "  --save-force            Bypass the CDU-idle save-point gate.  Only\n"
        "                          for testing the plumbing; may produce an\n"
        "                          inconsistent AGC/IMU state on resume.\n"
        "  --max-window            Scale the window up to the largest size\n"
        "                          that fits on the primary screen while\n"
        "                          preserving the scene's aspect ratio.\n"
        "                          (Enabled by default.)\n"
        "  --font-scale N          Extra multiplier for DebugWindow /\n"
        "                          StatusWindow (downlink) text, in world\n"
        "                          units.  Default 1.0.  --max-window\n"
        "                          already switches to scalable stroke\n"
        "                          fonts and lets the viewport stretch\n"
        "                          native-sized text to the enlarged\n"
        "                          window, so only use --font-scale when\n"
        "                          you want text LARGER than that.\n"
        "  --model-dir PATH        Directory containing the Saturn IB OBJ/MTL\n"
        "                          exports (asm_sib.obj, asm_upper.obj,\n"
        "                          asm_bpc_les.obj, saturn_ib_sa205.mtl).\n",
        argv0);
}

// Pick an initial window size.  --max-window (default): uniformly scale
// to the largest size that fits the primary screen without clipping,
// preserving aspect ratio.  Reserves a conservative margin for
// window-manager chrome (title bar, borders, taskbar/dock) that GLUT
// doesn't expose a portable way to query.  Returns the applied scale
// factor so callers can match other UI scaling (font size).
static double pick_window_size(bool max_window, int scene_w, int scene_h,
                               int &out_w, int &out_h)
{
    out_w = scene_w;
    out_h = scene_h;
    if (!max_window) return 1.0;

    const int screen_w = glutGet(GLUT_SCREEN_WIDTH);
    const int screen_h = glutGet(GLUT_SCREEN_HEIGHT);
    if (screen_w <= 0 || screen_h <= 0) return 1.0;

    // Chrome budget: ~16 px of vertical border + title bar (~40 px) plus a
    // taskbar/dock allowance (~60 px); ~16 px of horizontal borders.  These
    // are conservative round numbers — the goal is "fits every realistic
    // desktop without clipping", not pixel-perfect packing.
    constexpr int kChromeHoriz = 16;
    constexpr int kChromeVert  = 116;
    const int usable_w = screen_w - kChromeHoriz;
    const int usable_h = screen_h - kChromeVert;
    if (usable_w <= 0 || usable_h <= 0) return 1.0;

    const double sx = (double)usable_w / (double)scene_w;
    const double sy = (double)usable_h / (double)scene_h;
    const double s  = (sx < sy) ? sx : sy;
    if (s <= 0.0) return 1.0;

    out_w = (int)(scene_w * s);
    out_h = (int)(scene_h * s);
    std::fprintf(stderr,
        "window: scene=%dx%d screen=%dx%d usable=%dx%d scale=%.3f -> %dx%d\n",
        scene_w, scene_h, screen_w, screen_h, usable_w, usable_h, s,
        out_w, out_h);
    return s;
}

int main(int argc, char **argv) {
    std::string scene_path = "panel/panel.json";
    bool  scene_path_explicit = false;
    bool  max_window      = true;
    float user_font_scale = 0.0f;  // 0 = "unspecified; auto from window"
    std::string model_dir;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--save-state-time") == 0 && i + 1 < argc) {
            g_save_target_sec = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--resume") == 0) {
            // Optional filename: if the next arg exists and doesn't look
            // like another flag, consume it; otherwise default to
            // "saved-state" in the data directory.
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                g_save_resume_file = argv[++i];
            } else {
                g_save_resume_file = "saved-state";
            }
        } else if (std::strcmp(argv[i], "--no-resume") == 0) {
            g_save_resume_file.clear();
        } else if (std::strcmp(argv[i], "--save-force") == 0) {
            g_save_force = true;
        } else if (std::strcmp(argv[i], "--max-window") == 0) {
            max_window = true;
        } else if (std::strcmp(argv[i], "--view") == 0) {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "--view requires an argument: map, visual, or downlink\n");
                print_usage(argv[0]);
                return 2;
            }
            std::string v = argv[++i];
            for (char &ch : v) {
                ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            }
            if (v == "map") {
                g_view = StudioView::Map;
            } else if (v == "visual") {
                g_view = StudioView::Visual;
            } else if (v == "downlink") {
                g_view = StudioView::Downlink;
            } else {
                std::fprintf(stderr,
                    "invalid --view '%s' (expected map, visual, or downlink)\n",
                    v.c_str());
                print_usage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(argv[i], "--font-scale") == 0 && i + 1 < argc) {
            user_font_scale = (float)std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--model-dir") == 0 && i + 1 < argc) {
            model_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--version") == 0 || std::strcmp(argv[i], "-V") == 0) {
            std::printf("dskymatic-studio %s\n", DSKYMATIC_VERSION);
            return 0;
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return 0;
        } else if (argv[i][0] != '-') {
            scene_path = argv[i];
            scene_path_explicit = true;
        } else {
            std::fprintf(stderr, "unrecognized arg: %s\n", argv[i]);
            print_usage(argv[0]);
            return 2;
        }
    }

    // Relocatable runtime data discovery: if CWD is not already the data/
    // directory (no Colossus249.bin here), locate <exe_dir>/data (release zip)
    // or ./data (repo root) and switch CWD there so yaAGC, PAD loads, earth
    // maps, panel scenes, and default --resume all resolve automatically.
    {
        std::error_code ec;
        const std::filesystem::path orig_cwd = std::filesystem::current_path(ec);
        const std::filesystem::path data_dir = dskymatic::find_runtime_data_dir();
        if (!data_dir.empty() && !std::filesystem::equivalent(orig_cwd, data_dir, ec)) {
            auto pin_existing = [&](std::string &p) {
                if (p.empty()) return;
                std::filesystem::path fp(p);
                if (fp.is_relative() && std::filesystem::exists(orig_cwd / fp, ec)) {
                    p = (orig_cwd / fp).lexically_normal().string();
                }
            };
            if (scene_path_explicit) pin_existing(scene_path);
            pin_existing(g_save_resume_file);
            pin_existing(model_dir);

            std::filesystem::current_path(data_dir, ec);
            if (!ec) {
                std::fprintf(stderr, "runtime: using data directory %s\n",
                             data_dir.string().c_str());
            }
        }
    }

    g_scene = panel::Scene::load(scene_path, ".");
    std::printf("scene: %dx%d, %zu top-level children, %zu textures\n",
                g_scene->width, g_scene->height,
                g_scene->root->children.size(),
                g_scene->textures.entries.size());

    glutInit(&argc, argv);
    // GLUT_MULTISAMPLE requests an MSAA-capable framebuffer; the driver
    // typically gives 4x by default (8x on most modern GPUs).  Combined
    // with glEnable(GL_MULTISAMPLE) below, this smooths polygon edges
    // for DSKY digits, FDAI needles, and the panel outline.
    // GLUT_DEPTH is required for the map-view 3D renderer; without it,
    // depth test silently fails and nothing on the sphere beyond the
    // first draw is visible.
    glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE | GLUT_MULTISAMPLE | GLUT_DEPTH);
    int init_w = g_scene->width, init_h = g_scene->height;
    double window_scale =
        pick_window_size(max_window, g_scene->width, g_scene->height,
                         init_w, init_h);
    glutInitWindowSize(init_w, init_h);
    glutCreateWindow(g_scene->title.c_str());

    // Font rendering.  When --max-window stretches the viewport, bitmap
    // glyphs stay a fixed pixel count and would look tiny; switch to
    // stroke fonts, which render in world units and scale with the
    // viewport automatically.  --font-scale, if given, is an *extra*
    // multiplier on top of that (in world units) — not a replacement
    // for the viewport scaling.  Without --font-scale the default
    // multiplier is 1.0, so --max-window alone yields native-sized
    // glyphs stretched by the viewport, not viewport-squared.
    const float font_scale = (user_font_scale > 0.0f) ? user_font_scale : 1.0f;
    panel::set_font_scale(font_scale);
    panel::set_use_stroke_fonts(max_window || font_scale > 1.0f);
    if (max_window || font_scale > 1.0f)
        std::fprintf(stderr,
            "font: stroke, scale=%.3f (viewport=%.3f -> effective %.3f px/native-px)\n",
            font_scale, window_scale, font_scale * window_scale);
    (void)window_scale;
    glEnable(GL_MULTISAMPLE);

    panel::load_scene_textures(*g_scene);

    // Apollo 7 mission patch, drawn as a decorative overlay in the
    // top-right of the scene (NASA S68-26668, non-commercial use per
    // https://www.nasa.gov/nasa-brand-center/images-and-media/).
    g_patch_tex = panel::load_texture_file("textures/apollo7_patch.png",
                                           &g_patch_w, &g_patch_h);
    if (g_patch_tex == 0)
        std::fprintf(stderr, "apollo7_patch: texture failed to load\n");
    else
        std::fprintf(stderr, "apollo7_patch: %dx%d loaded as tex %u\n",
                     g_patch_w, g_patch_h, g_patch_tex);

    // Match DSKYELSegmentClass::Initialize (from the original DSKY segment code)
    // and DSKYELSignClass::Initialize (from the original DSKY sign code) which
    // in the original run once at startup:
    //     DSKYELSegment: DisplayValue(-1)  -> all segments off (blank)
    //     DSKYELSign:    SignValue(0)      -> minus/tp/bp off (blank)
    // Without these the scene's "Visible: 1" default leaves every
    // segment lit, so every register digit reads "8" until the AGC
    // sends a specific value on channel 010.
    const char *k_digit_names[] = {
        "PD1","PD2","VD1","VD2","ND1","ND2",
        "R1D1","R1D2","R1D3","R1D4","R1D5",
        "R2D1","R2D2","R2D3","R2D4","R2D5",
        "R3D1","R3D2","R3D3","R3D4","R3D5",
    };
    for (const char *n : k_digit_names) dsky_set_digit(n, -1);
    dsky_set_sign("R1S", 0);
    dsky_set_sign("R2S", 0);
    dsky_set_sign("R3S", 0);

    // Bring up the sim.  SaturnStartupHelper::Initialize is lazy on
    // first GetLaunchVehicle() call; prime it with an explicit TMX AS-205
    // BatchConfig so every ExternalInputs_saturn_ib_stack_tag member is
    // pinned here rather than inherited from upstream sentinel defaults.
    g_start_helper.SetBatchConfig(dskymatic::tmx_as205_config());
    g_lv = g_start_helper.GetLaunchVehicle();
    std::fprintf(stderr, "sim: launch vehicle = %p\n", (void *)g_lv);

    // Quick sanity check: make sure Colossus249.bin was findable.
    // agc_load_binfile is silent on failure; if the ROM isn't on the
    // CWD the AGC just runs zeros.  Verify by fstat.
    {
        std::FILE *rom = std::fopen("Colossus249.bin", "rb");
        if (!rom) {
            std::fprintf(stderr,
                "*** WARNING: Colossus249.bin not found in CWD -- AGC will "
                "have no code to execute.  Run from the data/ directory.\n");
        } else {
            std::fseek(rom, 0, SEEK_END);
            long sz = std::ftell(rom);
            std::fclose(rom);
            std::fprintf(stderr, "sim: Colossus249.bin OK (%ld bytes)\n", sz);
        }
    }

    // Relay-click audio (OpenAL+alut, per-bank).  Non-fatal if it fails —
    // the sim just runs silently.
    dsky_click::init();

    // Map-view data (GSHHG land/lakes/coastline binaries).  CWD is
    // expected to be DSKY-matic/data/, so the loader looks for
    // "./earth/gshhs_i_*.bin".  Non-fatal: if init fails the map is
    // never rendered (toggle still works, draws nothing).
    g_map.init(".");

    // Saturn IB 3D model for the monochrome vehicle inset.
    if (model_dir.empty()) {
        if (const char *env = std::getenv("DSKYMATIC_MODEL_DIR"); env && env[0]) {
            model_dir = env;
        } else if (std::filesystem::exists("saturn_ib/asm_upper.obj")) {
            model_dir = "saturn_ib";
        } else {
            model_dir = DSKYMATIC_SATURN_MODEL_DIR;
        }
    }
    g_map.init_vehicle_model(model_dir);
    apply_studio_view(g_view, false);
#ifdef DSKYMATIC_AUDIO
    g_cabin_audio.init();
    dsky_click::set_gain(g_cabin_audio.gains()[dso::CabinChannel::DskyRelays]
                       * g_cabin_audio.gains()[dso::CabinChannel::Master]);
#endif

    // Resume from a saved-state file, if requested.  The bridge has
    // already been constructed (ROM loaded, erasable patches applied);
    // we overwrite its state in-place and the sim picks up from there.
    if (!g_save_resume_file.empty()) {
        dskymatic::SaveFile sf;
        if (!dskymatic::SaveFile::read(g_save_resume_file, sf)) {
            std::fprintf(stderr, "resume: failed to read %s\n",
                         g_save_resume_file.c_str());
            return 1;
        }
        std::fprintf(stderr,
            "resume: %s (saved %s, sim-elapsed=%.3f s)\n",
            g_save_resume_file.c_str(),
            sf.iso_timestamp.c_str(), sf.sim_elapsed_sec);

        const dskymatic::Section *sec = nullptr;

        sec = sf.find("sim_clock");
        if (sec) {
            dskymatic::BinaryReader r(sec->data);
            if (!sim::GetSimClock()->DeserializeState(r))
                std::fprintf(stderr, "resume: sim_clock deserialize failed\n");
        } else {
            std::fprintf(stderr, "resume: missing sim_clock section\n");
        }

        sec = sf.find("sat_bridge");
        if (sec) {
            dskymatic::BinaryReader r(sec->data);
            if (!g_lv->DeserializeState(r))
                std::fprintf(stderr, "resume: sat_bridge deserialize failed\n");
        } else {
            std::fprintf(stderr, "resume: missing sat_bridge section\n");
        }


        // Repaint the DSKY from the restored AGC output caches.  The AGC
        // only emits a ch010/ch011 write on change, so without this the
        // scene sink starts blank and stays blank until the running
        // program next touches each field (e.g. P02's PROG digits
        // don't reappear until P11 overwrites them at liftoff).  yaAGC
        // keeps the last-written value per ch010 relay word in
        // OutputChannel10[AAAA] and the current ch011 bits in
        // InputChannel[011]; dispatch those through the normal path.
        // dsky_click is muted so priming its edge caches from UNSET→
        // saved-value doesn't fire a burst of spurious clicks.
        if (agc_t *agc = g_lv->DebugGetAGC()) {
            dsky_click::set_quiet(true);
            for (int cmd = 1; cmd <= 12; ++cmd) {
                unsigned short w = (unsigned short)agc->OutputChannel10[cmd];
                if (w == 0) continue;
                g_dispatch.on_ch010(w, g_scene_sink);
                dsky_click::on_ch010(w);
            }
            unsigned short ch11 = (unsigned short)agc->InputChannel[011];
            g_dispatch.on_ch011(ch11, g_scene_sink);
            dsky_click::on_ch011(ch11);
            dsky_click::set_quiet(false);
        }
    }

    g_last_tick = std::chrono::steady_clock::now();
    g_save_last_defer_log = g_last_tick;

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(key);
    glutMouseFunc(mouse);
    glutMotionFunc(motion);
    glutIdleFunc(idle);
    glutMainLoop();
    return 0;
}
