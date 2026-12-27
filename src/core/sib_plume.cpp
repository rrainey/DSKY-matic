#include "sib_plume.h"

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
#ifndef _WIN32
#  include <GL/glx.h>
#endif
#ifndef GL_DEPTH_COMPONENT24
#  define GL_DEPTH_COMPONENT24 0x81A6
#endif
#ifndef GL_TEXTURE_COMPARE_MODE
#  define GL_TEXTURE_COMPARE_MODE 0x884C
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace dskymatic {

namespace {

constexpr double kPi       = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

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
static inline float lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

struct RGB { float r, g, b; };
static inline RGB lerp_rgb(const RGB &a, const RGB &b, float t) {
    t = clampf(t, 0.0f, 1.0f);
    return {lerpf(a.r, b.r, t), lerpf(a.g, b.g, t), lerpf(a.b, b.b, t)};
}

// --- 1976 U.S. Standard Atmosphere ---------------------------------------

struct Atmo {
    double pressure_pa;
    double density_kgm3;
    double temp_k;
};

static Atmo standard_atmosphere(double alt_m) {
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
    return {P, P / (R * T), T};
}

// --- Compressible gasdynamics & plant lookup tables ----------------------

static double prandtl_meyer_rad(double M, double gamma) {
    if (M <= 1.0) return 0.0;
    double k = std::sqrt((gamma + 1.0) / (gamma - 1.0));
    double s = std::sqrt(M * M - 1.0);
    return k * std::atan(s / k) - std::atan(s);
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

// Exact H-1 thrust decay from saturn_ib_stack.c (0..0.5 s).
static double h1_cutoff_throttle(double dt_sec) {
    static constexpr double xs[4] = {0.0, 0.2, 0.3, 0.5};
    static constexpr double ys[4] = {1.0, 0.05, 0.03, 0.0};
    return eval_table(xs, ys, 4, dt_sec);
}

// Exact H-1 single-engine thrust vs MET from saturn_ib_stack.c (N) and
// propellant mass flow rate m_dot = 352.144735 kg/s -> v_e = T / m_dot
// (2439 m/s = 8003 ft/s at liftoff rising to 2832 m/s = 9291 ft/s at altitude).
static double h1_exhaust_velocity_mps(double met_sec) {
    static constexpr double xs[8] = {0, 20, 40, 60, 80, 100, 120, 140};
    static constexpr double ys[8] = {
        859000, 895819, 923597, 956249, 984994, 997243, 993749, 979176
    };
    constexpr double kH1Mdot_kgps = 352.1447354781125;
    double thrust_n = eval_table(xs, ys, 8, std::max(0.0, met_sec));
    return thrust_n / kH1Mdot_kgps;
}

// Exact S-IB retrorocket thrust curve from saturn_ib_stack.c (0..2.7 s).
static double retrorocket_throttle(double dt_sec) {
    static constexpr double xs[12] = {
        0.0, 0.02, 0.1, 0.7, 1.0, 1.1, 1.2, 1.4, 1.46, 1.6, 1.8, 2.7
    };
    static constexpr double ys[12] = {
        0.0, 170e3, 180e3, 172e3, 167e3, 160e3, 158e3, 157e3, 157e3, 75e3, 25e3, 0.0
    };
    if (dt_sec < 0.0 || dt_sec > 2.7) return 0.0;
    return clampd(eval_table(xs, ys, 12, dt_sec) / 180e3, 0.0, 1.0);
}

// Exact S-IVB solid ullage motor thrust curve from saturn_ib_stack.c (0..9.7 s,
// 3 motors, peak 17,000 N per motor).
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

// Exact S-IVB J-2 thrust buildup, PU shift, mass flow, and SECO decay tables
// from saturn_ib_stack.c.
struct J2Regime {
    double throttle   = 0.0;     // 0..1 normalized to 1,005.38 kN peak
    double bleed_vis  = 0.0;     // 0..1 pre-start cryogenic chilldown/bleed cloud
    double seco_vent  = 0.0;     // 0..1 post-SECO residual white cryo vapor tailoff
    double vex_mps    = 4129.0;  // physical v_e = T / m_dot [m/s]
    double pu_shift   = 0.0;     // 0 = 5.5:1 mainstage, 1 = 4.5:1 fuel-rich post-PU
};

static J2Regime evaluate_j2_regime(const UpperPlumeState &st) {
    J2Regime r{};
    if (!st.liftoff || !st.sivb_ign || st.sivb_ign_dt_sec < 0.0) return r;

    constexpr double kPeakThrust_N = 1005382.6012595629;
    static constexpr double t_in[12] = {
        147.26, 148.58, 151.50, 151.98, 155.00, 159.18,
        440.00, 460.00, 477.00, 480.00, 580.00, 592.91
    };
    static constexpr double f_out[12] = {
        0.0, 0.0, 748098.2227, 866037.2227, 880691.4406, kPeakThrust_N,
        kPeakThrust_N, 959550.6676, 809715.4998, 783273.9996, 783273.9996, 783273.9996
    };
    static constexpr double md_out[12] = {
        238.758, 238.758, 238.758, 240.500, 240.811, 243.490,
        243.490, 242.499, 239.312, 238.758, 238.758, 238.758
    };
    static constexpr double dec_t[16] = {
        0.0, 0.1, 0.15, 0.18, 0.2, 0.22, 0.24, 0.26, 0.28, 0.3,
        0.4, 0.5, 0.75, 1.0, 1.5, 2.0
    };
    static constexpr double dec_y[16] = {
        1.0, 1.0, 1.0, 0.98, 0.85, 0.55, 0.3, 0.16, 0.1, 0.07,
        0.045, 0.033, 0.02, 0.013, 0.007, 0.0
    };

    const double dt_ign = st.sivb_ign_dt_sec;
    const double t_bias = dt_ign + 147.26;
    const double thrust_nom = eval_table(t_in, f_out, 12, t_bias);
    const double mdot_nom   = eval_table(t_in, md_out, 12, t_bias);

    double decay = 1.0;
    if (st.sivb_cutoff && st.sivb_cutoff_dt_sec >= 0.0) {
        decay = eval_table(dec_t, dec_y, 16, st.sivb_cutoff_dt_sec);
        // Translucent white residual cryo-vapor puff as combustion snaps off
        r.seco_vent = smoothstep(0.16, 0.32, st.sivb_cutoff_dt_sec)
                    * (1.0 - smoothstep(0.85, 3.20, st.sivb_cutoff_dt_sec));
    }

    r.throttle = clampd((thrust_nom / kPeakThrust_N) * decay, 0.0, 1.0);
    // Pre-start cryogenic LH2/LOX chilldown bleed (0.00..1.32 s while m_dot > 0 and thrust = 0)
    r.bleed_vis = smoothstep(0.02, 0.18, dt_ign) * (1.0 - smoothstep(1.28, 1.95, dt_ign));
    r.pu_shift  = smoothstep(458.0, 480.0, t_bias);
    r.vex_mps   = (thrust_nom > 1e4 && mdot_nom > 1.0)
                  ? clampd(thrust_nom / mdot_nom, 2600.0, 4200.0)
                  : 3200.0;
    return r;
}

// Apollo Thiokol TE-395 Tower Jettison Motor solid-propellant profile (~1.15 s burn).
static double les_tjm_throttle(double dt_sec) {
    static constexpr double xs[6] = {0.0, 0.03, 0.12, 0.82, 0.98, 1.18};
    static constexpr double ys[6] = {0.0, 0.92, 1.00, 0.94, 0.25, 0.00};
    if (dt_sec < 0.0 || dt_sec > 1.18) return 0.0;
    return clampd(eval_table(xs, ys, 6, dt_sec), 0.0, 1.0);
}

struct H1Regime {
    double th_in      = 0.0;
    double th_out     = 0.0;
    double active_n   = 0.0;
    double p_amb_pa   = 101325.0;
    double rho_amb    = 1.225;
    double p_eff_pa   = 101325.0;
    double rp         = 1.0;
    double log_rp     = 0.0;
    double theta_pm   = 0.0;
    double vac_blend  = 0.0;
    double tropo_o2   = 1.0;
    double ieco_only  = 0.0;
    double r_max      = 4.0;
    double x_mach     = 14.0;
    double total_len  = 30.0;
    double vex_mps    = 2550.0;
};

static H1Regime evaluate_h1_regime(const SibPlumeState &st) {
    H1Regime r{};
    Atmo at = standard_atmosphere(st.altitude_m);
    r.p_amb_pa = at.pressure_pa;
    r.rho_amb  = at.density_kgm3;

    // Pre-liftoff H-1 ignition sequence begins at T-3.0 s on the LC-34 hold-down
    // arms (pairs ignite staggered over ~0.6 s, reaching 100% thrust by T-1.0 s).
    const bool pre_liftoff_ign = (!st.liftoff && st.met_sec >= -3.05 && st.met_sec < 5.0
                                  && st.h_above_pad_m < 100.0);
    if (!st.liftoff && !pre_liftoff_ign) return r;

    double ig = st.liftoff
                ? 1.0
                : smoothstep(-3.0, -1.05, st.met_sec);
    r.th_in  = st.ieco ? ((st.ieco_dt_sec >= 0.0) ? h1_cutoff_throttle(st.ieco_dt_sec) : 0.0) : ig;
    r.th_out = st.oeco ? ((st.oeco_dt_sec >= 0.0) ? h1_cutoff_throttle(st.oeco_dt_sec) : 0.0) : ig;
    r.active_n = 4.0 * r.th_in + 4.0 * r.th_out;

    // Rocketdyne H-1 (8:1 area ratio, RP-1/LOX): Pe ~ 78 kPa, Me ~ 3.05, gamma ~ 1.22.
    constexpr double kPe_pa = 78000.0;
    constexpr double kGamma = 1.22;
    constexpr double kMe    = 3.05;
    double q_inf = 0.5 * at.density_kgm3 * st.airspeed_mps * st.airspeed_mps;
    r.p_eff_pa = std::max(at.pressure_pa + 0.032 * q_inf, 14.0);

    double cluster_scale = (r.active_n > 0.01) ? std::pow(r.active_n / 8.0, 0.35) : 0.0;
    r.rp     = (kPe_pa / r.p_eff_pa) * std::max(0.35, cluster_scale);
    r.log_rp = std::log10(std::max(1.0, r.rp));

    double nu_e = prandtl_meyer_rad(kMe, kGamma);
    double P0_over_Pe = std::pow(1.0 + 0.5 * (kGamma - 1.0) * kMe * kMe,
                                 kGamma / (kGamma - 1.0));
    double P0_over_Pb = P0_over_Pe * std::max(1.0, r.rp);
    double M_b_sq = (2.0 / (kGamma - 1.0)) *
                    (std::pow(P0_over_Pb, (kGamma - 1.0) / kGamma) - 1.0);
    double M_b  = std::sqrt(std::max(kMe * kMe, M_b_sq));
    r.theta_pm  = clampd(prandtl_meyer_rad(M_b, kGamma) - nu_e, 0.0, 75.0 * kDegToRad);

    r.vac_blend = smoothstep(0.18, 2.55, r.log_rp);
    r.tropo_o2  = clampd(std::pow(at.density_kgm3 / 1.225, 0.55), 0.0, 1.0);
    r.ieco_only = clampd((r.th_out - r.th_in) * r.th_out, 0.0, 1.0);

    // Ashkenas-Sherman underexpanded barrel scaling:
    //   80s (15 km, rp~6):   r_max ~ 9 m,  x_mach ~ 21 m
    //   100s (26 km, rp~28): r_max ~ 17 m, x_mach ~ 31 m
    //   140s (56 km, rp~900):r_max ~ 33 m, x_mach ~ 44 m
    double rp_pow = std::pow(std::max(1.0, r.rp), 0.36);
    r.r_max     = std::min(34.0, 3.2 + 2.75 * rp_pow * (1.0 - 0.10 * r.ieco_only));
    r.x_mach    = std::min(46.0, 11.5 + 4.3 * rp_pow);
    r.total_len = std::min(92.0, r.x_mach * (2.35 - 0.30 * r.vac_blend));
    r.vex_mps   = h1_exhaust_velocity_mps(st.met_sec);
    return r;
}

// --- 4x4 Column-Major Matrix Multiply & Inverse (double precision) -------

static void mul_mat4(const double a[16], const double b[16], double out[16]) {
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += a[k * 4 + row] * b[col * 4 + k];
            }
            out[col * 4 + row] = s;
        }
    }
}

static bool invert_mat4(const double m[16], float out_f[16]) {
    double a[4][8];
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            a[r][c]     = m[c * 4 + r];
            a[r][c + 4] = (r == c) ? 1.0 : 0.0;
        }
    }
    for (int col = 0; col < 4; ++col) {
        int piv = col;
        double best = std::abs(a[col][col]);
        for (int r = col + 1; r < 4; ++r) {
            if (std::abs(a[r][col]) > best) { best = std::abs(a[r][col]); piv = r; }
        }
        if (best < 1e-18) return false;
        if (piv != col) {
            for (int c = 0; c < 8; ++c) std::swap(a[col][c], a[piv][c]);
        }
        double inv_p = 1.0 / a[col][col];
        for (int c = 0; c < 8; ++c) a[col][c] *= inv_p;
        for (int r = 0; r < 4; ++r) {
            if (r == col) continue;
            double f = a[r][col];
            for (int c = 0; c < 8; ++c) a[r][c] -= f * a[col][c];
        }
    }
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
            out_f[c * 4 + r] = static_cast<float>(a[r][c + 4]);
        }
    }
    return true;
}

// --- GLSL 2.0 Extension Loader (GLX on Linux, WGL on Windows) ------------

static void *resolve_gl_proc(const char *name) {
#ifdef _WIN32
    return reinterpret_cast<void *>(wglGetProcAddress(name));
#else
    return reinterpret_cast<void *>(
        glXGetProcAddressARB(reinterpret_cast<const GLubyte *>(name)));
#endif
}

struct GlslProcs {
    PFNGLCREATESHADERPROC      create_shader     = nullptr;
    PFNGLSHADERSOURCEPROC      shader_source     = nullptr;
    PFNGLCOMPILESHADERPROC     compile_shader    = nullptr;
    PFNGLGETSHADERIVPROC       get_shader_iv     = nullptr;
    PFNGLGETSHADERINFOLOGPROC  get_shader_log    = nullptr;
    PFNGLDELETESHADERPROC      delete_shader     = nullptr;
    PFNGLCREATEPROGRAMPROC     create_program    = nullptr;
    PFNGLATTACHSHADERPROC      attach_shader     = nullptr;
    PFNGLLINKPROGRAMPROC       link_program      = nullptr;
    PFNGLGETPROGRAMIVPROC      get_program_iv    = nullptr;
    PFNGLGETPROGRAMINFOLOGPROC get_program_log   = nullptr;
    PFNGLUSEPROGRAMPROC        use_program       = nullptr;
    PFNGLGETUNIFORMLOCATIONPROC get_uniform_loc  = nullptr;
    PFNGLUNIFORM1FPROC         uniform1f         = nullptr;
    PFNGLUNIFORM1IPROC         uniform1i         = nullptr;
    PFNGLUNIFORM3FPROC         uniform3f         = nullptr;
    PFNGLUNIFORM4FPROC         uniform4f         = nullptr;
    PFNGLUNIFORMMATRIX4FVPROC  uniform_mat4fv    = nullptr;

    bool available() const {
        return create_shader && shader_source && compile_shader &&
               get_shader_iv && get_shader_log && delete_shader &&
               create_program && attach_shader && link_program &&
               get_program_iv && get_program_log && use_program &&
               get_uniform_loc && uniform1f && uniform1i &&
               uniform3f && uniform4f && uniform_mat4fv;
    }

    void resolve() {
        create_shader   = reinterpret_cast<PFNGLCREATESHADERPROC>(resolve_gl_proc("glCreateShader"));
        shader_source   = reinterpret_cast<PFNGLSHADERSOURCEPROC>(resolve_gl_proc("glShaderSource"));
        compile_shader  = reinterpret_cast<PFNGLCOMPILESHADERPROC>(resolve_gl_proc("glCompileShader"));
        get_shader_iv   = reinterpret_cast<PFNGLGETSHADERIVPROC>(resolve_gl_proc("glGetShaderiv"));
        get_shader_log  = reinterpret_cast<PFNGLGETSHADERINFOLOGPROC>(resolve_gl_proc("glGetShaderInfoLog"));
        delete_shader   = reinterpret_cast<PFNGLDELETESHADERPROC>(resolve_gl_proc("glDeleteShader"));
        create_program  = reinterpret_cast<PFNGLCREATEPROGRAMPROC>(resolve_gl_proc("glCreateProgram"));
        attach_shader   = reinterpret_cast<PFNGLATTACHSHADERPROC>(resolve_gl_proc("glAttachShader"));
        link_program    = reinterpret_cast<PFNGLLINKPROGRAMPROC>(resolve_gl_proc("glLinkProgram"));
        get_program_iv  = reinterpret_cast<PFNGLGETPROGRAMIVPROC>(resolve_gl_proc("glGetProgramiv"));
        get_program_log = reinterpret_cast<PFNGLGETPROGRAMINFOLOGPROC>(resolve_gl_proc("glGetProgramInfoLog"));
        use_program     = reinterpret_cast<PFNGLUSEPROGRAMPROC>(resolve_gl_proc("glUseProgram"));
        get_uniform_loc = reinterpret_cast<PFNGLGETUNIFORMLOCATIONPROC>(resolve_gl_proc("glGetUniformLocation"));
        uniform1f       = reinterpret_cast<PFNGLUNIFORM1FPROC>(resolve_gl_proc("glUniform1f"));
        uniform1i       = reinterpret_cast<PFNGLUNIFORM1IPROC>(resolve_gl_proc("glUniform1i"));
        uniform3f       = reinterpret_cast<PFNGLUNIFORM3FPROC>(resolve_gl_proc("glUniform3f"));
        uniform4f       = reinterpret_cast<PFNGLUNIFORM4FPROC>(resolve_gl_proc("glUniform4f"));
        uniform_mat4fv  = reinterpret_cast<PFNGLUNIFORMMATRIX4FVPROC>(resolve_gl_proc("glUniformMatrix4fv"));
    }
};

// =========================================================================
// GLSL 1.20 Volumetric Raymarching Shaders (universal NVIDIA/Mesa/Windows)
// =========================================================================

static const char *kVertShaderSrc = R"GLSL(
#version 120
void main() {
    gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;
}
)GLSL";

static const char *kFragShaderSrc = R"GLSL(
#version 120

uniform mat4  u_inv_mvp;
uniform vec4  u_vp;          // (vp_x, vp_y, vp_w, vp_h)
uniform vec3  u_cam_body;    // camera origin in S-IB body frame [m]
uniform vec3  u_sun_body;    // sun unit vector in S-IB body frame
uniform float u_sun_vis;     // 0..1 sunlight factor
uniform vec3  u_box_min;     // active raymarch AABB min [m]
uniform vec3  u_box_max;     // active raymarch AABB max [m]
uniform sampler2D u_depth_tex;

// Flight & gasdynamics uniforms
uniform float u_time;        // MET seconds
uniform float u_vex_mps;     // H-1 physical exhaust velocity T / m_dot [m/s] (~2440-2830)
uniform float u_airspeed;    // vehicle airspeed [m/s] for smoke-wake slipstream
uniform float u_th_in;       // inboard 4 H-1 throttle [0..1]
uniform float u_th_out;      // outboard 4 H-1 throttle [0..1]
uniform float u_log_rp;      // log10(max(1, P_e / P_eff))
uniform float u_vac_blend;   // 0 = dense troposphere, 1 = high-alt vacuum
uniform float u_tropo_o2;    // 1 = rich sea-level O2, 0 = vacuum
uniform float u_ieco_only;   // 1 when only 4 outboard engines fire
uniform float u_theta_pm;    // Prandtl-Meyer turning angle [rad]
uniform float u_r_max;       // merged barrel max radius [m]
uniform float u_x_mach;      // Mach disk axial distance [m]
uniform float u_total_len;   // total luminous plume length [m]

// Post-MECO venting & S-IB retrorockets
uniform float u_vent_vis;    // 0..1 post-MECO sunlit outgassing trail
uniform float u_retro_th;    // 0..1 retrorocket active motor thrust
uniform float u_retro_dt;    // seconds since bStageSep (<0 if inactive)

// S-IVB ullage, J-2 cryogenic mainstage, & LES Tower Jettison Motor
uniform float u_ullage_th;   // 0..1 S-IVB solid ullage throttle
uniform float u_ullage_dt;   // seconds since bUllageMotorStart
uniform float u_j2_th;       // 0..1 J-2 normalized thrust (1.0 = 1005 kN)
uniform float u_j2_bleed;    // 0..1 J-2 pre-start cryo bleed cloud
uniform float u_j2_seco_v;   // 0..1 J-2 post-SECO cryo vapor tailoff
uniform float u_j2_vex;      // J-2 physical exhaust velocity [m/s] (3281-4129)
uniform float u_j2_pu;       // 0 = 5.5:1 mainstage, 1 = 4.5:1 PU-shifted
uniform float u_les_th;      // 0..1 LES Tower Jettison Motor throttle
uniform float u_les_dt;      // seconds since LES_Jettison
uniform vec3  u_aps_m1;      // APS Module I (+Z) levels: (P, II, IV)
uniform vec3  u_aps_m3;      // APS Module III (-Z) levels: (P, II, IV)

// LC-34 pad liftoff ground plume, flame deflector, & water deluge uniforms
uniform float u_h1_dclip;    // max aft distance for H-1 jet before hitting pad ground
uniform float u_pad_th;      // 0..1 H-1 ignition/burn throttle at pad
uniform float u_pad_deluge;  // 0..1 water deluge curtain intensity (T-5 s+)
uniform float u_pad_h;       // vehicle height above hold-down plane [m]
uniform float u_pad_tau;     // seconds since H-1 ignition (MET + 3.0 s)

// Ambient air condensation uniforms (82 F / 70 F dewpoint, 20 kt E wind -> climb)
uniform vec3  u_cryo_flow;     // relative airflow vector past rocket in S-IB body [m/s]
uniform vec3  u_cryo_wind_dir; // unit downwind surface drift vector (West + slight sink)
uniform float u_cryo_humid;    // 0..1 atmospheric moisture factor vs altitude
uniform float u_cryo_burst;    // 0..1 acoustic frost-dust / boil-off surge at ignition
uniform float u_cryo_fire;     // 0..1 active H-1 plume firelight under-illumination
uniform float u_cryo_mach;     // vehicle Mach number (subtle transonic vapor collar)

uniform float u_pass_mode;   // 0=H1, 1=Retro, 2=Ullage, 3=J-2, 4=LES, 5=APS, 6=Pad, 7=Cryo

// --- Fast 3D hash & smooth value noise (no uint ops -> GLSL 1.20 safe) ---

float hash31(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.x + p.y) * p.z);
}

float noise3(vec3 p) {
    vec3 i = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);

    float n000 = hash31(i + vec3(0.0, 0.0, 0.0));
    float n100 = hash31(i + vec3(1.0, 0.0, 0.0));
    float n010 = hash31(i + vec3(0.0, 1.0, 0.0));
    float n110 = hash31(i + vec3(1.0, 1.0, 0.0));
    float n001 = hash31(i + vec3(0.0, 0.0, 1.0));
    float n101 = hash31(i + vec3(1.0, 0.0, 1.0));
    float n011 = hash31(i + vec3(0.0, 1.0, 1.0));
    float n111 = hash31(i + vec3(1.0, 1.0, 1.0));

    float nx00 = mix(n000, n100, f.x);
    float nx10 = mix(n010, n110, f.x);
    float nx01 = mix(n001, n101, f.x);
    float nx11 = mix(n011, n111, f.x);
    float nxy0 = mix(nx00, nx10, f.y);
    float nxy1 = mix(nx01, nx11, f.y);
    return mix(nxy0, nxy1, f.z);
}

float fbm3(vec3 p) {
    float v = 0.0;
    float a = 0.55;
    v += a * noise3(p); p = p * 2.07 + vec3(13.1, 7.7, 5.3); a *= 0.5;
    v += a * noise3(p); p = p * 2.03 + vec3(3.7, 17.3, 11.9); a *= 0.5;
    v += a * noise3(p);
    return v;
}

// --- RP-1/LOX soot continuum + afterburning blackbody color ramp ---------
// Maps normalized thermal excitation T_n in [0..1.35] (~900 K -> 3100 K):
//   0.15 = deep crimson-red (IECO outer bell)
//   0.45 = fiery orange-amber (140s vacuum bell & retrorockets)
//   0.78 = bright golden-yellow (80s/100s barrel & Mach disk)
//   1.15+= blinding incandescent white-yellow (24s/40s sea-level core)
vec3 plume_blackbody(float tn) {
    tn = clamp(tn, 0.0, 1.45);
    vec3 c0 = vec3(0.26, 0.012, 0.004);
    vec3 c1 = vec3(0.84, 0.085, 0.014);
    vec3 c2 = vec3(1.00, 0.340, 0.038);
    vec3 c3 = vec3(1.00, 0.740, 0.190);
    vec3 c4 = vec3(1.42, 1.360, 1.180);
    if (tn < 0.25) return mix(c0, c1, tn / 0.25);
    if (tn < 0.55) return mix(c1, c2, (tn - 0.25) / 0.30);
    if (tn < 0.85) return mix(c2, c3, (tn - 0.55) / 0.30);
    return mix(c3, c4, clamp((tn - 0.85) / 0.50, 0.0, 1.0));
}

vec2 intersect_aabb(vec3 ro, vec3 rd, vec3 bmin, vec3 bmax) {
    vec3 inv_d = 1.0 / (rd + vec3(1e-9));
    vec3 t0 = (bmin - ro) * inv_d;
    vec3 t1 = (bmax - ro) * inv_d;
    vec3 tmin = min(t0, t1);
    vec3 tmax = max(t0, t1);
    float enter = max(max(tmin.x, tmin.y), tmin.z);
    float exit  = min(min(tmax.x, tmax.y), tmax.z);
    return vec2(enter, exit);
}

// Evaluate one individual canted H-1 nozzle jet contribution (emit, temp)
void eval_h1_jet(vec3 p, vec3 noz_pos, vec3 noz_dir, float throttle,
                 float is_outboard, float turb, float spread_tan,
                 inout vec3 emit_sum) {
    if (throttle <= 0.01) return;
    vec3 rel = p - noz_pos;
    float d = dot(rel, noz_dir);
    if (d < -0.6) return;

    // Low altitude: outboard jets are distinct ~14 m outward-canted plumes,
    // while inboard nozzles feed the coalesced 2x-length central plume (~28 m).
    // High altitude: all active jets flare into striated shear rays inside barrel.
    float jet_len_sl = mix(10.0, 14.5, is_outboard);
    float jet_len    = mix(jet_len_sl, 22.0, u_vac_blend) * (0.45 + 0.55 * throttle);
    if (d > jet_len * 1.25) return;

    vec3 perp = rel - noz_dir * d;
    float r = length(perp);
    float s = clamp(d / jet_len, 0.0, 1.0);

    // Radius: taut standing supersonic wave (only slight high-frequency acoustic
    // shimmer on boundary; internal striations carry the high-speed turbulence)
    float diamond = (1.0 - u_vac_blend) * 0.12 * sin(s * 14.137);
    float r_sl = 0.60 * (1.0 + 0.42 * s + diamond) * (1.0 - 0.70 * s * s);
    float r_va = 0.60 + max(0.0, d) * spread_tan * pow(1.0 - 0.30 * s, 0.65);
    float rad  = max(0.18, mix(r_sl, r_va, u_vac_blend));
    rad *= (0.95 + 0.10 * turb);

    float nr = r / rad;
    if (nr > 1.30) return;

    float radial_w = exp(-2.4 * nr * nr) * (1.0 - smoothstep(0.75, 1.30, nr));
    float entry_w  = smoothstep(-0.4, 0.35, d);
    float axial_w  = pow(1.0 - s, mix(1.10, 1.75, u_vac_blend));
    // High-altitude individual jets concentrate near nozzle exits + striated rays
    float alt_att  = mix(0.86 + 0.28 * turb, exp(-1.85 * s) * (0.62 + 0.70 * turb), u_vac_blend);
    float shock_hi = 1.0 + (1.0 - u_vac_blend) * 0.28 * max(0.0, cos(s * 14.137));

    // Thermal temperature: blinding white-yellow at sea level -> warm orange-gold -> crimson IECO
    float t_sl = mix(1.26, 0.56, s) * (0.88 + 0.22 * (1.0 - clamp(nr, 0.0, 1.0))) * shock_hi;
    float t_va = mix(0.64, 0.24, s) * (0.82 + 0.32 * turb) * (1.0 - 0.36 * u_ieco_only);
    float tn   = mix(t_sl, t_va, u_vac_blend);

    float strength = throttle * mix(mix(0.42, 0.94, is_outboard), 0.26, u_vac_blend)
                   * (1.0 - 0.22 * u_ieco_only);
    emit_sum += plume_blackbody(tn) * (strength * radial_w * entry_w * axial_w * alt_att);
}

// Evaluate one S-IVB 150-lbf hypergolic (MMH / N2O4) vacuum APS thruster jet
void eval_aps_jet(vec3 p, vec3 npos, vec3 ndir, float level,
                  float adv_aps, float flicker, inout vec3 emit_sum) {
    if (level <= 0.01) return;
    vec3  rel = p - npos;
    float d   = dot(rel, ndir);
    if (d < -0.15 || d > 5.4) return;
    vec3  perp = rel - ndir * d;
    float rp   = length(perp);

    float jlen = 3.8 + 1.0 * level;
    float s    = clamp(d / jlen, 0.0, 1.0);
    // Supersonic hypergolic exhaust (~2850 m/s): crisp near-nozzle core + rapid vacuum fan
    vec3  tp   = vec3(d * 0.09 - adv_aps, perp.x * 1.8 + perp.y * 1.4, perp.z * 1.6);
    float tn   = fbm3(tp);
    float jrad = (0.086 + max(0.0, d) * 0.44 * pow(s + 0.06, 0.80)) * (0.93 + 0.14 * tn);
    float nr   = rp / max(0.08, jrad);
    if (nr > 1.25) return;

    float rw = exp(-2.6 * nr * nr) * (1.0 - smoothstep(0.72, 1.25, nr));
    float aw = smoothstep(-0.08, 0.14, d) * pow(1.0 - s, 1.55);
    // Clean hypergolic MMH/N2O4 vacuum color: bright ivory/pale gold core -> translucent peach-white fan
    vec3  col = mix(vec3(1.22, 1.04, 0.80),
                    vec3(0.88, 0.72, 0.68),
                    clamp(s * 0.85 + nr * 0.30, 0.0, 1.0));
    emit_sum += col * (level * 1.35 * rw * aw * (0.86 + 0.28 * tn) * flicker);
}

// Evaluate ambient condensation contribution from one exact S-IB outer white LOX tank
// (70-inch Redstone-derived tank, radius 0.889 m, X = 5.4 .. 23.9 m).
// Only the 4 white LOX tanks produce cryogenic frost & condensation; the 4 alternating
// black RP-1 tanks stay ambient-temperature and dry.
void eval_sib_lox_tank_cond(vec3 p, vec2 t_ctr, vec3 w_dir, float pad_w, float ascent_w,
                            float flow_spd, float burst_k,
                            inout float dens_pad, inout float dens_asc, inout vec3 n_accum) {
    // 1. Pad / low-speed downwind condensation plume driven by 20 kt Easterly breeze
    //    (drifting West + parabolically sinking from negative cold-air buoyancy)
    if (pad_w > 0.005 && p.x > 0.5 && p.x < 26.8) {
        // Project point relative to LOX tank cylinder onto downwind drift axis w_dir
        float x_cl = clamp(p.x, 5.6, 23.8);
        vec3  src  = vec3(x_cl, t_ctr.x, t_ctr.y);
        vec3  rel  = p - src;
        float d_w  = dot(rel, w_dir);
        if (d_w > -0.95 && d_w < 11.2) {
            vec3  perp  = rel - w_dir * max(0.0, d_w);
            float r_p   = length(perp.yz);
            float d_pos = max(0.0, d_w);
            float u_d   = clamp(d_pos / 9.8, 0.0, 1.0);

            // Multi-scale curling turbulence advected downwind at 20 kt (~10.3 m/s)
            vec3  adv  = w_dir * mod(u_time * max(7.0, min(flow_spd, 18.0)), 512.0);
            vec3  np   = (p - adv) * vec3(0.32, 0.38, 0.38) + vec3(0.0, t_ctr.x * 0.9, t_ctr.y * 0.9);
            float n1   = fbm3(np);
            float n2   = fbm3(np * 2.25 + vec3(5.3, 11.7, 3.1));
            float n3   = fbm3(np * 4.10 + vec3(13.7, 2.9, 8.3));
            float puff = 0.50 * n1 + 0.34 * n2 + 0.16 * n3;

            // Organic turbulent vertical edge + parabolic cold-air droop
            float droop   = 0.030 * d_pos * d_pos;
            float x_turb  = (n1 - 0.48) * (2.4 + 6.5 * u_d) + (n2 - 0.48) * (1.2 + 2.8 * u_d);
            float x_src   = p.x - w_dir.x * d_pos + droop + x_turb;
            float x_env   = smoothstep(4.2, 9.5, x_src) * (1.0 - smoothstep(17.5, 24.4, x_src));
            // Plume billows outward & breaks into wispy curls downwind (1/2 reach)
            float r_plume = (0.92 + 1.65 * pow(u_d, 0.72) + 0.50 * burst_k) * (0.72 + 0.56 * puff);
            float nr      = r_p / r_plume;
            float wall_out = smoothstep(0.76, 1.02, length(p.yz - t_ctr));
            if (nr < 1.35 && x_env > 0.01) {
                float w_r    = exp(-2.1 * nr * nr) * (1.0 - smoothstep(0.72, 1.35, nr));
                float w_d    = smoothstep(-0.85, 0.55, d_w) * pow(1.0 - u_d, 1.65);
                // Higher threshold farther downwind so plumes break into curling wisps!
                float thr0   = mix(0.28, 0.46, u_d);
                float billow = smoothstep(thr0, thr0 + 0.30, puff);
                float d_c    = pad_w * x_env * wall_out * w_r * w_d * billow * (0.72 + 0.95 * burst_k);
                dens_pad    += d_c;
                n_accum     += normalize(perp + vec3(0.28, 0.0, 0.0) + vec3(0.0, 1e-4, 0.0)) * d_c;
            }
        }
    }

    // 2. Ascent boundary-layer condensation ribbon clinging to each white LOX tank
    //    (streaming aft along -X, thickening downward toward aft skirt & fins)
    if (ascent_w > 0.005 && p.x > 0.8 && p.x < 24.6) {
        vec2  dp_yz = p.yz - t_ctr;
        float r_t   = length(dp_yz);
        if (r_t > 0.80 && r_t < 3.40) {
            // Distance aft from top of LOX tank (0 at X=24.0 -> 1 at X=4.0)
            float s_aft = clamp((24.0 - p.x) / 20.0, 0.0, 1.0);
            // Exposed exterior arc of the white LOX tank (r_cyl > 2.35 m)
            float ext_w = smoothstep(2.30, 2.98, length(p.yz));
            // Boundary layer grows from 0.35 m near top to 1.85 m turbulent sheath near fins
            float bl_th = 0.36 + 1.55 * pow(s_aft, 0.72);
            float dr    = (r_t - 0.885) / bl_th;
            if (dr > -0.15 && dr < 1.35 && ext_w > 0.01) {
                float adv_x = mod(u_time * clamp(u_airspeed, 24.0, 280.0) * 0.19, 512.0);
                // Silky axially-stretched turbulent vapor streaks (matching Apollo 7 Tracking E-38!)
                vec3  sp = vec3(p.x * 0.11 + adv_x, dp_yz.x * 0.85, dp_yz.y * 0.85);
                float sn = fbm3(sp);
                float sf = fbm3(sp * 2.35 + vec3(3.1, 7.9, 13.7));
                float streak = smoothstep(0.24, 0.64, 0.62 * sn + 0.38 * sf);
                float rw = smoothstep(-0.12, 0.14, dr) * exp(-1.95 * max(0.0, dr) * max(0.0, dr))
                         * (1.0 - smoothstep(0.72, 1.35, dr));
                float aw = smoothstep(24.4, 21.5, p.x) * (0.42 + 0.78 * pow(s_aft, 0.52));
                float d_c = ascent_w * ext_w * rw * aw * streak * 1.85;
                dens_asc += d_c;
                n_accum  += normalize(vec3(0.14, dp_yz.x, dp_yz.y) + vec3(0.0, 1e-4, 0.0)) * d_c;
            }
        }
    }
}

void main() {
    vec2 uv  = (gl_FragCoord.xy - u_vp.xy) / u_vp.zw;
    vec2 ndc = uv * 2.0 - 1.0;

    // Reconstruct exact ray in S-IB body coordinates
    vec4 far_h = u_inv_mvp * vec4(ndc, 1.0, 1.0);
    vec3 p_far = far_h.xyz / far_h.w;
    vec3 ro    = u_cam_body;
    vec3 rd    = normalize(p_far - ro);

    // Hardware depth-buffer occlusion against Saturn IB, S-IVB, and pedestal
    float scene_z = texture2D(u_depth_tex, uv).r;
    float t_scene = 1e6;
    if (scene_z < 0.99998) {
        vec4 hit_h = u_inv_mvp * vec4(ndc, scene_z * 2.0 - 1.0, 1.0);
        vec3 p_hit = hit_h.xyz / hit_h.w;
        t_scene = dot(p_hit - ro, rd);
    }

    vec2 box_t = intersect_aabb(ro, rd, u_box_min, u_box_max);
    float t_start = max(box_t.x, 0.0);
    float t_end   = min(box_t.y, t_scene);
    if (t_end <= t_start) discard;

    // Interleaved gradient noise per-pixel ray jitter to eliminate step banding
    float jitter = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));

    const int MAX_STEPS = 72;
    int   n_steps   = (u_pass_mode > 6.5) ? 60 : ((u_pass_mode > 5.5) ? 72 : 52);
    float march_len = t_end - t_start;
    float ds = march_len / float(n_steps);

    vec3  L_accum = vec3(0.0);
    float T       = 1.0;

    float active_frac = clamp(0.5 * u_th_in + 0.5 * u_th_out, 0.0, 1.0);
    float barrel_vis  = smoothstep(0.06, 0.52, u_log_rp) * active_frac;
    float mid_alt     = smoothstep(0.18, 0.85, u_log_rp) * (1.0 - smoothstep(1.85, 2.85, u_log_rp));
    float spread_tan  = tan(0.05 + 0.55 * u_theta_pm);
    float pinch_str   = 0.44 * (1.0 - 0.72 * smoothstep(1.40, 2.90, u_log_rp));
    float lip_exp     = 0.54 - 0.22 * u_vac_blend;
    float ieco_dim    = 1.0 - 0.64 * u_ieco_only;
    // High-frequency acoustic / combustion instability shimmer (supersonic roar)
    float flicker     = 0.94 + 0.04 * sin(u_time * 187.0) + 0.02 * cos(u_time * 311.0);
    // Keep advected phase wrapped in [0..512] so float32 noise stays sharp over long flights
    float adv_supersonic = mod(u_time * u_vex_mps * 0.032, 512.0);
    float adv_fine       = mod(u_time * u_vex_mps * 0.085, 512.0);
    float adv_smoke      = mod(u_time * max(65.0, u_airspeed) * 0.11, 512.0);
    float adv_retro      = mod(u_time * 2400.0 * 0.045, 512.0);
    float adv_j2         = mod(u_time * max(2400.0, u_j2_vex) * 0.026, 512.0);
    float adv_j2_fine    = mod(u_time * max(2400.0, u_j2_vex) * 0.072, 512.0);

    for (int i = 0; i < MAX_STEPS; ++i) {
        if (i >= n_steps) break;
        if (T < 0.015) break;
        float t = t_start + (float(i) + jitter) * ds;
        vec3  p = ro + rd * t;

        vec3  emit   = vec3(0.0);
        float sigma  = 0.0;
        vec3  scat   = vec3(0.0);

        if (u_pass_mode < 0.5) {
            // =============================================================
            // PASS 0: H-1 8-Engine Cluster + Barrel/Mach Disk + Smoke/Vent
            // =============================================================
            float d   = -p.x;                // distance aft of nozzle exit plane
            float ryz = length(p.yz);
            float pad_clip = 1.0 - smoothstep(u_h1_dclip - 1.8, u_h1_dclip + 0.4, d);

            // Physical supersonic exhaust advection at v_e (~2440-2830 m/s = 8000-9300 ft/s):
            // In a single 1/60s frame, exhaust travels ~44 m, so eddies stretch into taut
            // longitudinal motion-blurred streaks (~15:1 axial elongation) that strobe
            // rapidly rather than drifting lazily like a low-speed candle flame!
            vec3  p_flow = vec3(p.x * 0.032 + adv_supersonic, p.y * 0.52, p.z * 0.52);
            float turb   = fbm3(p_flow);
            float fine_t = noise3(vec3(p.x * 0.085 + adv_fine, p.y * 0.95, p.z * 0.95));

            if (active_frac > 0.01 && d > -3.5) {
                // 1. Base recirculation & gas-generator flame collar around aft skirt/fins
                //    Low alt (24s/40s): rich warm amber gas-generator glow under fins
                //    High alt (140s/IECO): glowing collar wrapping slightly forward onto skirt
                float bx = p.x - (1.0 * u_vac_blend - 0.4);
                float br_scale = 3.5 + 3.6 * u_vac_blend * (1.0 - 0.28 * u_ieco_only);
                float base_r2  = (bx * bx) / (2.0 + 3.4 * u_vac_blend) + (ryz * ryz) / (br_scale * br_scale);
                if (base_r2 < 2.2) {
                    float bw = exp(-2.1 * base_r2) * (0.76 + 0.44 * turb);
                    float bt = mix(0.50, 0.44, u_vac_blend) * (1.0 - 0.32 * u_ieco_only);
                    float bs = active_frac * (0.28 + 0.10 * u_vac_blend) * (1.0 - 0.42 * u_ieco_only);
                    emit += plume_blackbody(bt) * (bw * bs);
                }

                // 2. Coalesced central 4-inboard merged plume (~28 m = 2x outer plume length!)
                //    Plainly visible in 24s & 40s footage; shuts down immediately at IECO!
                if (u_th_in > 0.01 && u_vac_blend < 0.88 && d > -0.5 && d < 36.0) {
                    float c_vis = u_th_in * (1.0 - smoothstep(0.32, 0.88, u_vac_blend));
                    float c_len = 28.5 * (0.50 + 0.50 * u_th_in);
                    float s = clamp(d / c_len, 0.0, 1.0);
                    float diam = (1.0 - u_vac_blend) * 0.10 * sin(s * 18.85);
                    float c_rad = max(0.22, (1.50 + 0.62 * sin(s * 2.356) + diam) * (1.0 - 0.72 * s * s));
                    // Taut supersonic jet boundary (high-speed striations modulate brightness, not floppy blobs)
                    c_rad *= (0.94 + 0.12 * turb);
                    float nr = ryz / c_rad;
                    if (nr < 1.30) {
                        float rw = exp(-2.2 * nr * nr) * (1.0 - smoothstep(0.75, 1.30, nr));
                        float ew = smoothstep(-0.3, 0.8, d) * pow(1.0 - s, 1.15);
                        float shk = 1.0 + (1.0 - u_vac_blend) * 0.22 * max(0.0, cos(s * 18.85));
                        float tn = mix(1.32, 0.52, s) * (0.88 + 0.22 * (1.0 - clamp(nr, 0.0, 1.0))) * shk;
                        float streak = 0.84 + 0.32 * turb;
                        emit += plume_blackbody(tn) * (c_vis * 0.92 * rw * ew * streak);
                    }
                }

                // 3. Four outboard H-1 jets (r=2.31 m, 6 deg outward cant, ~14.5 m at low alt)
                if (u_th_out > 0.01 && d > -0.8 && d < 32.0) {
                    const float c6 = 0.994522;
                    const float s6 = 0.104528;
                    const float h2 = 0.70710678;
                    const float r_ex = 2.5822;
                    const float x_ex = -0.0366;
                    eval_h1_jet(p, vec3(x_ex, -r_ex * h2,  r_ex * h2), vec3(-c6, -s6 * h2,  s6 * h2), u_th_out, 1.0, turb, spread_tan, emit);
                    eval_h1_jet(p, vec3(x_ex, -r_ex * h2, -r_ex * h2), vec3(-c6, -s6 * h2, -s6 * h2), u_th_out, 1.0, turb, spread_tan, emit);
                    eval_h1_jet(p, vec3(x_ex,  r_ex * h2, -r_ex * h2), vec3(-c6,  s6 * h2, -s6 * h2), u_th_out, 1.0, turb, spread_tan, emit);
                    eval_h1_jet(p, vec3(x_ex,  r_ex * h2,  r_ex * h2), vec3(-c6,  s6 * h2,  s6 * h2), u_th_out, 1.0, turb, spread_tan, emit);
                }

                // High-altitude inboard nozzle-exit rays (0, 90, 180, 270 deg)
                if (u_th_in > 0.01 && u_vac_blend > 0.25 && d > -0.6 && d < 28.0) {
                    const float c3 = 0.998630;
                    const float s3 = 0.052336;
                    const float r_in = 0.9281;
                    const float x_in = -0.0472;
                    float in_ray_w = u_th_in * smoothstep(0.25, 0.75, u_vac_blend);
                    eval_h1_jet(p, vec3(x_in,  0.0,  r_in), vec3(-c3,  0.0,  s3), in_ray_w, 0.0, turb, spread_tan, emit);
                    eval_h1_jet(p, vec3(x_in, -r_in,  0.0), vec3(-c3, -s3,  0.0), in_ray_w, 0.0, turb, spread_tan, emit);
                    eval_h1_jet(p, vec3(x_in,  0.0, -r_in), vec3(-c3,  0.0, -s3), in_ray_w, 0.0, turb, spread_tan, emit);
                    eval_h1_jet(p, vec3(x_in,  r_in,  0.0), vec3(-c3,  s3,  0.0), in_ray_w, 0.0, turb, spread_tan, emit);
                }

                // 4. Merged Underexpanded Barrel Shock + Mach Disk + Afterburning Tail
                //    (80s -> 100s -> 140s -> IECO)
                if (barrel_vis > 0.01 && d > -0.8 && d < u_total_len * 1.1) {
                    float xm_f = max(0.0, d) / max(1.0, u_x_mach);
                    float r_base = 3.1;
                    float rb;
                    if (xm_f <= 1.0) {
                        float arch  = sin(pow(max(xm_f, 1e-4), lip_exp) * 3.14159265);
                        float swell = (u_r_max - r_base) * pow(max(0.0, arch), 0.70);
                        float neck  = r_base + (u_r_max - r_base) * (1.0 - pinch_str) * smoothstep(0.35, 1.0, xm_f);
                        rb = max(r_base, r_base + swell * 0.86 + (neck - r_base) * 0.34);
                    } else {
                        float tail_u = clamp((d - u_x_mach) / max(1.0, u_total_len - u_x_mach), 0.0, 1.0);
                        float r_at_m = r_base + (u_r_max - r_base) * (1.0 - pinch_str) * 0.78;
                        float tail_sc = mix(0.42, 1.28, u_vac_blend);
                        rb = r_at_m * mix(1.0, tail_sc, smoothstep(0.0, 1.0, tail_u));
                    }

                    // Standing barrel shock with crisp radial striations + taut acoustic shimmer
                    // (no slow floppy blob wobble — standing wave pinned to supersonic flow!)
                    float ang = atan(p.y, p.z);
                    float rays = 0.82 + 0.24 * sin(ang * 8.0 + turb * 2.0) * (1.0 - 0.45 * u_ieco_only);
                    float wisp = 0.78 + 0.36 * turb + 0.24 * (fine_t - 0.5);
                    float rb_turb = rb * (0.95 + 0.10 * turb);
                    float u_r = ryz / max(0.5, rb_turb);

                    if (u_r < 1.22) {
                        // True 3D hollow-shell density: thick luminous shear layer near u_r~0.85,
                        // cooler/darker rapid-expansion core at u_r < 0.65 (at high altitude)!
                        // Raymarching this 3D shell AUTOMATICALLY produces natural optical-depth
                        // limb brightening matching 100s, 140s, 240s, and IECO!
                        float outer_edge = 1.0 - smoothstep(0.76, 1.20, u_r);
                        float shell_wall = smoothstep(0.42, 0.84, u_r) * outer_edge;
                        float core_fill  = (1.0 - smoothstep(0.0, 1.05, u_r)) * mix(0.72, 0.12, u_vac_blend);

                        // Bright forward base lip (near d = 0..5 m) & Mach disk recompression core!
                        float lip_glow   = 0.48 * exp(-xm_f * 4.5) * outer_edge;
                        float mach_ax    = exp(-pow((xm_f - 1.0) / 0.28, 2.0));
                        float mach_rad   = exp(-2.2 * u_r * u_r);
                        float mach_core  = mach_ax * mach_rad * (0.95 * mid_alt + 0.30 * u_vac_blend) * (1.0 - 0.82 * u_ieco_only);

                        // Long bright afterburning tail behind Mach disk at 80s (mid_alt)
                        float tail_env   = (xm_f <= 1.0)
                                           ? 1.0
                                           : pow(1.0 - clamp((d - u_x_mach) / max(1.0, u_total_len - u_x_mach), 0.0, 1.0),
                                                 mix(1.15, 2.05, u_vac_blend));
                        float entry_w    = smoothstep(-0.3, 1.6, d);

                        // Density normalization by 1/rb keeps integrated optical brightness consistent
                        // as the plume balloons from 9 m to 33 m radius!
                        float norm_dens  = (1.0 / max(4.5, rb)) * 1.42;
                        float vol_d      = entry_w * tail_env * norm_dens *
                                           ((shell_wall * wisp * rays + core_fill * (0.72 + 0.40 * turb)) +
                                            lip_glow * 0.65 * wisp + mach_core * 1.55);

                        // Local temperature T_n:
                        //   Wall cools with altitude (orange-gold 80s -> amber-red 140s -> crimson IECO)
                        //   Mach disk reheats flow sharply back to golden-yellow!
                        float t_wall = mix(0.66, 0.40, u_vac_blend) * (0.82 + 0.28 * turb)
                                     * (1.0 - 0.18 * clamp(xm_f - 1.0, 0.0, 1.0));
                        float t_mach = mix(0.86, 0.48, u_vac_blend);
                        float tn = mix(t_wall, t_mach, clamp(mach_ax * mach_rad * 1.35, 0.0, 1.0));
                        tn += 0.10 * lip_glow;
                        tn *= (1.0 - 0.46 * u_ieco_only);

                        emit += plume_blackbody(tn) * (barrel_vis * ieco_dim * vol_d * 0.88);
                    }
                }
            }

            // 5. Tropospheric sunlit kerosene soot / condensation smoke wake (24s & 40s!)
            //    Decelerated by ambient air to vehicle slipstream speed (u_airspeed).
            //    Near the launch pad (u_h1_dclip < 90 m), entrained deluge steam
            //    forms a thicker bright sunlit cream-white vertical column.
            if (active_frac > 0.01 && u_tropo_o2 > 0.12 && d > 11.0 && d < 88.0) {
                float smoke_vis = smoothstep(0.12, 0.55, u_tropo_o2) * active_frac;
                float pad_steam = 1.0 - smoothstep(18.0, 85.0, u_h1_dclip);
                float su = clamp((d - 11.0) / 74.0, 0.0, 1.0);
                vec3  sp = vec3(p.x * 0.11 + adv_smoke, p.y * 0.18, p.z * 0.18);
                float sn = fbm3(sp);
                float sw_rad = (2.8 + (7.2 + 4.5 * pad_steam) * pow(su, 0.80)) * (0.76 + 0.48 * sn);
                float nr = ryz / sw_rad;
                if (nr < 1.15) {
                    float d_smoke = exp(-2.0 * nr * nr) * smoothstep(0.0, 0.14, su) * (1.0 - smoothstep(0.45, 1.0, su));
                    d_smoke *= max(0.0, sn - 0.20) * (1.45 + 0.85 * pad_steam);
                    vec3 radial_n = normalize(vec3(0.0, p.y, p.z) + vec3(0.0, 1e-4, 0.0));
                    float sun_lit = (0.62 + 0.38 * max(0.0, dot(radial_n, u_sun_body))) * (0.45 + 0.55 * u_sun_vis);
                    float s_t = smoke_vis * d_smoke * (0.065 + 0.115 * pad_steam);
                    sigma += s_t;
                    vec3 wake_col = mix(vec3(0.56, 0.62, 0.78), vec3(0.92, 0.90, 0.88), pad_steam);
                    scat  += wake_col * sun_lit;
                }
            }

            // 6. Post-MECO faint sunlit residual outgassing / venting haze (MECO & Staging+5)
            if (u_vent_vis > 0.01 && d > 0.5 && d < 46.0) {
                float vu = clamp((d - 0.5) / 44.0, 0.0, 1.0);
                vec3  vp = vec3(p.x * 0.09 + mod(u_time * 14.0, 512.0), p.y * 0.16, p.z * 0.16);
                float vn = fbm3(vp);
                float vr = (2.4 + 9.0 * vu) * (0.78 + 0.42 * vn);
                float nr = ryz / vr;
                if (nr < 1.15) {
                    float dv = exp(-2.0 * nr * nr) * smoothstep(0.0, 0.12, vu) * (1.0 - vu) * max(0.0, vn - 0.18);
                    float sun_lit = 0.45 + 0.55 * u_sun_vis;
                    sigma += u_vent_vis * dv * 0.048;
                    scat  += vec3(0.60, 0.68, 0.82) * sun_lit;
                }
            }

            emit *= flicker * pad_clip;
            sigma *= pad_clip;
        } else if (u_pass_mode < 1.5) {
            // =============================================================
            // PASS 1: 4 S-IB Interstage Retrorockets + Expanding Al2O3 Clouds
            //         Exact physical nozzle exits on asm_sib.obj:
            //           STA 1134.0 in (X = 28.8036 m), R = 3.5624 m,
            //           clock = 45, 135, 225, 315 deg,
            //           cant = 9.5 deg outward from +X (matches
            //           S_IB_Stage_Retrorocket_Motors_Retro_Motor_cant_angle = 9.5
            //           in saturn_ib_stack.c and SIB_retro_rockets in asm_sib.obj).
            // =============================================================
            float dt = u_retro_dt;
            if (dt >= 0.0 && dt < 4.9) {
                const float x_ret  = 28.8036;
                const float r_ret  = 3.5624;
                const float h2     = 0.70710678;
                const float c_cant = 0.986286;  // cos(9.5 deg)
                const float s_cant = 0.165048;  // sin(9.5 deg)

                float cloud_env = smoothstep(0.04, 0.28, dt) * (1.0 - smoothstep(1.75, 4.70, dt));
                float cool_t    = smoothstep(1.05, 2.65, dt);
                vec3  cloud_col = mix(vec3(0.95, 0.42, 0.15), vec3(0.60, 0.38, 0.35), cool_t)
                                * (0.45 + 0.55 * u_sun_vis);

                for (int m = 0; m < 4; ++m) {
                    float sy = (m == 0 || m == 1) ? -h2 :  h2;
                    float sz = (m == 0 || m == 3) ?  h2 : -h2;
                    vec3  npos = vec3(x_ret,  r_ret * sy,  r_ret * sz);
                    vec3  ndir = vec3(c_cant, s_cant * sy, s_cant * sz);

                    vec3  rel = p - npos;
                    float d   = dot(rel, ndir);
                    if (d < -0.5) continue;
                    vec3  perp = rel - ndir * d;
                    float rp   = length(perp);

                    // Active fiery solid-propellant jet (~2400 m/s exhaust, taut vacuum cone)
                    if (u_retro_th > 0.01 && d < 20.0) {
                        float jlen = 11.5 + 5.0 * u_retro_th;
                        float s = clamp(d / jlen, 0.0, 1.0);
                        // Supersonic streak coordinates along nozzle axis
                        vec3  tp = vec3(d * 0.045 - adv_retro, perp.y * 0.70, perp.z * 0.70);
                        float tn_n = fbm3(tp);
                        // Starts tightly at the 0.11 m steel nozzle bell and flares into vacuum (~26 deg half-angle)
                        float jrad = (0.12 + max(0.0, d) * 0.46 * pow(s + 0.05, 0.75)) * (0.92 + 0.16 * tn_n);
                        float nr = rp / max(0.12, jrad);
                        if (nr < 1.25) {
                            float rw = exp(-2.5 * nr * nr) * (1.0 - smoothstep(0.75, 1.25, nr));
                            float aw = smoothstep(-0.15, 0.25, d) * pow(1.0 - s, 1.30);
                            float temp_n = mix(0.86, 0.28, s) * (0.86 + 0.26 * tn_n);
                            emit += plume_blackbody(temp_n) * (u_retro_th * 1.05 * rw * aw * flicker);
                        }
                    }

                    // Expanding billowing sunlit Al2O3 particulate cloud (0..4.7 s)
                    // Drifts forward along the 9.5 deg nozzle axis + radial vacuum expansion
                    if (cloud_env > 0.005) {
                        vec3  rad_out = vec3(0.0, sy, sz);
                        float c_dist  = 2.6 + 9.2 * pow(dt, 0.85);
                        float c_lat   = 0.8 + 3.4 * pow(dt, 0.85); // vacuum plume deflection around aft skirt
                        float c_rad   = 1.8 + 4.4 * pow(dt, 0.78);
                        vec3  c_ctr   = npos + ndir * c_dist + rad_out * c_lat;
                        vec3  c_rel   = p - c_ctr;
                        float cd      = length(c_rel);
                        if (cd < c_rad * 1.45) {
                            vec3  cp = c_rel * (0.28 / (1.0 + 0.14 * dt)) + vec3(float(m) * 4.7);
                            float cn = fbm3(cp);
                            float nr = cd / (c_rad * (0.72 + 0.56 * cn));
                            if (nr < 1.15) {
                                float dens = exp(-2.1 * nr * nr) * max(0.0, cn - 0.20) * 1.65;
                                float slit = 0.70 + 0.30 * max(0.0, dot(normalize(c_rel + vec3(1e-4)), u_sun_body));
                                float s_c  = cloud_env * dens * 0.095;
                                sigma += s_c;
                                scat  += cloud_col * slit;
                                if (u_retro_th > 0.02) {
                                    emit += vec3(1.0, 0.40, 0.09) * (u_retro_th * dens * 0.14);
                                }
                            }
                        }
                    }
                }
            }
        } else if (u_pass_mode < 2.5) {
            // =============================================================
            // PASS 2: 3 S-IVB Aft-Skirt Solid Ullage Rocket Motors
            //         Exact physical steel nozzle exits on asm_upper.obj:
            //           X = 30.057 m, R = 3.503 m, r_exit = 0.112 m,
            //           clock = -150, -30, +90 deg, cant = 8.22 deg outward
            //           from -X (aligned to SIVB_ullage paint_steel bells).
            // =============================================================
            float dt = u_ullage_dt;
            if (dt >= 0.0 && dt < 11.4) {
                const float c_u = 0.98958;  // cos(8.28 deg)
                const float s_u = 0.14401;  // sin(8.28 deg)
                float trail_env = smoothstep(0.06, 0.35, dt) * (1.0 - smoothstep(4.2, 11.2, dt));
                vec3  trail_col = mix(vec3(0.95, 0.48, 0.18), vec3(0.62, 0.44, 0.38),
                                      smoothstep(2.5, 6.5, dt)) * (0.45 + 0.55 * u_sun_vis);

                for (int m = 0; m < 3; ++m) {
                    vec3 npos;
                    vec2 rad2;
                    if (m == 0) {
                        npos = vec3(30.0817, -1.7928, -3.0391);
                        rad2 = vec2(-0.5081, -0.8613);
                    } else if (m == 1) {
                        npos = vec3(30.0817, -1.7928,  3.0391);
                        rad2 = vec2(-0.5081,  0.8613);
                    } else {
                        npos = vec3(30.0817,  3.5271, -0.0990);
                        rad2 = vec2( 0.9996, -0.0281);
                    }
                    vec3 ndir = vec3(-c_u, s_u * rad2.x, s_u * rad2.y);

                    vec3  rel = p - npos;
                    float d   = dot(rel, ndir);
                    if (d < -0.35) continue;
                    vec3  perp = rel - ndir * d;
                    float rp   = length(perp);

                    // Active fiery solid-propellant jet (~2400 m/s exhaust, taut vacuum cone)
                    if (u_ullage_th > 0.01 && d < 16.5) {
                        float jlen = 7.5 + 6.0 * pow(u_ullage_th, 0.55);
                        float s    = clamp(d / jlen, 0.0, 1.0);
                        vec3  tp   = vec3(d * 0.055 - adv_retro, perp.y * 0.85, perp.z * 0.85);
                        float tn_n = fbm3(tp);
                        float jrad = (0.115 + max(0.0, d) * 0.36 * pow(s + 0.05, 0.78)) * (0.93 + 0.14 * tn_n);
                        float nr   = rp / max(0.11, jrad);
                        if (nr < 1.25) {
                            float rw = exp(-2.5 * nr * nr) * (1.0 - smoothstep(0.75, 1.25, nr));
                            float aw = smoothstep(-0.12, 0.22, d) * pow(1.0 - s, 1.35);
                            float temp_n = mix(0.88, 0.28, s) * (0.86 + 0.24 * tn_n);
                            emit += plume_blackbody(temp_n) * (u_ullage_th * 1.08 * rw * aw * flicker);
                        }
                    }

                    // Sunlit Al2O3 solid-propellant particulate wake along the nozzle path
                    if (trail_env > 0.005 && d > 0.8 && d < 24.0) {
                        float su  = clamp((d - 0.8) / 22.0, 0.0, 1.0);
                        vec3  sp  = vec3(d * 0.14 - mod(u_time * 32.0, 512.0),
                                         perp.y * 0.36 + float(m) * 3.1,
                                         perp.z * 0.36);
                        float sn  = fbm3(sp);
                        float sr  = (0.55 + 3.8 * pow(su, 0.82)) * (0.78 + 0.44 * sn);
                        float nr  = rp / sr;
                        if (nr < 1.15) {
                            float dens = exp(-2.2 * nr * nr) * smoothstep(0.0, 0.14, su)
                                       * (1.0 - smoothstep(0.35, 1.0, su)) * max(0.0, sn - 0.20) * 1.5;
                            float slit = 0.68 + 0.32 * max(0.0, dot(normalize(perp + vec3(1e-4)), u_sun_body));
                            sigma += trail_env * dens * 0.068;
                            scat  += trail_col * slit;
                            if (u_ullage_th > 0.05) {
                                emit += vec3(1.0, 0.44, 0.12) * (u_ullage_th * dens * 0.09);
                            }
                        }
                    }
                }
            }
        } else if (u_pass_mode < 3.5) {
            // =============================================================
            // PASS 3: S-IVB Rocketdyne J-2 Cryogenic LH2/LOX Vacuum Engine
            //         27.5:1 bell exit on asm_upper.obj: X = 25.190 m,
            //         R_exit = 1.022 m, firing aft along -X at physical
            //         v_e = 4129 m/s (5.5:1) -> 3281 m/s (4.5:1 PU shift).
            //         Clean soot-free H2O/OH chemistry -> crisp collimated
            //         white / faint cool-white core, far less expansion
            //         than the sea-level 8:1 H-1 bells.
            // =============================================================
            float d   = 25.190 - p.x;   // distance aft of J-2 nozzle exit plane
            float ryz = length(p.yz);

            // Supersonic axially stretched streaks at physical v_e (~3280-4130 m/s)
            vec3  p_j2   = vec3(p.x * 0.026 + adv_j2, p.y * 0.72, p.z * 0.72);
            float turb   = fbm3(p_j2);
            float fine_t = noise3(vec3(p.x * 0.072 + adv_j2_fine, p.y * 1.25, p.z * 1.25));

            // 1. Pre-start cryogenic LH2/LOX chilldown & bleed mist cloud (0..1.9 s)
            if (u_j2_bleed > 0.005 && d > -0.4 && d < 18.0) {
                float bu = clamp((d + 0.2) / 17.5, 0.0, 1.0);
                vec3  bp = vec3(p.x * 0.16 + mod(u_time * 38.0, 512.0), p.y * 0.34, p.z * 0.34);
                float bn = fbm3(bp);
                float br = (1.02 + 5.2 * pow(bu, 0.78)) * (0.78 + 0.44 * bn);
                float nr = ryz / br;
                if (nr < 1.18) {
                    float dens = exp(-2.0 * nr * nr) * smoothstep(-0.3, 0.6, d)
                               * (1.0 - smoothstep(0.28, 1.0, bu)) * max(0.0, bn - 0.16) * 1.75;
                    vec3  rn   = normalize(vec3(-0.2, p.y, p.z) + vec3(0.0, 1e-4, 0.0));
                    float slit = (0.58 + 0.42 * max(0.0, dot(rn, u_sun_body))) * (0.40 + 0.60 * u_sun_vis);
                    sigma += u_j2_bleed * dens * 0.165;
                    scat  += vec3(0.94, 0.97, 1.00) * slit;
                    emit  += vec3(0.42, 0.48, 0.56) * (u_j2_bleed * dens * 0.15);
                }
            }

            // 2. Active J-2 mainstage cryogenic plume (clean luminous white core
            //    + faint translucent cool-white outer H2O vapor expansion fan)
            if (u_j2_th > 0.01 && d > -0.9 && d < 26.0) {
                float th_p = pow(u_j2_th, 0.50);

                // (a) Bright incandescent white glow inside & right at the 27.5:1 bell lip
                if (d > -0.85 && d < 2.6) {
                    float lip_r  = mix(0.88, 1.06, clamp((d + 0.85) / 1.4, 0.0, 1.0));
                    float nr_lip = ryz / lip_r;
                    if (nr_lip < 1.15) {
                        float rw_l = exp(-2.4 * nr_lip * nr_lip) * (1.0 - smoothstep(0.78, 1.15, nr_lip));
                        float aw_l = smoothstep(-0.80, -0.05, d) * (1.0 - smoothstep(0.25, 2.5, d));
                        emit += vec3(1.30, 1.34, 1.42) * (u_j2_th * 1.05 * rw_l * aw_l * (0.90 + 0.20 * turb));
                    }
                }

                // (b) Collimated white supersonic exhaust core (narrower than H-1!)
                float core_len = 10.5 + 5.5 * th_p;
                if (d > -0.25 && d < core_len * 1.18) {
                    float s = clamp(d / core_len, 0.0, 1.0);
                    // Tight vacuum-bell half-angle (~10.5 deg) with subtle standing shock wave
                    float wave = 0.06 * sin(s * 12.566) * (1.0 - s);
                    float c_rad = (1.02 + max(0.0, d) * 0.185 + wave) * (0.96 + 0.08 * turb);
                    float nr = ryz / c_rad;
                    if (nr < 1.28) {
                        float rw = exp(-2.6 * nr * nr) * (1.0 - smoothstep(0.72, 1.28, nr));
                        float aw = smoothstep(-0.22, 0.40, d) * pow(1.0 - s, 1.45);
                        float shock = 1.0 + 0.14 * max(0.0, cos(s * 12.566)) * (1.0 - s);
                        float streak = 0.86 + 0.26 * turb + 0.10 * (fine_t - 0.5);
                        // Pure clean white center tapering to faint cool ice-white at outer edge
                        vec3  core_col = mix(vec3(1.18, 1.22, 1.30),
                                             vec3(0.84, 0.91, 1.00),
                                             clamp(s * 0.72 + nr * 0.38, 0.0, 1.0));
                        // Post-PU shift (4.5:1 fuel-rich) is fractionally cooler/softer
                        core_col = mix(core_col, vec3(0.92, 0.96, 1.04), 0.12 * u_j2_pu);
                        emit += core_col * (u_j2_th * 0.78 * rw * aw * shock * streak);
                    }
                }

                // (c) Subtle translucent outer H2O vapor expansion fan (~23 deg half-angle)
                float fan_len = 18.0 + 6.5 * th_p;
                if (d > 0.0 && d < fan_len) {
                    float fu = clamp(d / fan_len, 0.0, 1.0);
                    float f_rad = (1.04 + d * 0.42 * pow(fu + 0.08, 0.85)) * (0.92 + 0.16 * turb);
                    float nr = ryz / f_rad;
                    if (nr < 1.22) {
                        float rw = exp(-2.3 * nr * nr) * (1.0 - smoothstep(0.70, 1.22, nr));
                        float aw = smoothstep(0.0, 1.2, d) * pow(1.0 - fu, 1.85);
                        float streak = 0.78 + 0.38 * turb;
                        vec3  fan_col = vec3(0.82, 0.89, 0.98) * (0.65 + 0.35 * u_sun_vis);
                        emit += fan_col * (u_j2_th * 0.095 * rw * aw * streak);
                    }
                }
            }

            // 3. Post-SECO residual sunlit cryogenic vapor tailoff (0.16..3.2 s)
            if (u_j2_seco_v > 0.005 && d > 0.0 && d < 22.0) {
                float vu = clamp(d / 21.0, 0.0, 1.0);
                vec3  vp = vec3(p.x * 0.14 + mod(u_time * 24.0, 512.0), p.y * 0.30, p.z * 0.30);
                float vn = fbm3(vp);
                float vr = (1.05 + 5.8 * pow(vu, 0.80)) * (0.78 + 0.44 * vn);
                float nr = ryz / vr;
                if (nr < 1.15) {
                    float dens = exp(-2.1 * nr * nr) * smoothstep(0.0, 0.14, vu)
                               * (1.0 - vu) * max(0.0, vn - 0.18) * 1.4;
                    float slit = 0.50 + 0.50 * u_sun_vis;
                    sigma += u_j2_seco_v * dens * 0.075;
                    scat  += vec3(0.88, 0.93, 1.00) * slit;
                }
            }

            emit *= flicker;
        } else if (u_pass_mode < 4.5) {
            // =============================================================
            // PASS 4: LES Tower Jettison Motor (Thiokol TE-395)
            //         Two opposing solid-propellant nozzles on asm_bpc_les.obj:
            //           (65.2780, 0.0, +/-0.3683), r_exit = 0.112 m,
            //           cant = 20.54 deg outward from -X (clears CM cone).
            // =============================================================
            float dt = u_les_dt;
            if (dt >= 0.0 && dt < 3.4) {
                const float c_l = 0.9364;  // cos(20.54 deg)
                const float s_l = 0.3509;  // sin(20.54 deg)
                float cloud_env = smoothstep(0.03, 0.22, dt) * (1.0 - smoothstep(1.15, 3.25, dt));
                vec3  cloud_col = mix(vec3(0.96, 0.48, 0.18), vec3(0.66, 0.50, 0.44),
                                      smoothstep(0.75, 1.85, dt)) * (0.45 + 0.55 * u_sun_vis);

                for (int m = 0; m < 2; ++m) {
                    float sz   = (m == 0) ? 1.0 : -1.0;
                    vec3  npos = vec3(65.2780, 0.0, 0.3683 * sz);
                    vec3  ndir = vec3(-c_l, 0.0, s_l * sz);

                    vec3  rel = p - npos;
                    float d   = dot(rel, ndir);
                    if (d < -0.3) continue;
                    vec3  perp = rel - ndir * d;
                    float rp   = length(perp);

                    // Active fiery solid-propellant jet (~2400 m/s, crisp vacuum cone)
                    if (u_les_th > 0.01 && d < 15.0) {
                        float jlen = 8.5 + 4.5 * u_les_th;
                        float s    = clamp(d / jlen, 0.0, 1.0);
                        vec3  tp   = vec3(d * 0.055 - adv_retro, perp.y * 0.90, perp.z * 0.90);
                        float tn_n = fbm3(tp);
                        float jrad = (0.112 + max(0.0, d) * 0.38 * pow(s + 0.05, 0.78)) * (0.93 + 0.14 * tn_n);
                        float nr   = rp / max(0.11, jrad);
                        if (nr < 1.25) {
                            float rw = exp(-2.5 * nr * nr) * (1.0 - smoothstep(0.75, 1.25, nr));
                            float aw = smoothstep(-0.10, 0.20, d) * pow(1.0 - s, 1.32);
                            float temp_n = mix(0.92, 0.30, s) * (0.86 + 0.24 * tn_n);
                            emit += plume_blackbody(temp_n) * (u_les_th * 1.15 * rw * aw * flicker);
                        }
                    }

                    // Sunlit Al2O3 exhaust puff trailing behind the departing LES
                    if (cloud_env > 0.005 && d > 0.6 && d < 18.0) {
                        float su = clamp((d - 0.6) / 16.5, 0.0, 1.0);
                        vec3  sp = vec3(d * 0.16 - mod(u_time * 36.0, 512.0),
                                        perp.y * 0.42 + float(m) * 4.3,
                                        perp.z * 0.42);
                        float sn = fbm3(sp);
                        float sr = (0.45 + 3.4 * pow(su, 0.80)) * (0.78 + 0.44 * sn);
                        float nr = rp / sr;
                        if (nr < 1.15) {
                            float dens = exp(-2.2 * nr * nr) * smoothstep(0.0, 0.14, su)
                                       * (1.0 - smoothstep(0.32, 1.0, su)) * max(0.0, sn - 0.18) * 1.5;
                            float slit = 0.68 + 0.32 * max(0.0, dot(normalize(perp + vec3(1e-4)), u_sun_body));
                            sigma += cloud_env * dens * 0.075;
                            scat  += cloud_col * slit;
                            if (u_les_th > 0.04) {
                                emit += vec3(1.0, 0.46, 0.14) * (u_les_th * dens * 0.11);
                            }
                        }
                    }
                }
            }
        } else if (u_pass_mode < 5.5) {
            // =============================================================
            // PASS 5: S-IVB APS 6 Hypergolic 150-lbf Attitude Thrusters
            //         Exact nozzle exits on revised AS-205 asm_upper.obj:
            //           APS_I  (+Z): P (exhaust +Z), II (exhaust -Y), IV (exhaust +Y)
            //           APS_III(-Z): P (exhaust -Z), II (exhaust -Y), IV (exhaust +Y)
            // =============================================================
            float adv_aps = mod(u_time * 2850.0 * 0.09, 512.0);
            eval_aps_jet(p, vec3(30.6781,  0.0000,  3.7706), vec3(0.0,  0.0,  1.0), u_aps_m1.x, adv_aps, flicker, emit);
            eval_aps_jet(p, vec3(30.5511, -0.3099,  3.5370), vec3(0.0, -1.0,  0.0), u_aps_m1.y, adv_aps, flicker, emit);
            eval_aps_jet(p, vec3(30.8051,  0.3099,  3.5370), vec3(0.0,  1.0,  0.0), u_aps_m1.z, adv_aps, flicker, emit);
            eval_aps_jet(p, vec3(30.6781,  0.0000, -3.7706), vec3(0.0,  0.0, -1.0), u_aps_m3.x, adv_aps, flicker, emit);
            eval_aps_jet(p, vec3(30.8051, -0.3099, -3.5370), vec3(0.0, -1.0,  0.0), u_aps_m3.y, adv_aps, flicker, emit);
            eval_aps_jet(p, vec3(30.5511,  0.3099, -3.5370), vec3(0.0,  1.0,  0.0), u_aps_m3.z, adv_aps, flicker, emit);
        } else if (u_pass_mode < 6.5) {
            // =============================================================
            // PASS 6: LC-34 Liftoff Ground Plume, Flame Deflector Exhaust,
            //         & Water Deluge Steam (in exact LC-34 pedestal frame:
            //           Z = 0 ground, Deflector_Mesh X = -6.8..+6.6 m,
            //           side walls Y = +/-4.0 m, open exits +X (SE) & -X (NW),
            //           Deluge_Pipe_Torus R = 3.65 m @ Z = 6.8..8.95 m)
            // =============================================================
            if (p.z >= -0.05) {
                float ax   = abs(p.x);
                float ay   = abs(p.y);
                float rxy  = length(p.xy);
                float sx   = (p.x >= 0.0) ? 1.0 : -1.0;
                float tau  = max(0.0, u_pad_tau);
                // Deflector impingement strongest at hold-down & early liftoff
                float imp  = u_pad_th / (1.0 + pow(max(0.0, u_pad_h) / 26.0, 1.75));
                float fade_out = 1.0 - smoothstep(16.0, 25.5, tau);

                // 1. Water Deluge Spray Curtain (T-5 s -> flashes to steam on ignition)
                if (u_pad_deluge > 0.01 && rxy < 7.8 && p.z < 11.2) {
                    float ring_d = abs(rxy - 3.65) / 1.95;
                    float fill_d = rxy / 5.2;
                    float radial_m = max(exp(-1.8 * ring_d * ring_d), 0.55 * exp(-2.0 * fill_d * fill_d));
                    float z_w = smoothstep(0.0, 0.9, p.z) * (1.0 - smoothstep(8.2, 10.6, p.z));
                    vec3  dp = vec3(p.x * 0.38, p.y * 0.38, p.z * 0.32 + mod(u_time * 14.0, 512.0));
                    float dn = fbm3(dp);
                    float d_mist = radial_m * z_w * max(0.0, dn - 0.14) * 1.65;
                    float s_del = u_pad_deluge * (1.0 - 0.55 * imp) * d_mist * 0.38;
                    sigma += s_del;
                    scat  += vec3(0.84, 0.89, 0.96) * (0.62 + 0.38 * u_sun_vis);
                }

                // 2. Dual Horizontal Flame Deflector Exhaust Jets (+X SE & -X NW)
                //    Blazing white-yellow-orange core confined inside deflector
                //    trench (|X|<6.6, |Y|<3.9) and blasting furiously out both ends!
                if (imp > 0.015 && ax < 56.0 && ay < 20.0 && p.z < 20.0) {
                    float jet_len = 14.0 + 34.0 * smoothstep(0.0, 0.65, tau) * imp;
                    float u_x     = clamp(ax / max(1.0, jet_len), 0.0, 1.0);
                    float out_x   = max(0.0, ax - 6.2);
                    float half_y  = 3.4 + 0.30 * out_x;
                    float z_ctr   = 2.3 + 0.18 * out_x + 0.6 * exp(-ax * 0.25);
                    float half_z  = 2.3 + 0.22 * out_x + 1.1 * exp(-ax * 0.28);

                    float ny = ay / half_y;
                    float nz = (p.z - z_ctr) / half_z;
                    float r2 = ny * ny + nz * nz;
                    if (r2 < 1.45) {
                        float adv_jet = mod(u_time * 140.0, 512.0);
                        vec3  jp = vec3(ax * 0.065 - adv_jet, p.y * 0.28, p.z * 0.28);
                        float jn = fbm3(jp);
                        float w_rad = exp(-2.0 * r2) * (1.0 - smoothstep(0.75, 1.45, r2));
                        float w_ax  = pow(1.0 - u_x, 1.25);
                        float w_gnd = smoothstep(0.0, 0.45, p.z);
                        float tn = mix(1.24, 0.36, clamp(u_x * 1.02 + 0.28 * sqrt(r2), 0.0, 1.0))
                                 * (0.84 + 0.30 * jn);
                        emit += plume_blackbody(tn) * (imp * 1.20 * w_rad * w_ax * w_gnd * (0.76 + 0.44 * jn) * flicker);
                    }
                }

                // 3. Towering Billowing Cauliflower Steam / Smoke Ground Cloud
                //    High-mdot 8-engine H-1 + water-deluge eruption: evolves ~3.5x
                //    faster and swells to ~8x volume (~2x linear scale in X, Y, Z)
                //    with violent outward/upward scrolling cauliflower billows!
                if (tau > 0.04 && fade_out > 0.01) {
                    float c_grow  = smoothstep(0.04, 0.52, tau);
                    float c_reach = 22.0 + 78.0 * smoothstep(0.05, 2.3, tau)
                                         + 34.0 * smoothstep(2.3, 8.5, tau);
                    float c_width = 14.0 + 32.0 * smoothstep(0.08, 2.8, tau)
                                         + 10.0 * smoothstep(2.8, 9.0, tau);
                    float c_ht    = 18.0 + 48.0 * smoothstep(0.08, 2.8, tau)
                                         + 16.0 * smoothstep(2.8, 9.0, tau);

                    // High-velocity outward-and-upward scrolling cauliflower billows
                    float adv_c = mod(u_time * 42.0, 512.0);
                    float adv_z = mod(u_time * 18.0, 512.0);
                    vec3  cp = vec3(p.x * 0.088 - sx * adv_c * 0.088,
                                    p.y * 0.095,
                                    p.z * 0.092 - adv_z * 0.092);
                    float cn1 = fbm3(cp);
                    float cn2 = fbm3(cp * 2.25 + vec3(7.3, 3.1, 11.7));
                    float cn3 = fbm3(cp * 4.40 + vec3(19.1, 5.7, 2.3));
                    float puff = clamp(0.48 * cn1 + 0.34 * cn2 + 0.18 * cn3, 0.0, 1.0);

                    // (a) Massive dual +/-X deflector rolling cauliflower towers curling skyward
                    float lobe_x   = clamp((ax - 4.0) / max(8.0, c_reach), 0.0, 1.0);
                    float lobe_z0  = 4.2 + c_ht * 0.45 * pow(lobe_x + 0.05, 0.78);
                    float lobe_rz  = (6.5 + c_ht * 0.44 * pow(lobe_x + 0.10, 0.68)) * (0.70 + 0.60 * puff);
                    float lobe_ry  = (7.5 + c_width * pow(lobe_x + 0.08, 0.74)) * (0.70 + 0.60 * puff);
                    float ey       = ay / lobe_ry;
                    float ez       = (p.z - lobe_z0) / lobe_rz;
                    float ex_env   = smoothstep(2.8, 10.5, ax) * (1.0 - smoothstep(0.52, 0.98, lobe_x));
                    float d_lobe   = exp(-2.05 * (ey * ey + ez * ez)) * ex_env;

                    // (b) Dense pedestal-deck billowing collar (hugs the pad base & lower skirt,
                    //     kept clear of the upper rocket body so the vehicle rises sharply out!)
                    float col_vis  = smoothstep(0.22, 0.85, tau);
                    float col_r    = (11.0 + 21.0 * smoothstep(0.25, 2.8, tau)
                                           +  7.0 * smoothstep(2.8, 9.0, tau)) * (0.74 + 0.52 * puff);
                    float col_zmax = 12.0 + 18.0 * smoothstep(0.25, 3.0, tau)
                                          +  6.0 * smoothstep(3.0, 9.5, tau);
                    float nr_col   = rxy / col_r;
                    float nz_col   = (p.z - col_zmax * 0.38) / (col_zmax * 0.48);
                    float d_collar = col_vis * exp(-2.25 * (nr_col * nr_col + nz_col * nz_col));

                    // Supersonic exhaust column blasts a clean central channel above the deck
                    float rkt_clear = 1.0 - (1.0 - smoothstep(5.5, 13.0, rxy)) * smoothstep(9.0, 20.0, p.z);

                    // Smooth fade before AABB boundaries so box edges are NEVER visible
                    vec3  edge_d   = min(p - u_box_min, u_box_max - p);
                    float box_fade = smoothstep(0.0, 8.0, min(edge_d.x, edge_d.y))
                                   * smoothstep(0.0, 9.0, u_box_max.z - p.z)
                                   * smoothstep(0.0, 0.70, p.z);

                    float env_d   = max(d_lobe, d_collar) * rkt_clear * box_fade;
                    // Crisp billowing cauliflower threshold (sculpted dense clouds, not soft fog!)
                    float cloud_d = env_d * smoothstep(0.35, 0.63, puff) * 2.15 * c_grow * fade_out;

                    if (cloud_d > 0.004) {
                        // High-contrast sunlit creamy-white cumulus tops + deep slate-blue crevices
                        vec3 approx_n = normalize(vec3(p.x * 0.020, p.y * 0.032, 0.45 + 1.35 * (puff - 0.50)));
                        float sun_k = clamp(0.28 + 0.72 * dot(approx_n, u_sun_body), 0.0, 1.0) * (0.38 + 0.62 * u_sun_vis);
                        float h_top = clamp(p.z / max(12.0, c_ht * 0.85), 0.0, 1.0);
                        vec3 shadow_col = vec3(0.26, 0.30, 0.42);
                        vec3 sunlit_col = mix(vec3(0.93, 0.88, 0.80), vec3(0.99, 0.98, 0.96), h_top);
                        vec3 steam_col  = mix(shadow_col, sunlit_col, clamp(sun_k * 0.85 + 0.22 * h_top, 0.0, 1.0));

                        // Rich warm fiery orange-amber underlighting from both the
                        // deflector trench and the ~30 m ascending H-1 exhaust pillar
                        float d_core  = length(vec3(max(0.0, ax - 18.0), ay, max(0.0, p.z - 4.0)));
                        float z_plume = clamp(p.z, max(4.0, u_pad_h - 22.0), u_pad_h + 6.5);
                        float d_rkt   = length(vec3(p.x, p.y, p.z - z_plume));
                        float rkt_h_fade = 1.0 - smoothstep(120.0, 360.0, u_pad_h);
                        float fire_ill = imp / (1.0 + (d_core * d_core) / 560.0)
                                       + u_pad_th * rkt_h_fade * 0.85 / (1.0 + (d_rkt * d_rkt) / 1850.0);
                        fire_ill = clamp(fire_ill, 0.0, 1.0);
                        vec3 fire_tint = mix(vec3(0.96, 0.35, 0.07), vec3(1.00, 0.68, 0.24),
                                             clamp(fire_ill * 1.15, 0.0, 1.0));

                        float s_cloud = cloud_d * 0.30;
                        sigma += s_cloud;
                        scat  += mix(steam_col, fire_tint, clamp(fire_ill * 0.74, 0.0, 0.86));
                        if (fire_ill > 0.08) {
                            emit += fire_tint * (fire_ill * cloud_d * 0.12 * flicker);
                        }
                    }
                }
            }
        } else {
            // =============================================================
            // PASS 7: Humid Ambient Air Cryogenic Condensation Clouds
            //         (Oct 11, 1968 LC-34: 82 F, 70 F dewpoint, 20 kt E wind)
            //         - Pad/liftoff: wind-blown cold vapor plumes off ONLY the
            //           4 white S-IB LOX tanks + S-IVB LOX/LH2 tank & vents
            //         - Ascent: boundary-layer condensation ribbons hugging the
            //           4 S-IB LOX tanks + S-IVB + trailing aft mist veil
            //           wrapping outside the H-1 exhaust plume
            // =============================================================
            float r_cyl  = length(p.yz);
            float pad_w  = 1.0 - smoothstep(10.0, 48.0, u_airspeed);
            float asc_w  = smoothstep(3.5, 28.0, u_airspeed);
            float f_spd  = length(u_cryo_flow);
            vec3  w_dir  = normalize(u_cryo_wind_dir + vec3(1e-5, 0.0, 0.0));

            // Exclude solid rocket body interior (S-IB/S-IVB R ~ 3.26..3.30 m)
            float outside_hull = (p.x > 1.3 && p.x < 43.2)
                                 ? smoothstep(2.98, 3.26, r_cyl)
                                 : 1.0;

            // Smooth fade near AABB boundaries so box edges never clip harshly
            vec3  ed_c = min(p - u_box_min, u_box_max - p);
            float box_f = smoothstep(0.0, 3.2, min(min(ed_c.x, ed_c.y), ed_c.z));

            if (outside_hull > 0.01 && box_f > 0.01 && u_cryo_humid > 0.01) {
                float dens_pad = 0.0;
                float dens_asc = 0.0;
                vec3  n_accum  = vec3(0.0);

                // --- (A) Exact 4 S-IB White Outer LOX Tanks (+67.5, +157.5, -112.5, -22.5 deg) ---
                eval_sib_lox_tank_cond(p, vec2( 0.909,  2.194), w_dir, pad_w, asc_w, f_spd, u_cryo_burst, dens_pad, dens_asc, n_accum);
                eval_sib_lox_tank_cond(p, vec2(-2.194,  0.909), w_dir, pad_w, asc_w, f_spd, u_cryo_burst, dens_pad, dens_asc, n_accum);
                eval_sib_lox_tank_cond(p, vec2(-0.909, -2.194), w_dir, pad_w, asc_w, f_spd, u_cryo_burst, dens_pad, dens_asc, n_accum);
                eval_sib_lox_tank_cond(p, vec2( 2.194, -0.909), w_dir, pad_w, asc_w, f_spd, u_cryo_burst, dens_pad, dens_asc, n_accum);

                // --- (B) S-IVB Cryogenic Tank (X = 31.8..39.3 m, R = 3.30 m) ---
                //     Internally foam-insulated LH2 upper half -> lighter frost/mist;
                //     lower LOX bulkhead & interstage umbilical vents (X ~ 32.0..35.2 m)
                //     produce a distinct sunlit white condensation plume & vent streamer.
                if (pad_w > 0.005 && p.x > 26.5 && p.x < 42.0) {
                    float x_s4 = clamp(p.x, 31.8, 39.2);
                    vec3  rel4 = p - vec3(x_s4, 0.0, 0.0);
                    float d_w4 = dot(rel4, w_dir);
                    if (d_w4 > -1.2 && d_w4 < 10.5) {
                        vec3  perp4 = rel4 - w_dir * max(0.0, d_w4);
                        float d_p4  = max(0.0, d_w4);
                        float u_d4  = clamp(d_p4 / 9.5, 0.0, 1.0);
                        vec3  adv4  = w_dir * mod(u_time * max(6.5, min(f_spd, 18.0)), 512.0);
                        vec3  np4   = (p - adv4) * vec3(0.32, 0.36, 0.36) + vec3(19.3, 4.1, 8.7);
                        float n4a   = fbm3(np4);
                        float n4b   = fbm3(np4 * 2.2 + vec3(2.1, 9.3, 5.7));
                        float puff4 = 0.58 * n4a + 0.42 * n4b;
                        float r_p4  = (3.42 + 1.45 * pow(u_d4, 0.78)) * (0.76 + 0.48 * puff4);
                        float nr4   = length(perp4.yz) / r_p4;
                        float x_orig = p.x - w_dir.x * d_p4 + 0.028 * d_p4 * d_p4 + (n4a - 0.48) * (1.6 + 4.2 * u_d4);
                        // Stronger on aft S-IVB LOX bulkhead (31.8..35.0), lighter on LH2 barrel
                        float s4_ax = smoothstep(31.0, 32.8, x_orig) * (1.0 - smoothstep(37.2, 39.8, x_orig))
                                    * mix(0.85, 0.38, smoothstep(34.2, 36.8, x_orig));
                        if (nr4 < 1.30 && s4_ax > 0.01) {
                            float w_r4 = exp(-2.2 * nr4 * nr4) * (1.0 - smoothstep(0.75, 1.30, nr4));
                            float w_d4 = smoothstep(-0.8, 1.1, d_w4) * pow(1.0 - u_d4, 1.65);
                            float t4   = mix(0.30, 0.48, u_d4);
                            float d4   = pad_w * s4_ax * outside_hull * w_r4 * w_d4 * smoothstep(t4, t4 + 0.28, puff4) * 0.62;
                            dens_pad += d4;
                            n_accum  += normalize(perp4 + vec3(0.25, 0.0, 0.0) + vec3(0.0, 1e-4, 0.0)) * d4;
                        }
                    }

                    // Crisp S-IVB / interstage umbilical vent streamer (1/2 dissipation reach)
                    vec3  vent_pos = vec3(32.9, 0.0, 0.0) + normalize(vec3(0.0, w_dir.y, w_dir.z) + vec3(0.0, 1e-4, 0.0)) * 3.32;
                    vec3  v_rel    = p - vent_pos;
                    float v_d      = dot(v_rel, w_dir);
                    if (v_d > -0.3 && v_d < 8.0) {
                        vec3  v_perp = v_rel - w_dir * max(0.0, v_d);
                        float v_u    = clamp(max(0.0, v_d) / 7.5, 0.0, 1.0);
                        vec3  v_adv  = w_dir * mod(u_time * 12.5, 512.0);
                        float vn     = fbm3((p - v_adv) * 0.52 + vec3(7.1, 13.3, 2.9));
                        float v_rad  = (0.38 + 1.25 * pow(v_u, 0.72)) * (0.76 + 0.48 * vn);
                        float v_nr   = length(v_perp) / v_rad;
                        if (v_nr < 1.25) {
                            float dv = pad_w * exp(-2.4 * v_nr * v_nr) * smoothstep(-0.2, 0.45, v_d)
                                     * pow(1.0 - v_u, 1.35) * smoothstep(0.24, 0.62, vn) * 1.25;
                            dens_pad += dv;
                            n_accum  += normalize(v_perp + vec3(0.25, 0.0, 0.0) + vec3(0.0, 1e-4, 0.0)) * dv;
                        }
                    }
                }

                // S-IVB ascent boundary-layer mist streaming aft over interstage (X = 39.2 -> 21.5)
                if (asc_w > 0.005 && p.x > 21.5 && p.x < 39.6 && r_cyl > 3.22 && r_cyl < 5.15) {
                    float s4_aft = clamp((39.3 - p.x) / 17.8, 0.0, 1.0);
                    float bl4    = 0.34 + 1.15 * pow(s4_aft, 0.76);
                    float dr4    = (r_cyl - 3.30) / bl4;
                    if (dr4 > -0.10 && dr4 < 1.30) {
                        float adv4x = mod(u_time * clamp(u_airspeed, 24.0, 280.0) * 0.18, 512.0);
                        vec3  sp4   = vec3(p.x * 0.11 + adv4x, p.y * 0.52, p.z * 0.52);
                        float sn4   = fbm3(sp4);
                        float sf4   = fbm3(sp4 * 2.2 + vec3(6.7, 2.3, 11.1));
                        float st4   = smoothstep(0.26, 0.66, 0.62 * sn4 + 0.38 * sf4);
                        float rw4   = smoothstep(-0.08, 0.16, dr4) * exp(-2.0 * max(0.0, dr4) * max(0.0, dr4))
                                    * (1.0 - smoothstep(0.70, 1.30, dr4));
                        float aw4   = smoothstep(39.5, 36.2, p.x) * smoothstep(21.5, 25.0, p.x);
                        float d4a   = asc_w * rw4 * aw4 * st4 * 1.05;
                        dens_asc += d4a;
                        n_accum  += normalize(vec3(0.12, p.y, p.z) + vec3(0.0, 1e-4, 0.0)) * d4a;
                    }
                }

                // --- (C) Ascent Trailing Aft Condensation Veil (X = 7.0 -> -18.5 m, 1/2 reach) ---
                if (asc_w > 0.005 && p.x < 7.0 && p.x > -18.5) {
                    float d_aft = max(0.0, 6.2 - p.x);
                    float u_aft = clamp(d_aft / 23.0, 0.0, 1.0);
                    float drift_k = clamp(10.0 / max(12.0, u_airspeed), 0.0, 0.45);
                    vec2  p_shift = p.yz - w_dir.yz * (d_aft * drift_k * 0.35);
                    float r_sh    = length(p_shift);

                    // Annular cold-vapor sheath: hollowed inside blazing H-1 exhaust core
                    float r_in  = mix(2.45, 2.05, u_aft);
                    float r_out = 4.75 + 3.8 * pow(u_aft, 0.76);
                    if (r_sh > r_in * 0.72 && r_sh < r_out * 1.25) {
                        float adv_v = mod(u_time * clamp(u_airspeed, 24.0, 280.0) * 0.145, 512.0);
                        vec3  vp    = vec3(p.x * 0.11 + adv_v, p_shift.x * 0.30, p_shift.y * 0.30);
                        float vn1   = fbm3(vp);
                        float vn2   = fbm3(vp * 2.25 + vec3(11.3, 3.7, 17.1));
                        float vpuff = 0.56 * vn1 + 0.44 * vn2;

                        // Preserve 4 LOX-tank azimuthal lobes near the fins, mixing to full ring aft
                        float ang   = atan(p_shift.y, p_shift.x);
                        float lobe4 = 0.5 + 0.5 * cos(4.0 * (ang + 0.3927)); // peaks at -22.5, +67.5, +157.5, -112.5 deg
                        float az_w  = mix(0.42 + 0.58 * lobe4, 1.0, smoothstep(0.0, 0.52, u_aft));

                        float r_mid = mix(3.60, 4.85, pow(u_aft, 0.72));
                        float r_sig = (1.25 + 1.95 * pow(u_aft, 0.78)) * (0.76 + 0.48 * vpuff);
                        float dr_v  = (r_sh - r_mid) / r_sig;
                        float hollow = smoothstep(r_in * 0.75, r_in * 1.25, r_sh);
                        float rw_v  = exp(-1.45 * dr_v * dr_v) * hollow;
                        float aw_v  = smoothstep(7.0, 2.0, p.x) * pow(1.0 - u_aft, 1.08);
                        float bill  = smoothstep(0.24, 0.64, vpuff);

                        float d_veil = asc_w * az_w * rw_v * aw_v * bill * 1.95;
                        dens_asc += d_veil;
                        n_accum  += normalize(vec3(-0.08, p_shift.x, p_shift.y) + vec3(0.0, 1e-4, 0.0)) * d_veil;
                    }
                }

                // --- (D) Subtle Transonic Expansion Vapor Collar (Mach 0.88 .. 1.06) ---
                float mach_k = smoothstep(0.86, 0.97, u_cryo_mach) * (1.0 - smoothstep(1.00, 1.10, u_cryo_mach));
                if (mach_k > 0.01 && p.x > 40.5 && p.x < 47.0 && r_cyl > 2.5 && r_cyl < 6.8) {
                    float dm_x = (p.x - 43.4) / 1.55;
                    float dm_r = (r_cyl - 4.15) / 1.25;
                    float mn   = fbm3(vec3(p.x * 0.35 + mod(u_time * 40.0, 512.0), p.y * 0.5, p.z * 0.5));
                    float dm   = mach_k * exp(-2.2 * dm_x * dm_x - 2.0 * dm_r * dm_r)
                               * smoothstep(2.9, 3.4, r_cyl) * (0.55 + 0.45 * mn) * 0.55;
                    dens_asc += dm;
                    n_accum  += normalize(vec3(0.25, p.y, p.z) + vec3(0.0, 1e-4, 0.0)) * dm;
                }

                float total_d = (dens_pad * 0.88 + dens_asc * 1.45) * u_cryo_humid * box_f;
                if (total_d > 0.003) {
                    vec3  n_est = normalize(n_accum + vec3(0.0, 1e-4, 0.0));
                    float sun_d = clamp(0.45 + 0.55 * dot(n_est, u_sun_body), 0.0, 1.0);
                    // Bright isotropic/forward Mie scatter in pure white cold water-droplet mist
                    float cos_v = dot(rd, u_sun_body);
                    float fwd_s = 0.25 * pow(max(0.0, cos_v), 2.5);
                    float lit_k = clamp((0.28 + 0.72 * sun_d + fwd_s) * (0.42 + 0.58 * u_sun_vis), 0.0, 1.15);

                    vec3  shad_col = vec3(0.64, 0.71, 0.82);   // crisp bright Florida sky shadow
                    vec3  sun_col  = vec3(1.00, 1.00, 1.00);   // luminous pure-white cold vapor
                    vec3  vap_col  = mix(shad_col, sun_col, clamp(lit_k, 0.0, 1.0));

                    // Warm orange-amber H-1 plume underlighting on inner/lower aft mist
                    float fire_d = length(vec3(p.x + 3.5, p.y, p.z));
                    float fire_k = u_cryo_fire * smoothstep(20.0, 2.5, p.x)
                                 / (1.0 + (fire_d * fire_d) / 220.0);
                    vec3  fire_c = vec3(1.00, 0.56, 0.18);
                    vap_col      = mix(vap_col, fire_c, clamp(fire_k * 0.62, 0.0, 0.68));

                    sigma += total_d * 0.24;
                    scat  += vap_col;
                    if (fire_k > 0.05) {
                        emit += fire_c * (fire_k * total_d * 0.075 * flicker);
                    }
                }
            }
        }

        // Front-to-back radiative transfer integration (premultiplied alpha)
        if (sigma > 1e-5) {
            float step_T = exp(-sigma * ds);
            L_accum += T * scat * (1.0 - step_T);
            T *= step_T;
        }
        L_accum += T * emit * ds;
    }

    // Soft filmic shoulder to prevent harsh RGB channel clipping while keeping
    // the blazing white-yellow sea-level core intensely luminous!
    L_accum = L_accum / (vec3(1.0) + 0.24 * L_accum);

    float out_a = clamp(1.0 - T, 0.0, 1.0);
    // Discard completely empty fragments
    if (dot(L_accum, L_accum) < 1e-6 && out_a < 1e-4) discard;
    gl_FragColor = vec4(L_accum, out_a);
}
)GLSL";

static GLuint compile_shader(const GlslProcs &gl, GLenum type, const char *src) {
    GLuint sh = gl.create_shader(type);
    if (!sh) return 0;
    gl.shader_source(sh, 1, &src, nullptr);
    gl.compile_shader(sh);
    GLint ok = 0;
    gl.get_shader_iv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        GLsizei n = 0;
        gl.get_shader_log(sh, sizeof log, &n, log);
        std::fprintf(stderr, "sib_plume: shader compile failed: %s\n", log);
        gl.delete_shader(sh);
        return 0;
    }
    return sh;
}

static void draw_box_geometry(const float bmin[3], const float bmax[3]) {
    const float x0 = bmin[0], y0 = bmin[1], z0 = bmin[2];
    const float x1 = bmax[0], y1 = bmax[1], z1 = bmax[2];
    glBegin(GL_QUADS);
      // +X face (CCW outward)
      glVertex3f(x1, y0, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x1, y0, z1);
      // -X face
      glVertex3f(x0, y0, z1); glVertex3f(x0, y1, z1); glVertex3f(x0, y1, z0); glVertex3f(x0, y0, z0);
      // +Y face
      glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1); glVertex3f(x1, y1, z1); glVertex3f(x1, y1, z0);
      // -Y face
      glVertex3f(x0, y0, z1); glVertex3f(x0, y0, z0); glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1);
      // +Z face
      glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1);
      // -Z face
      glVertex3f(x1, y0, z0); glVertex3f(x0, y0, z0); glVertex3f(x0, y1, z0); glVertex3f(x1, y1, z0);
    glEnd();
}

// =========================================================================
// GLSL 1.20 Crystalline 3D Tumbling Ice-Sheet & Sublimation-Streak Shader
// =========================================================================

static const char *kIceVertShaderSrc = R"GLSL(
#version 120
varying vec3 v_pos_body;
varying vec3 v_nrm_body;
varying vec4 v_meta; // r=alpha, g=is_vapor_streak(0/1), b=glint_seed, a=frost_rough

void main() {
    v_pos_body = gl_Vertex.xyz;
    v_nrm_body = gl_Normal;
    v_meta     = gl_Color;
    gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;
}
)GLSL";

static const char *kIceFragShaderSrc = R"GLSL(
#version 120
uniform vec3  u_cam_body;
uniform vec3  u_sun_body;
uniform float u_sun_vis;
uniform float u_fire_lvl;   // 0..1 active H-1 plume firelight glow

varying vec3 v_pos_body;
varying vec3 v_nrm_body;
varying vec4 v_meta;

void main() {
    float alpha    = v_meta.r;
    float is_vapor = v_meta.g;
    if (alpha < 0.01) discard;

    vec3 V = normalize(u_cam_body - v_pos_body);
    vec3 L = normalize(u_sun_body);

    // Warm orange-amber H-1 plume firelight illuminating undersides near engines
    float fire_d = length(vec3(v_pos_body.x + 2.5, v_pos_body.y, v_pos_body.z));
    float fire_k = u_fire_lvl * smoothstep(26.0, 2.0, v_pos_body.x)
                 / (1.0 + (fire_d * fire_d) / 180.0);
    vec3  fire_c = vec3(1.00, 0.52, 0.14);

    if (is_vapor > 0.5) {
        // Sublimating cold-vapor tail trailing behind fast-falling ice chunk
        float sun_f = 0.55 + 0.45 * u_sun_vis;
        vec3  col   = mix(vec3(0.84, 0.90, 0.98) * sun_f, fire_c, clamp(fire_k * 0.65, 0.0, 0.70));
        gl_FragColor = vec4(col, alpha);
        return;
    }

    // Two-sided tumbling ice plate shading (sunlit snow-white face + cool blue
    // shadow face + translucent backlit frost scatter + crisp crystalline glint!)
    vec3 N = normalize(v_nrm_body + vec3(1e-5, 0.0, 0.0));
    if (dot(N, V) < 0.0) N = -N;

    float ndl      = max(0.0, dot(N, L));
    float back_lit = max(0.0, dot(-N, L)) * 0.68; // thin translucent snow-white frost sheet!
    vec3  H        = normalize(L + V);
    float spec     = pow(max(0.0, dot(N, H)), 24.0) * (0.50 + 0.50 * v_meta.b);

    vec3 amb_col = vec3(0.76, 0.82, 0.92);
    vec3 sun_col = vec3(1.00, 0.99, 0.97);
    vec3 col     = amb_col * (0.62 + 0.26 * u_sun_vis)
                 + sun_col * ((ndl * 0.72 + back_lit) * (0.35 + 0.65 * u_sun_vis))
                 + vec3(1.00, 1.00, 1.00) * (spec * 0.85 * u_sun_vis);

    // Warm engine fire glow on falling ice sheets near the H-1 flame
    col = mix(col, fire_c * 1.18, clamp(fire_k * 0.55, 0.0, 0.62));
    col = col / (vec3(1.0) + 0.18 * col);
    gl_FragColor = vec4(col, alpha);
}
)GLSL";

struct IceFlake {
    bool  active   = false;
    float pos[3]   = {0.0f, 0.0f, 0.0f};
    float vel[3]   = {0.0f, 0.0f, 0.0f};
    float rot[3]   = {0.0f, 0.0f, 0.0f};
    float omega[3] = {0.0f, 0.0f, 0.0f};
    float size_a   = 0.20f;
    float size_b   = 0.14f;
    float drag_k   = 0.055f;
    float age      = 0.0f;
    float max_age  = 3.5f;
    float seed     = 0.0f;
};

struct IceVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b, a;
};

static inline uint32_t xorshift32(uint32_t &state) {
    uint32_t x = state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state = x;
    return x;
}

static inline float rand01(uint32_t &state) {
    return static_cast<float>(xorshift32(state) & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

static inline float rand_range(uint32_t &state, float lo, float hi) {
    return lo + (hi - lo) * rand01(state);
}

} // namespace

// =========================================================================
// SibPlume::Impl
// =========================================================================

struct SibPlume::Impl {
    bool      initialized = false;
    GlslProcs gl;
    GLuint    prog        = 0;
    GLuint    ice_prog    = 0;
    GLuint    depth_tex   = 0;
    int       depth_w     = 0;
    int       depth_h     = 0;

    // Uniform locations (volumetric raymarcher)
    GLint loc_inv_mvp        = -1;
    GLint loc_vp             = -1;
    GLint loc_cam_body       = -1;
    GLint loc_sun_body       = -1;
    GLint loc_sun_vis        = -1;
    GLint loc_box_min        = -1;
    GLint loc_box_max        = -1;
    GLint loc_depth_tex      = -1;
    GLint loc_time           = -1;
    GLint loc_vex_mps        = -1;
    GLint loc_airspeed       = -1;
    GLint loc_th_in          = -1;
    GLint loc_th_out         = -1;
    GLint loc_log_rp         = -1;
    GLint loc_vac_blend      = -1;
    GLint loc_tropo_o2       = -1;
    GLint loc_ieco_only      = -1;
    GLint loc_theta_pm       = -1;
    GLint loc_r_max          = -1;
    GLint loc_x_mach         = -1;
    GLint loc_total_len      = -1;
    GLint loc_vent_vis       = -1;
    GLint loc_retro_th       = -1;
    GLint loc_retro_dt       = -1;
    GLint loc_ullage_th      = -1;
    GLint loc_ullage_dt      = -1;
    GLint loc_j2_th          = -1;
    GLint loc_j2_bleed       = -1;
    GLint loc_j2_seco_v      = -1;
    GLint loc_j2_vex         = -1;
    GLint loc_j2_pu          = -1;
    GLint loc_les_th         = -1;
    GLint loc_les_dt         = -1;
    GLint loc_aps_m1         = -1;
    GLint loc_aps_m3         = -1;
    GLint loc_h1_dclip       = -1;
    GLint loc_pad_th         = -1;
    GLint loc_pad_deluge     = -1;
    GLint loc_pad_h          = -1;
    GLint loc_pad_tau        = -1;
    GLint loc_cryo_flow      = -1;
    GLint loc_cryo_wind_dir  = -1;
    GLint loc_cryo_humid     = -1;
    GLint loc_cryo_burst     = -1;
    GLint loc_cryo_fire      = -1;
    GLint loc_cryo_mach      = -1;
    GLint loc_pass_mode      = -1;

    // Uniform locations (3D tumbling ice shader)
    GLint loc_ice_cam        = -1;
    GLint loc_ice_sun        = -1;
    GLint loc_ice_sun_vis    = -1;
    GLint loc_ice_fire       = -1;

    // Stateful 3D tumbling ice-sheet physics pool (auto-resets & pre-warms on scrub)
    static constexpr size_t kMaxIceFlakes = 560;
    mutable std::vector<IceFlake>  ice_pool;
    mutable std::vector<IceVertex> ice_verts_solid;
    mutable std::vector<IceVertex> ice_verts_vapor;
    mutable uint32_t rng_state       = 0xA5205C34u;
    mutable double   ice_last_met    = -1e9;
    mutable double   ice_last_v      = 0.0;
    mutable double   ice_spawn_accum = 0.0;

    void spawn_one_ice_flake(const SibPlumeState &st, double met, float burst_k) const {
        // Find free slot (or recycle oldest active flake if saturated during ignition cascade)
        IceFlake *slot = nullptr;
        float oldest_age = -1.0f;
        for (auto &f : ice_pool) {
            if (!f.active) { slot = &f; break; }
            if (f.age > oldest_age) { oldest_age = f.age; slot = &f; }
        }
        if (!slot) return;

        // Exact 4 white S-IB LOX tank centers from asm_sib.obj (R_ctr = 2.375 m, r_tank = 0.889 m):
        //   +67.5, +157.5, -112.5, -22.5 deg (the 4 alternating black tanks are ambient RP-1!)
        static constexpr float kLoxTankCtr[4][2] = {
            { 0.909f,  2.194f},
            {-2.194f,  0.909f},
            {-0.909f, -2.194f},
            { 2.194f, -0.909f},
        };
        static constexpr float kLoxTankAng[4] = {
             1.1780972f,   // +67.5 deg
             2.7488936f,   // +157.5 deg
            -1.9634954f,   // -112.5 deg
            -0.3926991f,   // -22.5 deg
        };

        // ~78% shed from uninsulated S-IB white LOX tanks, ~22% from S-IVB tank / LOX aft dome
        const bool from_sib = (rand01(rng_state) < 0.78f);
        float px, py, pz, nx, ny, nz;
        if (from_sib) {
            int ti = static_cast<int>(xorshift32(rng_state) & 3u);
            // Spawn strictly on the exposed exterior arc (+/- 65 deg around tank outward normal)
            float ang = kLoxTankAng[ti] + rand_range(rng_state, -1.12f, 1.12f);
            float ca  = std::cos(ang);
            float sa  = std::sin(ang);
            constexpr float r_spawn = 0.905f;
            px = rand_range(rng_state, 5.6f, 23.85f);
            py = kLoxTankCtr[ti][0] + r_spawn * ca;
            pz = kLoxTankCtr[ti][1] + r_spawn * sa;
            nx = 0.0f; ny = ca; nz = sa;
        } else {
            // S-IVB tank (X = 31.6..39.1 m, R = 3.32 m; 65% from lower LOX dome & aft interstage)
            bool lower_lox = (rand01(rng_state) < 0.65f);
            px = lower_lox ? rand_range(rng_state, 31.6f, 35.0f)
                           : rand_range(rng_state, 35.0f, 39.1f);
            float ang = rand_range(rng_state, 0.0f, 6.2831853f);
            float ca  = std::cos(ang);
            float sa  = std::sin(ang);
            constexpr float r_sivb = 3.33f;
            py = r_sivb * ca;
            pz = r_sivb * sa;
            nx = 0.0f; ny = ca; nz = sa;
        }

        // Slight radial pop as acoustic vibration / shear breaks the frost sheet free
        float pop_v = rand_range(rng_state, 0.25f, 1.45f) * (1.0f + 0.95f * burst_k);
        slot->active   = true;
        slot->pos[0]   = px;
        slot->pos[1]   = py;
        slot->pos[2]   = pz;
        slot->vel[0]   = rand_range(rng_state, -0.8f, 0.25f);
        slot->vel[1]   = ny * pop_v + rand_range(rng_state, -0.35f, 0.35f);
        slot->vel[2]   = nz * pop_v + rand_range(rng_state, -0.35f, 0.35f);
        slot->rot[0]   = rand_range(rng_state, 0.0f, 6.283f);
        slot->rot[1]   = rand_range(rng_state, 0.0f, 6.283f);
        slot->rot[2]   = rand_range(rng_state, 0.0f, 6.283f);
        slot->omega[0] = rand_range(rng_state, -13.0f, 13.0f);
        slot->omega[1] = rand_range(rng_state, -13.0f, 13.0f);
        slot->omega[2] = rand_range(rng_state, -10.0f, 10.0f);

        // Compact frost sheets (~1/3 previous max size, ~3..22 cm across)
        float scale_b = 1.0f + 0.40f * burst_k * (from_sib ? 1.0f : 0.70f);
        float base_sz = rand_range(rng_state, 0.032f, 0.110f) * scale_b;
        slot->size_a  = base_sz * rand_range(rng_state, 0.85f, 1.38f);
        slot->size_b  = base_sz * rand_range(rng_state, 0.50f, 0.95f);
        // Flat thin sheets have higher aerodynamic drag than compact chunks
        slot->drag_k  = rand_range(rng_state, 0.028f, 0.135f);
        slot->age     = 0.0f;
        slot->max_age = (st.airspeed_mps > 35.0)
                        ? rand_range(rng_state, 1.1f, 2.4f)
                        : rand_range(rng_state, 2.4f, 4.6f);
        slot->seed    = rand01(rng_state);
        (void)met; (void)nx;
    }

    void step_ice_physics(const SibPlumeState &st, double dt, double met_cur,
                          const float v_air[3], float a_veh_x, float burst_k,
                          float spawn_rate) const {
        if (dt <= 1e-6) return;
        const float dtf = static_cast<float>(dt);

        // Spawn new ice sheets according to acoustic shock / aerodynamic shear schedule
        ice_spawn_accum += spawn_rate * dt;
        int n_spawn = static_cast<int>(ice_spawn_accum);
        ice_spawn_accum -= static_cast<double>(n_spawn);
        n_spawn = std::min(n_spawn, 24);
        for (int s = 0; s < n_spawn; ++s) {
            spawn_one_ice_flake(st, met_cur, burst_k);
        }

        // Gravity in S-IB body frame + inertial acceleration from ascending Saturn IB
        const float gx = static_cast<float>(-9.80665 * st.up_dir_body[0]) - a_veh_x;
        const float gy = static_cast<float>(-9.80665 * st.up_dir_body[1]);
        const float gz = static_cast<float>(-9.80665 * st.up_dir_body[2]);
        // Pad ground plane X limit in S-IB body coords (so ice doesn't fall underground)
        const float x_ground = (st.h_above_pad_m < 140.0)
                               ? static_cast<float>(1.37 - st.h_above_pad_m - 9.0)
                               : -62.0f;

        for (auto &f : ice_pool) {
            if (!f.active) continue;
            f.age += dtf;
            if (f.age >= f.max_age || f.pos[0] < std::max(x_ground, -60.0f)) {
                f.active = false;
                continue;
            }
            float rvx = v_air[0] - f.vel[0];
            float rvy = v_air[1] - f.vel[1];
            float rvz = v_air[2] - f.vel[2];
            float rspd = std::sqrt(rvx * rvx + rvy * rvy + rvz * rvz);

            // Quadratic aerodynamic drag + subtle lateral tumble flutter lift
            float drag = f.drag_k * rspd;
            float fl_y = std::sin(f.rot[0] * 2.0f + f.seed * 6.28f) * std::min(rspd * 0.14f, 6.5f);
            float fl_z = std::cos(f.rot[1] * 2.0f + f.seed * 9.42f) * std::min(rspd * 0.14f, 6.5f);

            f.vel[0] += (gx + drag * rvx) * dtf;
            f.vel[1] += (gy + drag * rvy + fl_y) * dtf;
            f.vel[2] += (gz + drag * rvz + fl_z) * dtf;

            f.pos[0] += f.vel[0] * dtf;
            f.pos[1] += f.vel[1] * dtf;
            f.pos[2] += f.vel[2] * dtf;

            // Gentle aerodynamic push outside hull if flake drifts inward while beside rocket
            if (f.pos[0] > 1.5f && f.pos[0] < 42.5f) {
                float r2 = f.pos[1] * f.pos[1] + f.pos[2] * f.pos[2];
                if (r2 < 3.24f * 3.24f && r2 > 1e-4f) {
                    float inv_r = 3.27f / std::sqrt(r2);
                    f.pos[1] *= inv_r;
                    f.pos[2] *= inv_r;
                }
            }

            // Spin faster when caught in high-speed slipstream
            float spin_k = 1.0f + std::min(rspd * 0.015f, 2.2f);
            f.rot[0] += f.omega[0] * spin_k * dtf;
            f.rot[1] += f.omega[1] * spin_k * dtf;
            f.rot[2] += f.omega[2] * spin_k * dtf;
        }
    }

    bool begin_raymarch(int vp_x, int vp_y, int vp_w, int vp_h,
                        const double cam_pos_body[3],
                        const double sun_dir_body[3],
                        float sun_vis, double met_sec) {
        double mv[16], pr[16], mvp[16];
        glGetDoublev(GL_MODELVIEW_MATRIX,  mv);
        glGetDoublev(GL_PROJECTION_MATRIX, pr);
        mul_mat4(pr, mv, mvp);
        float inv_mvp[16];
        if (!invert_mat4(mvp, inv_mvp)) return false;

        glPushAttrib(GL_ALL_ATTRIB_BITS);
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, depth_tex);
        if (depth_w != vp_w || depth_h != vp_h) {
            glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24,
                             vp_x, vp_y, vp_w, vp_h, 0);
            depth_w = vp_w;
            depth_h = vp_h;
        } else {
            glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, vp_x, vp_y, vp_w, vp_h);
        }

        glDisable(GL_LIGHTING);
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_FRONT);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

        gl.use_program(prog);
        gl.uniform_mat4fv(loc_inv_mvp, 1, GL_FALSE, inv_mvp);
        gl.uniform4f(loc_vp,
                     static_cast<float>(vp_x), static_cast<float>(vp_y),
                     static_cast<float>(vp_w), static_cast<float>(vp_h));
        gl.uniform3f(loc_cam_body,
                     static_cast<float>(cam_pos_body[0]),
                     static_cast<float>(cam_pos_body[1]),
                     static_cast<float>(cam_pos_body[2]));
        gl.uniform3f(loc_sun_body,
                     static_cast<float>(sun_dir_body[0]),
                     static_cast<float>(sun_dir_body[1]),
                     static_cast<float>(sun_dir_body[2]));
        gl.uniform1f(loc_sun_vis,   sun_vis);
        gl.uniform1i(loc_depth_tex, 0);
        gl.uniform1f(loc_time,      static_cast<float>(met_sec));
        return true;
    }

    void end_raymarch() const {
        gl.use_program(0);
        glBindTexture(GL_TEXTURE_2D, 0);
        glDepthMask(GL_TRUE);
        glPopAttrib();
    }
};

SibPlume::SibPlume() : m_impl(std::make_unique<Impl>()) {}
SibPlume::~SibPlume() = default;

void SibPlume::init() {
    if (m_impl->initialized) return;
    m_impl->initialized = true;

    m_impl->gl.resolve();
    if (!m_impl->gl.available()) {
        std::fprintf(stderr, "sib_plume: GLSL 2.0 procs unavailable; plume disabled\n");
        return;
    }

    GLuint vs = compile_shader(m_impl->gl, GL_VERTEX_SHADER,   kVertShaderSrc);
    GLuint fs = compile_shader(m_impl->gl, GL_FRAGMENT_SHADER, kFragShaderSrc);
    if (!vs || !fs) {
        if (vs) m_impl->gl.delete_shader(vs);
        if (fs) m_impl->gl.delete_shader(fs);
        return;
    }

    GLuint p = m_impl->gl.create_program();
    m_impl->gl.attach_shader(p, vs);
    m_impl->gl.attach_shader(p, fs);
    m_impl->gl.link_program(p);
    m_impl->gl.delete_shader(vs);
    m_impl->gl.delete_shader(fs);

    GLint ok = 0;
    m_impl->gl.get_program_iv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        GLsizei n = 0;
        m_impl->gl.get_program_log(p, sizeof log, &n, log);
        std::fprintf(stderr, "sib_plume: shader link failed: %s\n", log);
        return;
    }

    m_impl->prog = p;
    const auto &g = m_impl->gl;
    m_impl->loc_inv_mvp   = g.get_uniform_loc(p, "u_inv_mvp");
    m_impl->loc_vp        = g.get_uniform_loc(p, "u_vp");
    m_impl->loc_cam_body  = g.get_uniform_loc(p, "u_cam_body");
    m_impl->loc_sun_body  = g.get_uniform_loc(p, "u_sun_body");
    m_impl->loc_sun_vis   = g.get_uniform_loc(p, "u_sun_vis");
    m_impl->loc_box_min   = g.get_uniform_loc(p, "u_box_min");
    m_impl->loc_box_max   = g.get_uniform_loc(p, "u_box_max");
    m_impl->loc_depth_tex = g.get_uniform_loc(p, "u_depth_tex");
    m_impl->loc_time      = g.get_uniform_loc(p, "u_time");
    m_impl->loc_vex_mps   = g.get_uniform_loc(p, "u_vex_mps");
    m_impl->loc_airspeed  = g.get_uniform_loc(p, "u_airspeed");
    m_impl->loc_th_in     = g.get_uniform_loc(p, "u_th_in");
    m_impl->loc_th_out    = g.get_uniform_loc(p, "u_th_out");
    m_impl->loc_log_rp    = g.get_uniform_loc(p, "u_log_rp");
    m_impl->loc_vac_blend = g.get_uniform_loc(p, "u_vac_blend");
    m_impl->loc_tropo_o2  = g.get_uniform_loc(p, "u_tropo_o2");
    m_impl->loc_ieco_only = g.get_uniform_loc(p, "u_ieco_only");
    m_impl->loc_theta_pm  = g.get_uniform_loc(p, "u_theta_pm");
    m_impl->loc_r_max     = g.get_uniform_loc(p, "u_r_max");
    m_impl->loc_x_mach    = g.get_uniform_loc(p, "u_x_mach");
    m_impl->loc_total_len = g.get_uniform_loc(p, "u_total_len");
    m_impl->loc_vent_vis  = g.get_uniform_loc(p, "u_vent_vis");
    m_impl->loc_retro_th  = g.get_uniform_loc(p, "u_retro_th");
    m_impl->loc_retro_dt  = g.get_uniform_loc(p, "u_retro_dt");
    m_impl->loc_ullage_th = g.get_uniform_loc(p, "u_ullage_th");
    m_impl->loc_ullage_dt = g.get_uniform_loc(p, "u_ullage_dt");
    m_impl->loc_j2_th     = g.get_uniform_loc(p, "u_j2_th");
    m_impl->loc_j2_bleed  = g.get_uniform_loc(p, "u_j2_bleed");
    m_impl->loc_j2_seco_v = g.get_uniform_loc(p, "u_j2_seco_v");
    m_impl->loc_j2_vex    = g.get_uniform_loc(p, "u_j2_vex");
    m_impl->loc_j2_pu     = g.get_uniform_loc(p, "u_j2_pu");
    m_impl->loc_les_th    = g.get_uniform_loc(p, "u_les_th");
    m_impl->loc_les_dt    = g.get_uniform_loc(p, "u_les_dt");
    m_impl->loc_aps_m1     = g.get_uniform_loc(p, "u_aps_m1");
    m_impl->loc_aps_m3     = g.get_uniform_loc(p, "u_aps_m3");
    m_impl->loc_h1_dclip   = g.get_uniform_loc(p, "u_h1_dclip");
    m_impl->loc_pad_th        = g.get_uniform_loc(p, "u_pad_th");
    m_impl->loc_pad_deluge    = g.get_uniform_loc(p, "u_pad_deluge");
    m_impl->loc_pad_h         = g.get_uniform_loc(p, "u_pad_h");
    m_impl->loc_pad_tau       = g.get_uniform_loc(p, "u_pad_tau");
    m_impl->loc_cryo_flow     = g.get_uniform_loc(p, "u_cryo_flow");
    m_impl->loc_cryo_wind_dir = g.get_uniform_loc(p, "u_cryo_wind_dir");
    m_impl->loc_cryo_humid    = g.get_uniform_loc(p, "u_cryo_humid");
    m_impl->loc_cryo_burst    = g.get_uniform_loc(p, "u_cryo_burst");
    m_impl->loc_cryo_fire     = g.get_uniform_loc(p, "u_cryo_fire");
    m_impl->loc_cryo_mach     = g.get_uniform_loc(p, "u_cryo_mach");
    m_impl->loc_pass_mode     = g.get_uniform_loc(p, "u_pass_mode");

    // Compile dedicated 3D tumbling ice-sheet & sublimation-streak shader
    GLuint ivs = compile_shader(g, GL_VERTEX_SHADER,   kIceVertShaderSrc);
    GLuint ifs = compile_shader(g, GL_FRAGMENT_SHADER, kIceFragShaderSrc);
    if (ivs && ifs) {
        GLuint ip = g.create_program();
        g.attach_shader(ip, ivs);
        g.attach_shader(ip, ifs);
        g.link_program(ip);
        g.delete_shader(ivs);
        g.delete_shader(ifs);
        GLint iok = 0;
        g.get_program_iv(ip, GL_LINK_STATUS, &iok);
        if (iok) {
            m_impl->ice_prog        = ip;
            m_impl->loc_ice_cam     = g.get_uniform_loc(ip, "u_cam_body");
            m_impl->loc_ice_sun     = g.get_uniform_loc(ip, "u_sun_body");
            m_impl->loc_ice_sun_vis = g.get_uniform_loc(ip, "u_sun_vis");
            m_impl->loc_ice_fire    = g.get_uniform_loc(ip, "u_fire_lvl");
        } else {
            char log[1024];
            GLsizei n = 0;
            g.get_program_log(ip, sizeof log, &n, log);
            std::fprintf(stderr, "sib_plume: ice shader link failed: %s\n", log);
        }
    } else {
        if (ivs) g.delete_shader(ivs);
        if (ifs) g.delete_shader(ifs);
    }

    m_impl->ice_pool.resize(Impl::kMaxIceFlakes);
    m_impl->ice_verts_solid.reserve(Impl::kMaxIceFlakes * 18);
    m_impl->ice_verts_vapor.reserve(Impl::kMaxIceFlakes * 6);

    glGenTextures(1, &m_impl->depth_tex);
    glBindTexture(GL_TEXTURE_2D, m_impl->depth_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
    glBindTexture(GL_TEXTURE_2D, 0);

    std::fprintf(stderr, "sib_plume: GLSL volumetric raymarcher compiled (prog=%u)\n", p);
}

void SibPlume::compute_sky_color(double altitude_m, float sun_elev_sin,
                                 float out_rgb[3]) {
    Atmo at = standard_atmosphere(altitude_m);
    float dens_f = clampf(static_cast<float>(std::pow(at.density_kgm3 / 1.225, 0.72)), 0.0f, 1.0f);
    float day_f  = clampf((sun_elev_sin + 0.08f) / 0.45f, 0.0f, 1.0f);
    float sky_f  = dens_f * day_f;
    out_rgb[0] = lerpf(0.012f, 0.068f, sky_f);
    out_rgb[1] = lerpf(0.012f, 0.115f, sky_f);
    out_rgb[2] = lerpf(0.016f, 0.225f, sky_f);
}

PlumeBounceLight SibPlume::compute_bounce_light(const SibPlumeState &st) {
    PlumeBounceLight bl{};
    H1Regime reg = evaluate_h1_regime(st);

    if (reg.active_n > 0.05) {
        double flicker = 0.95 + 0.03 * std::sin(st.met_sec * 187.0)
                              + 0.02 * std::cos(st.met_sec * 311.0);
        float power    = static_cast<float>((reg.active_n / 8.0) * flicker);
        float ieco_dim = static_cast<float>(1.0 - 0.55 * reg.ieco_only);
        RGB col = lerp_rgb({1.0f, 0.62f, 0.26f}, {1.0f, 0.34f, 0.08f},
                           static_cast<float>(reg.vac_blend));
        col = lerp_rgb(col, {0.85f, 0.16f, 0.05f}, static_cast<float>(reg.ieco_only));

        bl.active      = true;
        bl.pos_body[0] = -1.8f;
        bl.pos_body[1] =  0.0f;
        bl.pos_body[2] =  0.0f;
        bl.color[0]    = col.r * power * ieco_dim * 1.15f;
        bl.color[1]    = col.g * power * ieco_dim * 1.15f;
        bl.color[2]    = col.b * power * ieco_dim * 1.15f;
        bl.radius_m    = 14.0f;
        return bl;
    }

    if (st.stage_sep && st.sep_dt_sec >= 0.0 && st.sep_dt_sec < 2.7) {
        float rt = static_cast<float>(retrorocket_throttle(st.sep_dt_sec));
        if (rt > 0.02f) {
            bl.active      = true;
            bl.pos_body[0] = 29.5f;
            bl.pos_body[1] =  0.0f;
            bl.pos_body[2] =  0.0f;
            bl.color[0]    = 1.00f * rt * 0.95f;
            bl.color[1]    = 0.45f * rt * 0.95f;
            bl.color[2]    = 0.14f * rt * 0.95f;
            bl.radius_m    = 16.0f;
        }
    }
    return bl;
}

PlumeBounceLight SibPlume::compute_upper_bounce_light(const UpperPlumeState &st) {
    PlumeBounceLight bl{};
    if (!st.liftoff) return bl;

    const J2Regime j2 = evaluate_j2_regime(st);
    const double u_th = (st.ullage_dt_sec >= 0.0 && st.ullage_dt_sec < 9.7)
                        ? ullage_throttle(st.ullage_dt_sec)
                        : 0.0;

    if (j2.throttle > 0.03) {
        double flicker = 0.96 + 0.025 * std::sin(st.met_sec * 187.0)
                              + 0.015 * std::cos(st.met_sec * 311.0);
        float power = static_cast<float>(std::pow(j2.throttle, 0.65) * flicker);
        // Clean cool-white cryogenic bounce on S-IVB aft skirt & J-2 bell
        bl.active      = true;
        bl.pos_body[0] = 24.0f;
        bl.pos_body[1] =  0.0f;
        bl.pos_body[2] =  0.0f;
        bl.color[0]    = 0.78f * power;
        bl.color[1]    = 0.84f * power;
        bl.color[2]    = 0.94f * power;
        bl.radius_m    = 14.0f;
        // Blend warm ullage tint while both are firing simultaneously
        if (u_th > 0.05) {
            float uw = static_cast<float>(u_th * 0.45);
            bl.color[0] += 0.95f * uw;
            bl.color[1] += 0.46f * uw;
            bl.color[2] += 0.14f * uw;
        }
        return bl;
    }

    if (u_th > 0.03) {
        float power = static_cast<float>(u_th * 0.72);
        bl.active      = true;
        bl.pos_body[0] = 29.4f;
        bl.pos_body[1] =  0.0f;
        bl.pos_body[2] =  0.0f;
        bl.color[0]    = 1.00f * power;
        bl.color[1]    = 0.48f * power;
        bl.color[2]    = 0.16f * power;
        bl.radius_m    = 12.0f;
    }
    return bl;
}

void SibPlume::render(int vp_x, int vp_y, int vp_w, int vp_h,
                      const SibPlumeState &st) const {
    if (!m_impl || m_impl->prog == 0 || vp_w <= 2 || vp_h <= 2) return;

    const H1Regime reg = evaluate_h1_regime(st);
    const bool h1_on          = (reg.active_n > 0.01);
    const bool post_meco_vent = (st.liftoff && st.oeco && st.oeco_dt_sec >= 0.0 && st.oeco_dt_sec < 12.0);
    const bool retro_active   = (st.stage_sep && st.sep_dt_sec >= 0.0 && st.sep_dt_sec < 4.9);

    if (!h1_on && !post_meco_vent && !retro_active) return;

    if (!m_impl->begin_raymarch(vp_x, vp_y, vp_w, vp_h,
                                st.cam_pos_body, st.sun_dir_body,
                                st.sun_vis, st.met_sec)) {
        return;
    }

    const auto &g = m_impl->gl;
    g.uniform1f(m_impl->loc_vex_mps,   static_cast<float>(reg.vex_mps));
    g.uniform1f(m_impl->loc_airspeed,  static_cast<float>(st.airspeed_mps));
    g.uniform1f(m_impl->loc_th_in,     static_cast<float>(reg.th_in));
    g.uniform1f(m_impl->loc_th_out,    static_cast<float>(reg.th_out));
    g.uniform1f(m_impl->loc_log_rp,    static_cast<float>(reg.log_rp));
    g.uniform1f(m_impl->loc_vac_blend, static_cast<float>(reg.vac_blend));
    g.uniform1f(m_impl->loc_tropo_o2,  static_cast<float>(reg.tropo_o2));
    g.uniform1f(m_impl->loc_ieco_only, static_cast<float>(reg.ieco_only));
    g.uniform1f(m_impl->loc_theta_pm,  static_cast<float>(reg.theta_pm));
    g.uniform1f(m_impl->loc_r_max,     static_cast<float>(reg.r_max));
    g.uniform1f(m_impl->loc_x_mach,    static_cast<float>(reg.x_mach));
    g.uniform1f(m_impl->loc_total_len, static_cast<float>(reg.total_len));

    float vent_vis = post_meco_vent
                     ? static_cast<float>(1.0 - smoothstep(1.0, 11.5, st.oeco_dt_sec))
                     : 0.0f;
    float retro_th = retro_active
                     ? static_cast<float>(retrorocket_throttle(st.sep_dt_sec))
                     : 0.0f;
    g.uniform1f(m_impl->loc_vent_vis, vent_vis);
    g.uniform1f(m_impl->loc_retro_th, retro_th);
    g.uniform1f(m_impl->loc_retro_dt, static_cast<float>(st.sep_dt_sec));
    float dclip = (st.h_above_pad_m < 120.0)
                  ? static_cast<float>(std::max(0.0, st.h_above_pad_m) + 9.2)
                  : 1e5f;
    g.uniform1f(m_impl->loc_h1_dclip, dclip);

    // Pass 0: Tight bounding box for H-1 plumes, barrel shock, smoke wake, & venting
    if (h1_on || post_meco_vent) {
        float x_aft = 48.0f;
        if (h1_on) {
            x_aft = std::max(x_aft, static_cast<float>(reg.total_len * 1.12));
            if (reg.tropo_o2 > 0.12) x_aft = std::max(x_aft, 88.0f);
        }
        float r_box = h1_on
                      ? std::max(13.0f, static_cast<float>(reg.r_max * 1.32))
                      : 14.0f;
        const float bmin[3] = {-x_aft, -r_box, -r_box};
        const float bmax[3] = {  4.5f,  r_box,  r_box};
        g.uniform1f(m_impl->loc_pass_mode, 0.0f);
        g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
        g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
        draw_box_geometry(bmin, bmax);
    }

    // Pass 1: Tight bounding box for 4 interstage retrorockets & expanding Al2O3 clouds
    if (retro_active) {
        double dt = st.sep_dt_sec;
        float span = static_cast<float>(std::min(38.0, 14.0 + 9.5 * std::pow(dt, 0.85)));
        const float bmin[3] = {18.0f, -span, -span};
        const float bmax[3] = {28.8f + span * 1.25f, span, span};
        g.uniform1f(m_impl->loc_pass_mode, 1.0f);
        g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
        g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
        draw_box_geometry(bmin, bmax);
    }

    m_impl->end_raymarch();
}

void SibPlume::render_upper(int vp_x, int vp_y, int vp_w, int vp_h,
                            const UpperPlumeState &st) const {
    if (!m_impl || m_impl->prog == 0 || vp_w <= 2 || vp_h <= 2 || !st.liftoff) return;

    const bool ullage_active = (st.ullage_dt_sec >= 0.0 && st.ullage_dt_sec < 11.4);
    const J2Regime j2 = evaluate_j2_regime(st);
    const bool j2_active = (j2.throttle > 0.005 || j2.bleed_vis > 0.005 || j2.seco_vent > 0.005);
    bool aps_active = false;
    for (int k = 0; k < 6; ++k) {
        if (st.aps_level[k] > 0.01f) { aps_active = true; break; }
    }

    if (!ullage_active && !j2_active && !aps_active) return;

    if (!m_impl->begin_raymarch(vp_x, vp_y, vp_w, vp_h,
                                st.cam_pos_body, st.sun_dir_body,
                                st.sun_vis, st.met_sec)) {
        return;
    }

    const auto &g = m_impl->gl;
    float u_th = ullage_active
                 ? static_cast<float>(ullage_throttle(st.ullage_dt_sec))
                 : 0.0f;
    g.uniform1f(m_impl->loc_ullage_th, u_th);
    g.uniform1f(m_impl->loc_ullage_dt, static_cast<float>(st.ullage_dt_sec));
    g.uniform1f(m_impl->loc_j2_th,     static_cast<float>(j2.throttle));
    g.uniform1f(m_impl->loc_j2_bleed,  static_cast<float>(j2.bleed_vis));
    g.uniform1f(m_impl->loc_j2_seco_v, static_cast<float>(j2.seco_vent));
    g.uniform1f(m_impl->loc_j2_vex,    static_cast<float>(j2.vex_mps));
    g.uniform1f(m_impl->loc_j2_pu,     static_cast<float>(j2.pu_shift));
    g.uniform3f(m_impl->loc_aps_m1,    st.aps_level[0], st.aps_level[1], st.aps_level[2]);
    g.uniform3f(m_impl->loc_aps_m3,    st.aps_level[3], st.aps_level[4], st.aps_level[5]);

    // Pass 2: 3 S-IVB aft-skirt solid ullage rocket motors
    if (ullage_active) {
        const float bmin[3] = {  5.0f, -14.0f, -14.0f};
        const float bmax[3] = { 31.2f,  14.0f,  14.0f};
        g.uniform1f(m_impl->loc_pass_mode, 2.0f);
        g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
        g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
        draw_box_geometry(bmin, bmax);
    }

    // Pass 3: S-IVB J-2 cryogenic LH2/LOX engine (bleed + mainstage + SECO tailoff)
    if (j2_active) {
        const float bmin[3] = { -2.5f, -13.0f, -13.0f};
        const float bmax[3] = { 26.8f,  13.0f,  13.0f};
        g.uniform1f(m_impl->loc_pass_mode, 3.0f);
        g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
        g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
        draw_box_geometry(bmin, bmax);
    }

    // Pass 5: S-IVB APS 6 hypergolic 150-lbf attitude thrusters
    if (aps_active) {
        const float bmin[3] = { 27.0f, -6.5f, -10.5f};
        const float bmax[3] = { 34.5f,  6.5f,  10.5f};
        g.uniform1f(m_impl->loc_pass_mode, 5.0f);
        g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
        g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
        draw_box_geometry(bmin, bmax);
    }

    m_impl->end_raymarch();
}

void SibPlume::render_les(int vp_x, int vp_y, int vp_w, int vp_h,
                          const LesPlumeState &st) const {
    if (!m_impl || m_impl->prog == 0 || vp_w <= 2 || vp_h <= 2) return;
    if (st.les_dt_sec < 0.0 || st.les_dt_sec >= 3.4) return;

    if (!m_impl->begin_raymarch(vp_x, vp_y, vp_w, vp_h,
                                st.cam_pos_body, st.sun_dir_body,
                                st.sun_vis, st.met_sec)) {
        return;
    }

    const auto &g = m_impl->gl;
    float les_th = static_cast<float>(les_tjm_throttle(st.les_dt_sec));
    g.uniform1f(m_impl->loc_les_th, les_th);
    g.uniform1f(m_impl->loc_les_dt, static_cast<float>(st.les_dt_sec));

    // Pass 4: Tight bounding box around the 2 TJM nozzles at (65.28, 0, +/-0.37)
    const float bmin[3] = { 46.0f,  -7.0f, -12.0f};
    const float bmax[3] = { 66.2f,   7.0f,  12.0f};
    g.uniform1f(m_impl->loc_pass_mode, 4.0f);
    g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
    g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
    draw_box_geometry(bmin, bmax);

    m_impl->end_raymarch();
}

void SibPlume::render_pad_plume(int vp_x, int vp_y, int vp_w, int vp_h,
                                const PadPlumeState &st) const {
    if (!m_impl || m_impl->prog == 0 || vp_w <= 2 || vp_h <= 2) return;
    if (st.met_sec < -5.2 || st.met_sec > 24.0) return;

    const double tau    = std::max(0.0, st.met_sec + 3.0);
    const double pad_th = st.liftoff
                          ? 1.0
                          : smoothstep(-3.0, -1.05, st.met_sec);
    const double deluge = smoothstep(-5.0, -3.5, st.met_sec)
                        * (1.0 - smoothstep(10.0, 18.0, st.met_sec));
    if (deluge < 0.005 && pad_th < 0.005 && tau < 0.05) return;

    if (!m_impl->begin_raymarch(vp_x, vp_y, vp_w, vp_h,
                                st.cam_pos_ped, st.sun_dir_ped,
                                st.sun_vis, st.met_sec)) {
        return;
    }

    const auto &g = m_impl->gl;
    g.uniform1f(m_impl->loc_pad_th,     static_cast<float>(pad_th));
    g.uniform1f(m_impl->loc_pad_deluge, static_cast<float>(deluge));
    g.uniform1f(m_impl->loc_pad_h,      static_cast<float>(std::max(0.0, st.h_above_pad_m)));
    g.uniform1f(m_impl->loc_pad_tau,    static_cast<float>(tau));

    // Generous adaptive AABB in LC-34 pedestal coords (~2x linear = 8x volume)
    float span_x = static_cast<float>(std::min(182.0, 44.0 + 106.0 * smoothstep(0.0, 2.3, tau)
                                                           +  36.0 * smoothstep(2.3, 8.5, tau)));
    float span_y = static_cast<float>(std::min(104.0, 28.0 +  58.0 * smoothstep(0.05, 2.8, tau)
                                                           +  20.0 * smoothstep(2.8, 9.0, tau)));
    float top_z  = static_cast<float>(std::min(118.0, 38.0 +  62.0 * smoothstep(0.05, 2.8, tau)
                                                           +  22.0 * smoothstep(2.8, 9.5, tau)));
    const float bmin[3] = {-span_x, -span_y,  0.0f};
    const float bmax[3] = { span_x,  span_y, top_z};

    g.uniform1f(m_impl->loc_pass_mode, 6.0f);
    g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
    g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
    draw_box_geometry(bmin, bmax);

    m_impl->end_raymarch();
}

void SibPlume::render_cryo_effects(int vp_x, int vp_y, int vp_w, int vp_h,
                                   const SibPlumeState &st) const {
    if (!m_impl || m_impl->prog == 0 || vp_w <= 2 || vp_h <= 2) return;
    if (st.stage_sep || st.altitude_m > 9500.0) return;

    // Oct 11, 1968 LC-34 launch weather: 82 F (27.8 C), 70 F dewpoint (21.1 C, ~67% RH),
    // surface winds from the East at 20 knots (10.289 m/s blowing due West = -east_dir).
    const double alt_m = std::max(0.0, st.altitude_m);
    const double humid = std::exp(-alt_m / 2500.0) * (1.0 - smoothstep(4200.0, 8800.0, alt_m));
    const double wind_fade = 1.0 - 0.65 * smoothstep(300.0, 4500.0, alt_m);
    constexpr double kWind20Kt_mps = 20.0 * 0.51444444; // 10.289 m/s

    const double pad_w = 1.0 - smoothstep(10.0, 48.0, st.airspeed_mps);
    // Relative airflow vector past the Saturn IB in S-IB body coordinates:
    //   20 kt due West (-east_dir) + cold-air negative buoyancy (-1.65 m/s * up_dir on pad)
    //   + aft vehicle slipstream (-airspeed along -X_body)
    const float v_air[3] = {
        static_cast<float>(-kWind20Kt_mps * wind_fade * st.east_dir_body[0]
                           - 1.65 * pad_w * st.up_dir_body[0]
                           - st.airspeed_mps),
        static_cast<float>(-kWind20Kt_mps * wind_fade * st.east_dir_body[1]
                           - 1.65 * pad_w * st.up_dir_body[1]),
        static_cast<float>(-kWind20Kt_mps * wind_fade * st.east_dir_body[2]
                           - 1.65 * pad_w * st.up_dir_body[2]),
    };

    // Pure surface downwind drift direction (20 kt West + gentle cold-air sink)
    float w_dir[3] = {
        static_cast<float>(-kWind20Kt_mps * st.east_dir_body[0] - 1.75 * st.up_dir_body[0]),
        static_cast<float>(-kWind20Kt_mps * st.east_dir_body[1] - 1.75 * st.up_dir_body[1]),
        static_cast<float>(-kWind20Kt_mps * st.east_dir_body[2] - 1.75 * st.up_dir_body[2]),
    };
    float w_len = std::sqrt(w_dir[0] * w_dir[0] + w_dir[1] * w_dir[1] + w_dir[2] * w_dir[2]);
    if (w_len > 1e-4f) { w_dir[0] /= w_len; w_dir[1] /= w_len; w_dir[2] /= w_len; }

    // H-1 ignition acoustic burst (T-2.8 s .. T+3.5 s) + active plume firelight
    const H1Regime reg = evaluate_h1_regime(st);
    const float fire_lvl = clampf(static_cast<float>(reg.active_n / 8.0), 0.0f, 1.0f);
    const double ign_burst = smoothstep(-2.85, -2.05, st.met_sec)
                           * (1.0 - smoothstep(0.85, 4.2, st.met_sec));

    // Mach number (for subtle transonic SLA/S-IVB vapor collar if humid)
    const Atmo at = standard_atmosphere(alt_m);
    const double a_sound = std::sqrt(1.4 * 287.05287 * at.temp_k);
    const float mach = static_cast<float>(st.airspeed_mps / std::max(240.0, a_sound));

    // =====================================================================
    // PART 1: 3D Tumbling Shedding Ice Sheets & Sublimating Vapor Streaks
    // =====================================================================
    if (m_impl->ice_prog != 0) {
        // Ice shedding begins ONLY at H-1 engine ignition (T-2.95 s):
        //   - Pre-ignition (T < -2.95 s): 0 flakes/sec (no ice shedding on quiet pad)
        //   - H-1 ignition acoustic shock (T-2.85..+1.2 s): ~48 flakes/sec
        //   - Hold-down release & tower clear (T+1.2..+8 s): ~26 flakes/sec
        //   - Early/mid climb aero stripping (T+8..+42 s): ~28 -> 0 flakes/sec
        const double frost_rem = 1.0 - smoothstep(18.0, 44.0, st.met_sec);
        double spawn_rate = 0.0;
        if (st.met_sec >= -2.95 && st.met_sec < 46.0 && alt_m < 8200.0) {
            double acoustic    = 48.0 * smoothstep(-2.90, -2.20, st.met_sec)
                                      * (1.0 - smoothstep(0.9, 3.8, st.met_sec));
            double liftoff_vib = 26.0 * smoothstep(-0.3, 0.4, st.met_sec)
                                      * (1.0 - smoothstep(4.5, 11.5, st.met_sec));
            double aero_strip  = 28.0 * smoothstep(2.0, 8.5, st.met_sec) * frost_rem;
            spawn_rate = (acoustic + liftoff_vib + aero_strip)
                       * (1.0 - smoothstep(5000.0, 8200.0, alt_m));
        }

        // Clear any leftover flakes cleanly when rewound before engine ignition
        if (st.met_sec < -2.95) {
            for (auto &f : m_impl->ice_pool) f.active = false;
            m_impl->ice_spawn_accum = 0.0;
        }

        // Smooth vehicle axial acceleration along +X_body for inertial shedding force
        float a_veh_x = 0.0f;
        if (st.liftoff) {
            a_veh_x = static_cast<float>(clampd(2.35 + 0.32 * std::max(0.0, st.met_sec), 2.35, 22.0));
        }

        double dt_total = st.met_sec - m_impl->ice_last_met;
        const bool need_reset = (m_impl->ice_last_met < -1e8)
                             || (dt_total < -0.05)
                             || (dt_total > 1.5);
        if (need_reset) {
            for (auto &f : m_impl->ice_pool) f.active = false;
            m_impl->ice_spawn_accum = 0.0;
            m_impl->rng_state = 0xA5205C34u ^ static_cast<uint32_t>(std::max(0.0, (st.met_sec + 60.0) * 100.0));
            // Pre-warm ~1.6 s of falling ice so jumps/resets show an active cascade immediately
            if (spawn_rate > 0.5) {
                constexpr int kWarmSteps = 40;
                constexpr double kWarmDt = 0.04;
                for (int w = 0; w < kWarmSteps; ++w) {
                    m_impl->step_ice_physics(st, kWarmDt, st.met_sec, v_air, a_veh_x,
                                             static_cast<float>(ign_burst),
                                             static_cast<float>(spawn_rate));
                }
            }
        } else if (dt_total > 1e-6) {
            // Substep at <= 0.025 s for smooth, rock-solid trajectories even at low FPS
            int n_sub = std::max(1, std::min(12, static_cast<int>(std::ceil(dt_total / 0.025))));
            double sub_dt = dt_total / static_cast<double>(n_sub);
            for (int s = 0; s < n_sub; ++s) {
                m_impl->step_ice_physics(st, sub_dt, st.met_sec, v_air, a_veh_x,
                                         static_cast<float>(ign_burst),
                                         static_cast<float>(spawn_rate));
            }
        }
        m_impl->ice_last_met = st.met_sec;
        m_impl->ice_last_v   = st.airspeed_mps;

        // Build dynamic vertex arrays: 3D irregular 6-sided tumbling frost plates
        // + soft sublimating cold-vapor streaks behind fast-falling shards
        m_impl->ice_verts_solid.clear();
        m_impl->ice_verts_vapor.clear();

        const float camx = static_cast<float>(st.cam_pos_body[0]);
        const float camy = static_cast<float>(st.cam_pos_body[1]);
        const float camz = static_cast<float>(st.cam_pos_body[2]);

        for (const auto &f : m_impl->ice_pool) {
            if (!f.active) continue;
            float life_u = clampf(f.age / f.max_age, 0.0f, 1.0f);
            float alpha  = clampf(smoothstep(0.0, 0.04, static_cast<double>(life_u))
                                  * (1.0 - smoothstep(0.72, 1.0, static_cast<double>(life_u))), 0.0, 1.0);
            if (alpha < 0.02f) continue;

            // Compute orthonormal 3D rotation basis from Euler angles (rot[0], rot[1], rot[2])
            float cx = std::cos(f.rot[0]), sx = std::sin(f.rot[0]);
            float cy = std::cos(f.rot[1]), sy = std::sin(f.rot[1]);
            float cz = std::cos(f.rot[2]), sz = std::sin(f.rot[2]);
            // Basis vectors (u, v = flake plane; n = plate face normal)
            float ux = cy * cz;
            float uy = cy * sz;
            float uz = -sy;
            float vx = sx * sy * cz - cx * sz;
            float vy = sx * sy * sz + cx * cz;
            float vz = sx * cy;
            float nx = cx * sy * cz + sx * sz;
            float ny = cx * sy * sz - sx * cz;
            float nz = cx * cy;

            // 6 irregular jagged polygon vertices around the plate perimeter (triangle fan -> 4 tris)
            float px_v[6], py_v[6], pz_v[6];
            for (int k = 0; k < 6; ++k) {
                float a = static_cast<float>(k) * (6.2831853f / 6.0f) + f.seed * 6.283f;
                // Deterministic per-corner jaggedness so every ice sheet looks broken/natural
                float jag = 0.68f + 0.44f * std::abs(std::sin(f.seed * 37.1f + static_cast<float>(k) * 2.17f));
                float ca = std::cos(a) * f.size_a * jag;
                float sa = std::sin(a) * f.size_b * jag;
                px_v[k] = f.pos[0] + ux * ca + vx * sa;
                py_v[k] = f.pos[1] + uy * ca + vy * sa;
                pz_v[k] = f.pos[2] + uz * ca + vz * sa;
            }
            for (int k = 1; k < 5; ++k) {
                m_impl->ice_verts_solid.push_back({px_v[0],     py_v[0],     pz_v[0],     nx, ny, nz, alpha, 0.0f, f.seed, 1.0f});
                m_impl->ice_verts_solid.push_back({px_v[k],     py_v[k],     pz_v[k],     nx, ny, nz, alpha, 0.0f, f.seed, 1.0f});
                m_impl->ice_verts_solid.push_back({px_v[k + 1], py_v[k + 1], pz_v[k + 1], nx, ny, nz, alpha, 0.0f, f.seed, 1.0f});
            }

            // Subtle sublimating cold-vapor streak quad trailing behind fast-moving shards
            float spd = std::sqrt(f.vel[0] * f.vel[0] + f.vel[1] * f.vel[1] + f.vel[2] * f.vel[2]);
            if (spd > 6.5f && humid > 0.08) {
                float inv_s = 1.0f / spd;
                float tx = -f.vel[0] * inv_s;
                float ty = -f.vel[1] * inv_s;
                float tz = -f.vel[2] * inv_s;
                // Billboard perpendicular vector orthogonal to trail dir & camera view dir
                float to_cx = camx - f.pos[0];
                float to_cy = camy - f.pos[1];
                float to_cz = camz - f.pos[2];
                float sx_b = ty * to_cz - tz * to_cy;
                float sy_b = tz * to_cx - tx * to_cz;
                float sz_b = tx * to_cy - ty * to_cx;
                float slen = std::sqrt(sx_b * sx_b + sy_b * sy_b + sz_b * sz_b);
                if (slen > 1e-4f) {
                    sx_b /= slen; sy_b /= slen; sz_b /= slen;
                    float tail_len = clampf(spd * 0.024f, 0.18f, 2.0f);
                    float w0 = std::max(f.size_a, f.size_b) * 0.78f;
                    float w1 = w0 * 2.2f;
                    float va = alpha * static_cast<float>(humid) * clampf((spd - 6.5f) / 26.0f, 0.0f, 1.0f) * 0.30f;
                    float p0x = f.pos[0], p0y = f.pos[1], p0z = f.pos[2];
                    float p1x = p0x + tx * tail_len;
                    float p1y = p0y + ty * tail_len;
                    float p1z = p0z + tz * tail_len;
                    IceVertex q00{p0x - sx_b * w0, p0y - sy_b * w0, p0z - sz_b * w0, 0, 0, 1, va,   1.0f, 0.0f, 1.0f};
                    IceVertex q01{p0x + sx_b * w0, p0y + sy_b * w0, p0z + sz_b * w0, 0, 0, 1, va,   1.0f, 0.0f, 1.0f};
                    IceVertex q11{p1x + sx_b * w1, p1y + sy_b * w1, p1z + sz_b * w1, 0, 0, 1, 0.0f, 1.0f, 0.0f, 1.0f};
                    IceVertex q10{p1x - sx_b * w1, p1y - sy_b * w1, p1z - sz_b * w1, 0, 0, 1, 0.0f, 1.0f, 0.0f, 1.0f};
                    m_impl->ice_verts_vapor.push_back(q00);
                    m_impl->ice_verts_vapor.push_back(q01);
                    m_impl->ice_verts_vapor.push_back(q11);
                    m_impl->ice_verts_vapor.push_back(q00);
                    m_impl->ice_verts_vapor.push_back(q11);
                    m_impl->ice_verts_vapor.push_back(q10);
                }
            }
        }

        if (!m_impl->ice_verts_solid.empty() || !m_impl->ice_verts_vapor.empty()) {
            const auto &g = m_impl->gl;
            glPushAttrib(GL_ALL_ATTRIB_BITS);
            glDisable(GL_LIGHTING);
            glDisable(GL_TEXTURE_2D);
            glDisable(GL_CULL_FACE);
            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_LESS);
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

            g.use_program(m_impl->ice_prog);
            g.uniform3f(m_impl->loc_ice_cam, camx, camy, camz);
            g.uniform3f(m_impl->loc_ice_sun,
                        static_cast<float>(st.sun_dir_body[0]),
                        static_cast<float>(st.sun_dir_body[1]),
                        static_cast<float>(st.sun_dir_body[2]));
            g.uniform1f(m_impl->loc_ice_sun_vis, st.sun_vis);
            g.uniform1f(m_impl->loc_ice_fire,    fire_lvl);

            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_NORMAL_ARRAY);
            glEnableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_TEXTURE_COORD_ARRAY);

            // Soft sublimation streaks first (no depth write)
            if (!m_impl->ice_verts_vapor.empty()) {
                glDepthMask(GL_FALSE);
                const IceVertex *vp = m_impl->ice_verts_vapor.data();
                glVertexPointer(3, GL_FLOAT, sizeof(IceVertex), &vp->px);
                glNormalPointer(GL_FLOAT,    sizeof(IceVertex), &vp->nx);
                glColorPointer (4, GL_FLOAT, sizeof(IceVertex), &vp->r);
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_impl->ice_verts_vapor.size()));
            }
            // Crisp 3D tumbling ice plates (depth-tested & depth-written)
            if (!m_impl->ice_verts_solid.empty()) {
                glDepthMask(GL_TRUE);
                const IceVertex *sp = m_impl->ice_verts_solid.data();
                glVertexPointer(3, GL_FLOAT, sizeof(IceVertex), &sp->px);
                glNormalPointer(GL_FLOAT,    sizeof(IceVertex), &sp->nx);
                glColorPointer (4, GL_FLOAT, sizeof(IceVertex), &sp->r);
                glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(m_impl->ice_verts_solid.size()));
            }

            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_NORMAL_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
            g.use_program(0);
            glDepthMask(GL_TRUE);
            glPopAttrib();
        }
    }

    // =====================================================================
    // PART 2: Volumetric Raymarched Ambient Air Condensation Clouds (Pass 7)
    // =====================================================================
    if (humid < 0.015) return;

    if (!m_impl->begin_raymarch(vp_x, vp_y, vp_w, vp_h,
                                st.cam_pos_body, st.sun_dir_body,
                                st.sun_vis, st.met_sec)) {
        return;
    }

    const auto &g = m_impl->gl;
    g.uniform1f(m_impl->loc_airspeed,      static_cast<float>(st.airspeed_mps));
    g.uniform3f(m_impl->loc_cryo_flow,     v_air[0], v_air[1], v_air[2]);
    g.uniform3f(m_impl->loc_cryo_wind_dir, w_dir[0], w_dir[1], w_dir[2]);
    g.uniform1f(m_impl->loc_cryo_humid,    static_cast<float>(humid));
    g.uniform1f(m_impl->loc_cryo_burst,    static_cast<float>(ign_burst));
    g.uniform1f(m_impl->loc_cryo_fire,     fire_lvl);
    g.uniform1f(m_impl->loc_cryo_mach,     mach);

    // Adaptive tight AABB covering the 1/2-reach downwind pad drift & trailing ascent veil
    const float asc_w = static_cast<float>(smoothstep(3.5, 28.0, st.airspeed_mps));
    const float reach = static_cast<float>(12.8 * pad_w + 8.5 * asc_w);
    const float x_min = (asc_w > 0.05f) ? -21.0f : 0.0f;
    const float x_max = (mach > 0.84f && mach < 1.12f) ? 48.0f : 43.0f;
    // Expand YZ asymmetrically in the downwind direction on the pad to keep raymarch dense!
    float ymin = -std::max(8.5f, (w_dir[1] < 0.0f ? -w_dir[1] * reach : 0.0f) + 6.0f);
    float ymax =  std::max(8.5f, (w_dir[1] > 0.0f ?  w_dir[1] * reach : 0.0f) + 6.0f);
    float zmin = -std::max(8.5f, (w_dir[2] < 0.0f ? -w_dir[2] * reach : 0.0f) + 6.0f);
    float zmax =  std::max(8.5f, (w_dir[2] > 0.0f ?  w_dir[2] * reach : 0.0f) + 6.0f);

    const float bmin[3] = {x_min, ymin, zmin};
    const float bmax[3] = {x_max, ymax, zmax};

    g.uniform1f(m_impl->loc_pass_mode, 7.0f);
    g.uniform3f(m_impl->loc_box_min, bmin[0], bmin[1], bmin[2]);
    g.uniform3f(m_impl->loc_box_max, bmax[0], bmax[1], bmax[2]);
    draw_box_geometry(bmin, bmax);

    m_impl->end_raymarch();
}

} // namespace dskymatic
