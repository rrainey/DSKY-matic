#include "vehicle_inset.h"
#include "sib_plume.h"

#include "stb_image.h"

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
#include <GL/glu.h>
#ifndef _WIN32
#  include <GL/glx.h>
#endif
#ifndef GL_GENERATE_MIPMAP
#  define GL_GENERATE_MIPMAP 0x8191
#endif
#ifndef GL_FRAMEBUFFER
#  define GL_FRAMEBUFFER 0x8D40
#endif
#ifndef GL_DEPTH_ATTACHMENT
#  define GL_DEPTH_ATTACHMENT 0x8D00
#endif
#ifndef GL_FRAMEBUFFER_COMPLETE
#  define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#endif
#ifndef GL_DEPTH_COMPONENT24
#  define GL_DEPTH_COMPONENT24 0x81A6
#endif
#ifndef GL_TEXTURE_COMPARE_MODE
#  define GL_TEXTURE_COMPARE_MODE 0x884C
#endif
#ifndef GL_CLAMP_TO_BORDER
#  define GL_CLAMP_TO_BORDER 0x812D
#endif
#ifndef GL_TEXTURE0
#  define GL_TEXTURE0 0x84C0
#endif
#ifndef GL_TEXTURE1
#  define GL_TEXTURE1 0x84C1
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace dskymatic {

namespace {

constexpr double kDegToRad       = 3.14159265358979323846 / 180.0;
constexpr double kEarthR_m       = 6378136.3;
constexpr double kWgs84A2OverB2  = 1.0067394967422764;  // a^2 / b^2 for WGS-84 geodetic normal
constexpr double kJD_J2000       = 2451545.0;

// Saturn IB SA-205 structural body frame stations (meters, from sa205.json
// and saturn_ib_stack.c):
//   +X = toward nose (thrust axis)
//   +Y = Position IV (pitch axis)
//   +Z = Position I  (yaw axis)
//
// S-IVB structural shell spans STA 1186.8 in (30.1447 m) to STA 1662.9 in
// (42.2377 m); its geometric center is X = 36.1912 m.
constexpr double kSivbCenterObjX  = 36.1912;
constexpr double kSibGimbalObjX   = 2.5400;                  // STA 100.0 in
constexpr double kLiftoffCgObjX   = kSibGimbalObjX + 15.8332;      // wet liftoff CG (582491 kg)
constexpr double kSibHoldDownObjX = 1.3716;                  // S-IB outrigger base at hold-down pads
constexpr double kSibCgObjX       = kSibGimbalObjX + 7.0989952;   // post-sep CG
constexpr double kSivbRefObjX     = kSibGimbalObjX + 25.0483878;  // S-IVB gimbal ref
constexpr double kBpcBaseObjX     = 56.172;                  // BPC aft station

// LC-34 launch pedestal model (Autodesk ATF OBJ in cm, +Z up):
//   - Scale 0.01 converts cm -> meters (1:1 replica scale matching Saturn IB)
//   - Origin normalized to hold-down ring XY center (10.759, 4.166 cm) and
//     pedestal base (z_min = 0) so all 8 hold-down pads are concentric with S-IB
//   - Rotated 44.07 deg counterclockwise about +Z (local vertical) from ENU
//     so all 8 hold-down pads align dead-center beneath the 8 S-IB fin
//     hold-down arms (Position I at 100 deg true) with deflector at NE/SW
//   - Static on pad; exits camera view well before MET 20 s
constexpr float  kPedestalScale          = 0.01f;
constexpr float  kPedestalCenterX_raw    = 10.759f;
constexpr float  kPedestalCenterY_raw    = 4.166f;
constexpr double kPedestalYawCCW_deg     = (44.07-90.0);
constexpr double kPedestalMaxMet_sec     = 24.0;

// Apollo 7 (SA-205) LC-34 hinged umbilical swing arms & 220' Crew Access Arm
// (pivots in meters in the aligned M_ped frame; matches data/lc_34/LC-34-arms.json).
struct Lc34SwingArmSpec {
    const char *filename;
    double      pivot_m[3];
    double      connected_yaw_deg;
    double      retract_angle_deg;
    double      retract_start_met_sec;
    double      retract_duration_sec;
    bool        parked_retracted;
};

constexpr size_t kNumLc34Arms = 5;
constexpr Lc34SwingArmSpec kLc34ArmSpecs[kNumLc34Arms] = {
    {"LC-34-arm-1-sib.obj",  {-1.3213, 10.3643, 33.10}, -82.735,  78.0,   0.0, 3.6, false},
    {"LC-34-arm-2-sivb.obj", {-1.3616, 10.6150, 40.75}, -82.691, -78.0,   0.0, 3.6, false},
    {"LC-34-arm-3-iu.obj",   {-1.4179, 10.9657, 51.45}, -82.632, -80.0,   0.0, 3.8, false},
    {"LC-34-arm-4-sm.obj",   {-1.4817, 11.3623, 63.55}, -82.570, -82.0,   0.0, 4.0, false},
    {"LC-34-arm-5-caa.obj",  {-0.1643, 10.7906, 67.06}, -89.128,  96.0, -2520.0, 45.0, true},
};

// Ullage & LES jettison times post-liftoff (matches saturn_ib_stack.c:
// Ullage_Jettison T1_sec >= 156.41, LES_Jettison T1_sec >= 163.11)
constexpr double kUllageJettisonMet_sec = 156.41;
constexpr double kLesJettisonMet_sec    = 163.11;

// Camera framing: telephoto perspective pulled out far enough so the entire
// 68.2 m stack (spanning -36.3 m aft to +31.9 m fwd from S-IVB center) fits
// cleanly inside the square inset at all pitch attitudes.  After LES jettison,
// ease 40% closer (190 m -> 114 m) over 10 s while staying centered on S-IVB.
constexpr double kCamFOVdeg           = 25.0;
constexpr double kCamDistFullStack_m  = 190.0;
constexpr double kCamDistPostLes_m    = kCamDistFullStack_m * 0.60;  // 40% closer
constexpr double kPostLesZoomDur_sec  = 10.0;

struct V3 {
    double x, y, z;
    V3 operator+(const V3 &b) const { return {x + b.x, y + b.y, z + b.z}; }
    V3 operator-(const V3 &b) const { return {x - b.x, y - b.y, z - b.z}; }
    V3 operator*(double s) const    { return {x * s, y * s, z * s}; }
};

static double dot(const V3 &a, const V3 &b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static V3 cross(const V3 &a, const V3 &b) {
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

static double length(const V3 &a) {
    return std::sqrt(dot(a, a));
}

static V3 normalize(const V3 &a) {
    double n = length(a);
    if (n < 1e-15) return {0.0, 0.0, 1.0};
    return {a.x / n, a.y / n, a.z / n};
}

// --- Sun ephemeris in TRUE ECI (equatorial inertial, +X = vernal equinox,
//     +Z = north pole; Meeus "Astronomical Algorithms") -------------------

static double julian_date(int year, int month, int day,
                          int hour, int minute, double sec) {
    int y = year, m = month;
    if (m <= 2) { y -= 1; m += 12; }
    int A = y / 100;
    int B = 2 - A + A / 4;
    double jd0 = std::floor(365.25 * (y + 4716))
               + std::floor(30.6001 * (m + 1))
               + day + B - 1524.5;
    double frac = (hour + minute / 60.0 + sec / 3600.0) / 24.0;
    return jd0 + frac;
}

static V3 sun_true_eci_unit(int y, int mo, int d, int h, int mi, double s) {
    double jd = julian_date(y, mo, d, h, mi, s);
    double n  = jd - kJD_J2000;
    double L  = std::fmod(280.460 + 0.9856474 * n, 360.0);
    double g  = std::fmod(357.528 + 0.9856003 * n, 360.0);
    if (L < 0.0) L += 360.0;
    if (g < 0.0) g += 360.0;
    double lam   = (L + 1.915 * std::sin(g * kDegToRad)
                      + 0.020 * std::sin(2.0 * g * kDegToRad)) * kDegToRad;
    double eps   = (23.439 - 0.0000004 * n) * kDegToRad;
    double ra    = std::atan2(std::cos(eps) * std::sin(lam), std::cos(lam));
    double dec   = std::asin(std::sin(eps) * std::sin(lam));
    return { std::cos(dec) * std::cos(ra),
             std::cos(dec) * std::sin(ra),
             std::sin(dec) };
}

// Compute 3x3 Body->ECI rotation columns from plant scalar-first ECI->Body
// quaternion q = (q0, q1, q2, q3).  Matches saturn_ib_stack.c quat_to_dcm
// transposed.
struct Mat3 {
    // Columns (each column is a Body axis expressed in ECI)
    V3 col0, col1, col2;
    V3 mul(const V3 &v) const {
        return { col0.x * v.x + col1.x * v.y + col2.x * v.z,
                 col0.y * v.x + col1.y * v.y + col2.y * v.z,
                 col0.z * v.x + col1.z * v.y + col2.z * v.z };
    }
};

static Mat3 body_to_eci_from_q(const double q_in[4]) {
    double q0 = q_in[0], q1 = q_in[1], q2 = q_in[2], q3 = q_in[3];
    double n = std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (n < 1e-12 || !std::isfinite(n)) {
        return {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    }
    q0 /= n; q1 /= n; q2 /= n; q3 /= n;
    double q0_sq = q0 * q0;
    double q1_sq = q1 * q1;
    double q2_sq = q2 * q2;
    double q3_sq = q3 * q3;

    // Row 0 of ECI->Body = Col 0 of Body->ECI
    V3 c0{ q0_sq + q1_sq - q2_sq - q3_sq,
           2.0 * (q1 * q2 + q0 * q3),
           2.0 * (q1 * q3 - q0 * q2) };
    // Row 1 of ECI->Body = Col 1 of Body->ECI
    V3 c1{ 2.0 * (q1 * q2 - q0 * q3),
           q0_sq - q1_sq + q2_sq - q3_sq,
           2.0 * (q2 * q3 + q0 * q1) };
    // Row 2 of ECI->Body = Col 2 of Body->ECI
    V3 c2{ 2.0 * (q1 * q3 + q0 * q2),
           2.0 * (q2 * q3 - q0 * q1),
           q0_sq - q1_sq - q2_sq + q3_sq };
    return {c0, c1, c2};
}

static void make_gl_matrix(const Mat3 &R, const V3 &t, double out[16]) {
    out[0]  = R.col0.x; out[1]  = R.col0.y; out[2]  = R.col0.z; out[3]  = 0.0;
    out[4]  = R.col1.x; out[5]  = R.col1.y; out[6]  = R.col1.z; out[7]  = 0.0;
    out[8]  = R.col2.x; out[9]  = R.col2.y; out[10] = R.col2.z; out[11] = 0.0;
    out[12] = t.x;      out[13] = t.y;      out[14] = t.z;      out[15] = 1.0;
}

static float rgb_to_luma(float r, float g, float b) {
    return 0.2126f * r + 0.7152f * g + 0.0722f * b;
}

// --- GL VBO extension pointers (core GL 1.5, resolved via GLX/WGL) ------

static void *resolve_gl_proc(const char *name) {
#ifdef _WIN32
    return reinterpret_cast<void *>(wglGetProcAddress(name));
#else
    return reinterpret_cast<void *>(
        glXGetProcAddressARB(reinterpret_cast<const GLubyte *>(name)));
#endif
}

struct VboProcs {
    PFNGLGENBUFFERSPROC    gen_buffers    = nullptr;
    PFNGLBINDBUFFERPROC    bind_buffer    = nullptr;
    PFNGLBUFFERDATAPROC    buffer_data    = nullptr;
    PFNGLDELETEBUFFERSPROC delete_buffers = nullptr;

    bool available() const {
        return gen_buffers && bind_buffer && buffer_data && delete_buffers;
    }

    void resolve() {
        gen_buffers    = reinterpret_cast<PFNGLGENBUFFERSPROC>(resolve_gl_proc("glGenBuffers"));
        bind_buffer    = reinterpret_cast<PFNGLBINDBUFFERPROC>(resolve_gl_proc("glBindBuffer"));
        buffer_data    = reinterpret_cast<PFNGLBUFFERDATAPROC>(resolve_gl_proc("glBufferData"));
        delete_buffers = reinterpret_cast<PFNGLDELETEBUFFERSPROC>(resolve_gl_proc("glDeleteBuffers"));
    }
};

// --- GLSL 1.20 + FBO extension pointers (for shadows & PBR shading) ------

struct ShaderFboProcs {
    PFNGLCREATESHADERPROC             create_shader       = nullptr;
    PFNGLSHADERSOURCEPROC             shader_source       = nullptr;
    PFNGLCOMPILESHADERPROC            compile_shader      = nullptr;
    PFNGLGETSHADERIVPROC              get_shader_iv       = nullptr;
    PFNGLGETSHADERINFOLOGPROC         get_shader_log      = nullptr;
    PFNGLDELETESHADERPROC             delete_shader       = nullptr;
    PFNGLCREATEPROGRAMPROC            create_program      = nullptr;
    PFNGLATTACHSHADERPROC             attach_shader       = nullptr;
    PFNGLLINKPROGRAMPROC              link_program        = nullptr;
    PFNGLGETPROGRAMIVPROC             get_program_iv      = nullptr;
    PFNGLGETPROGRAMINFOLOGPROC        get_program_log     = nullptr;
    PFNGLUSEPROGRAMPROC               use_program         = nullptr;
    PFNGLGETUNIFORMLOCATIONPROC       get_uniform_loc     = nullptr;
    PFNGLUNIFORM1IPROC                uniform1i           = nullptr;
    PFNGLUNIFORM1FPROC                uniform1f           = nullptr;
    PFNGLUNIFORM3FPROC                uniform3f           = nullptr;
    PFNGLUNIFORMMATRIX4FVPROC         uniform_mat4fv      = nullptr;
    PFNGLACTIVETEXTUREPROC            active_texture      = nullptr;
    PFNGLGENFRAMEBUFFERSPROC          gen_framebuffers    = nullptr;
    PFNGLBINDFRAMEBUFFERPROC          bind_framebuffer    = nullptr;
    PFNGLFRAMEBUFFERTEXTURE2DPROC     fb_texture_2d       = nullptr;
    PFNGLCHECKFRAMEBUFFERSTATUSPROC   check_fb_status     = nullptr;
    PFNGLDELETEFRAMEBUFFERSPROC       delete_framebuffers = nullptr;

    bool shaders_ok() const {
        return create_shader && shader_source && compile_shader && get_shader_iv &&
               create_program && attach_shader && link_program && get_program_iv &&
               use_program && get_uniform_loc && uniform1i && uniform1f &&
               uniform3f && uniform_mat4fv && active_texture;
    }

    bool fbo_ok() const {
        return gen_framebuffers && bind_framebuffer && fb_texture_2d && check_fb_status;
    }

    void resolve() {
        create_shader  = reinterpret_cast<PFNGLCREATESHADERPROC>(resolve_gl_proc("glCreateShader"));
        shader_source  = reinterpret_cast<PFNGLSHADERSOURCEPROC>(resolve_gl_proc("glShaderSource"));
        compile_shader = reinterpret_cast<PFNGLCOMPILESHADERPROC>(resolve_gl_proc("glCompileShader"));
        get_shader_iv  = reinterpret_cast<PFNGLGETSHADERIVPROC>(resolve_gl_proc("glGetShaderiv"));
        get_shader_log = reinterpret_cast<PFNGLGETSHADERINFOLOGPROC>(resolve_gl_proc("glGetShaderInfoLog"));
        delete_shader  = reinterpret_cast<PFNGLDELETESHADERPROC>(resolve_gl_proc("glDeleteShader"));
        create_program = reinterpret_cast<PFNGLCREATEPROGRAMPROC>(resolve_gl_proc("glCreateProgram"));
        attach_shader  = reinterpret_cast<PFNGLATTACHSHADERPROC>(resolve_gl_proc("glAttachShader"));
        link_program   = reinterpret_cast<PFNGLLINKPROGRAMPROC>(resolve_gl_proc("glLinkProgram"));
        get_program_iv = reinterpret_cast<PFNGLGETPROGRAMIVPROC>(resolve_gl_proc("glGetProgramiv"));
        get_program_log = reinterpret_cast<PFNGLGETPROGRAMINFOLOGPROC>(resolve_gl_proc("glGetProgramInfoLog"));
        use_program    = reinterpret_cast<PFNGLUSEPROGRAMPROC>(resolve_gl_proc("glUseProgram"));
        get_uniform_loc = reinterpret_cast<PFNGLGETUNIFORMLOCATIONPROC>(resolve_gl_proc("glGetUniformLocation"));
        uniform1i      = reinterpret_cast<PFNGLUNIFORM1IPROC>(resolve_gl_proc("glUniform1i"));
        uniform1f      = reinterpret_cast<PFNGLUNIFORM1FPROC>(resolve_gl_proc("glUniform1f"));
        uniform3f      = reinterpret_cast<PFNGLUNIFORM3FPROC>(resolve_gl_proc("glUniform3f"));
        uniform_mat4fv = reinterpret_cast<PFNGLUNIFORMMATRIX4FVPROC>(resolve_gl_proc("glUniformMatrix4fv"));
        active_texture = reinterpret_cast<PFNGLACTIVETEXTUREPROC>(resolve_gl_proc("glActiveTexture"));
        if (!active_texture) {
            active_texture = reinterpret_cast<PFNGLACTIVETEXTUREPROC>(resolve_gl_proc("glActiveTextureARB"));
        }

        gen_framebuffers = reinterpret_cast<PFNGLGENFRAMEBUFFERSPROC>(resolve_gl_proc("glGenFramebuffers"));
        bind_framebuffer = reinterpret_cast<PFNGLBINDFRAMEBUFFERPROC>(resolve_gl_proc("glBindFramebuffer"));
        fb_texture_2d    = reinterpret_cast<PFNGLFRAMEBUFFERTEXTURE2DPROC>(resolve_gl_proc("glFramebufferTexture2D"));
        check_fb_status  = reinterpret_cast<PFNGLCHECKFRAMEBUFFERSTATUSPROC>(resolve_gl_proc("glCheckFramebufferStatus"));
        delete_framebuffers = reinterpret_cast<PFNGLDELETEFRAMEBUFFERSPROC>(resolve_gl_proc("glDeleteFramebuffers"));
        if (!fbo_ok()) {
            gen_framebuffers = reinterpret_cast<PFNGLGENFRAMEBUFFERSPROC>(resolve_gl_proc("glGenFramebuffersEXT"));
            bind_framebuffer = reinterpret_cast<PFNGLBINDFRAMEBUFFERPROC>(resolve_gl_proc("glBindFramebufferEXT"));
            fb_texture_2d    = reinterpret_cast<PFNGLFRAMEBUFFERTEXTURE2DPROC>(resolve_gl_proc("glFramebufferTexture2DEXT"));
            check_fb_status  = reinterpret_cast<PFNGLCHECKFRAMEBUFFERSTATUSPROC>(resolve_gl_proc("glCheckFramebufferStatusEXT"));
            delete_framebuffers = reinterpret_cast<PFNGLDELETEFRAMEBUFFERSPROC>(resolve_gl_proc("glDeleteFramebuffersEXT"));
        }
    }
};

constexpr int kShadowMapRes = 2048;

static GLuint compile_glsl_program(const ShaderFboProcs &gl,
                                   const char *vsrc, const char *fsrc,
                                   const char *label) {
    auto compile_stage = [&](GLenum type, const char *src) -> GLuint {
        GLuint s = gl.create_shader(type);
        gl.shader_source(s, 1, &src, nullptr);
        gl.compile_shader(s);
        GLint ok = 0;
        gl.get_shader_iv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char log[1024] = {};
            gl.get_shader_log(s, sizeof log, nullptr, log);
            std::fprintf(stderr, "vehicle_inset: %s shader compile failed:\n%s\n", label, log);
            gl.delete_shader(s);
            return 0;
        }
        return s;
    };
    GLuint vs = compile_stage(GL_VERTEX_SHADER, vsrc);
    GLuint fs = compile_stage(GL_FRAGMENT_SHADER, fsrc);
    if (!vs || !fs) {
        if (vs) gl.delete_shader(vs);
        if (fs) gl.delete_shader(fs);
        return 0;
    }
    GLuint prog = gl.create_program();
    gl.attach_shader(prog, vs);
    gl.attach_shader(prog, fs);
    gl.link_program(prog);
    gl.delete_shader(vs);
    gl.delete_shader(fs);
    GLint ok = 0;
    gl.get_program_iv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024] = {};
        gl.get_program_log(prog, sizeof log, nullptr, log);
        std::fprintf(stderr, "vehicle_inset: %s program link failed:\n%s\n", label, log);
        return 0;
    }
    return prog;
}

static void mul_mat4_d(const double a[16], const double b[16], double out[16]) {
    for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
            out[c * 4 + r] = a[0 * 4 + r] * b[c * 4 + 0]
                           + a[1 * 4 + r] * b[c * 4 + 1]
                           + a[2 * 4 + r] * b[c * 4 + 2]
                           + a[3 * 4 + r] * b[c * 4 + 3];
        }
    }
}

static void make_ortho_gl(double l, double r, double b, double t,
                          double n, double f, double out[16]) {
    std::memset(out, 0, sizeof(double) * 16);
    out[0]  =  2.0 / (r - l);
    out[5]  =  2.0 / (t - b);
    out[10] = -2.0 / (f - n);
    out[12] = -(r + l) / (r - l);
    out[13] = -(t + b) / (t - b);
    out[14] = -(f + n) / (f - n);
    out[15] =  1.0;
}

static void make_lookat_gl(const V3 &eye, const V3 &center, const V3 &up, double out[16]) {
    const V3 f = normalize(center - eye);
    const V3 s = normalize(cross(f, up));
    const V3 u = cross(s, f);
    out[0]  =  s.x; out[4]  =  s.y; out[8]  =  s.z; out[12] = -dot(s, eye);
    out[1]  =  u.x; out[5]  =  u.y; out[9]  =  u.z; out[13] = -dot(u, eye);
    out[2]  = -f.x; out[6]  = -f.y; out[10] = -f.z; out[14] =  dot(f, eye);
    out[3]  =  0.0; out[7]  =  0.0; out[11] =  0.0; out[15] =  1.0;
}

// --- GLSL 1.20 Shaders: Shadow Depth, Atmospheric Sky, & PBR Surface -----

static const char *kShadowVertSrc = R"GLSL(
#version 120
void main() {
    gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;
}
)GLSL";

static const char *kShadowFragSrc = R"GLSL(
#version 120
void main() {
    // Hardware depth buffer write only.
}
)GLSL";

static const char *kSkyVertSrc = R"GLSL(
#version 120
varying vec2 v_ndc;
void main() {
    v_ndc = gl_Vertex.xy;
    gl_Position = vec4(gl_Vertex.xy, 0.0, 1.0);
}
)GLSL";

static const char *kSkyFragSrc = R"GLSL(
#version 120
varying vec2 v_ndc;

uniform vec3  u_cam_fwd;
uniform vec3  u_cam_right;
uniform vec3  u_cam_up;
uniform float u_tan_half_fov;
uniform float u_aspect;
uniform vec3  u_up_hat;
uniform vec3  u_sun_dir;
uniform float u_sun_vis;
uniform float u_alt_m;

float hash31(vec3 p) {
    p = fract(p * vec3(443.8975, 397.2973, 491.1871));
    p += dot(p.zxy, p.yxz + 19.19);
    return fract(p.x * p.y * p.z);
}

void main() {
    vec3 rd = normalize(u_cam_fwd
                      + v_ndc.x * u_aspect * u_tan_half_fov * u_cam_right
                      + v_ndc.y * u_tan_half_fov * u_cam_up);

    // Atmospheric optical density drops exponentially with altitude (~9 km scale height)
    float atmo = clamp(exp(-max(0.0, u_alt_m) / 9200.0), 0.0, 1.0);
    float atmo_hi = clamp(exp(-max(0.0, u_alt_m) / 17000.0), 0.0, 1.0);
    float day_k = clamp((dot(u_up_hat, u_sun_dir) + 0.10) / 0.46, 0.0, 1.0) * u_sun_vis;

    float elev = dot(rd, u_up_hat);
    // True geometric Earth-limb depression angle at altitude (0 on pad, drops cleanly during ascent)
    float hor_dip = -sqrt(max(0.0, 2.0 * max(0.0, u_alt_m) / 6378137.0));
    float e_rel   = elev - hor_dip;

    // Rich NASA 16mm tracking-camera Florida sky: deep cobalt zenith -> soft cerulean horizon haze
    float hor_curve  = pow(1.0 - clamp(max(e_rel, 0.0), 0.0, 1.0), 3.1);
    vec3 sky_zenith  = vec3(0.030, 0.082, 0.220);
    vec3 sky_horizon = vec3(0.220, 0.370, 0.545);
    vec3 sky_above   = mix(sky_zenith, sky_horizon, hor_curve * (0.28 + 0.72 * atmo));

    // Completely smooth C1 blend across the horizon into atmospheric coastal/limb haze below
    vec3 coastal_haze = mix(vec3(0.045, 0.090, 0.165), vec3(0.140, 0.205, 0.255), atmo);
    float below_t = smoothstep(0.035, -0.14, e_rel);
    vec3 sky_day  = mix(sky_above, coastal_haze, below_t);

    // Subtle warm horizon haze band hugging the true horizon line in lower atmosphere
    float band = exp(-pow(e_rel / 0.055, 2.0)) * atmo;
    sky_day += vec3(0.095, 0.110, 0.120) * band;

    // Subtle solar Mie forward scattering aureole in lower atmosphere
    float sun_cos = max(0.0, dot(rd, u_sun_dir));
    sky_day += vec3(0.95, 0.88, 0.74) * (pow(sun_cos, 14.0) * 0.11 * atmo);

    vec3 space_bg = vec3(0.008, 0.009, 0.014);
    vec3 col = mix(space_bg, sky_day, atmo_hi * day_k);

    // Faint stars emerge cleanly only during orbital eclipse / dark sky
    float star_vis = (1.0 - smoothstep(0.05, 0.28, atmo_hi * day_k)) * (1.0 - smoothstep(0.25, 0.65, u_sun_vis));
    if (star_vis > 0.01) {
        vec3 cell = floor(rd * 210.0);
        float h = hash31(cell);
        if (h > 0.9965) {
            float b = pow((h - 0.9965) / 0.0035, 1.8) * 0.75 * star_vis;
            col += vec3(0.85, 0.90, 1.0) * b;
        }
    }

    gl_FragColor = vec4(col, 1.0);
}
)GLSL";

static const char *kSurfaceVertSrc = R"GLSL(
#version 120
uniform mat4 u_inv_view;

varying vec3 v_world_pos;
varying vec3 v_world_nrm;
varying vec2 v_uv;

void main() {
    vec4 eye_pos = gl_ModelViewMatrix * gl_Vertex;
    vec4 wpos    = u_inv_view * eye_pos;
    v_world_pos  = wpos.xyz;

    vec3 eye_nrm = gl_NormalMatrix * gl_Normal;
    v_world_nrm  = (u_inv_view * vec4(eye_nrm, 0.0)).xyz;
    v_uv         = gl_MultiTexCoord0.xy;

    gl_Position  = gl_ProjectionMatrix * eye_pos;
}
)GLSL";

static const char *kSurfaceFragSrc = R"GLSL(
#version 120
varying vec3 v_world_pos;
varying vec3 v_world_nrm;
varying vec2 v_uv;

uniform sampler2D u_diffuse_tex;
uniform sampler2D u_shadow_map;
uniform float     u_has_tex;
uniform float     u_has_shadow;
uniform float     u_is_pad_env;

uniform vec3  u_kd;
uniform vec3  u_ks;
uniform float u_shininess;

uniform vec3  u_cam_pos;
uniform vec3  u_sun_dir;
uniform float u_sun_vis;
uniform vec3  u_up_hat;
uniform float u_alt_m;

uniform mat4  u_light_vp;
uniform float u_shadow_texel_m;
uniform float u_shadow_inv_res;

uniform vec3  u_plume1_pos;
uniform vec3  u_plume1_col;
uniform float u_plume1_rad;

uniform vec3  u_plume2_pos;
uniform vec3  u_plume2_col;
uniform float u_plume2_rad;

const float kPi = 3.14159265;

float hash31(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.x + p.y) * p.z);
}

float vnoise3(vec3 p) {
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
    return mix(mix(nx00, nx10, f.y), mix(nx01, nx11, f.y), f.z);
}

// 9-tap rotated Poisson-disk PCF shadow lookup with slope-aware normal bias
float sample_shadow(vec3 wpos, vec3 N, vec3 L, float atmo_d) {
    if (u_has_shadow < 0.5 || u_sun_vis <= 0.001) return 1.0;

    float ndotl = max(dot(N, L), 0.0);
    // Normal-offset bias eliminates grazing acne on curved tanks without detaching thin trusses
    float n_bias = u_shadow_texel_m * (1.25 + 2.65 * (1.0 - ndotl));
    vec4 lclip = u_light_vp * vec4(wpos + N * n_bias, 1.0);
    vec3 lproj = (lclip.xyz / lclip.w) * 0.5 + 0.5;

    if (lproj.x <= 0.002 || lproj.x >= 0.998 ||
        lproj.y <= 0.002 || lproj.y >= 0.998 ||
        lproj.z >= 0.999 || lproj.z <= 0.001) {
        return 1.0;
    }

    float z_bias = 0.00075 + 0.0022 * (1.0 - ndotl);
    float cur_z  = lproj.z - z_bias;

    // Softer atmospheric penumbra near LC-34; razor-sharp umbra in orbital vacuum
    float radius = mix(0.80, 1.95, atmo_d) * u_shadow_inv_res;

    // Per-pixel interleaved gradient noise angle removes regular PCF grid banding
    float ang = 6.2831853 * fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    float ca  = cos(ang);
    float sa  = sin(ang);
    mat2  rot = mat2(ca, -sa, sa, ca);

    float lit = 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2( 0.326, -0.406) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2(-0.840, -0.074) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2(-0.696,  0.457) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2(-0.203,  0.621) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2( 0.962, -0.195) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2( 0.473, -0.480) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2( 0.519,  0.767) * radius).r) ? 1.0 : 0.0;
    lit += (cur_z <= texture2D(u_shadow_map, lproj.xy + rot * vec2(-0.322, -0.933) * radius).r) ? 1.0 : 0.0;

    return lit / 9.0;
}

// Cook-Torrance GGX direct light evaluation
vec3 eval_ggx_light(vec3 N, vec3 V, vec3 L, vec3 radiance,
                    vec3 albedo, float metallic, float roughness, vec3 F0) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0) return vec3(0.0);

    float NdotV = max(dot(N, V), 0.001);
    vec3  H     = normalize(V + L);
    float NdotH = max(dot(N, H), 0.0);
    float HdotV = max(dot(H, V), 0.0);

    float a  = roughness * roughness;
    float a2 = a * a;
    float denom_d = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    float D = a2 / max(kPi * denom_d * denom_d, 1e-5);

    float k = (roughness + 1.0);
    k = (k * k) * 0.125;
    float Gv = NdotV / (NdotV * (1.0 - k) + k);
    float Gl = NdotL / (NdotL * (1.0 - k) + k);
    float G  = Gv * Gl;

    vec3  F  = F0 + (1.0 - F0) * pow(1.0 - HdotV, 5.0);
    vec3  spec = (D * G * F) / max(4.0 * NdotV * NdotL, 1e-4);
    vec3  kD   = (vec3(1.0) - F) * (1.0 - metallic);

    return (kD * albedo / kPi + spec) * radiance * NdotL;
}

vec3 eval_plume_point(vec3 wpos, vec3 N, vec3 V, vec3 p_pos, vec3 p_col, float p_rad,
                      vec3 albedo, float metallic, float roughness, vec3 F0) {
    if (p_rad <= 0.01) return vec3(0.0);
    vec3  to_l = p_pos - wpos;
    float d2   = dot(to_l, to_l);
    float d    = sqrt(max(d2, 1e-4));
    vec3  L    = to_l / d;
    float att  = 1.0 / (1.0 + d2 / max(p_rad * p_rad * 0.42, 1.0));
    return eval_ggx_light(N, V, L, p_col * (2.6 * att), albedo, metallic, roughness, F0);
}

// ACES Filmic tone mapping curve (Narkowicz approximation)
vec3 aces_tonemap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec3 N = normalize(v_world_nrm);
    if (!gl_FrontFacing) N = -N;
    vec3 V = normalize(u_cam_pos - v_world_pos);
    vec3 L = normalize(u_sun_dir);

    // Base albedo in sRGB -> linear
    vec3 base_srgb = u_kd;
    if (u_has_tex > 0.5) {
        base_srgb *= texture2D(u_diffuse_tex, v_uv).rgb;
    } else if (u_is_pad_env > 0.5) {
        // Subtle weathered concrete & structural grain on untextured LC-34 pad/pedestal
        float g1 = vnoise3(v_world_pos * 0.35);
        float g2 = vnoise3(v_world_pos * 1.90 + vec3(11.3, 5.7, 2.1));
        float grain = 0.93 + 0.14 * (0.65 * g1 + 0.35 * g2);
        base_srgb *= grain;
    }
    vec3 albedo = pow(max(base_srgb, vec3(0.0)), vec3(2.2));

    // Derive physical roughness & metallic response directly from MTL Ks & Ns
    float ks_lum    = dot(u_ks, vec3(0.2126, 0.7152, 0.0722));
    float metallic  = clamp((ks_lum - 0.11) / 0.18, 0.0, 0.88);
    float roughness = clamp(mix(0.88, 0.22, clamp((u_shininess - 4.0) / 96.0, 0.0, 1.0)), 0.22, 0.90);
    vec3  F0        = mix(vec3(0.04), albedo, metallic);

    float atmo_d = clamp(exp(-max(0.0, u_alt_m) / 14000.0), 0.0, 1.0);
    float sun_el = dot(u_up_hat, L);
    float day_k  = clamp((sun_el + 0.12) / 0.45, 0.0, 1.0) * u_sun_vis;

    // 1. Directional Sun + 9-tap rotated PCF Shadow Map
    float shadow = sample_shadow(v_world_pos, N, L, atmo_d);
    // Warm Cape daylight shifting smoothly to crisp pure white orbital sunlight
    vec3  sun_tint = mix(vec3(1.00, 0.995, 1.00), vec3(1.00, 0.975, 0.930), atmo_d);
    vec3  sun_rad  = sun_tint * (mix(2.65, 2.35, atmo_d) * u_sun_vis);
    vec3  Lo       = eval_ggx_light(N, V, L, sun_rad, albedo, metallic, roughness, F0) * shadow;

    // 2. Altitude-aware Hemisphere Ambient + Orbital Earthshine Bounce
    //    Kept deliberately restrained so the non-sun side of the vehicle & tower
    //    clearly reads in authentic high-contrast sunlit/shadowed relief.
    float up_f = 0.5 * dot(N, u_up_hat) + 0.5;
    // Lower atmosphere: cool Florida sky zenith fill + restrained warm concrete bounce
    vec3 atmo_top = vec3(0.062, 0.132, 0.270) * (0.15 + 0.85 * day_k);
    vec3 atmo_bot = vec3(0.072, 0.066, 0.058) * (0.15 + 0.85 * day_k);
    // Orbital vacuum: near-black deep space zenith + restrained pale-blue Earthshine nadir glow
    vec3 orb_top  = vec3(0.004, 0.005, 0.009);
    vec3 orb_bot  = vec3(0.068, 0.118, 0.220) * (0.08 + 0.92 * day_k);

    vec3 hemi_top = mix(orb_top, atmo_top, atmo_d);
    vec3 hemi_bot = mix(orb_bot, atmo_bot, atmo_d);
    vec3 ambient_env = mix(hemi_bot, hemi_top, up_f);

    // Contact/crevice grounding in cast shadows so shadows sit crisply on pad & hull
    float amb_occ = mix(0.62, 1.0, shadow);
    vec3  kD_amb  = (vec3(1.0) - F0) * (1.0 - metallic);
    vec3  ambient = kD_amb * albedo * ambient_env * (0.85 * amb_occ);

    // Metallic / grazing Fresnel environment reflection (SM radiators, silver risers, steel bells)
    vec3  R     = reflect(-V, N);
    float r_up  = 0.5 * dot(R, u_up_hat) + 0.5;
    vec3  r_env = mix(hemi_bot, hemi_top, r_up);
    float NdotV = max(dot(N, V), 0.0);
    vec3  F_env = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - NdotV, 5.0);
    ambient += F_env * r_env * (0.45 + 0.55 * (1.0 - roughness)) * mix(0.55, 1.0, shadow);

    // 3. Per-pixel dynamic propulsion plume bounce lights (H-1/retro + ullage/J-2)
    Lo += eval_plume_point(v_world_pos, N, V, u_plume1_pos, u_plume1_col, u_plume1_rad,
                           albedo, metallic, roughness, F0);
    Lo += eval_plume_point(v_world_pos, N, V, u_plume2_pos, u_plume2_col, u_plume2_rad,
                           albedo, metallic, roughness, F0);

    vec3 color_lin = ambient + Lo;
    vec3 color_tm  = aces_tonemap(color_lin);
    vec3 color_out = pow(max(color_tm, vec3(0.0)), vec3(1.0 / 2.2));

    gl_FragColor = vec4(color_out, 1.0);
}
)GLSL";

// --- Full-color / monochrome material + texture loader -------------------
// Full-color mode enabled while developing physics-based propulsion plumes.
constexpr bool kFullColorInset = true;

struct MaterialRGB {
    float  ka[3]     = {0.7f, 0.7f, 0.7f};
    float  kd[3]     = {0.7f, 0.7f, 0.7f};
    float  ks[3]     = {0.05f, 0.05f, 0.05f};
    float  shininess = 32.0f;
    GLuint tex_id    = 0;
};

static GLuint load_model_texture(const std::string &path) {
    int w = 0, h = 0, chan = 0;
    stbi_set_flip_vertically_on_load(1);
    unsigned char *pixels = stbi_load(path.c_str(), &w, &h, &chan, 4);
    if (!pixels) {
        std::fprintf(stderr, "vehicle_inset: texture load failed: %s (%s)\n",
                     path.c_str(), stbi_failure_reason());
        return 0;
    }

    if (!kFullColorInset) {
        // Convert RGBA pixels in-place to monochrome Rec. 709 luminance.
        const size_t npix = static_cast<size_t>(w) * static_cast<size_t>(h);
        for (size_t i = 0; i < npix; ++i) {
            unsigned char *p = pixels + i * 4;
            float y = 0.2126f * p[0] + 0.7152f * p[1] + 0.0722f * p[2];
            unsigned char g = static_cast<unsigned char>(
                std::max(0.0f, std::min(255.0f, std::round(y))));
            p[0] = g;
            p[1] = g;
            p[2] = g;
        }
    }

    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP,   GL_TRUE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, pixels);
#ifdef GL_TEXTURE_MAX_ANISOTROPY_EXT
    GLfloat max_aniso = 1.0f;
    glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &max_aniso);
    if (max_aniso > 1.0f) {
        GLfloat use = max_aniso > 16.0f ? 16.0f : max_aniso;
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, use);
    }
#endif
    glBindTexture(GL_TEXTURE_2D, 0);
    stbi_image_free(pixels);
    return tex;
}

static bool load_mtl_file(const std::string &mtl_path,
                          const std::string &base_dir,
                          std::unordered_map<std::string, MaterialRGB> &mats) {
    std::FILE *fp = std::fopen(mtl_path.c_str(), "rb");
    if (!fp) {
        std::fprintf(stderr, "vehicle_inset: cannot open MTL %s\n", mtl_path.c_str());
        return false;
    }
    char line[1024];
    std::string cur;
    auto assign_rgb = [](float dst[3], float r, float g, float b) {
        if (kFullColorInset) {
            dst[0] = r; dst[1] = g; dst[2] = b;
        } else {
            float l = rgb_to_luma(r, g, b);
            dst[0] = l; dst[1] = l; dst[2] = l;
        }
    };
    while (std::fgets(line, sizeof line, fp)) {
        char *p = line;
        while (*p == ' ' || *p == '\t') ++p;
        if (*p == '#' || *p == '\0' || *p == '\n' || *p == '\r') continue;

        char key[64];
        int nread = 0;
        if (std::sscanf(p, "%63s%n", key, &nread) != 1) continue;
        p += nread;
        while (*p == ' ' || *p == '\t') ++p;

        // Strip trailing CR/LF/whitespace
        size_t len = std::strlen(p);
        while (len > 0 && (p[len - 1] == '\n' || p[len - 1] == '\r' ||
                           p[len - 1] == ' '  || p[len - 1] == '\t')) {
            p[--len] = '\0';
        }

        if (std::strcmp(key, "newmtl") == 0) {
            cur = p;
            mats[cur] = MaterialRGB{};
        } else if (!cur.empty()) {
            auto &m = mats[cur];
            float r = 0.0f, g = 0.0f, b = 0.0f;
            if (std::strcmp(key, "Ka") == 0 && std::sscanf(p, "%f %f %f", &r, &g, &b) == 3) {
                assign_rgb(m.ka, r, g, b);
            } else if (std::strcmp(key, "Kd") == 0 && std::sscanf(p, "%f %f %f", &r, &g, &b) == 3) {
                assign_rgb(m.kd, r, g, b);
            } else if (std::strcmp(key, "Ks") == 0 && std::sscanf(p, "%f %f %f", &r, &g, &b) == 3) {
                assign_rgb(m.ks, r, g, b);
            } else if (std::strcmp(key, "Ns") == 0) {
                float ns = 32.0f;
                if (std::sscanf(p, "%f", &ns) == 1) {
                    m.shininess = std::max(1.0f, std::min(128.0f, ns));
                }
            } else if (std::strcmp(key, "map_Kd") == 0 && len > 0) {
                std::filesystem::path tp = std::filesystem::path(base_dir) / p;
                m.tex_id = load_model_texture(tp.string());
            }
        }
    }
    std::fclose(fp);
    return true;
}

// --- Mesh batching & fast ASCII OBJ parser ------------------------------

struct Vertex {
    float px, py, pz;
    float nx, ny, nz;
    float u, v;
};

struct MeshBatch {
    std::string         material;
    GLuint              vbo          = 0;
    GLsizei             vertex_count = 0;
    std::vector<Vertex> cpu_verts;   // retained only if VBO upload unavailable
};

struct MeshAssembly {
    std::vector<MeshBatch> batches;
    size_t                 total_tris = 0;

    bool valid() const { return total_tris > 0; }
};

static inline void skip_ws(const char *&p, const char *end) {
    while (p < end && (*p == ' ' || *p == '\t')) ++p;
}

static inline float parse_float(const char *&p, const char *end) {
    skip_ws(p, end);
    char *next = nullptr;
    float val = std::strtof(p, &next);
    if (next == p) return 0.0f;
    p = next;
    return val;
}

static inline int parse_int(const char *&p, const char *end, bool &ok) {
    ok = false;
    if (p >= end) return 0;
    bool neg = false;
    if (*p == '-') { neg = true; ++p; }
    else if (*p == '+') { ++p; }
    if (p >= end || *p < '0' || *p > '9') return 0;
    int v = 0;
    while (p < end && *p >= '0' && *p <= '9') {
        v = v * 10 + (*p - '0');
        ++p;
    }
    ok = true;
    return neg ? -v : v;
}

static inline int resolve_obj_index(int idx, int count) {
    if (idx > 0) return idx - 1;
    if (idx < 0) return count + idx;
    return -1;
}

static bool load_obj_assembly(const std::string &obj_path,
                              const VboProcs &vbo,
                              MeshAssembly &out,
                              float scale = 1.0f,
                              bool center_xy_base_z = false,
                              double *out_height_m = nullptr) {
    std::FILE *fp = std::fopen(obj_path.c_str(), "rb");
    if (!fp) {
        std::fprintf(stderr, "vehicle_inset: cannot open OBJ %s\n", obj_path.c_str());
        return false;
    }
    std::fseek(fp, 0, SEEK_END);
    long fsize = std::ftell(fp);
    std::fseek(fp, 0, SEEK_SET);
    if (fsize <= 0) {
        std::fclose(fp);
        return false;
    }
    std::vector<char> buf(static_cast<size_t>(fsize) + 1);
    size_t got = std::fread(buf.data(), 1, static_cast<size_t>(fsize), fp);
    std::fclose(fp);
    buf[got] = '\0';

    std::vector<float> pos;
    std::vector<float> tex;
    std::vector<float> nrm;
    pos.reserve(static_cast<size_t>(fsize) / 24);
    tex.reserve(static_cast<size_t>(fsize) / 64);
    nrm.reserve(static_cast<size_t>(fsize) / 36);

    std::unordered_map<std::string, size_t> mat_to_batch;
    std::vector<std::vector<Vertex>> batch_verts;
    std::vector<std::string> batch_names;

    auto get_batch = [&](const std::string &name) -> size_t {
        auto it = mat_to_batch.find(name);
        if (it != mat_to_batch.end()) return it->second;
        size_t idx = batch_verts.size();
        mat_to_batch.emplace(name, idx);
        batch_verts.emplace_back();
        batch_names.push_back(name);
        return idx;
    };

    size_t cur_batch = get_batch("");

    const char *p   = buf.data();
    const char *end = buf.data() + got;

    struct FaceCorner { int vi, ti, ni; };
    FaceCorner corners[16];

    while (p < end) {
        skip_ws(p, end);
        const char *line_end = p;
        while (line_end < end && *line_end != '\n' && *line_end != '\r') ++line_end;

        if (p < line_end) {
            if (p[0] == 'v' && (p + 1 < line_end)) {
                if (p[1] == ' ' || p[1] == '\t') {
                    const char *q = p + 2;
                    float x = parse_float(q, line_end);
                    float y = parse_float(q, line_end);
                    float z = parse_float(q, line_end);
                    pos.push_back(x); pos.push_back(y); pos.push_back(z);
                } else if (p[1] == 'n' && p + 2 < line_end && (p[2] == ' ' || p[2] == '\t')) {
                    const char *q = p + 3;
                    float x = parse_float(q, line_end);
                    float y = parse_float(q, line_end);
                    float z = parse_float(q, line_end);
                    nrm.push_back(x); nrm.push_back(y); nrm.push_back(z);
                } else if (p[1] == 't' && p + 2 < line_end && (p[2] == ' ' || p[2] == '\t')) {
                    const char *q = p + 3;
                    float u = parse_float(q, line_end);
                    float v = parse_float(q, line_end);
                    tex.push_back(u); tex.push_back(v);
                }
            } else if (p[0] == 'f' && p + 1 < line_end && (p[1] == ' ' || p[1] == '\t')) {
                const char *q = p + 2;
                int nc = 0;
                const int n_pos = static_cast<int>(pos.size() / 3);
                const int n_tex = static_cast<int>(tex.size() / 2);
                const int n_nrm = static_cast<int>(nrm.size() / 3);

                while (q < line_end && nc < 16) {
                    skip_ws(q, line_end);
                    if (q >= line_end) break;
                    bool ok = false;
                    int vi = parse_int(q, line_end, ok);
                    if (!ok) {
                        while (q < line_end && *q != ' ' && *q != '\t') ++q;
                        continue;
                    }
                    int ti = 0, ni = 0;
                    if (q < line_end && *q == '/') {
                        ++q;
                        if (q < line_end && *q != '/' && *q != ' ' && *q != '\t') {
                            ti = parse_int(q, line_end, ok);
                        }
                        if (q < line_end && *q == '/') {
                            ++q;
                            if (q < line_end && *q != ' ' && *q != '\t') {
                                ni = parse_int(q, line_end, ok);
                            }
                        }
                    }
                    corners[nc++] = {
                        resolve_obj_index(vi, n_pos),
                        resolve_obj_index(ti, n_tex),
                        resolve_obj_index(ni, n_nrm)
                    };
                }

                if (nc >= 3) {
                    auto &dst = batch_verts[cur_batch];
                    for (int k = 1; k + 1 < nc; ++k) {
                        const FaceCorner tri[3] = {corners[0], corners[k], corners[k + 1]};
                        if (tri[0].vi < 0 || tri[1].vi < 0 || tri[2].vi < 0 ||
                            tri[0].vi >= n_pos || tri[1].vi >= n_pos || tri[2].vi >= n_pos) {
                            continue;
                        }
                        // Fallback flat face normal if any corner lacks vn
                        float fnx = 0.0f, fny = 0.0f, fnz = 1.0f;
                        if (tri[0].ni < 0 || tri[1].ni < 0 || tri[2].ni < 0) {
                            const float *p0 = &pos[tri[0].vi * 3];
                            const float *p1 = &pos[tri[1].vi * 3];
                            const float *p2 = &pos[tri[2].vi * 3];
                            float ex = p1[0] - p0[0], ey = p1[1] - p0[1], ez = p1[2] - p0[2];
                            float fx = p2[0] - p0[0], fy = p2[1] - p0[1], fz = p2[2] - p0[2];
                            fnx = ey * fz - ez * fy;
                            fny = ez * fx - ex * fz;
                            fnz = ex * fy - ey * fx;
                            float fl = std::sqrt(fnx * fnx + fny * fny + fnz * fnz);
                            if (fl > 1e-12f) { fnx /= fl; fny /= fl; fnz /= fl; }
                        }

                        for (int c = 0; c < 3; ++c) {
                            Vertex vx{};
                            const float *vp = &pos[tri[c].vi * 3];
                            vx.px = vp[0]; vx.py = vp[1]; vx.pz = vp[2];
                            if (tri[c].ni >= 0 && tri[c].ni < n_nrm) {
                                const float *vn = &nrm[tri[c].ni * 3];
                                vx.nx = vn[0]; vx.ny = vn[1]; vx.nz = vn[2];
                            } else {
                                vx.nx = fnx; vx.ny = fny; vx.nz = fnz;
                            }
                            if (tri[c].ti >= 0 && tri[c].ti < n_tex) {
                                const float *vt = &tex[tri[c].ti * 2];
                                vx.u = vt[0]; vx.v = vt[1];
                            } else {
                                vx.u = 0.0f; vx.v = 0.0f;
                            }
                            dst.push_back(vx);
                        }
                    }
                }
            } else if ((line_end - p) > 7 && std::memcmp(p, "usemtl", 6) == 0 &&
                       (p[6] == ' ' || p[6] == '\t')) {
                const char *q = p + 7;
                skip_ws(q, line_end);
                const char *e = line_end;
                while (e > q && (e[-1] == ' ' || e[-1] == '\t')) --e;
                cur_batch = get_batch(std::string(q, static_cast<size_t>(e - q)));
            }
        }

        p = line_end;
        while (p < end && (*p == '\n' || *p == '\r')) ++p;
    }

    out.batches.clear();
    out.total_tris = 0;

    float shift_x = 0.0f, shift_y = 0.0f, shift_z = 0.0f;
    if ((center_xy_base_z || out_height_m != nullptr) && pos.size() >= 3) {
        float min_x = pos[0], max_x = pos[0];
        float min_y = pos[1], max_y = pos[1];
        float min_z = pos[2], max_z = pos[2];
        for (size_t i = 0; i + 2 < pos.size(); i += 3) {
            min_x = std::min(min_x, pos[i]);     max_x = std::max(max_x, pos[i]);
            min_y = std::min(min_y, pos[i + 1]); max_y = std::max(max_y, pos[i + 1]);
            min_z = std::min(min_z, pos[i + 2]); max_z = std::max(max_z, pos[i + 2]);
        }
        if (center_xy_base_z) {
            shift_x = -kPedestalCenterX_raw;
            shift_y = -kPedestalCenterY_raw;
            shift_z = -min_z;
        }
        if (out_height_m != nullptr) {
            *out_height_m = static_cast<double>(max_z - min_z) * static_cast<double>(scale);
        }
    }

    const bool apply_xform = center_xy_base_z || (scale != 1.0f);
    for (size_t i = 0; i < batch_verts.size(); ++i) {
        if (batch_verts[i].empty()) continue;
        if (apply_xform) {
            for (auto &vx : batch_verts[i]) {
                vx.px = (vx.px + shift_x) * scale;
                vx.py = (vx.py + shift_y) * scale;
                vx.pz = (vx.pz + shift_z) * scale;
            }
        }
        MeshBatch b;
        b.material     = batch_names[i];
        b.vertex_count = static_cast<GLsizei>(batch_verts[i].size());
        out.total_tris += batch_verts[i].size() / 3;

        if (vbo.available()) {
            vbo.gen_buffers(1, &b.vbo);
            vbo.bind_buffer(GL_ARRAY_BUFFER, b.vbo);
            vbo.buffer_data(GL_ARRAY_BUFFER,
                            static_cast<GLsizeiptr>(batch_verts[i].size() * sizeof(Vertex)),
                            batch_verts[i].data(),
                            GL_STATIC_DRAW);
            vbo.bind_buffer(GL_ARRAY_BUFFER, 0);
        } else {
            b.cpu_verts = std::move(batch_verts[i]);
        }
        out.batches.push_back(std::move(b));
    }

    return out.valid();
}

} // namespace

// =========================================================================
// VehicleInset::Impl
// =========================================================================

struct VehicleInset::Impl {
    bool                                         ready = false;
    VboProcs                                     vbo;
    ShaderFboProcs                               gl;
    GLuint                                       shadow_prog   = 0;
    GLuint                                       sky_prog      = 0;
    GLuint                                       surface_prog  = 0;
    GLuint                                       shadow_fbo    = 0;
    GLuint                                       shadow_tex    = 0;
    bool                                         shadow_ready  = false;

    // Sky shader uniform locations
    GLint loc_sky_fwd        = -1;
    GLint loc_sky_right      = -1;
    GLint loc_sky_up         = -1;
    GLint loc_sky_tan_fov    = -1;
    GLint loc_sky_aspect     = -1;
    GLint loc_sky_up_hat     = -1;
    GLint loc_sky_sun_dir    = -1;
    GLint loc_sky_sun_vis    = -1;
    GLint loc_sky_alt_m      = -1;

    // Surface PBR + shadow shader uniform locations
    GLint loc_inv_view       = -1;
    GLint loc_diffuse_tex    = -1;
    GLint loc_shadow_map     = -1;
    GLint loc_has_tex        = -1;
    GLint loc_has_shadow     = -1;
    GLint loc_is_pad_env     = -1;
    GLint loc_kd             = -1;
    GLint loc_ks             = -1;
    GLint loc_shininess      = -1;
    GLint loc_cam_pos        = -1;
    GLint loc_sun_dir        = -1;
    GLint loc_sun_vis        = -1;
    GLint loc_up_hat         = -1;
    GLint loc_alt_m          = -1;
    GLint loc_light_vp       = -1;
    GLint loc_shadow_texel_m = -1;
    GLint loc_shadow_inv_res = -1;
    GLint loc_plume1_pos     = -1;
    GLint loc_plume1_col     = -1;
    GLint loc_plume1_rad     = -1;
    GLint loc_plume2_pos     = -1;
    GLint loc_plume2_col     = -1;
    GLint loc_plume2_rad     = -1;

    std::unordered_map<std::string, MaterialRGB> materials;
    std::unordered_map<std::string, MaterialRGB> pedestal_materials;
    std::unordered_map<std::string, MaterialRGB> lc34_materials;
    MeshAssembly                                 sib;
    MeshAssembly                                 upper;
    MeshAssembly                                 bpc_les;
    MeshAssembly                                 ullage[3];
    MeshAssembly                                 pedestal;
    MeshAssembly                                 lc34_tower;
    MeshAssembly                                 lc34_ecs;
    MeshAssembly                                 lc34_pad;
    MeshAssembly                                 lc34_arms[kNumLc34Arms];
    double                                       pedestal_height_m = 0.0;
    SibPlume                                     sib_plume;

    ~Impl() {
        // Note: GL context may already be torn down at process exit; skip unsafe
        // GL calls during static destruction.
    }

    void init_shaders_and_shadows() {
        gl.resolve();
        if (!gl.shaders_ok()) {
            std::fprintf(stderr, "vehicle_inset: GLSL 1.20 unavailable — using fixed-function fallback\n");
            return;
        }

        sky_prog     = compile_glsl_program(gl, kSkyVertSrc,     kSkyFragSrc,     "sky");
        surface_prog = compile_glsl_program(gl, kSurfaceVertSrc, kSurfaceFragSrc, "pbr_surface");
        shadow_prog  = compile_glsl_program(gl, kShadowVertSrc,  kShadowFragSrc,  "shadow_depth");

        if (sky_prog) {
            loc_sky_fwd     = gl.get_uniform_loc(sky_prog, "u_cam_fwd");
            loc_sky_right   = gl.get_uniform_loc(sky_prog, "u_cam_right");
            loc_sky_up      = gl.get_uniform_loc(sky_prog, "u_cam_up");
            loc_sky_tan_fov = gl.get_uniform_loc(sky_prog, "u_tan_half_fov");
            loc_sky_aspect  = gl.get_uniform_loc(sky_prog, "u_aspect");
            loc_sky_up_hat  = gl.get_uniform_loc(sky_prog, "u_up_hat");
            loc_sky_sun_dir = gl.get_uniform_loc(sky_prog, "u_sun_dir");
            loc_sky_sun_vis = gl.get_uniform_loc(sky_prog, "u_sun_vis");
            loc_sky_alt_m   = gl.get_uniform_loc(sky_prog, "u_alt_m");
        }

        if (surface_prog) {
            loc_inv_view       = gl.get_uniform_loc(surface_prog, "u_inv_view");
            loc_diffuse_tex    = gl.get_uniform_loc(surface_prog, "u_diffuse_tex");
            loc_shadow_map     = gl.get_uniform_loc(surface_prog, "u_shadow_map");
            loc_has_tex        = gl.get_uniform_loc(surface_prog, "u_has_tex");
            loc_has_shadow     = gl.get_uniform_loc(surface_prog, "u_has_shadow");
            loc_is_pad_env     = gl.get_uniform_loc(surface_prog, "u_is_pad_env");
            loc_kd             = gl.get_uniform_loc(surface_prog, "u_kd");
            loc_ks             = gl.get_uniform_loc(surface_prog, "u_ks");
            loc_shininess      = gl.get_uniform_loc(surface_prog, "u_shininess");
            loc_cam_pos        = gl.get_uniform_loc(surface_prog, "u_cam_pos");
            loc_sun_dir        = gl.get_uniform_loc(surface_prog, "u_sun_dir");
            loc_sun_vis        = gl.get_uniform_loc(surface_prog, "u_sun_vis");
            loc_up_hat         = gl.get_uniform_loc(surface_prog, "u_up_hat");
            loc_alt_m          = gl.get_uniform_loc(surface_prog, "u_alt_m");
            loc_light_vp       = gl.get_uniform_loc(surface_prog, "u_light_vp");
            loc_shadow_texel_m = gl.get_uniform_loc(surface_prog, "u_shadow_texel_m");
            loc_shadow_inv_res = gl.get_uniform_loc(surface_prog, "u_shadow_inv_res");
            loc_plume1_pos     = gl.get_uniform_loc(surface_prog, "u_plume1_pos");
            loc_plume1_col     = gl.get_uniform_loc(surface_prog, "u_plume1_col");
            loc_plume1_rad     = gl.get_uniform_loc(surface_prog, "u_plume1_rad");
            loc_plume2_pos     = gl.get_uniform_loc(surface_prog, "u_plume2_pos");
            loc_plume2_col     = gl.get_uniform_loc(surface_prog, "u_plume2_col");
            loc_plume2_rad     = gl.get_uniform_loc(surface_prog, "u_plume2_rad");
        }

        if (shadow_prog && surface_prog && gl.fbo_ok()) {
            glGenTextures(1, &shadow_tex);
            glBindTexture(GL_TEXTURE_2D, shadow_tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24,
                         kShadowMapRes, kShadowMapRes, 0,
                         GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
            const GLfloat border_one[4] = {1.0f, 1.0f, 1.0f, 1.0f};
            glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, border_one);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
            glBindTexture(GL_TEXTURE_2D, 0);

            gl.gen_framebuffers(1, &shadow_fbo);
            gl.bind_framebuffer(GL_FRAMEBUFFER, shadow_fbo);
            gl.fb_texture_2d(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                             GL_TEXTURE_2D, shadow_tex, 0);
            glDrawBuffer(GL_NONE);
            glReadBuffer(GL_NONE);
            GLenum status = gl.check_fb_status(GL_FRAMEBUFFER);
            gl.bind_framebuffer(GL_FRAMEBUFFER, 0);

            if (status == GL_FRAMEBUFFER_COMPLETE) {
                shadow_ready = true;
            } else {
                std::fprintf(stderr, "vehicle_inset: shadow FBO incomplete (0x%x) — shadows disabled\n",
                             static_cast<unsigned>(status));
            }
        }

        std::fprintf(stderr, "vehicle_inset: shaders ready (pbr=%d, sky=%d, shadow=%d %dx%d)\n",
                     surface_prog != 0 ? 1 : 0,
                     sky_prog != 0 ? 1 : 0,
                     shadow_ready ? 1 : 0,
                     kShadowMapRes, kShadowMapRes);
    }

    // Fast depth-only draw for the directional shadow map pass
    void draw_assembly_shadow(const MeshAssembly &asm_mesh) const {
        if (!asm_mesh.valid()) return;
        const bool use_vbo = vbo.available();
        for (const auto &b : asm_mesh.batches) {
            if (b.vertex_count <= 0) continue;
            if (use_vbo && b.vbo != 0) {
                vbo.bind_buffer(GL_ARRAY_BUFFER, b.vbo);
                glVertexPointer(3, GL_FLOAT, sizeof(Vertex),
                                reinterpret_cast<const void *>(offsetof(Vertex, px)));
                glDrawArrays(GL_TRIANGLES, 0, b.vertex_count);
            } else if (!b.cpu_verts.empty()) {
                const char *base = reinterpret_cast<const char *>(b.cpu_verts.data());
                glVertexPointer(3, GL_FLOAT, sizeof(Vertex), base + offsetof(Vertex, px));
                glDrawArrays(GL_TRIANGLES, 0, b.vertex_count);
            }
        }
        if (use_vbo) vbo.bind_buffer(GL_ARRAY_BUFFER, 0);
    }

    // Shaded draw (uses active GLSL PBR shader when use_shader=true, else fixed-function)
    void draw_assembly(const MeshAssembly &asm_mesh,
                       const std::unordered_map<std::string, MaterialRGB> &mats,
                       bool use_shader = false,
                       bool is_pad_env = false) const {
        if (!asm_mesh.valid()) return;
        const bool use_vbo = vbo.available();

        if (use_shader) {
            gl.uniform1f(loc_is_pad_env, is_pad_env ? 1.0f : 0.0f);
        }

        for (const auto &b : asm_mesh.batches) {
            if (b.vertex_count <= 0) continue;

            MaterialRGB mat{};
            auto it = mats.find(b.material);
            if (it != mats.end()) mat = it->second;

            if (use_shader) {
                gl.uniform3f(loc_kd, mat.kd[0], mat.kd[1], mat.kd[2]);
                gl.uniform3f(loc_ks, mat.ks[0], mat.ks[1], mat.ks[2]);
                gl.uniform1f(loc_shininess, mat.shininess);
                gl.uniform1f(loc_has_tex, mat.tex_id != 0 ? 1.0f : 0.0f);
            } else {
                const GLfloat amb[4]  = {mat.ka[0], mat.ka[1], mat.ka[2], 1.0f};
                const GLfloat diff[4] = {mat.kd[0], mat.kd[1], mat.kd[2], 1.0f};
                const GLfloat spec[4] = {mat.ks[0], mat.ks[1], mat.ks[2], 1.0f};
                glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT,   amb);
                glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE,   diff);
                glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR,  spec);
                glMaterialf (GL_FRONT_AND_BACK, GL_SHININESS, mat.shininess);
            }

            if (mat.tex_id != 0) {
                if (!use_shader) glEnable(GL_TEXTURE_2D);
                glBindTexture(GL_TEXTURE_2D, mat.tex_id);
                glEnableClientState(GL_TEXTURE_COORD_ARRAY);
            } else {
                if (!use_shader) glDisable(GL_TEXTURE_2D);
                glDisableClientState(GL_TEXTURE_COORD_ARRAY);
            }

            if (use_vbo && b.vbo != 0) {
                vbo.bind_buffer(GL_ARRAY_BUFFER, b.vbo);
                glVertexPointer(3, GL_FLOAT, sizeof(Vertex),
                                reinterpret_cast<const void *>(offsetof(Vertex, px)));
                glNormalPointer(GL_FLOAT, sizeof(Vertex),
                                reinterpret_cast<const void *>(offsetof(Vertex, nx)));
                if (mat.tex_id != 0) {
                    glTexCoordPointer(2, GL_FLOAT, sizeof(Vertex),
                                      reinterpret_cast<const void *>(offsetof(Vertex, u)));
                }
                glDrawArrays(GL_TRIANGLES, 0, b.vertex_count);
            } else if (!b.cpu_verts.empty()) {
                const char *base = reinterpret_cast<const char *>(b.cpu_verts.data());
                glVertexPointer(3, GL_FLOAT, sizeof(Vertex), base + offsetof(Vertex, px));
                glNormalPointer(GL_FLOAT, sizeof(Vertex), base + offsetof(Vertex, nx));
                if (mat.tex_id != 0) {
                    glTexCoordPointer(2, GL_FLOAT, sizeof(Vertex), base + offsetof(Vertex, u));
                }
                glDrawArrays(GL_TRIANGLES, 0, b.vertex_count);
            }
        }

        if (use_vbo) {
            vbo.bind_buffer(GL_ARRAY_BUFFER, 0);
        }
        if (!use_shader) glDisable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, 0);
    }
};

VehicleInset::VehicleInset() : m_impl(std::make_unique<Impl>()) {}
VehicleInset::~VehicleInset() = default;

bool VehicleInset::loaded() const {
    return m_impl && m_impl->ready;
}

bool VehicleInset::init(const std::string &model_dir,
                        const std::string &pedestal_dir) {
    if (model_dir.empty()) return false;
    std::filesystem::path dir(model_dir);
    if (!std::filesystem::exists(dir)) {
        std::fprintf(stderr, "vehicle_inset: model dir not found: %s\n", model_dir.c_str());
        return false;
    }

    m_impl->vbo.resolve();

    // Load MTL + monochrome textures (non-fatal if missing; falls back to gray)
    std::filesystem::path mtl_path = dir / "saturn_ib_sa205.mtl";
    load_mtl_file(mtl_path.string(), dir.string(), m_impl->materials);

    bool ok_upper = load_obj_assembly((dir / "asm_upper.obj").string(),
                                      m_impl->vbo, m_impl->upper);
    bool ok_sib   = load_obj_assembly((dir / "asm_sib.obj").string(),
                                      m_impl->vbo, m_impl->sib);
    bool ok_les   = load_obj_assembly((dir / "asm_bpc_les.obj").string(),
                                      m_impl->vbo, m_impl->bpc_les);
    size_t ull_tris = 0;
    for (int i = 0; i < 3; ++i) {
        std::string fn = "asm_ullage_" + std::to_string(i + 1) + ".obj";
        if (std::filesystem::exists(dir / fn)) {
            if (load_obj_assembly((dir / fn).string(), m_impl->vbo, m_impl->ullage[i])) {
                ull_tris += m_impl->ullage[i].total_tris;
            }
        }
    }

    // Optional static LC-34 launch pedestal (scaled cm -> m, origin at base center).
    std::filesystem::path ped_dir;
    if (!pedestal_dir.empty()) {
        ped_dir = pedestal_dir;
    } else if (std::filesystem::exists(dir.parent_path() / "lc_34" / "LC-34-pedestal.obj")) {
        ped_dir = dir.parent_path() / "lc_34";
    } else if (std::filesystem::exists("lc_34/LC-34-pedestal.obj")) {
        ped_dir = "lc_34";
    }
#ifdef DSKYMATIC_LC34_MODEL_DIR
    else if (std::filesystem::exists(std::filesystem::path(DSKYMATIC_LC34_MODEL_DIR) / "LC-34-pedestal.obj")) {
        ped_dir = DSKYMATIC_LC34_MODEL_DIR;
    }
#endif
    bool ok_ped = false;
    size_t lc34_env_tris = 0;
    if (!ped_dir.empty() && std::filesystem::exists(ped_dir / "LC-34-pedestal.obj")) {
        load_mtl_file((ped_dir / "LC-34-pedestal.mtl").string(),
                      ped_dir.string(), m_impl->pedestal_materials);
        ok_ped = load_obj_assembly((ped_dir / "LC-34-pedestal.obj").string(),
                                   m_impl->vbo, m_impl->pedestal,
                                   kPedestalScale, /*center_xy_base_z=*/true,
                                   &m_impl->pedestal_height_m);

        // Optional LC-34 launch umbilical tower, animated swing arms, ECS shelter,
        // and 430-ft circular concrete pad apron (exported in meters in M_ped frame).
        if (std::filesystem::exists(ped_dir / "LC-34.mtl")) {
            load_mtl_file((ped_dir / "LC-34.mtl").string(),
                          ped_dir.string(), m_impl->lc34_materials);
        }
        auto load_lc34_part = [&](const char *fname, MeshAssembly &dst) {
            std::filesystem::path fp = ped_dir / fname;
            if (std::filesystem::exists(fp)) {
                if (load_obj_assembly(fp.string(), m_impl->vbo, dst)) {
                    lc34_env_tris += dst.total_tris;
                }
            }
        };
        load_lc34_part("LC-34-tower.obj", m_impl->lc34_tower);
        load_lc34_part("LC-34-ecs.obj",   m_impl->lc34_ecs);
        load_lc34_part("LC-34-pad.obj",   m_impl->lc34_pad);
        for (size_t i = 0; i < kNumLc34Arms; ++i) {
            load_lc34_part(kLc34ArmSpecs[i].filename, m_impl->lc34_arms[i]);
        }
    }

    m_impl->init_shaders_and_shadows();
    m_impl->sib_plume.init();

    m_impl->ready = ok_upper;
    std::fprintf(stderr,
        "vehicle_inset: loaded from %s (vbo=%d, mats=%zu, tris: sib=%zu upper=%zu ullage=%zu les=%zu ped=%zu lc34_env=%zu h=%.2fm)\n",
        model_dir.c_str(),
        m_impl->vbo.available() ? 1 : 0,
        m_impl->materials.size(),
        m_impl->sib.total_tris,
        m_impl->upper.total_tris,
        ull_tris,
        m_impl->bpc_les.total_tris,
        m_impl->pedestal.total_tris,
        lc34_env_tris,
        m_impl->pedestal_height_m);

    if (!ok_sib) std::fprintf(stderr, "vehicle_inset: warning: asm_sib.obj failed to load\n");
    if (!ok_les) std::fprintf(stderr, "vehicle_inset: warning: asm_bpc_les.obj failed to load\n");
    if (!ok_ped) std::fprintf(stderr, "vehicle_inset: warning: LC-34-pedestal.obj not loaded\n");
    return m_impl->ready;
}

void VehicleInset::render(int vp_x, int vp_y, int vp_w, int vp_h,
                          const VehicleInsetState &st,
                          bool draw_border) const {
    if (!m_impl || !m_impl->ready || vp_w <= 2 || vp_h <= 2) return;

    // Save complete GL state so the enclosing MapView and panel renderer are untouched.
    GLint saved_vp[4];
    glGetIntegerv(GL_VIEWPORT, saved_vp);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
    glMatrixMode(GL_PROJECTION); glPushMatrix();
    glMatrixMode(GL_MODELVIEW);  glPushMatrix();

    // Restrict rendering + depth clear to the inset pixel rectangle.
    glViewport(vp_x, vp_y, vp_w, vp_h);
    glEnable(GL_SCISSOR_TEST);
    glScissor(vp_x, vp_y, vp_w, vp_h);
    glClear(GL_DEPTH_BUFFER_BIT);

    // 1. Construct instantaneous LVLH frame and sun vector first so the
    //    sky backdrop reflects atmospheric density & daytime elevation.
    V3 r_eci{st.pos_eci_m[0], st.pos_eci_m[1], st.pos_eci_m[2]};
    V3 v_eci{st.vel_eci_mps[0], st.vel_eci_mps[1], st.vel_eci_mps[2]};

    if (length(r_eci) < 1e5) {
        // Safe fallback if called before first plant step
        r_eci = {kEarthR_m, 0.0, 0.0};
        v_eci = {0.0, 400.0, 0.0};
    }

    V3 up_hat = normalize(r_eci);              // Local Vertical (+radial)
    V3 h_vec  = cross(r_eci, v_eci);           // Orbital angular momentum (cross-track)
    if (length(h_vec) < 1e-3) {
        // Fallback perpendicular to up_hat using Earth north axis
        V3 z_axis{0.0, 0.0, 1.0};
        V3 east = cross(z_axis, up_hat);
        if (length(east) < 1e-3) east = {0.0, 1.0, 0.0};
        h_vec = cross(up_hat, east);
    }
    V3 h_hat = normalize(h_vec);

    V3 sun_eci = sun_true_eci_unit(st.year, st.month, st.day,
                                   st.hour, st.minute, st.second);

    // Check Earth shadow occlusion (eclipse) in ECI.
    float sun_vis = 1.0f;
    double sun_proj = dot(r_eci, sun_eci);
    if (sun_proj < 0.0) {
        V3 perp_v = r_eci - sun_eci * sun_proj;
        double perp = length(perp_v);
        constexpr double kPenumbra_m = 30000.0;
        if (perp <= kEarthR_m - kPenumbra_m) {
            sun_vis = 0.0f;
        } else if (perp < kEarthR_m + kPenumbra_m) {
            sun_vis = static_cast<float>(
                (perp - (kEarthR_m - kPenumbra_m)) / (2.0 * kPenumbra_m));
        }
    }

    // Co-altitude camera on the -h_hat side (starboard / broadside to flight
    // plane) looking toward the S-IVB center at (0,0,0), with screen-up =
    // Local Vertical (+r_ECI) and screen-right = Local Horizontal downrange.
    // After LES jettison, smoothly ease 40% closer over kPostLesZoomDur_sec.
    double cam_dist_m = kCamDistFullStack_m;
    const double met_sec = st.sim_elapsed_sec - st.liftoff_offset_sec;
    if (st.liftoff && met_sec > kLesJettisonMet_sec) {
        double u = (met_sec - kLesJettisonMet_sec) / kPostLesZoomDur_sec;
        if (u > 1.0) u = 1.0;
        const double ease = u * u * (3.0 - 2.0 * u);  // C1 smoothstep
        cam_dist_m = kCamDistFullStack_m
                   + ease * (kCamDistPostLes_m - kCamDistFullStack_m);
    }
    const V3 cam_pos   = h_hat * (-cam_dist_m);
    const V3 cam_fwd   = normalize(cam_pos * (-1.0));
    const V3 cam_right = normalize(cross(cam_fwd, up_hat));
    const V3 cam_up    = cross(cam_right, cam_fwd);
    const double aspect = static_cast<double>(vp_w) / static_cast<double>(std::max(1, vp_h));

    // Precompute active upper-stage, S-IB, LES, and LC-34 transforms so the
    // shadow map pass, PBR shaded pass, and volumetric raymarcher share exact
    // frame transforms.
    const Mat3 R_upper = body_to_eci_from_q(st.q_eci);
    const V3   sivb_center_shift = R_upper.mul({-kSivbCenterObjX, 0.0, 0.0});
    double M_upper[16];
    make_gl_matrix(R_upper, sivb_center_shift, M_upper);

    bool sib_visible = false;
    Mat3 R_sib_active = R_upper;
    V3   t_sib_active = sivb_center_shift;
    double M_sib_active[16];
    std::memcpy(M_sib_active, M_upper, sizeof M_upper);

    if (m_impl->sib.valid()) {
        if (!st.stage_sep) {
            sib_visible = true;
        } else {
            V3 sib_r_eci{st.sib_pos_eci_m[0], st.sib_pos_eci_m[1], st.sib_pos_eci_m[2]};
            V3 dXe_eci = sib_r_eci - r_eci;
            if (length(sib_r_eci) > 1e5 && length(dXe_eci) < 600.0) {
                sib_visible  = true;
                R_sib_active = body_to_eci_from_q(st.sib_q_eci);
                V3 p_sivb_ref = R_upper.mul({kSivbRefObjX - kSivbCenterObjX, 0.0, 0.0});
                V3 p_sib_cg   = p_sivb_ref + dXe_eci;
                t_sib_active  = p_sib_cg - R_sib_active.mul({kSibCgObjX, 0.0, 0.0});
                make_gl_matrix(R_sib_active, t_sib_active, M_sib_active);
            }
        }
    }

    // Precompute BPC + LES visibility and jettison rigid-body transform
    bool   les_visible = false;
    bool   les_firing  = false;
    double les_dt      = -1.0;
    Mat3   R_les       = R_upper;
    V3     t_les       = sivb_center_shift;
    double M_les[16];
    std::memcpy(M_les, M_upper, sizeof M_upper);

    if (m_impl->bpc_les.valid()) {
        const bool les_jett = st.les_jettison || (st.liftoff && met_sec >= kLesJettisonMet_sec);
        if (!st.liftoff || !les_jett) {
            les_visible = true;
        } else {
            les_dt = (st.les_jett_dt_sec >= 0.0)
                     ? st.les_jett_dt_sec
                     : std::max(0.0, met_sec - kLesJettisonMet_sec);
            if (les_dt < 5.0) {
                const double dx    = 0.5 * 55.0 * les_dt * les_dt;
                const double dz    = 0.5 * 8.0  * les_dt * les_dt;
                const double rad_p = (12.0 * les_dt) * kDegToRad;  // rad around +Y
                const double cp    = std::cos(rad_p);
                const double sp    = std::sin(rad_p);
                R_les.col0 = R_upper.mul({cp, 0.0, -sp});
                R_les.col1 = R_upper.col1;
                R_les.col2 = R_upper.mul({sp, 0.0,  cp});
                t_les = sivb_center_shift
                      + R_upper.mul({kBpcBaseObjX + dx, 0.0, dz})
                      - R_les.mul({kBpcBaseObjX, 0.0, 0.0});
                make_gl_matrix(R_les, t_les, M_les);
                les_visible = true;
                les_firing  = (les_dt < 3.4);
            }
        }
    }

    // Precompute LC-34 launch complex transform & vertical rise above hold-down
    bool   ped_visible   = false;
    double h_above_pad_m = st.liftoff ? 1e6 : 0.0;
    Mat3   R_ped{};
    V3     t_ped{0.0, 0.0, 0.0};
    V3     pad_up_vec = up_hat;
    double M_ped[16];
    if (m_impl->pedestal.valid() && (!st.liftoff || met_sec <= kPedestalMaxMet_sec)) {
        V3 r_pad_eci{st.pad_pos_eci_m[0], st.pad_pos_eci_m[1], st.pad_pos_eci_m[2]};
        if (length(r_pad_eci) < 1e5 && !st.liftoff) {
            r_pad_eci = r_eci;
        }
        if (length(r_pad_eci) > 1e5) {
            const V3 pad_up = normalize({
                r_pad_eci.x,
                r_pad_eci.y,
                r_pad_eci.z * kWgs84A2OverB2
            });
            V3 pad_east = cross({0.0, 0.0, 1.0}, r_pad_eci);
            if (length(pad_east) < 1e-3) pad_east = {0.0, 1.0, 0.0};
            pad_east = normalize(pad_east);
            const V3 pad_north = cross(pad_up, pad_east);

            const double cy = std::cos(kPedestalYawCCW_deg * kDegToRad);
            const double sy = std::sin(kPedestalYawCCW_deg * kDegToRad);
            R_ped = {
                pad_east * cy + pad_north * sy,
                pad_east * (-sy) + pad_north * cy,
                pad_up
            };

            const V3 p_cg_render     = R_upper.mul({kLiftoffCgObjX - kSivbCenterObjX, 0.0, 0.0});
            const V3 p_pad_cg_render = p_cg_render + (r_pad_eci - r_eci);
            const double cg_to_base  = (kLiftoffCgObjX - kSibHoldDownObjX)
                                     + m_impl->pedestal_height_m;
            t_ped      = p_pad_cg_render - pad_up * cg_to_base;
            pad_up_vec = pad_up;
            make_gl_matrix(R_ped, t_ped, M_ped);
            ped_visible = true;
            h_above_pad_m = st.liftoff ? std::max(0.0, dot(r_eci - r_pad_eci, pad_up)) : 0.0;
        }
    }

    // Prepare S-IB & S-IVB plume states + dynamic bounce lights
    SibPlumeState plume_st;
    plume_st.met_sec       = met_sec;
    plume_st.altitude_m    = st.altitude_m;
    plume_st.airspeed_mps  = st.airspeed_mps;
    plume_st.h_above_pad_m = h_above_pad_m;
    plume_st.liftoff       = st.liftoff;
    plume_st.ieco          = st.ieco;
    plume_st.oeco          = st.oeco;
    plume_st.stage_sep     = st.stage_sep;
    plume_st.ieco_dt_sec   = st.ieco_dt_sec;
    plume_st.oeco_dt_sec   = st.oeco_dt_sec;
    plume_st.sep_dt_sec    = st.sep_dt_sec;
    plume_st.sun_vis       = sun_vis;

    V3 cam_rel = cam_pos - t_sib_active;
    plume_st.cam_pos_body[0] = dot(R_sib_active.col0, cam_rel);
    plume_st.cam_pos_body[1] = dot(R_sib_active.col1, cam_rel);
    plume_st.cam_pos_body[2] = dot(R_sib_active.col2, cam_rel);
    plume_st.sun_dir_body[0] = dot(R_sib_active.col0, sun_eci);
    plume_st.sun_dir_body[1] = dot(R_sib_active.col1, sun_eci);
    plume_st.sun_dir_body[2] = dot(R_sib_active.col2, sun_eci);

    // Local geodetic vertical (+up) and geographic East unit vectors in S-IB body
    // coordinates for 82 F / 70 F dewpoint ambient condensation, 20 kt E wind, & ice.
    V3 local_east = cross({0.0, 0.0, 1.0}, r_eci);
    if (length(local_east) < 1e-3) local_east = {0.0, 1.0, 0.0};
    local_east = normalize(local_east);
    plume_st.up_dir_body[0]   = dot(R_sib_active.col0, up_hat);
    plume_st.up_dir_body[1]   = dot(R_sib_active.col1, up_hat);
    plume_st.up_dir_body[2]   = dot(R_sib_active.col2, up_hat);
    plume_st.east_dir_body[0] = dot(R_sib_active.col0, local_east);
    plume_st.east_dir_body[1] = dot(R_sib_active.col1, local_east);
    plume_st.east_dir_body[2] = dot(R_sib_active.col2, local_east);

    UpperPlumeState upper_plume_st;
    upper_plume_st.met_sec            = met_sec;
    upper_plume_st.liftoff            = st.liftoff;
    upper_plume_st.stage_sep          = st.stage_sep;
    upper_plume_st.sivb_ign           = st.sivb_ign;
    upper_plume_st.sivb_cutoff        = st.sivb_cutoff;
    upper_plume_st.ullage_dt_sec      = st.ullage_dt_sec;
    if (upper_plume_st.ullage_dt_sec < 0.0) {
        if (st.oeco && st.oeco_dt_sec >= 1.10) {
            upper_plume_st.ullage_dt_sec = st.oeco_dt_sec - 1.10;
        } else if (st.stage_sep && st.sep_dt_sec >= 0.0) {
            upper_plume_st.ullage_dt_sec = st.sep_dt_sec + 0.28;
        }
    }
    upper_plume_st.sivb_ign_dt_sec    = st.sivb_ign_dt_sec;
    upper_plume_st.sivb_cutoff_dt_sec = st.sivb_cutoff_dt_sec;
    for (int k = 0; k < 6; ++k) upper_plume_st.aps_level[k] = st.aps_level[k];
    upper_plume_st.sun_vis            = sun_vis;

    V3 cam_rel_u = cam_pos - sivb_center_shift;
    upper_plume_st.cam_pos_body[0] = dot(R_upper.col0, cam_rel_u);
    upper_plume_st.cam_pos_body[1] = dot(R_upper.col1, cam_rel_u);
    upper_plume_st.cam_pos_body[2] = dot(R_upper.col2, cam_rel_u);
    upper_plume_st.sun_dir_body[0] = dot(R_upper.col0, sun_eci);
    upper_plume_st.sun_dir_body[1] = dot(R_upper.col1, sun_eci);
    upper_plume_st.sun_dir_body[2] = dot(R_upper.col2, sun_eci);

    PlumeBounceLight bl1{};
    V3 bl1_world{0.0, 0.0, 0.0};
    auto smoothstep_d = [](double e0, double e1, double x) {
        double t = std::max(0.0, std::min(1.0, (x - e0) / (e1 - e0)));
        return t * t * (3.0 - 2.0 * t);
    };
    if (sib_visible) {
        bl1 = SibPlume::compute_bounce_light(plume_st);
        if (bl1.active) {
            bl1_world = t_sib_active + R_sib_active.mul({bl1.pos_body[0], bl1.pos_body[1], bl1.pos_body[2]});
            if (ped_visible) {
                // Smoothly broaden nozzle plume light near LC-34 and taper gracefully
                // well past 73 m tower clearance (no abrupt step cliff at 45 m).
                const double pad_rad_w = 1.0 - smoothstep_d(45.0, 320.0, h_above_pad_m);
                bl1.radius_m = std::max(bl1.radius_m,
                                        static_cast<float>(14.0 + 34.0 * pad_rad_w));
            }
        }
    }
    PlumeBounceLight bl2 = SibPlume::compute_upper_bounce_light(upper_plume_st);
    V3 bl2_world{0.0, 0.0, 0.0};
    if (bl2.active) {
        bl2_world = sivb_center_shift + R_upper.mul({bl2.pos_body[0], bl2.pos_body[1], bl2.pos_body[2]});
    } else if (ped_visible && sib_visible && bl1.active) {
        // Extended luminous H-1 exhaust-column floodlight: the blazing ~40 m
        // sea-level plume continues illuminating the 73 m umbilical tower,
        // swing arms, pedestal, and pad apron for many seconds after tower clear.
        const double col_open = 0.35 + 0.65 * smoothstep_d(0.0, 28.0, h_above_pad_m);
        const double col_fade = 1.0 - smoothstep_d(55.0, 400.0, h_above_pad_m);
        const float  col_gain = static_cast<float>(0.72 * col_open * col_fade);
        if (col_gain > 0.005f) {
            const double d_col = std::min(24.0, 0.65 * h_above_pad_m);
            bl2.active      = true;
            bl2.pos_body[0] = static_cast<float>(bl1.pos_body[0] - d_col);
            bl2.pos_body[1] = 0.0f;
            bl2.pos_body[2] = 0.0f;
            bl2.color[0]    = bl1.color[0] * col_gain * 1.04f;
            bl2.color[1]    = bl1.color[1] * col_gain * 0.88f;
            bl2.color[2]    = bl1.color[2] * col_gain * 0.68f;
            bl2.radius_m    = 105.0f;
            bl2_world = t_sib_active + R_sib_active.mul({bl2.pos_body[0], bl2.pos_body[1], bl2.pos_body[2]});
        }
    }

    // Unified opaque scene draw helper — drives BOTH the 2048x2048 directional
    // shadow map pass and the main PBR shaded pass so every animated component
    // (swing arms, tumbling ullage casings, departing LES, separating S-IB)
    // casts exact bit-identical shadows.
    auto draw_opaque_scene = [&](bool shadow_pass, bool use_shader) {
        auto emit_mesh = [&](const MeshAssembly &mesh,
                             const std::unordered_map<std::string, MaterialRGB> &mats,
                             bool is_pad_env) {
            if (!mesh.valid()) return;
            if (shadow_pass) {
                m_impl->draw_assembly_shadow(mesh);
            } else {
                m_impl->draw_assembly(mesh, mats, use_shader, is_pad_env);
            }
        };

        // 4a. Upper stage (S-IVB + IU + SLA + CSM)
        glPushMatrix();
        glMultMatrixd(M_upper);
        emit_mesh(m_impl->upper, m_impl->materials, false);
        glPopMatrix();

        // 4a2. Three detachable S-IVB TX-280-10 solid ullage motor casings
        {
            bool   ull_jett = st.ullage_jettison || (st.liftoff && met_sec >= kUllageJettisonMet_sec);
            double udt      = (st.ullage_jett_dt_sec >= 0.0)
                              ? st.ullage_jett_dt_sec
                              : (ull_jett ? std::max(0.0, met_sec - kUllageJettisonMet_sec) : -1.0);
            static constexpr double kUllCtr[3][3] = {
                {30.6104, -1.7618,  2.9866},
                {30.6104, -1.7618, -2.9866},
                {30.6104,  3.4662, -0.0972},
            };
            static constexpr double kUllRad[3][2] = {
                {-0.5081,  0.8613},
                {-0.5081, -0.8613},
                { 0.9996, -0.0281},
            };
            for (int i = 0; i < 3; ++i) {
                if (!m_impl->ullage[i].valid()) continue;
                if (!st.liftoff || !ull_jett) {
                    glPushMatrix();
                    glMultMatrixd(M_upper);
                    emit_mesh(m_impl->ullage[i], m_impl->materials, false);
                    glPopMatrix();
                } else if (udt >= 0.0 && udt < 4.5) {
                    const double d_rad = 2.8 * udt;
                    const double d_x   = -0.5 * 8.0 * udt * udt;
                    const double pitch = 55.0 * udt;
                    const double ry    = kUllRad[i][0];
                    const double rz    = kUllRad[i][1];
                    glPushMatrix();
                    glMultMatrixd(M_upper);
                    glTranslated(d_x, d_rad * ry, d_rad * rz);
                    glTranslated(kUllCtr[i][0], kUllCtr[i][1], kUllCtr[i][2]);
                    glRotated(pitch, 0.0, -rz, ry);
                    glTranslated(-kUllCtr[i][0], -kUllCtr[i][1], -kUllCtr[i][2]);
                    emit_mesh(m_impl->ullage[i], m_impl->materials, false);
                    glPopMatrix();
                }
            }
        }

        // 4b. S-IB stage + interstage
        if (sib_visible) {
            glPushMatrix();
            glMultMatrixd(M_sib_active);
            emit_mesh(m_impl->sib, m_impl->materials, false);
            glPopMatrix();
        }

        // 4c. BPC + LES assembly
        if (les_visible) {
            glPushMatrix();
            glMultMatrixd(M_les);
            emit_mesh(m_impl->bpc_les, m_impl->materials, false);
            glPopMatrix();
        }

        // 4d. Static LC-34 launch complex & 5 animated swing arms
        if (ped_visible) {
            glPushMatrix();
            glMultMatrixd(M_ped);
            emit_mesh(m_impl->pedestal,   m_impl->pedestal_materials, true);
            emit_mesh(m_impl->lc34_pad,   m_impl->lc34_materials,     true);
            emit_mesh(m_impl->lc34_tower, m_impl->lc34_materials,     true);
            emit_mesh(m_impl->lc34_ecs,   m_impl->lc34_materials,     true);
            for (size_t i = 0; i < kNumLc34Arms; ++i) {
                if (!m_impl->lc34_arms[i].valid()) continue;
                const auto &arm = kLc34ArmSpecs[i];
                double swing_deg = 0.0;
                if (arm.parked_retracted) {
                    swing_deg = arm.retract_angle_deg;
                } else if (st.liftoff && met_sec > arm.retract_start_met_sec) {
                    double u = (met_sec - arm.retract_start_met_sec) / arm.retract_duration_sec;
                    u = std::max(0.0, std::min(1.0, u));
                    const double ease = u * u * (3.0 - 2.0 * u);
                    swing_deg = arm.retract_angle_deg * ease;
                }
                glPushMatrix();
                glTranslated(arm.pivot_m[0], arm.pivot_m[1], arm.pivot_m[2]);
                glRotated(arm.connected_yaw_deg + swing_deg, 0.0, 0.0, 1.0);
                emit_mesh(m_impl->lc34_arms[i], m_impl->lc34_materials, true);
                glPopMatrix();
            }
            glPopMatrix();
        }
    };

    // =========================================================================
    // PASS A: 2048x2048 Directional Sun Shadow Map (texel-snapped adaptive ortho)
    // =========================================================================
    float light_vp_f[16]   = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    float shadow_texel_m   = 0.05f;
    bool  shadow_valid     = false;

    const bool use_pbr = (kFullColorInset && m_impl->surface_prog != 0);
    if (use_pbr && m_impl->shadow_ready && sun_vis > 0.01f) {
        // Choose tight shadow frustum matching active scene scale
        V3     sh_ctr{0.0, 0.0, 0.0};
        double sh_half = 42.0;
        double sh_depth = 160.0;
        if (ped_visible && h_above_pad_m < 115.0) {
            sh_ctr   = t_ped + pad_up_vec * (32.0 + 0.50 * h_above_pad_m);
            sh_half  = 90.0 + 0.20 * h_above_pad_m;   // keeps full tower + rising rocket in shadow map until tower exits frame
            sh_depth = 230.0;
        } else if (sib_visible && st.stage_sep) {
            sh_half  = 58.0;
            sh_depth = 180.0;
        } else if (!sib_visible) {
            sh_half  = 32.0;   // ultra-crisp ~3.1 cm/texel orbital self-shadows
            sh_depth = 110.0;
        }

        // Stable light-space basis + texel-grid snapping to prevent shimmer
        V3 light_up = up_hat;
        if (std::abs(dot(sun_eci, light_up)) > 0.96) {
            light_up = h_hat;
        }
        const V3 l_right = normalize(cross(sun_eci * (-1.0), light_up));
        const V3 l_up    = cross(l_right, sun_eci * (-1.0));
        const double texel_w = (2.0 * sh_half) / static_cast<double>(kShadowMapRes);
        const double cx = std::floor(dot(sh_ctr, l_right) / texel_w) * texel_w;
        const double cy = std::floor(dot(sh_ctr, l_up)    / texel_w) * texel_w;
        const double cz = dot(sh_ctr, sun_eci);
        const V3 snapped_ctr = l_right * cx + l_up * cy + sun_eci * cz;
        const V3 light_eye   = snapped_ctr + sun_eci * sh_depth;

        double V_light[16], P_light[16], VP_light[16];
        make_lookat_gl(light_eye, snapped_ctr, light_up, V_light);
        make_ortho_gl(-sh_half, sh_half, -sh_half, sh_half, 1.0, 2.0 * sh_depth, P_light);
        mul_mat4_d(P_light, V_light, VP_light);
        for (int k = 0; k < 16; ++k) light_vp_f[k] = static_cast<float>(VP_light[k]);
        shadow_texel_m = static_cast<float>(texel_w);

        m_impl->gl.bind_framebuffer(GL_FRAMEBUFFER, m_impl->shadow_fbo);
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, kShadowMapRes, kShadowMapRes);
        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glDepthMask(GL_TRUE);
        glDisable(GL_CULL_FACE);
        glDisable(GL_BLEND);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(2.0f, 4.0f);
        glClear(GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION); glLoadMatrixd(P_light);
        glMatrixMode(GL_MODELVIEW);  glLoadMatrixd(V_light);

        m_impl->gl.use_program(m_impl->shadow_prog);
        glEnableClientState(GL_VERTEX_ARRAY);
        glDisableClientState(GL_NORMAL_ARRAY);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);

        draw_opaque_scene(/*shadow_pass=*/true, /*use_shader=*/false);

        m_impl->gl.use_program(0);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        m_impl->gl.bind_framebuffer(GL_FRAMEBUFFER, 0);
        shadow_valid = true;

        // Restore inset viewport & scissor for main camera passes
        glViewport(vp_x, vp_y, vp_w, vp_h);
        glEnable(GL_SCISSOR_TEST);
        glScissor(vp_x, vp_y, vp_w, vp_h);
    }

    // =========================================================================
    // PASS B: Atmospheric Rayleigh Sky Gradient / Deep-Space Backdrop
    // =========================================================================
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_BLEND);
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); glOrtho(-1, 1, -1, 1, -1, 1);
    glMatrixMode(GL_MODELVIEW);  glLoadIdentity();

    if (kFullColorInset && m_impl->sky_prog != 0) {
        const auto &sh = m_impl->gl;
        sh.use_program(m_impl->sky_prog);
        sh.uniform3f(m_impl->loc_sky_fwd,
                     static_cast<float>(cam_fwd.x), static_cast<float>(cam_fwd.y), static_cast<float>(cam_fwd.z));
        sh.uniform3f(m_impl->loc_sky_right,
                     static_cast<float>(cam_right.x), static_cast<float>(cam_right.y), static_cast<float>(cam_right.z));
        sh.uniform3f(m_impl->loc_sky_up,
                     static_cast<float>(cam_up.x), static_cast<float>(cam_up.y), static_cast<float>(cam_up.z));
        sh.uniform1f(m_impl->loc_sky_tan_fov,
                     static_cast<float>(std::tan(0.5 * kCamFOVdeg * kDegToRad)));
        sh.uniform1f(m_impl->loc_sky_aspect, static_cast<float>(aspect));
        sh.uniform3f(m_impl->loc_sky_up_hat,
                     static_cast<float>(up_hat.x), static_cast<float>(up_hat.y), static_cast<float>(up_hat.z));
        sh.uniform3f(m_impl->loc_sky_sun_dir,
                     static_cast<float>(sun_eci.x), static_cast<float>(sun_eci.y), static_cast<float>(sun_eci.z));
        sh.uniform1f(m_impl->loc_sky_sun_vis, sun_vis);
        sh.uniform1f(m_impl->loc_sky_alt_m, static_cast<float>(std::max(0.0, st.altitude_m)));
        glBegin(GL_QUADS);
          glVertex2f(-1, -1); glVertex2f(1, -1); glVertex2f(1, 1); glVertex2f(-1, 1);
        glEnd();
        sh.use_program(0);
    } else {
        float sky_rgb[3] = {0.02f, 0.02f, 0.02f};
        if (kFullColorInset) {
            SibPlume::compute_sky_color(st.altitude_m,
                                        static_cast<float>(dot(up_hat, sun_eci)),
                                        sky_rgb);
        }
        glColor3f(sky_rgb[0], sky_rgb[1], sky_rgb[2]);
        glBegin(GL_QUADS);
          glVertex2f(-1, -1); glVertex2f(1, -1); glVertex2f(1, 1); glVertex2f(-1, 1);
        glEnd();
    }

    // =========================================================================
    // PASS C: Camera Setup + Physically-Based Shadow-Mapped Opaque Geometry
    // =========================================================================
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(kCamFOVdeg, aspect, 5.0, 2500.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(cam_pos.x, cam_pos.y, cam_pos.z,
              0.0,       0.0,       0.0,
              up_hat.x,  up_hat.y,  up_hat.z);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glDisable(GL_CULL_FACE);  // thin skirts & nozzle interiors should stay visible
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);

    if (use_pbr) {
        const auto &sh = m_impl->gl;
        // Exact orthonormal inverse of cam lookAt (camera eye -> render-ECI world)
        const V3 cam_z = cam_fwd * (-1.0);
        const float inv_view_f[16] = {
            static_cast<float>(cam_right.x), static_cast<float>(cam_right.y), static_cast<float>(cam_right.z), 0.0f,
            static_cast<float>(cam_up.x),    static_cast<float>(cam_up.y),    static_cast<float>(cam_up.z),    0.0f,
            static_cast<float>(cam_z.x),     static_cast<float>(cam_z.y),     static_cast<float>(cam_z.z),     0.0f,
            static_cast<float>(cam_pos.x),   static_cast<float>(cam_pos.y),   static_cast<float>(cam_pos.z),   1.0f
        };

        sh.use_program(m_impl->surface_prog);
        sh.uniform_mat4fv(m_impl->loc_inv_view, 1, GL_FALSE, inv_view_f);
        sh.uniform_mat4fv(m_impl->loc_light_vp, 1, GL_FALSE, light_vp_f);
        sh.uniform1i(m_impl->loc_diffuse_tex, 0);
        sh.uniform1i(m_impl->loc_shadow_map,  1);
        sh.uniform1f(m_impl->loc_has_shadow,  shadow_valid ? 1.0f : 0.0f);
        sh.uniform1f(m_impl->loc_shadow_texel_m, shadow_texel_m);
        sh.uniform1f(m_impl->loc_shadow_inv_res, 1.0f / static_cast<float>(kShadowMapRes));

        sh.uniform3f(m_impl->loc_cam_pos,
                     static_cast<float>(cam_pos.x), static_cast<float>(cam_pos.y), static_cast<float>(cam_pos.z));
        sh.uniform3f(m_impl->loc_sun_dir,
                     static_cast<float>(sun_eci.x), static_cast<float>(sun_eci.y), static_cast<float>(sun_eci.z));
        sh.uniform1f(m_impl->loc_sun_vis, sun_vis);
        sh.uniform3f(m_impl->loc_up_hat,
                     static_cast<float>(up_hat.x), static_cast<float>(up_hat.y), static_cast<float>(up_hat.z));
        sh.uniform1f(m_impl->loc_alt_m, static_cast<float>(std::max(0.0, st.altitude_m)));

        sh.uniform3f(m_impl->loc_plume1_pos,
                     static_cast<float>(bl1_world.x), static_cast<float>(bl1_world.y), static_cast<float>(bl1_world.z));
        sh.uniform3f(m_impl->loc_plume1_col, bl1.color[0], bl1.color[1], bl1.color[2]);
        sh.uniform1f(m_impl->loc_plume1_rad, bl1.active ? bl1.radius_m : 0.0f);

        sh.uniform3f(m_impl->loc_plume2_pos,
                     static_cast<float>(bl2_world.x), static_cast<float>(bl2_world.y), static_cast<float>(bl2_world.z));
        sh.uniform3f(m_impl->loc_plume2_col, bl2.color[0], bl2.color[1], bl2.color[2]);
        sh.uniform1f(m_impl->loc_plume2_rad, bl2.active ? bl2.radius_m : 0.0f);

        sh.active_texture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, shadow_valid ? m_impl->shadow_tex : 0);
        sh.active_texture(GL_TEXTURE0);

        draw_opaque_scene(/*shadow_pass=*/false, /*use_shader=*/true);

        // Cleanly unbind shaders & shadow texture unit before volumetric plumes
        sh.use_program(0);
        sh.active_texture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, 0);
        sh.active_texture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, 0);
    } else {
        // Fixed-function GL 1.1 fallback when GLSL is unavailable
        glShadeModel(GL_SMOOTH);
        glEnable(GL_NORMALIZE);
        glEnable(GL_LIGHTING);
        glEnable(GL_LIGHT0);
        glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, GL_TRUE);
        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

        const GLfloat global_amb[4] = {0.26f, 0.26f, 0.26f, 1.0f};
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, global_amb);

        const GLfloat light_pos[4]  = {
            static_cast<GLfloat>(sun_eci.x),
            static_cast<GLfloat>(sun_eci.y),
            static_cast<GLfloat>(sun_eci.z),
            0.0f
        };
        const GLfloat light_amb[4]  = {0.04f, 0.04f, 0.04f, 1.0f};
        const GLfloat light_diff[4] = {0.92f * sun_vis, 0.92f * sun_vis, 0.92f * sun_vis, 1.0f};
        const GLfloat light_spec[4] = {0.35f * sun_vis, 0.35f * sun_vis, 0.35f * sun_vis, 1.0f};
        glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
        glLightfv(GL_LIGHT0, GL_AMBIENT,  light_amb);
        glLightfv(GL_LIGHT0, GL_DIFFUSE,  light_diff);
        glLightfv(GL_LIGHT0, GL_SPECULAR, light_spec);

        auto apply_point_light = [](GLenum light_id, const V3 &world_p, const float col[3]) {
            const GLfloat lpos[4]  = {
                static_cast<GLfloat>(world_p.x),
                static_cast<GLfloat>(world_p.y),
                static_cast<GLfloat>(world_p.z),
                1.0f
            };
            const GLfloat lamb[4]  = {0.0f, 0.0f, 0.0f, 1.0f};
            const GLfloat ldiff[4] = {col[0], col[1], col[2], 1.0f};
            const GLfloat lspec[4] = {col[0] * 0.45f, col[1] * 0.45f, col[2] * 0.45f, 1.0f};
            glEnable(light_id);
            glLightfv(light_id, GL_POSITION, lpos);
            glLightfv(light_id, GL_AMBIENT,  lamb);
            glLightfv(light_id, GL_DIFFUSE,  ldiff);
            glLightfv(light_id, GL_SPECULAR, lspec);
            glLightf (light_id, GL_CONSTANT_ATTENUATION,  0.35f);
            glLightf (light_id, GL_LINEAR_ATTENUATION,    0.04f);
            glLightf (light_id, GL_QUADRATIC_ATTENUATION, 0.008f);
        };
        if (bl1.active) apply_point_light(GL_LIGHT1, bl1_world, bl1.color); else glDisable(GL_LIGHT1);
        if (bl2.active) apply_point_light(GL_LIGHT2, bl2_world, bl2.color); else glDisable(GL_LIGHT2);

        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
        draw_opaque_scene(/*shadow_pass=*/false, /*use_shader=*/false);
    }

    // 4e. Volumetric raymarched LC-34 flame-deflector & water-deluge ground
    //     cloud, propulsion plumes, venting, retrorockets, S-IVB ullage/J-2/APS,
    //     and LES Tower Jettison Motor.  Rendered after all opaque geometry so
    //     the shader clips cleanly against the inset depth buffer; pad cloud
    //     renders before the H-1 plume so the blazing supersonic exhaust pillar
    //     punches cleanly out of the steam cloud during liftoff.
    if (ped_visible && met_sec >= -5.2 && met_sec <= kPedestalMaxMet_sec) {
        PadPlumeState pad_st;
        pad_st.met_sec       = met_sec;
        pad_st.h_above_pad_m = h_above_pad_m;
        pad_st.liftoff       = st.liftoff;
        pad_st.sun_vis       = sun_vis;
        V3 cam_rel_p = cam_pos - t_ped;
        pad_st.cam_pos_ped[0] = dot(R_ped.col0, cam_rel_p);
        pad_st.cam_pos_ped[1] = dot(R_ped.col1, cam_rel_p);
        pad_st.cam_pos_ped[2] = dot(R_ped.col2, cam_rel_p);
        pad_st.sun_dir_ped[0] = dot(R_ped.col0, sun_eci);
        pad_st.sun_dir_ped[1] = dot(R_ped.col1, sun_eci);
        pad_st.sun_dir_ped[2] = dot(R_ped.col2, sun_eci);

        glPushMatrix();
        glMultMatrixd(M_ped);
        m_impl->sib_plume.render_pad_plume(vp_x, vp_y, vp_w, vp_h, pad_st);
        glPopMatrix();
    }

    if (sib_visible) {
        glPushMatrix();
        glMultMatrixd(M_sib_active);
        if (!st.stage_sep && st.altitude_m < 9500.0) {
            m_impl->sib_plume.render_cryo_effects(vp_x, vp_y, vp_w, vp_h, plume_st);
        }
        m_impl->sib_plume.render(vp_x, vp_y, vp_w, vp_h, plume_st);
        glPopMatrix();
    }

    glPushMatrix();
    glMultMatrixd(M_upper);
    m_impl->sib_plume.render_upper(vp_x, vp_y, vp_w, vp_h, upper_plume_st);
    glPopMatrix();

    if (les_firing) {
        LesPlumeState les_st;
        les_st.met_sec    = met_sec;
        les_st.les_dt_sec = les_dt;
        les_st.sun_vis    = sun_vis;
        V3 cam_rel_l = cam_pos - t_les;
        les_st.cam_pos_body[0] = dot(R_les.col0, cam_rel_l);
        les_st.cam_pos_body[1] = dot(R_les.col1, cam_rel_l);
        les_st.cam_pos_body[2] = dot(R_les.col2, cam_rel_l);
        les_st.sun_dir_body[0] = dot(R_les.col0, sun_eci);
        les_st.sun_dir_body[1] = dot(R_les.col1, sun_eci);
        les_st.sun_dir_body[2] = dot(R_les.col2, sun_eci);

        glPushMatrix();
        glMultMatrixd(M_les);
        m_impl->sib_plume.render_les(vp_x, vp_y, vp_w, vp_h, les_st);
        glPopMatrix();
    }

    // 5. Crisp 1 px border when rendered as an inset (omitted when main view).
    if (draw_border) {
        glDisable(GL_LIGHTING);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_TEXTURE_2D);
        glDisable(GL_BLEND);
        glMatrixMode(GL_PROJECTION); glLoadIdentity();
        glOrtho(0.0, vp_w, 0.0, vp_h, -1.0, 1.0);
        glMatrixMode(GL_MODELVIEW);  glLoadIdentity();
        glLineWidth(1.0f);
        glColor3f(0.38f, 0.38f, 0.38f);
        glBegin(GL_LINE_LOOP);
          glVertex2f(0.5f, 0.5f);
          glVertex2f(vp_w - 0.5f, 0.5f);
          glVertex2f(vp_w - 0.5f, vp_h - 0.5f);
          glVertex2f(0.5f, vp_h - 0.5f);
        glEnd();
    }

    // Restore all GL state.
    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW);  glPopMatrix();
    glPopClientAttrib();
    glPopAttrib();
    glViewport(saved_vp[0], saved_vp[1], saved_vp[2], saved_vp[3]);
}

} // namespace dskymatic
