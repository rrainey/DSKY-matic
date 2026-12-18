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
    {"LC-34-arm-1-sib.obj",  {-1.4378, 10.9634, 33.10}, -82.528,  78.0,   0.0, 3.6, false},
    {"LC-34-arm-2-sivb.obj", {-1.4781, 11.2141, 40.75}, -82.491, -78.0,   0.0, 3.6, false},
    {"LC-34-arm-3-iu.obj",   {-1.5345, 11.5648, 51.45}, -82.442, -80.0,   0.0, 3.8, false},
    {"LC-34-arm-4-sm.obj",   {-1.5982, 11.9614, 63.55}, -82.389, -82.0,   0.0, 4.0, false},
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
        // Note: GL context may already be torn down at process exit; only
        // delete buffers/textures if we want explicit teardown, skip unsafe
        // GL calls during static destruction.
    }

    void draw_assembly(const MeshAssembly &asm_mesh,
                       const std::unordered_map<std::string, MaterialRGB> &mats) const {
        if (!asm_mesh.valid()) return;
        const bool use_vbo = vbo.available();

        for (const auto &b : asm_mesh.batches) {
            if (b.vertex_count <= 0) continue;

            MaterialRGB mat{};
            auto it = mats.find(b.material);
            if (it != mats.end()) mat = it->second;

            const GLfloat amb[4]  = {mat.ka[0], mat.ka[1], mat.ka[2], 1.0f};
            const GLfloat diff[4] = {mat.kd[0], mat.kd[1], mat.kd[2], 1.0f};
            const GLfloat spec[4] = {mat.ks[0], mat.ks[1], mat.ks[2], 1.0f};
            glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT,   amb);
            glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE,   diff);
            glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR,  spec);
            glMaterialf (GL_FRONT_AND_BACK, GL_SHININESS, mat.shininess);

            if (mat.tex_id != 0) {
                glEnable(GL_TEXTURE_2D);
                glBindTexture(GL_TEXTURE_2D, mat.tex_id);
                glEnableClientState(GL_TEXTURE_COORD_ARRAY);
            } else {
                glDisable(GL_TEXTURE_2D);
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
        glDisable(GL_TEXTURE_2D);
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

    // 2. Sky / space backdrop inside the inset (altitude-dependent deep
    //    tracking-camera navy fading smoothly to black space above ~25 km).
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_BLEND);
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); glOrtho(-1, 1, -1, 1, -1, 1);
    glMatrixMode(GL_MODELVIEW);  glLoadIdentity();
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
    V3 cam_pos = h_hat * (-cam_dist_m);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    double aspect = static_cast<double>(vp_w) / static_cast<double>(std::max(1, vp_h));
    gluPerspective(kCamFOVdeg, aspect, 5.0, 2500.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    gluLookAt(cam_pos.x, cam_pos.y, cam_pos.z,
              0.0,       0.0,       0.0,
              up_hat.x,  up_hat.y,  up_hat.z);

    // 3. Ambient + datetime-accurate directional Sun lighting (+ dynamic
    //    warm engine-plume bounce light GL_LIGHT1 on aft skirt/fins/interstage).
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDisable(GL_CULL_FACE);  // thin skirts & nozzle interiors should stay visible
    glShadeModel(GL_SMOOTH);
    glEnable(GL_NORMALIZE);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, GL_TRUE);
    // Two-sided lighting ensures double-walled / CW-exported cylindrical shells
    // (e.g. S-IVB tank, SLA cone, SM, interstage) shade with outward-facing
    // normals toward the camera and sun.
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

    const GLfloat global_amb[4] = {0.26f, 0.26f, 0.26f, 1.0f};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, global_amb);

    const GLfloat light_pos[4]  = {
        static_cast<GLfloat>(sun_eci.x),
        static_cast<GLfloat>(sun_eci.y),
        static_cast<GLfloat>(sun_eci.z),
        0.0f  // directional light at infinity in ECI
    };
    const GLfloat light_amb[4]  = {0.04f, 0.04f, 0.04f, 1.0f};
    const GLfloat light_diff[4] = {0.92f * sun_vis, 0.92f * sun_vis, 0.92f * sun_vis, 1.0f};
    const GLfloat light_spec[4] = {0.35f * sun_vis, 0.35f * sun_vis, 0.35f * sun_vis, 1.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, light_pos);
    glLightfv(GL_LIGHT0, GL_AMBIENT,  light_amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE,  light_diff);
    glLightfv(GL_LIGHT0, GL_SPECULAR, light_spec);

    // Precompute active upper-stage and S-IB transforms so both GL_LIGHT1
    // plume bounce lighting and the post-opaque volumetric raymarcher share
    // the exact S-IB body frame.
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

    // Precompute LC-34 pedestal transform & vertical rise above hold-down plane
    // so both pre-liftoff H-1 ignition (T-3 s), bounce lighting, and Pass 6
    // LC-34 flame-deflector / water-deluge steam share the exact pad frame.
    bool   ped_visible   = false;
    double h_above_pad_m = st.liftoff ? 1e6 : 0.0;
    Mat3   R_ped{};
    V3     t_ped{0.0, 0.0, 0.0};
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
            t_ped = p_pad_cg_render - pad_up * cg_to_base;
            make_gl_matrix(R_ped, t_ped, M_ped);
            ped_visible = true;
            h_above_pad_m = st.liftoff ? std::max(0.0, dot(r_eci - r_pad_eci, pad_up)) : 0.0;
        }
    }

    // Prepare S-IB plume state (transforming camera & sun into S-IB body coords)
    SibPlumeState plume_st;
    plume_st.met_sec       = met_sec;
    plume_st.altitude_m    = st.altitude_m;
    plume_st.airspeed_mps  = st.airspeed_mps;
    plume_st.h_above_pad_m = h_above_pad_m;
    plume_st.liftoff       = st.liftoff;
    plume_st.ieco         = st.ieco;
    plume_st.oeco         = st.oeco;
    plume_st.stage_sep    = st.stage_sep;
    plume_st.ieco_dt_sec  = st.ieco_dt_sec;
    plume_st.oeco_dt_sec  = st.oeco_dt_sec;
    plume_st.sep_dt_sec   = st.sep_dt_sec;
    plume_st.sun_vis      = sun_vis;

    V3 cam_rel = cam_pos - t_sib_active;
    plume_st.cam_pos_body[0] = dot(R_sib_active.col0, cam_rel);
    plume_st.cam_pos_body[1] = dot(R_sib_active.col1, cam_rel);
    plume_st.cam_pos_body[2] = dot(R_sib_active.col2, cam_rel);
    plume_st.sun_dir_body[0] = dot(R_sib_active.col0, sun_eci);
    plume_st.sun_dir_body[1] = dot(R_sib_active.col1, sun_eci);
    plume_st.sun_dir_body[2] = dot(R_sib_active.col2, sun_eci);

    // Prepare S-IVB upper-stage plume state (camera & sun in S-IVB body frame)
    UpperPlumeState upper_plume_st;
    upper_plume_st.met_sec            = met_sec;
    upper_plume_st.liftoff            = st.liftoff;
    upper_plume_st.stage_sep          = st.stage_sep;
    upper_plume_st.sivb_ign           = st.sivb_ign;
    upper_plume_st.sivb_cutoff        = st.sivb_cutoff;
    upper_plume_st.ullage_dt_sec      = st.ullage_dt_sec;
    // Fallback if caller did not populate ullage_dt_sec explicitly:
    // LVDC fires ullage at T3 = 1.10 s after OECO (0.28 s before stage sep).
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

    // Dynamic engine/retrorocket/ullage/J-2 bounce lights:
    //   GL_LIGHT1 = S-IB (H-1 engines or retrorockets)
    //   GL_LIGHT2 = S-IVB (ullage motors or cryogenic J-2)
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

    if (sib_visible) {
        PlumeBounceLight bl = SibPlume::compute_bounce_light(plume_st);
        if (bl.active) {
            V3 lp_world = t_sib_active + R_sib_active.mul({bl.pos_body[0], bl.pos_body[1], bl.pos_body[2]});
            apply_point_light(GL_LIGHT1, lp_world, bl.color);
        } else {
            glDisable(GL_LIGHT1);
        }
    } else {
        glDisable(GL_LIGHT1);
    }

    {
        PlumeBounceLight ubl = SibPlume::compute_upper_bounce_light(upper_plume_st);
        if (ubl.active) {
            V3 lp_world = sivb_center_shift + R_upper.mul({ubl.pos_body[0], ubl.pos_body[1], ubl.pos_body[2]});
            apply_point_light(GL_LIGHT2, lp_world, ubl.color);
        } else {
            glDisable(GL_LIGHT2);
        }
    }

    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);

    // 4a. Upper stage (S-IVB + IU + SLA + CSM): always centered on S-IVB.
    glPushMatrix();
    glMultMatrixd(M_upper);
    m_impl->draw_assembly(m_impl->upper, m_impl->materials);
    glPopMatrix();

    // 4a2. Three detachable S-IVB TX-280-10 solid ullage motor casings:
    //      rigidly mated until Ullage_Jettison (T1_sec >= 156.41 s), then
    //      kicked radially outward by ejection springs while accelerating aft
    //      relative to the J-2-powered S-IVB, exposing SIVB_ullage_mounts.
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
                m_impl->draw_assembly(m_impl->ullage[i], m_impl->materials);
                glPopMatrix();
            } else if (udt >= 0.0 && udt < 4.5) {
                // Radial spring kick (~2.8 m/s), nose-outward pitch tumble
                // (~55 deg/s around tangential axis), and ~0.8 g aft drift
                // relative to the accelerating S-IVB.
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
                m_impl->draw_assembly(m_impl->ullage[i], m_impl->materials);
                glPopMatrix();
            }
        }
    }

    // 4b. S-IB stage + interstage: mated pre-staging; real 6-DoF separation
    //     post-staging using OUT11 relative to OUT12.
    if (sib_visible) {
        glPushMatrix();
        glMultMatrixd(M_sib_active);
        m_impl->draw_assembly(m_impl->sib, m_impl->materials);
        glPopMatrix();
    }

    // 4c. BPC + LES assembly: attached until LES_Jettison (MET >= 163.11 s),
    //     then pulled rapidly forward along +X by the Tower Jettison Motor.
    bool   les_firing = false;
    double les_dt     = -1.0;
    Mat3   R_les      = R_upper;
    V3     t_les      = sivb_center_shift;
    double M_les[16];
    std::memcpy(M_les, M_upper, sizeof M_upper);

    if (m_impl->bpc_les.valid()) {
        const double met = st.sim_elapsed_sec - st.liftoff_offset_sec;
        const bool   les_jett = st.les_jettison || (st.liftoff && met >= kLesJettisonMet_sec);
        if (!st.liftoff || !les_jett) {
            glPushMatrix();
            glMultMatrixd(M_upper);
            m_impl->draw_assembly(m_impl->bpc_les, m_impl->materials);
            glPopMatrix();
        } else {
            les_dt = (st.les_jett_dt_sec >= 0.0)
                     ? st.les_jett_dt_sec
                     : std::max(0.0, met - kLesJettisonMet_sec);
            if (les_dt < 5.0) {
                // Realistic Tower Jettison Motor departure (~5.5 g along +X
                // with gentle pitch-off away from the flight path).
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
                les_firing = (les_dt < 3.4);

                glPushMatrix();
                glMultMatrixd(M_les);
                m_impl->draw_assembly(m_impl->bpc_les, m_impl->materials);
                glPopMatrix();
            }
        }
    }

    // 4d. Static LC-34 launch complex (pedestal, concrete pad apron, umbilical
    //     tower, ECS equipment shelter, and 5 hinged swing arms): Earth-fixed at
    //     the pad; exits camera view cleanly well before MET 24 s.
    if (ped_visible) {
        glPushMatrix();
        glMultMatrixd(M_ped);
        m_impl->draw_assembly(m_impl->pedestal, m_impl->pedestal_materials);
        if (m_impl->lc34_pad.valid()) {
            m_impl->draw_assembly(m_impl->lc34_pad, m_impl->lc34_materials);
        }
        if (m_impl->lc34_tower.valid()) {
            m_impl->draw_assembly(m_impl->lc34_tower, m_impl->lc34_materials);
        }
        if (m_impl->lc34_ecs.valid()) {
            m_impl->draw_assembly(m_impl->lc34_ecs, m_impl->lc34_materials);
        }
        for (size_t i = 0; i < kNumLc34Arms; ++i) {
            if (!m_impl->lc34_arms[i].valid()) continue;
            const auto &arm = kLc34ArmSpecs[i];
            double swing_deg = 0.0;
            if (arm.parked_retracted) {
                // Crew Access Arm retracted well prior to T-5:00
                swing_deg = arm.retract_angle_deg;
            } else if (st.liftoff && met_sec > arm.retract_start_met_sec) {
                double u = (met_sec - arm.retract_start_met_sec) / arm.retract_duration_sec;
                u = std::max(0.0, std::min(1.0, u));
                const double ease = u * u * (3.0 - 2.0 * u);  // C1 smoothstep
                swing_deg = arm.retract_angle_deg * ease;
            }
            glPushMatrix();
            glTranslated(arm.pivot_m[0], arm.pivot_m[1], arm.pivot_m[2]);
            glRotated(arm.connected_yaw_deg + swing_deg, 0.0, 0.0, 1.0);
            m_impl->draw_assembly(m_impl->lc34_arms[i], m_impl->lc34_materials);
            glPopMatrix();
        }
        glPopMatrix();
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
