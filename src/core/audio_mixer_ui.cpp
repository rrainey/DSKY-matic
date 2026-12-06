#include "audio_mixer_ui.h"
#include "dsky_click.h"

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
#include <GL/glut.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dskymatic {

namespace {

static void fill_rect(float x0, float y0, float x1, float y1,
                      float r, float g, float b, float a) {
    glColor4f(r, g, b, a);
    glBegin(GL_QUADS);
      glVertex2f(x0, y0);
      glVertex2f(x1, y0);
      glVertex2f(x1, y1);
      glVertex2f(x0, y1);
    glEnd();
}

static void stroke_rect(float x0, float y0, float x1, float y1,
                        float r, float g, float b, float a, float lw = 1.0f) {
    glLineWidth(lw);
    glColor4f(r, g, b, a);
    glBegin(GL_LINE_LOOP);
      glVertex2f(x0, y0);
      glVertex2f(x1, y0);
      glVertex2f(x1, y1);
      glVertex2f(x0, y1);
    glEnd();
}

static void draw_text(float x, float y, float px_height, const char *s,
                      float r, float g, float b, float a = 1.0f) {
    if (!s || !*s) return;
    // GLUT_STROKE_MONO_ROMAN cap height ~ 119.05 units
    float sc = px_height / 119.05f;
    glPushMatrix();
    glTranslatef(x, y, 0.0f);
    glScalef(sc, sc, 1.0f);
    glLineWidth(std::max(1.0f, px_height * 0.095f));
    glColor4f(r, g, b, a);
    for (const unsigned char *p = reinterpret_cast<const unsigned char *>(s); *p; ++p) {
        glutStrokeCharacter(GLUT_STROKE_MONO_ROMAN, *p);
    }
    glPopMatrix();
}

static float text_width(float px_height, const char *s) {
    if (!s) return 0.0f;
    return static_cast<float>(std::strlen(s)) * (104.76f * (px_height / 119.05f));
}

static void sync_dsky_relay_gain(const dso::CabinAudio &audio) {
    const float g = audio.is_muted()
        ? 0.0f
        : audio.gains()[dso::CabinChannel::DskyRelays]
          * audio.gains()[dso::CabinChannel::Master];
    dsky_click::set_gain(g);
}

}  // namespace

void AudioMixerUI::set_visible(bool v) {
    m_visible = v;
    if (!v) m_drag_channel = -1;
}

void AudioMixerUI::render(int px_x, int px_y, int px_w, int px_h,
                          int win_w, int win_h,
                          double met_sec,
                          const dso::CabinAudio &audio) {
    if (!m_visible || px_w < 100 || px_h < 100) return;
    m_win_h = win_h;

    // Fit a clean panel inside the right-hand overview region
    const float pad = std::max(10.0f, std::min(px_w, px_h) * 0.035f);
    const float pw  = std::min(static_cast<float>(px_w) - 2.0f * pad, 620.0f);
    const float ph  = std::min(static_cast<float>(px_h) - 2.0f * pad, 505.0f);
    const float x0  = static_cast<float>(px_x) + (static_cast<float>(px_w) - pw) * 0.5f;
    const float y0  = static_cast<float>(px_y) + (static_cast<float>(px_h) - ph) * 0.5f;
    const float x1  = x0 + pw;
    const float y1  = y0 + ph;
    m_panel = {x0, y0, x1, y1};

    GLint saved_vp[4];
    glGetIntegerv(GL_VIEWPORT, saved_vp);
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glMatrixMode(GL_PROJECTION); glPushMatrix();
    glMatrixMode(GL_MODELVIEW);  glPushMatrix();

    glViewport(0, 0, win_w, win_h);
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    glOrtho(0.0, static_cast<double>(win_w), 0.0, static_cast<double>(win_h), -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);  glLoadIdentity();

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LINE_SMOOTH);

    // Panel backdrop & crisp aerospace border
    fill_rect(x0, y0, x1, y1, 0.045f, 0.055f, 0.068f, 0.92f);
    stroke_rect(x0, y0, x1, y1, 0.36f, 0.52f, 0.64f, 0.95f, 1.5f);

    const float hdr_h  = ph * 0.105f;
    const float foot_h = ph * 0.135f;
    const float body_y0 = y0 + foot_h;
    const float body_y1 = y1 - hdr_h;

    // Header bar
    fill_rect(x0 + 1, body_y1, x1 - 1, y1 - 1, 0.08f, 0.11f, 0.14f, 0.95f);
    const float hdr_fs = std::max(10.0f, hdr_h * 0.34f);
    draw_text(x0 + 14.0f, body_y1 + (hdr_h - hdr_fs) * 0.45f, hdr_fs,
              "CM CABIN AUDIO MIXER  [A: HIDE]", 0.72f, 0.90f, 1.0f);

    // Close [X] button in top-right
    const float cb_w = hdr_h * 0.85f;
    const float cb_h = hdr_h * 0.60f;
    m_btn_close = {x1 - cb_w - 10.0f, body_y1 + (hdr_h - cb_h) * 0.5f,
                   x1 - 10.0f,        body_y1 + (hdr_h + cb_h) * 0.5f};
    fill_rect(m_btn_close.x0, m_btn_close.y0, m_btn_close.x1, m_btn_close.y1,
              0.28f, 0.12f, 0.12f, 0.9f);
    stroke_rect(m_btn_close.x0, m_btn_close.y0, m_btn_close.x1, m_btn_close.y1,
                0.75f, 0.38f, 0.38f, 0.9f);
    draw_text(m_btn_close.x0 + (cb_w - text_width(hdr_fs * 0.85f, "X")) * 0.5f,
              m_btn_close.y0 + (cb_h - hdr_fs * 0.85f) * 0.45f,
              hdr_fs * 0.85f, "X", 1.0f, 0.82f, 0.82f);

    // Channel rows
    constexpr int kN = static_cast<int>(dso::CabinChannel::Count);
    static_assert(kN <= kMaxChannels, "Increase AudioMixerUI::kMaxChannels");
    const float row_h  = (body_y1 - body_y0 - 12.0f) / static_cast<float>(kN);
    const float lbl_fs = std::max(8.5f, std::min(12.0f, row_h * 0.36f));

    const float col_lbl_x = x0 + 14.0f;
    const float col_act_x = x0 + pw * 0.335f;
    const float col_sld_x = x0 + pw * 0.370f;
    const float col_sld_w = pw * 0.360f;
    const float col_val_x = col_sld_x + col_sld_w + 10.0f;
    const float col_tst_x = x1 - pw * 0.135f - 10.0f;
    const float col_tst_w = pw * 0.135f;

    for (int i = 0; i < kN; ++i) {
        const auto ch = static_cast<dso::CabinChannel>(i);
        const float ry1 = body_y1 - 6.0f - i * row_h;
        const float ry0 = ry1 - row_h;
        const float rym = 0.5f * (ry0 + ry1);

        if (i % 2 == 1) {
            fill_rect(x0 + 6.0f, ry0 + 1.0f, x1 - 6.0f, ry1 - 1.0f,
                      1.0f, 1.0f, 1.0f, 0.03f);
        }
        if (i == 0) {
            // Subtle divider below Master Gain
            glColor4f(0.32f, 0.46f, 0.56f, 0.6f);
            glLineWidth(1.0f);
            glBegin(GL_LINES);
              glVertex2f(x0 + 10.0f, ry0);
              glVertex2f(x1 - 10.0f, ry0);
            glEnd();
        }

        // Channel label
        float lr = (i == 0) ? 0.95f : 0.80f;
        float lg = (i == 0) ? 0.98f : 0.86f;
        float lb = (i == 0) ? 0.72f : 0.92f;
        draw_text(col_lbl_x, rym - lbl_fs * 0.42f, lbl_fs,
                  dso::CabinAudio::channel_name(ch), lr, lg, lb);

        // Live activity LED / bar
        const float act = audio.channel_activity(ch);
        const float led_r = std::max(3.5f, row_h * 0.18f);
        fill_rect(col_act_x - led_r, rym - led_r, col_act_x + led_r, rym + led_r,
                  0.10f + 0.18f * act,
                  0.14f + 0.78f * act,
                  0.14f + 0.20f * act, 0.95f);
        stroke_rect(col_act_x - led_r, rym - led_r, col_act_x + led_r, rym + led_r,
                    0.35f, 0.45f, 0.50f, 0.7f);

        // Slider track + active fill + thumb
        const float tr_h = std::max(4.0f, row_h * 0.22f);
        const float sx0 = col_sld_x;
        const float sx1 = col_sld_x + col_sld_w;
        m_slider_rects[i] = {sx0 - 6.0f, ry0 + 2.0f, sx1 + 6.0f, ry1 - 2.0f};

        const float gmax = dso::CabinAudio::channel_max(ch);
        const float gval = audio.gains()[ch];
        const float frac = std::max(0.0f, std::min(1.0f, gval / gmax));
        const float tx   = sx0 + frac * (sx1 - sx0);

        fill_rect(sx0, rym - tr_h * 0.5f, sx1, rym + tr_h * 0.5f,
                  0.15f, 0.19f, 0.23f, 1.0f);
        fill_rect(sx0, rym - tr_h * 0.5f, tx,  rym + tr_h * 0.5f,
                  (i == 0) ? 0.85f : 0.26f,
                  (i == 0) ? 0.72f : 0.68f,
                  (i == 0) ? 0.28f : 0.86f, 0.95f);
        stroke_rect(sx0, rym - tr_h * 0.5f, sx1, rym + tr_h * 0.5f,
                    0.38f, 0.48f, 0.56f, 0.8f);

        const float tw = 5.5f;
        const float th = std::max(8.0f, row_h * 0.56f);
        const bool dragging = (m_drag_channel == i);
        fill_rect(tx - tw, rym - th * 0.5f, tx + tw, rym + th * 0.5f,
                  dragging ? 1.0f : 0.86f,
                  dragging ? 0.92f : 0.92f,
                  dragging ? 0.45f : 0.98f, 1.0f);

        // Numeric setting readout
        char vbuf[24];
        std::snprintf(vbuf, sizeof vbuf, "%.3f", gval);
        draw_text(col_val_x, rym - lbl_fs * 0.42f, lbl_fs, vbuf, 0.88f, 0.94f, 0.98f);

        // Audition [TEST] button on flight-phase / transient channels
        if (dso::CabinAudio::channel_has_test(ch)) {
            const float bh = row_h * 0.68f;
            m_test_rects[i] = {col_tst_x, rym - bh * 0.5f, col_tst_x + col_tst_w, rym + bh * 0.5f};
            const bool active = audio.is_test_active(ch);
            fill_rect(m_test_rects[i].x0, m_test_rects[i].y0,
                      m_test_rects[i].x1, m_test_rects[i].y1,
                      active ? 0.68f : 0.14f,
                      active ? 0.22f : 0.24f,
                      active ? 0.18f : 0.30f, 0.95f);
            stroke_rect(m_test_rects[i].x0, m_test_rects[i].y0,
                        m_test_rects[i].x1, m_test_rects[i].y1,
                        active ? 1.0f : 0.42f,
                        active ? 0.48f : 0.58f,
                        active ? 0.40f : 0.68f, 0.95f);
            const char *tlbl = active ? "STOP" : "TEST";
            const float tfs = lbl_fs * 0.88f;
            draw_text(m_test_rects[i].x0 + (col_tst_w - text_width(tfs, tlbl)) * 0.5f,
                      rym - tfs * 0.42f, tfs, tlbl, 0.96f, 0.96f, 0.96f);
        } else {
            m_test_rects[i] = {0, 0, 0, 0};
        }
    }

    // Footer: dynamic pressure readout + utility buttons
    fill_rect(x0 + 1, y0 + 1, x1 - 1, body_y0, 0.07f, 0.09f, 0.12f, 0.95f);
    glColor4f(0.30f, 0.42f, 0.52f, 0.8f);
    glBegin(GL_LINES);
      glVertex2f(x0 + 2, body_y0);
      glVertex2f(x1 - 2, body_y0);
    glEnd();

    const float f_fs = std::max(8.5f, foot_h * 0.19f);
    const double q_psf = audio.dynamic_pressure_pa() * 0.020885434;
    char tbuf[96];
    std::snprintf(tbuf, sizeof tbuf, "MET %+6.1fs  Q:%5.1f PSF (%4.1f kPa)  M %.2f%s",
                  met_sec, q_psf, audio.dynamic_pressure_pa() / 1000.0,
                  audio.mach_number(),
                  audio.is_ready() ? "" : " [NO AUD]");
    draw_text(x0 + 14.0f, body_y0 - foot_h * 0.34f, f_fs, tbuf, 0.70f, 0.82f, 0.88f);

    const float btn_h  = foot_h * 0.42f;
    const float btn_y0 = y0 + 6.0f;
    const float btn_y1 = btn_y0 + btn_h;
    const float gap    = 8.0f;
    const float bw     = (pw - 28.0f - 3.0f * gap) / 4.0f;

    auto draw_btn = [&](int idx, Rect &rc, const char *lbl, bool hi) {
        rc = {x0 + 14.0f + idx * (bw + gap), btn_y0,
              x0 + 14.0f + idx * (bw + gap) + bw, btn_y1};
        fill_rect(rc.x0, rc.y0, rc.x1, rc.y1,
                  hi ? 0.62f : 0.15f, hi ? 0.22f : 0.22f, hi ? 0.18f : 0.28f, 0.95f);
        stroke_rect(rc.x0, rc.y0, rc.x1, rc.y1,
                    hi ? 0.98f : 0.44f, hi ? 0.45f : 0.58f, hi ? 0.40f : 0.68f, 0.95f);
        draw_text(rc.x0 + (bw - text_width(f_fs, lbl)) * 0.5f,
                  rc.y0 + (btn_h - f_fs) * 0.42f, f_fs, lbl, 0.95f, 0.97f, 1.0f);
    };
    draw_btn(0, m_btn_mute,  audio.is_muted() ? "UNMUTE" : "MUTE", audio.is_muted());
    draw_btn(1, m_btn_stop,  "STOP TESTS", false);
    draw_btn(2, m_btn_reset, "DEFAULTS",   false);
    draw_btn(3, m_btn_log,   "LOG VALUES", false);

    glMatrixMode(GL_PROJECTION); glPopMatrix();
    glMatrixMode(GL_MODELVIEW);  glPopMatrix();
    glPopAttrib();
    glViewport(saved_vp[0], saved_vp[1], saved_vp[2], saved_vp[3]);
}

void AudioMixerUI::apply_slider_x(int ch_idx, float gl_x, dso::CabinAudio &audio) const {
    if (ch_idx < 0 || ch_idx >= static_cast<int>(dso::CabinChannel::Count)) return;
    const Rect &r = m_slider_rects[ch_idx];
    const float sx0 = r.x0 + 6.0f;
    const float sx1 = r.x1 - 6.0f;
    const float frac = std::max(0.0f, std::min(1.0f, (gl_x - sx0) / std::max(1.0f, sx1 - sx0)));
    const auto ch = static_cast<dso::CabinChannel>(ch_idx);
    audio.gains()[ch] = frac * dso::CabinAudio::channel_max(ch);
    if (ch == dso::CabinChannel::Master || ch == dso::CabinChannel::DskyRelays) {
        sync_dsky_relay_gain(audio);
    }
}

bool AudioMixerUI::on_mouse(int button, int state, int mx, int my, dso::CabinAudio &audio) {
    if (!m_visible || button != GLUT_LEFT_BUTTON) return false;
    const float gx = static_cast<float>(mx);
    const float gy = static_cast<float>(m_win_h - my);

    if (state == GLUT_UP) {
        if (m_drag_channel >= 0) {
            m_drag_channel = -1;
            return true;
        }
        return m_panel.contains(gx, gy);
    }

    if (!m_panel.contains(gx, gy)) return false;

    if (m_btn_close.contains(gx, gy)) {
        set_visible(false);
        return true;
    }
    if (m_btn_mute.contains(gx, gy)) {
        audio.set_muted(!audio.is_muted());
        sync_dsky_relay_gain(audio);
        return true;
    }
    if (m_btn_stop.contains(gx, gy)) {
        audio.stop_all_tests();
        return true;
    }
    if (m_btn_reset.contains(gx, gy)) {
        audio.gains().reset_defaults();
        sync_dsky_relay_gain(audio);
        return true;
    }
    if (m_btn_log.contains(gx, gy)) {
        audio.log_gains();
        return true;
    }

    constexpr int kN = static_cast<int>(dso::CabinChannel::Count);
    for (int i = 0; i < kN; ++i) {
        if (m_slider_rects[i].contains(gx, gy)) {
            m_drag_channel = i;
            apply_slider_x(i, gx, audio);
            return true;
        }
        if (m_test_rects[i].x1 > m_test_rects[i].x0 && m_test_rects[i].contains(gx, gy)) {
            const auto ch = static_cast<dso::CabinChannel>(i);
            if (ch == dso::CabinChannel::DskyRelays) {
                sync_dsky_relay_gain(audio);
                dsky_click::trigger_test();
            } else {
                audio.trigger_test(ch);
            }
            return true;
        }
    }
    return true;
}

bool AudioMixerUI::on_motion(int mx, int my, dso::CabinAudio &audio) {
    (void)my;
    if (!m_visible || m_drag_channel < 0) return false;
    apply_slider_x(m_drag_channel, static_cast<float>(mx), audio);
    return true;
}

}  // namespace dskymatic
