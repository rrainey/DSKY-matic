#pragma once

/*
 * Interactive OpenGL Audio Mixer overlay for dskymatic-studio.
 *
 * Toggled with 'a' / 'A'.  Renders over the right-hand overview region so the
 * DSKY and FDAI remain visible and clickable while experimentally tuning all
 * Apollo CM cabin sound channel levels, auditioning transient/flight-phase
 * sounds, and logging tuned settings to stderr.
 */

namespace dso { class CabinAudio; }

namespace dskymatic {

class AudioMixerUI {
public:
    AudioMixerUI() = default;

    void set_visible(bool v);
    bool visible() const { return m_visible; }
    void toggle() { set_visible(!m_visible); }

    /** Render the mixer overlay in pixel coordinates inside the given window.
     *  Panel occupies a clean rectangle inside the right-hand overview region
     *  (px_x, px_y, px_w, px_h in OpenGL bottom-left pixel coordinates). */
    void render(int px_x, int px_y, int px_w, int px_h,
                int win_w, int win_h,
                double met_sec,
                const dso::CabinAudio &audio);

    /** Handle GLUT mouse button press/release (mx, my in GLUT top-left coords).
     *  Returns true if the click was consumed by the mixer UI. */
    bool on_mouse(int button, int state, int mx, int my, dso::CabinAudio &audio);

    /** Handle GLUT active mouse drag (mx, my in GLUT top-left coords).
     *  Returns true if a slider drag is active. */
    bool on_motion(int mx, int my, dso::CabinAudio &audio);

private:
    struct Rect {
        float x0, y0, x1, y1;  // OpenGL bottom-left pixel coordinates
        bool contains(float x, float y) const {
            return x >= x0 && x <= x1 && y >= y0 && y <= y1;
        }
    };

    bool m_visible = false;
    int  m_win_h   = 800;
    Rect m_panel   = {0, 0, 0, 0};

    static constexpr int kMaxChannels = 16;

    int  m_drag_channel = -1;
    Rect m_slider_rects[kMaxChannels] = {};
    Rect m_test_rects[kMaxChannels]   = {};
    Rect m_btn_mute  = {};
    Rect m_btn_stop  = {};
    Rect m_btn_reset = {};
    Rect m_btn_log   = {};
    Rect m_btn_close = {};

    void apply_slider_x(int ch_idx, float gl_x, dso::CabinAudio &audio) const;
};

}  // namespace dskymatic
