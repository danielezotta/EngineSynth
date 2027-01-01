// The app's controls, drawn and answered in one pass over each frame. Tab moves between them, arrows and Enter work them.
#pragma once
#include "Gl.h"

namespace ui {

using gl::Color;
using gl::Hex;
using gl::Rect;

namespace look {
inline const Color ink = Hex(0xE9EEF5), dim = Hex(0x9AA8B8), faint = Hex(0x5D6B7C);
inline const Color panel = Hex(0x131A24, 0.96f), raised = Hex(0x1E2834), hover = Hex(0x283545), line = Hex(0x2A3646);
inline const Color accent = Hex(0xFF8F4A), onAccent = Hex(0x1A1009), focus = Hex(0x8EC5FF), warn = Hex(0xFFC857);
}

// What the window has seen since the last frame.
struct Input {
    float x = -1, y = -1, wheel = 0;
    bool down = false, pressed = false, released = false, twice = false;
    int step = 0;             // arrow keys on the control with the focus
    bool enter = false;
    int tab = 0;
};

class Ui {
public:
    Input in;
    gl::Fonts fonts;
    float scale = 1;
    bool busy = false;        // the mouse belongs to a control

    float S(float v) const { return std::round(v * scale); }
    void Begin()
    {
        next_ = 0;
        busy = active_ >= 0;
        if (in.pressed) focus_ = -1;
    }
    void End()
    {
        if (in.tab && next_) focus_ = focus_ < 0 ? (in.tab > 0 ? 0 : next_ - 1) : (focus_ + in.tab + next_) % next_;
        if (in.released) active_ = -1;
        if (!in.down) active_ = -1;
        in.pressed = in.released = in.twice = in.enter = false;
        in.wheel = 0; in.step = in.tab = 0;
    }
    void ClearFocus() { focus_ = -1; }
    bool Focused() const { return focus_ >= 0; }
    // An area whose clicks are not the scene's.
    void Cover(Rect r) { if (r.Has(in.x, in.y)) busy = true; }

    void Text(float x, float y, const std::wstring& s, Color c = look::ink) { fonts.body.Draw(x, y, s, c); }
    void Small(float x, float y, const std::wstring& s, Color c = look::dim) { fonts.small.Draw(x, y, s, c); }
    void Head(float x, float y, const std::wstring& s) { fonts.head.Draw(x, y, s, look::ink); }
    static float Middle(Rect r, const gl::Font& f) { return r.y + (r.h - f.Height()) / 2; }
    // Cut to the width it has.
    std::wstring Fit(std::wstring s, float width, const gl::Font& f) const
    {
        if (f.Width(s) <= width) return s;
        while (!s.empty() && f.Width(s + L"...") > width) s.pop_back();
        return s + L"...";
    }

    bool Button(Rect r, const std::wstring& label, bool lit = false, bool enabled = true)
    {
        const State s = Take(r, enabled);
        gl::Round(r, S(6), lit ? look::accent : s.hot && enabled ? look::hover : look::raised);
        Ring(r, s);
        const std::wstring shown = Fit(label, r.w - S(12), fonts.body);
        fonts.body.Draw(r.x + (r.w - fonts.body.Width(shown)) / 2, Middle(r, fonts.body), shown, lit ? look::onAccent : enabled ? look::ink : look::faint);
        return s.clicked;
    }
    // One of several, side by side. Returns the one chosen.
    int Choice(Rect r, const std::vector<std::wstring>& names, int current, bool enabled = true)
    {
        gl::Round(r, S(6), look::raised);
        const float w = r.w / names.size();
        for (int i = 0; i < (int)names.size(); ++i) {
            const Rect one{r.x + i * w, r.y, w, r.h};
            const State s = Take(one, enabled);
            if (i == current) gl::Round({one.x + S(2), one.y + S(2), one.w - S(4), one.h - S(4)}, S(5), enabled ? look::accent : look::hover);
            else if (s.hot && enabled) gl::Round({one.x + S(2), one.y + S(2), one.w - S(4), one.h - S(4)}, S(5), look::hover);
            Ring(one, s);
            const std::wstring shown = Fit(names[i], one.w - S(6), fonts.small);
            fonts.small.Draw(one.x + (one.w - fonts.small.Width(shown)) / 2, Middle(one, fonts.small), shown,
                             !enabled ? look::faint : i == current ? look::onAccent : look::ink);
            if (s.clicked) current = i;
        }
        return current;
    }
    // A row of a list.
    bool Row(Rect r, const std::wstring& label, bool chosen, const std::wstring& note = L"")
    {
        const State s = Take(r, true);
        if (chosen || s.hot) gl::Round(r, S(6), chosen ? look::raised : Hex(0x1A2330));
        if (chosen) gl::Round({r.x, r.y + S(6), S(3), r.h - S(12)}, S(2), look::accent);
        Ring(r, s);
        const float noteWidth = note.empty() ? 0 : fonts.small.Width(note) + S(8);
        fonts.body.Draw(r.x + S(12), Middle(r, fonts.body), Fit(label, r.w - S(20) - noteWidth, fonts.body), chosen ? look::ink : look::dim);
        if (!note.empty()) fonts.small.Draw(r.Right() - noteWidth, Middle(r, fonts.small), note, look::faint);
        return s.clicked;
    }
    bool Toggle(Rect r, const std::wstring& label, bool& on, bool enabled = true)
    {
        const State s = Take(r, enabled);
        if (s.clicked) on = !on;
        const Rect box{r.x, r.y + (r.h - S(16)) / 2, S(28), S(16)};
        gl::Round(box, S(8), on && enabled ? look::accent : s.hot && enabled ? look::hover : look::raised);
        const float knob = S(10);
        gl::Round({on ? box.Right() - knob - S(3) : box.x + S(3), box.y + S(3), knob, knob}, knob / 2, on && enabled ? look::onAccent : look::dim);
        Ring(box, s);
        fonts.body.Draw(box.Right() + S(8), Middle(r, fonts.body), Fit(label, r.w - box.w - S(8), fonts.body), enabled ? look::ink : look::faint);
        return s.clicked;
    }
    // Label and value over a track. step: what an arrow key moves it by.
    bool Slider(Rect r, const std::wstring& label, const std::wstring& shown, float& value, float lo, float hi, float step, bool enabled = true)
    {
        const float track = r.Bottom() - S(9), grab = S(7);
        const State s = Take(r, enabled);
        const float before = value;
        if (s.held) value = lo + (hi - lo) * std::clamp((in.x - r.x - grab) / (r.w - 2 * grab), 0.0f, 1.0f);
        if (s.focused && enabled) value = std::clamp(value + in.step * step, lo, hi);
        if (step >= 1 && value != before) value = std::round(value / step) * step;
        const float at = r.x + grab + (r.w - 2 * grab) * std::clamp((value - lo) / (hi - lo), 0.0f, 1.0f);
        fonts.body.Draw(r.x, r.y, label, enabled ? look::dim : look::faint);
        fonts.body.Draw(r.Right() - fonts.body.Width(shown), r.y, shown, enabled ? look::ink : look::faint);
        gl::Round({r.x, track - S(2), r.w, S(4)}, S(2), look::raised);
        gl::Round({r.x, track - S(2), at - r.x, S(4)}, S(2), enabled ? look::accent : look::faint);
        gl::Round({at - grab, track - grab, 2 * grab, 2 * grab}, grab, !enabled ? look::faint : s.held || s.hot ? look::ink : Hex(0xC9D3DF));
        Ring({at - grab, track - grab, 2 * grab, 2 * grab}, s);
        return value != before;
    }
    // A source's level with its switch.
    bool Source(Rect r, const std::wstring& name, float db, float peakDb, bool& on, Color c)
    {
        const State s = Take(r, true);
        if (s.clicked) on = !on;
        if (s.hot) gl::Round({r.x - S(6), r.y, r.w + S(12), r.h}, S(5), Hex(0x1A2330));
        const Color shade = on ? c : look::faint;
        const float dot = S(8), left = r.x + S(16), meter = r.x + S(98);
        if (on) gl::Round({r.x, r.y + (r.h - dot) / 2, dot, dot}, dot / 2, shade);
        else gl::Round({r.x + S(1), r.y + r.h / 2 - S(1), dot - S(2), S(2)}, 1, shade);
        fonts.body.Draw(left, Middle(r, fonts.body), name, on ? look::ink : look::faint);
        const Rect bar{meter, r.y + r.h / 2 - S(3), r.Right() - meter, S(6)};
        gl::Round(bar, S(3), look::raised);
        const auto share = [](float v) { return std::clamp((v + 60) / 60, 0.0f, 1.0f); };
        if (on && share(db) > 0) gl::Round({bar.x, bar.y, std::max(bar.w * share(db), bar.h), bar.h}, S(3), shade);
        if (on && share(peakDb) > 0) gl::Fill({bar.x + bar.w * share(peakDb) - S(2), bar.y, S(2), bar.h}, look::ink);
        Ring(r, s);
        return s.clicked;
    }

private:
    int next_ = 0, active_ = -1, focus_ = -1;
    struct State { bool hot, held, clicked, focused; };
    State Take(Rect r, bool enabled)
    {
        const int id = next_++;
        const bool over = r.Has(in.x, in.y);
        if (over) busy = true;
        if (enabled && over && in.pressed) active_ = id;
        const bool clicked = enabled && ((active_ == id && in.released && over) || (focus_ == id && in.enter));
        return {over && (active_ < 0 || active_ == id), enabled && active_ == id, clicked, focus_ == id};
    }
    void Ring(Rect r, const State& s) const
    {
        if (!s.focused) return;
        gl::Set(look::focus);
        glLineWidth(2);
        glBegin(GL_LINE_LOOP);
        glVertex2f(r.x - 2, r.y - 2); glVertex2f(r.Right() + 2, r.y - 2); glVertex2f(r.Right() + 2, r.Bottom() + 2); glVertex2f(r.x - 2, r.Bottom() + 2);
        glEnd();
    }
};

} // namespace ui
