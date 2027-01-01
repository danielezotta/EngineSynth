// OpenGL for the app's window and its pictures: the context, an offscreen target, text and flat shapes.
#pragma once
#include <windows.h>

#include <GL/gl.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#pragma comment(lib, "opengl32.lib")

namespace gl {

struct Color { float r, g, b, a = 1; };
inline Color Hex(unsigned rgb, float a = 1) { return {(rgb >> 16 & 255) / 255.0f, (rgb >> 8 & 255) / 255.0f, (rgb & 255) / 255.0f, a}; }
inline Color Mix(Color a, Color b, float t) { return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t}; }
inline void Set(Color c) { glColor4f(c.r, c.g, c.b, c.a); }

struct Rect {
    float x = 0, y = 0, w = 0, h = 0;
    bool Has(float px, float py) const { return px >= x && px < x + w && py >= y && py < y + h; }
    float Right() const { return x + w; }
    float Bottom() const { return y + h; }
};

inline void Fill(Rect r, Color c)
{
    Set(c);
    glRectf(r.x, r.y, r.Right(), r.Bottom());
}
inline void Round(Rect r, float radius, Color c)
{
    radius = std::min({radius, r.w / 2, r.h / 2});
    if (radius < 0.5f) { Fill(r, c); return; }
    Set(c);
    glBegin(GL_POLYGON);
    const float cx[] = {r.Right() - radius, r.x + radius, r.x + radius, r.Right() - radius};
    const float cy[] = {r.Bottom() - radius, r.Bottom() - radius, r.y + radius, r.y + radius};
    for (int k = 0; k < 4; ++k) for (int i = 0; i <= 6; ++i) {
        const float a = (k + i / 6.0f) * 1.5707963f;
        glVertex2f(cx[k] + radius * std::cos(a), cy[k] + radius * std::sin(a));
    }
    glEnd();
}

// One face at one size, as a texture of its Latin letters.
class Font {
    GLuint texture_ = 0;
    int size_ = 0, height_ = 0;
    struct Glyph { float u = 0, v = 0; int width = 0, advance = 0; } glyph_[256];
    static constexpr int kPad = 2;

public:
    void Make(int pixels, int weight, const wchar_t* face)
    {
        if (texture_) glDeleteTextures(1, &texture_);
        size_ = pixels <= 20 ? 256 : pixels <= 44 ? 512 : 1024;
        BITMAPINFO info = {{sizeof(BITMAPINFOHEADER), size_, -size_, 1, 32}};
        void* bits = nullptr;
        HDC dc = CreateCompatibleDC(nullptr);
        HBITMAP bitmap = CreateDIBSection(dc, &info, DIB_RGB_COLORS, &bits, nullptr, 0);
        HFONT font = CreateFontW(-pixels, 0, 0, 0, weight, 0, 0, 0, DEFAULT_CHARSET, 0, 0, ANTIALIASED_QUALITY, 0, face);
        HGDIOBJ oldBitmap = SelectObject(dc, bitmap), oldFont = SelectObject(dc, font);
        SetTextColor(dc, RGB(255, 255, 255));
        SetBkMode(dc, TRANSPARENT);
        TEXTMETRICW metric;
        GetTextMetricsW(dc, &metric);
        height_ = metric.tmHeight;
        int x = 0, y = 0;
        for (int c = 32; c < 256; ++c) {
            if (c > 126 && c < 160) continue;
            const wchar_t letter = (wchar_t)c;
            SIZE extent;
            GetTextExtentPoint32W(dc, &letter, 1, &extent);
            const int width = extent.cx + 2 * kPad;
            if (x + width > size_) { x = 0; y += height_ + 1; }
            if (y + height_ > size_) break;
            TextOutW(dc, x + kPad, y, &letter, 1);
            glyph_[c] = {(float)x, (float)y, width, extent.cx};
            x += width;
        }
        GdiFlush();
        std::vector<unsigned char> alpha((size_t)size_ * size_);
        for (size_t i = 0; i < alpha.size(); ++i) alpha[i] = ((unsigned char*)bits)[4 * i + 1];
        glGenTextures(1, &texture_);
        glBindTexture(GL_TEXTURE_2D, texture_);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_ALPHA, size_, size_, 0, GL_ALPHA, GL_UNSIGNED_BYTE, alpha.data());
        SelectObject(dc, oldBitmap); SelectObject(dc, oldFont);
        DeleteObject(bitmap); DeleteObject(font); DeleteDC(dc);
    }
    int Height() const { return height_; }
    float Width(const std::wstring& s) const { float w = 0; for (wchar_t c : s) w += glyph_[c & 255].advance; return w; }
    // The top left corner of the text; returns where it ends.
    float Draw(float x, float y, const std::wstring& s, Color c) const
    {
        x = std::round(x); y = std::round(y);
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, texture_);
        Set(c);
        glBegin(GL_QUADS);
        for (wchar_t letter : s) {
            const Glyph& g = glyph_[letter & 255];
            const float u0 = g.u / size_, u1 = (g.u + g.width) / size_, v0 = g.v / size_, v1 = (g.v + height_) / size_, x0 = x - kPad;
            glTexCoord2f(u0, v0); glVertex2f(x0, y);
            glTexCoord2f(u1, v0); glVertex2f(x0 + g.width, y);
            glTexCoord2f(u1, v1); glVertex2f(x0 + g.width, y + height_);
            glTexCoord2f(u0, v1); glVertex2f(x0, y + height_);
            x += g.advance;
        }
        glEnd();
        glDisable(GL_TEXTURE_2D);
        return x;
    }
};

struct Fonts {
    Font small, body, head, big;
    void Make(float scale)
    {
        small.Make((int)std::lround(12 * scale), FW_NORMAL, L"Segoe UI");
        body.Make((int)std::lround(14 * scale), FW_NORMAL, L"Segoe UI");
        head.Make((int)std::lround(14 * scale), FW_SEMIBOLD, L"Segoe UI");
        big.Make((int)std::lround(38 * scale), FW_LIGHT, L"Segoe UI");
    }
};

// A flat drawing area in pixels, origin at the top left.
inline void Flat(int width, int height)
{
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); glOrtho(0, width, height, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    glDisable(GL_LIGHTING); glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

// A context on a window, with 4x multisampling where the driver has it, in step with the screen.
class Context {
    HWND window_ = nullptr;
    HDC dc_ = nullptr;
    HGLRC gl_ = nullptr;

    static PIXELFORMATDESCRIPTOR Format()
    {
        PIXELFORMATDESCRIPTOR f = {sizeof(f), 1, PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER, PFD_TYPE_RGBA, 32};
        f.cDepthBits = 24;
        return f;
    }
    static int Multisampled(HDC dc)
    {
        // The choice needs a context first, on another window: a window's format is set once.
        HWND probe = CreateWindowExW(0, L"STATIC", L"", WS_POPUP, 0, 0, 1, 1, nullptr, nullptr, GetModuleHandleW(nullptr), nullptr);
        HDC probeDc = GetDC(probe);
        PIXELFORMATDESCRIPTOR f = Format();
        SetPixelFormat(probeDc, ChoosePixelFormat(probeDc, &f), &f);
        HGLRC gl = wglCreateContext(probeDc);
        int format = 0;
        if (gl && wglMakeCurrent(probeDc, gl)) {
            using Choose = BOOL(WINAPI*)(HDC, const int*, const float*, UINT, int*, UINT*);
            if (auto choose = (Choose)wglGetProcAddress("wglChoosePixelFormatARB")) {
                const int want[] = {0x2001, 1, 0x2010, 1, 0x2011, 1, 0x2013, 0x202B, 0x2014, 32, 0x2022, 24, 0x2041, 1, 0x2042, 4, 0};
                UINT count = 0;
                if (!choose(dc, want, nullptr, 1, &format, &count) || !count) format = 0;
            }
            wglMakeCurrent(nullptr, nullptr);
        }
        if (gl) wglDeleteContext(gl);
        ReleaseDC(probe, probeDc);
        DestroyWindow(probe);
        return format;
    }

public:
    explicit Context(HWND window) : window_(window), dc_(GetDC(window))
    {
        PIXELFORMATDESCRIPTOR f = Format();
        const int best = Multisampled(dc_);
        if (!(best && SetPixelFormat(dc_, best, &f)) && !SetPixelFormat(dc_, ChoosePixelFormat(dc_, &f), &f)) return;
        gl_ = wglCreateContext(dc_);
        if (!Begin()) return;
        using Swap = BOOL(WINAPI*)(int);
        const int refresh = GetDeviceCaps(dc_, VREFRESH);   // some 60 pictures a second on any screen: more only cost
        if (auto swap = (Swap)wglGetProcAddress("wglSwapIntervalEXT")) swap(std::max(1, (int)(refresh / 60.0 + 0.5)));
    }
    ~Context()
    {
        if (gl_) { wglMakeCurrent(nullptr, nullptr); wglDeleteContext(gl_); }
        ReleaseDC(window_, dc_);
    }
    Context(const Context&) = delete;
    Context& operator=(const Context&) = delete;
    bool Begin() { return gl_ && wglMakeCurrent(dc_, gl_); }
    void Present() { SwapBuffers(dc_); }
};

// Draws into memory instead of the window; bottom-up BGRA rows, as a BMP holds them.
class Offscreen {
    using Gen = void(APIENTRY*)(GLsizei, GLuint*);
    using Bind = void(APIENTRY*)(GLenum, GLuint);
    using Storage = void(APIENTRY*)(GLenum, GLsizei, GLenum, GLsizei, GLsizei);
    using Attach = void(APIENTRY*)(GLenum, GLenum, GLenum, GLuint);
    using Blit = void(APIENTRY*)(GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum);
    Bind bind_ = nullptr;
    Blit blit_ = nullptr;
    GLuint target_[2] = {};
    int width_, height_;

public:
    Offscreen(int width, int height) : width_(width), height_(height)
    {
        auto gen = (Gen)wglGetProcAddress("glGenFramebuffers"), genBuffers = (Gen)wglGetProcAddress("glGenRenderbuffers");
        auto bindBuffer = (Bind)wglGetProcAddress("glBindRenderbuffer");
        auto storage = (Storage)wglGetProcAddress("glRenderbufferStorageMultisample");
        auto attach = (Attach)wglGetProcAddress("glFramebufferRenderbuffer");
        auto bind = (Bind)wglGetProcAddress("glBindFramebuffer");
        blit_ = (Blit)wglGetProcAddress("glBlitFramebuffer");
        if (!gen || !genBuffers || !bindBuffer || !storage || !attach || !bind || !blit_) return;
        GLuint buffer[3];
        gen(2, target_);
        genBuffers(3, buffer);
        for (int i = 0; i < 3; ++i) {   // multisampled colour and depth, then the plain colour they resolve into
            bindBuffer(0x8D41, buffer[i]);
            storage(0x8D41, i < 2 ? 4 : 0, i == 1 ? 0x81A6 : 0x8058, width, height);
            bind(0x8D40, target_[i / 2]);
            attach(0x8D40, i == 1 ? 0x8D00 : 0x8CE0, 0x8D41, buffer[i]);
        }
        bind_ = bind;
    }
    bool Ok() const { return bind_ != nullptr; }
    void Begin() { bind_(0x8D40, target_[0]); }
    std::vector<unsigned char> Read()
    {
        bind_(0x8CA8, target_[0]); bind_(0x8CA9, target_[1]);
        blit_(0, 0, width_, height_, 0, 0, width_, height_, GL_COLOR_BUFFER_BIT, GL_NEAREST);
        bind_(0x8CA8, target_[1]);
        return Pixels(width_, height_);
    }
    static std::vector<unsigned char> Pixels(int width, int height)
    {
        std::vector<unsigned char> pixels((size_t)width * height * 4);
        glReadPixels(0, 0, width, height, 0x80E1, GL_UNSIGNED_BYTE, pixels.data());
        return pixels;
    }
};

inline bool WriteBmp(const std::wstring& path, int width, int height, const std::vector<unsigned char>& pixels)
{
    BITMAPFILEHEADER file = {0x4D42, (DWORD)(54 + pixels.size()), 0, 0, 54};
    BITMAPINFOHEADER info = {40, width, height, 1, 32};
    FILE* f = nullptr;
    if (_wfopen_s(&f, path.c_str(), L"wb") || !f) return false;
    const bool ok = fwrite(&file, 14, 1, f) == 1 && fwrite(&info, 40, 1, f) == 1 && fwrite(pixels.data(), 1, pixels.size(), f) == pixels.size();
    return fclose(f) == 0 && ok;
}

} // namespace gl
