// libfpv - Betaflight OSD rendering.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "osd/osd.h"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <string>

#include "util/fs.h"
#include "util/log.h"
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_NO_STDIO  // fonts are read with libfpv's UTF-8 path helpers
#include "stb/stb_image.h"
#if defined(LIBFPV_FONTS_EXTERNAL)
#include "util/platform.h"
#else
#include "util/embedded.h"
#endif

namespace fpv {

bool parseMcmFont(const char *text, size_t size, std::vector<uint8_t> &rgba, int atlasW, int xOffset) {
    std::vector<uint8_t> bytes;
    bytes.reserve(256 * 64);
    size_t i = 0;
    // skip header line
    while (i < size && text[i] != '\n') i++;
    while (i < size && bytes.size() < 256 * 64) {
        while (i < size && (text[i] == '\n' || text[i] == '\r' || text[i] == ' ')) i++;
        if (i + 8 > size) break;
        uint8_t b = 0;
        for (int k = 0; k < 8; k++) {
            char c = text[i + k];
            if (c != '0' && c != '1') return false;
            b = (uint8_t)((b << 1) | (c == '1'));
        }
        bytes.push_back(b);
        i += 8;
    }
    if (bytes.size() < 256 * 64) return false;
    for (int g = 0; g < 256; g++) {
        int gx = (g % 16) * OsdRenderer::kGlyphW + xOffset, gy = (g / 16) * OsdRenderer::kGlyphH;
        for (int p = 0; p < OsdRenderer::kGlyphW * OsdRenderer::kGlyphH; p++) {
            uint8_t byte = bytes[g * 64 + p / 4];
            int v = (byte >> (6 - 2 * (p % 4))) & 3;
            int px = gx + p % OsdRenderer::kGlyphW, py = gy + p / OsdRenderer::kGlyphW;
            uint8_t *o = &rgba[((size_t)py * atlasW + px) * 4];
            if (v == 0) {  // black (outline)
                o[0] = o[1] = o[2] = 0;
                o[3] = 255;
            } else if (v == 2) {  // white
                o[0] = o[1] = o[2] = 255;
                o[3] = 255;
            } else {  // transparent
                o[0] = o[1] = o[2] = o[3] = 0;
            }
        }
    }
    return true;
}

bool loadFontSheet(const std::string &bytes, FontFile kind, OsdRenderer::Sheet &out, std::string &error) {
    OsdRenderer::Sheet s;
    if (kind == FontFile::Png) {
        int w = 0, h = 0, n = 0;
        uint8_t *px = stbi_load_from_memory((const stbi_uc *)bytes.data(), (int)bytes.size(), &w, &h, &n, 4);
        if (!px) {
            error = std::string("not a readable PNG: ") + stbi_failure_reason();
            return false;
        }
        s.rgba.assign(px, px + (size_t)w * h * 4);
        stbi_image_free(px);
        s.w = w;
        s.h = h;
        // 256 glyphs of 2:3 cells, one per row (DJI O3 sheets)
        s.glyphH = h / 256;
        s.glyphW = s.glyphH * 2 / 3;
        if (h % 256 || s.glyphH < 3 || s.glyphW > w) {
            error = "expected 256 rows of 2:3 glyphs, got " + std::to_string(w) + "x" + std::to_string(h);
            return false;
        }
    } else if (kind == FontFile::WtfosBin) {
        // WTFOS msp-osd: raw RGBA, 256 glyphs of 36 x 54 (SD) or 24 x 36 (HD)
        const size_t sd = 256u * 36 * 54 * 4, hd = 256u * 24 * 36 * 4;
        if (bytes.size() != sd && bytes.size() != hd) {
            error = "expected a WTFOS font of " + std::to_string(sd) + " or " + std::to_string(hd) + " bytes, got " +
                    std::to_string(bytes.size());
            return false;
        }
        s.glyphW = bytes.size() == sd ? 36 : 24;
        s.glyphH = bytes.size() == sd ? 54 : 36;
        s.w = s.glyphW;
        s.h = s.glyphH * 256;
        s.rgba.assign(bytes.begin(), bytes.end());
    } else {
        s.glyphW = OsdRenderer::kGlyphW;
        s.glyphH = OsdRenderer::kGlyphH;
        s.w = s.glyphW * 16;
        s.h = s.glyphH * 16;
        s.grid16 = true;
        s.rgba.assign((size_t)s.w * s.h * 4, 0);
        if (!parseMcmFont(bytes.data(), bytes.size(), s.rgba, s.w, 0)) {
            error = "not a MAX7456 .mcm font";
            return false;
        }
    }
    out = std::move(s);
    return true;
}

bool OsdRenderer::loadPackage(const std::string &dirUtf8, std::string &error) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path dir = pathFromUtf8(dirUtf8);
    if (!fs::is_directory(dir, ec)) {
        error = "no folder " + dirUtf8;
        return false;
    }
    // Best file for each look: for HD the O3 sheet (DJI's HD goggles), then
    // msp-osd's (WTFOS 0.12+) font_<fc>_hd.png, Walksnail's *_24.png, the
    // older WTFOS .bin, the generic HD sheet; for analog the SD sheet, then
    // font_<fc>.png, *_36.png, the older .bin, a Betaflight .mcm.
    fs::path hd[5], sd[5];
    for (const auto &e : fs::directory_iterator(dir, ec)) {
        if (!e.is_regular_file(ec)) continue;
        std::string n = pathToUtf8(e.path().filename());
        std::transform(n.begin(), n.end(), n.begin(), [](unsigned char c) { return (char)std::tolower(c); });
        auto ends = [&](const char *x) {
            size_t k = std::strlen(x);
            return n.size() >= k && n.compare(n.size() - k, k, x) == 0;
        };
        const bool msp = n.rfind("font", 0) == 0 && ends(".png");  // font.png, font_btfl.png, font_btfl_hd.png
        if (ends("_o3.png")) hd[0] = e.path();
        else if (msp && ends("_hd.png")) hd[1] = e.path();
        else if (ends("_24.png")) hd[2] = e.path();
        else if (n == "font_bf_hd.bin") hd[3] = e.path();
        else if (ends("_hd.png")) hd[4] = e.path();
        else if (ends("_sd.png")) sd[0] = e.path();
        else if (msp) sd[1] = e.path();
        else if (ends("_36.png")) sd[2] = e.path();
        else if (n == "font_bf.bin") sd[3] = e.path();
        else if (ends(".mcm")) sd[4] = e.path();
    }
    auto load = [&](const fs::path *candidates, Sheet &out) {
        for (int i = 0; i < 5; i++) {
            std::string bytes, err;
            if (candidates[i].empty() || !readTextFile(candidates[i], bytes)) continue;
            std::string ext = pathToUtf8(candidates[i].extension());
            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return (char)std::tolower(c); });
            FontFile kind = ext == ".png" ? FontFile::Png : ext == ".mcm" ? FontFile::Mcm : FontFile::WtfosBin;
            if (loadFontSheet(bytes, kind, out, err)) return true;
            FPV_LOGW("OSD font %s skipped: %s", pathToUtf8(candidates[i]).c_str(), err.c_str());
        }
        return false;
    };
    Sheet newHd, newSd;
    bool anyHd = load(hd, newHd), anySd = load(sd, newSd);
    if (!anyHd && !anySd) {
        error = "no usable OSD font (font_<fc>.png, font_<fc>_hd.png, *_24.png, *_36.png, *_SD.png, *_HD.png, *_O3.png, "
                "font_bf.bin, font_bf_hd.bin, *.mcm) in " + dirUtf8;
        return false;
    }
    m_hd = std::move(newHd);
    m_sd = std::move(newSd);
    m_sheetRevision++;
    m_data = nullptr;
    FPV_LOGI("OSD font %s: HD %dx%d, SD %dx%d glyphs", dirUtf8.c_str(), m_hd.glyphW, m_hd.glyphH, m_sd.glyphW,
             m_sd.glyphH);
    return true;
}

// A shipped font's .mcm text: embedded, or in the split build's font folder.
static bool shippedFontText(const std::string &file, std::string &text);

std::vector<std::string> shippedOsdFonts() {
    static const char *const names[] = {"default", "bold",    "betaflight", "clarity",    "digital",   "extra_large",
                                        "impact",  "impact_mini", "large",   "vision",     "fbsmallone"};
    std::vector<std::string> out;
    for (const char *n : names) {
        std::string text;
        if (shippedFontText(std::string("betaflight-") + n + ".mcm", text)) out.push_back(n);
    }
    return out;
}

bool OsdRenderer::loadShipped(const std::string &name, std::string &error) {
    std::string text;
    if (name.find_first_of("/\\.") != std::string::npos || !shippedFontText("betaflight-" + name + ".mcm", text)) {
        error = "no shipped Betaflight font \"" + name + "\"";
        return false;
    }
    Sheet s;
    if (!loadFontSheet(text, FontFile::Mcm, s, error)) return false;
    m_sd = s;
    m_hd = std::move(s);
    m_sheetRevision++;
    m_data = nullptr;
    FPV_LOGI("OSD font: Betaflight's %s", name.c_str());
    return true;
}

void OsdRenderer::clearPackage() {
    m_hd = Sheet{};
    m_sd = Sheet{};
    m_sheetRevision++;
    m_data = nullptr;
}

OsdRenderer::Source OsdRenderer::source(bool hd) const {
    if (const Sheet *s = sheet(hd))
        return {s->rgba.data(), s->w, s->h, s->glyphW, s->glyphH, s, 0,
                hd ? FPV_TEXTURE_OSD_FONT_HD : FPV_TEXTURE_OSD_FONT_SD};
    return {m_atlas.data(), kAtlasW, kAtlasH, kGlyphW, kGlyphH, nullptr, hd ? 1 : 0, FPV_TEXTURE_OSD_FONT};
}

void OsdRenderer::Source::origin(uint8_t g, int &x, int &y) const {
    if (sheet && !sheet->grid16) {
        x = 0;  // the plain white column
        y = g * glyphH;
    } else {
        x = (g % 16) * glyphW + font * glyphW * 16;
        y = (g / 16) * glyphH;
    }
}

#if defined(LIBFPV_FONTS_EXTERNAL)
// Split builds ship Betaflight's fonts (GPL-3.0) as files, not inside the
// library (docs/DECISIONS.md, D37): LIBFPV_FONT_DIR, else the libfpv-fonts
// folder next to the library, else the libfpv runtime's (D42).
static std::string fontDirectory() {
    std::string dir = envUtf8("LIBFPV_FONT_DIR");
    if (!dir.empty()) return dir;
    return splitBuildPath("libfpv-fonts");
}
#endif

static bool shippedFontText(const std::string &file, std::string &text) {
#if defined(LIBFPV_FONTS_EXTERNAL)
    return readTextFile(pathFromUtf8(fontDirectory()) / file, text);
#else
    for (size_t i = 0; i < kEmbeddedFontsCount; i++)
        if (file == kEmbeddedFonts[i].path) {
            text.assign((const char *)kEmbeddedFonts[i].data, kEmbeddedFonts[i].size);
            return true;
        }
    return false;
#endif
}

OsdRenderer::OsdRenderer() {
    m_atlas.assign((size_t)kAtlasW * kAtlasH * 4, 0);
    const char *names[kFonts] = {"betaflight-default.mcm", "betaflight-bold.mcm"};
    int loaded = 0;
#if defined(LIBFPV_FONTS_EXTERNAL)
    std::string dir = fontDirectory();
    for (int f = 0; f < kFonts; f++) {
        std::string text;
        if (readTextFile(pathFromUtf8(dir) / names[f], text) &&
            parseMcmFont(text.data(), text.size(), m_atlas, kAtlasW, f * kGlyphW * 16))
            loaded++;
    }
    m_ok = loaded == kFonts;
    if (!m_ok) FPV_LOGE("OSD fonts missing or corrupt in %s (ship the libfpv-fonts folder next to libfpv, or install the libfpv runtime)", dir.c_str());
#else
    for (int f = 0; f < kFonts; f++) {
        for (size_t i = 0; i < kEmbeddedFontsCount; i++) {
            if (std::string(kEmbeddedFonts[i].path) == names[f] &&
                parseMcmFont((const char *)kEmbeddedFonts[i].data, kEmbeddedFonts[i].size, m_atlas, kAtlasW,
                             f * kGlyphW * 16))
                loaded++;
        }
    }
    m_ok = loaded == kFonts;
    if (!m_ok) FPV_LOGE("OSD font missing or corrupt");
#endif
}

void OsdRenderer::viewport(float width, float height, int style, float aspect, float &x, float &y, float &w,
                           float &h) {
    if (style == FPV_OSD_STYLE_HD) aspect = 16.0f / 9.0f;
    else if (!(aspect > 0.5f && aspect < 4.0f)) aspect = kAnalogAspect;
    w = width;
    h = width / aspect;
    if (h > height) {
        h = height;
        w = height * aspect;
    }
    x = (width - w) * 0.5f;
    y = (height - h) * 0.5f;
}

static bool blank(uint8_t c) { return c == 0 || c == ' '; }

const fpv_draw_data *OsdRenderer::drawData(const uint8_t *osd, float width, float height, int style, int rows,
                                           bool ntscLines, float aspect, bool runs, int cols) {
    // Betaflight's HD canvas (53 x 20) is laid out as HD goggles show it,
    // over a 16:9 picture; the analog grid is 30 x 16 (13 rows on NTSC)
    const bool canvas = cols > FPV_OSD_COLS;
    cols = canvas ? std::min(cols, FPV_OSD_MAX_COLS) : FPV_OSD_COLS;
    rows = std::clamp(rows, 1, canvas ? FPV_OSD_MAX_ROWS : FPV_OSD_ROWS);
    const size_t cells = (size_t)rows * cols;
#if defined(__vita__)
    const bool glyphs = !runs;
#else
    const bool glyphs = false;
    (void)runs;
#endif
    if (m_data && m_key.width == width && m_key.height == height && m_key.aspect == aspect &&
        m_key.style == style && m_key.rows == rows && m_key.cols == cols && m_key.ntscLines == ntscLines &&
        m_key.glyphs == glyphs && m_key.sheetRevision == m_sheetRevision && std::memcmp(m_key.osd, osd, cells) == 0)
        return m_data;
    m_data = nullptr;
    m_buffer.clear();
    float vx, vy, vw, vh;
    viewport(width, height, canvas ? FPV_OSD_STYLE_HD : style, aspect, vx, vy, vw, vh);
    // Analog: the OSD chip's own grid as the analog renderers draw it, cells
    // of 24 of the line's 720 samples by 18 field lines, column 0 nine
    // samples in (column 29 is cut at the right edge); NTSC's 13 rows start
    // two of its 240 lines above the picture, PAL's 16 fill its 288; all 16
    // rows on NTSC's 240 lines fit 0.95 of the picture around its centre. HD
    // uses a margin and bigger cells the way HD goggles render the same 30x16
    // Betaflight canvas.
    const bool hd = style == FPV_OSD_STYLE_HD || canvas, ntsc = !canvas && rows < FPV_OSD_ROWS;
    const bool fitted = !hd && !ntsc && ntscLines;
    float marginX = hd ? vw * 0.06f : fitted ? vw * 0.025f : vw * (9.0f / 720.0f);
    float marginY = hd ? vh * 0.04f : fitted ? vh * 0.025f : ntsc ? vh * (-2.0f / 240.0f) : 0.0f;
    float cw = hd || fitted ? (vw - 2 * marginX) / cols : vw * (24.0f / 720.0f);
    float ch = hd || fitted ? (vh - 2 * marginY) / rows : ntsc ? vh * (18.0f / 240.0f) : vh / FPV_OSD_ROWS;
    DrawListStorage &l = m_buffer.newList();
    // a host's analog look over the HD canvas (picked while armed, when the
    // video system cannot change yet): the analog font on the canvas' cells
    const Source src = source(style == FPV_OSD_STYLE_HD);
    const int gw = src.glyphW, gh = src.glyphH, texW = src.texW, texH = src.texH;
    // Each glyph goes in font pixel by font pixel, as the analog video
    // renderers' OSD chip picture does: a quad per run of same-coloured font
    // pixels in a glyph row, every vertex of it on the centre of one atlas
    // texel, so any filtering (games sample the atlas bilinear) gives that
    // texel's exact colour and never reaches into the neighbouring glyphs.
    const float fw = cw / gw, fh = ch / gh;
    const uint32_t white = 0xFFFFFFFFu;
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            uint8_t g = osd[r * cols + c];
            if (blank(g)) continue;
            float x0 = vx + marginX + c * cw, y0 = vy + marginY + r * ch;
            float x1 = vx + marginX + (c + 1) * cw, y1 = vy + marginY + (r + 1) * ch;
            int ax0, ay0;
            src.origin(g, ax0, ay0);
            if (glyphs) {
                // the glyph's cell, half a texel in so bilinear filtering
                // never reaches the neighbouring glyphs
                float u0 = (ax0 + 0.5f) / texW, u1 = (ax0 + gw - 0.5f) / texW;
                float v0 = (ay0 + 0.5f) / texH, v1 = (ay0 + gh - 0.5f) / texH;
                float hx = 0.5f * fw, hy = 0.5f * fh;  // the outer half texels, cut off
                uint32_t base = (uint32_t)l.vertices.size();
                l.vertices.push_back({{x0 + hx, y0 + hy}, {u0, v0}, white});
                l.vertices.push_back({{x1 - hx, y0 + hy}, {u1, v0}, white});
                l.vertices.push_back({{x1 - hx, y1 - hy}, {u1, v1}, white});
                l.vertices.push_back({{x0 + hx, y1 - hy}, {u0, v1}, white});
                uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
                l.indices.insert(l.indices.end(), q, q + 6);
                continue;
            }
            for (int py = 0; py < gh; py++) {
                const uint8_t *row = &src.rgba[((size_t)(ay0 + py) * texW + ax0) * 4];
                float top = y0 + py * fh, bottom = py + 1 == gh ? y1 : y0 + (py + 1) * fh;
                for (int px = 0; px < gw;) {
                    const uint8_t *s = row + px * 4;
                    if (!s[3]) {
                        px++;
                        continue;
                    }
                    int end = px + 1;
                    while (end < gw && std::memcmp(row + end * 4, s, 4) == 0) end++;
                    float left = x0 + px * fw, right = end == gw ? x1 : x0 + end * fw;
                    float u = (ax0 + px + 0.5f) / texW, v = (ay0 + py + 0.5f) / texH;
                    uint32_t base = (uint32_t)l.vertices.size();
                    l.vertices.push_back({{left, top}, {u, v}, white});
                    l.vertices.push_back({{right, top}, {u, v}, white});
                    l.vertices.push_back({{right, bottom}, {u, v}, white});
                    l.vertices.push_back({{left, bottom}, {u, v}, white});
                    uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
                    l.indices.insert(l.indices.end(), q, q + 6);
                    px = end;
                }
            }
        }
    }
    if (!l.indices.empty()) {
        fpv_draw_cmd cmd{};
        cmd.clip_rect[0] = vx;
        cmd.clip_rect[1] = vy;
        cmd.clip_rect[2] = vx + vw;
        cmd.clip_rect[3] = vy + vh;
        cmd.texture_id = src.textureId;
        cmd.index_count = (uint32_t)l.indices.size();
        l.commands.push_back(cmd);
    }
    const fpv_draw_data *dd = m_buffer.finish(width, height);
    std::memcpy(m_key.osd, osd, cells);
    m_key.width = width;
    m_key.height = height;
    m_key.aspect = aspect;
    m_key.style = style;
    m_key.rows = rows;
    m_key.cols = cols;
    m_key.sheetRevision = m_sheetRevision;
    m_key.ntscLines = ntscLines;
    m_key.glyphs = glyphs;
    m_data = dd;
    return dd;
}

void OsdRenderer::rasterize(const uint8_t *osd, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride,
                            int style, int rows, bool ntscLines, float aspect, int cols) {
    for (uint32_t y = 0; y < height; y++) std::memset(rgba + (size_t)y * stride, 0, (size_t)width * 4);
    const fpv_draw_data *dd = drawData(osd, (float)width, (float)height, style, rows, ntscLines, aspect, true, cols);
    if (!dd->list_count) return;
    const Source src = source(style == FPV_OSD_STYLE_HD);
    const fpv_draw_list &l = dd->lists[0];
    // every run of font pixels is an axis-aligned quad (4 vertices) of one
    // texel's colour; it covers the pixels whose centres lie inside it, so
    // neighbouring quads never overlap or leave gaps
    for (uint32_t q = 0; q + 3 < l.vertex_count; q += 4) {
        const fpv_draw_vertex &a = l.vertices[q], &c = l.vertices[q + 2];
        int x0 = (int)std::ceil(a.pos[0] - 0.5f), y0 = (int)std::ceil(a.pos[1] - 0.5f);
        int x1 = (int)std::ceil(c.pos[0] - 0.5f), y1 = (int)std::ceil(c.pos[1] - 0.5f);
        int ax = std::clamp((int)(a.uv[0] * src.texW), 0, src.texW - 1);
        int ay = std::clamp((int)(a.uv[1] * src.texH), 0, src.texH - 1);
        const uint8_t *s = &src.rgba[((size_t)ay * src.texW + ax) * 4];
        for (int y = std::max(0, y0); y < std::min((int)height, y1); y++)
            for (int x = std::max(0, x0); x < std::min((int)width, x1); x++)
                std::memcpy(rgba + (size_t)y * stride + (size_t)x * 4, s, 4);
    }
}

}  // namespace fpv
