// libfpv - Betaflight OSD rendering (font atlas, quads, CPU raster).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "osd/draw_buffer.h"

namespace fpv {

class OsdRenderer {
public:
    static constexpr int kGlyphW = 12, kGlyphH = 18;
    static constexpr int kFonts = 2;  // 0 analog (default), 1 HD (bold)
    static constexpr int kAtlasW = kGlyphW * 16 * kFonts, kAtlasH = kGlyphH * 16;

    // A font sheet loaded from a font folder: 256 glyphs of glyphW x glyphH,
    // in a 16 x 16 grid (a Betaflight .mcm) or one glyph per row (goggle
    // fonts: the plain white glyph in the first column; DJI O3 sheets add
    // colour columns for Betaflight's OSD severities).
    struct Sheet {
        std::vector<uint8_t> rgba;
        int w = 0, h = 0, glyphW = 0, glyphH = 0;
        bool grid16 = false;
    };

    OsdRenderer();
    bool ok() const { return m_ok; }
    const std::vector<uint8_t> &atlas() const { return m_atlas; }

    // A font folder: the files that go on the goggles' SD card, unchanged
    // (DJI O3 sheets *_SD.png, *_HD.png, *_O3.png; WTFOS msp-osd
    // font_bf.bin, font_bf_hd.bin), or a Betaflight .mcm. Its SD font draws
    // the analog grid, its HD font the HD look and canvas; a missing one
    // keeps the built-in font. False (nothing changes) when it has none.
    bool loadPackage(const std::string &dirUtf8, std::string &error);
    // One of Betaflight's own fonts that libfpv ships (shippedOsdFonts), for
    // both looks. False (nothing changes) when there is no such font.
    bool loadShipped(const std::string &name, std::string &error);
    void clearPackage();
    // The loaded sheet for the analog (false) or HD (true) look, or null.
    const Sheet *sheet(bool hd) const {
        const Sheet &s = hd ? m_hd : m_sd;
        return s.w ? &s : nullptr;
    }
    uint32_t sheetRevision() const { return m_sheetRevision; }

    // rows: the grid rows the video shows (13 when Betaflight's video system
    // is NTSC, else FPV_OSD_ROWS); ntscLines: an analog NTSC camera, whose 240
    // lines take all 16 rows scaled to fit; aspect: the analog grid's box,
    // width / height, the aspect the goggles show the camera's signal at
    // (4:3, or 3:2 for a 4:3 camera on a 720 x 480 DVR), so the OSD keeps the
    // proportions it has drawn into the signal
    // The result is kept while the grid, size and style stay the same:
    // Betaflight redraws its OSD 12 times a second (osd_framerate_hz, as on
    // the DVRs of real quads, D15), so a frame at the host's rate mostly
    // gets the same thousands of quads back. (On the PS Vita one quad per
    // glyph, sampling its whole cell of the atlas: the font pixel runs are
    // more than the console has to draw.)
    // cols: the grid's columns, FPV_OSD_COLS or Betaflight's HD canvas
    // (FPV_OSD_MAX_COLS x FPV_OSD_MAX_ROWS), which fills a 16:9 picture
    const fpv_draw_data *drawData(const uint8_t *osd, float width, float height, int style, int rows = FPV_OSD_ROWS,
                                  bool ntscLines = false, float aspect = kAnalogAspect, int cols = FPV_OSD_COLS) {
        return drawData(osd, width, height, style, rows, ntscLines, aspect, false, cols);
    }
    void rasterize(const uint8_t *osd, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride, int style,
                   int rows = FPV_OSD_ROWS, bool ntscLines = false, float aspect = kAnalogAspect,
                   int cols = FPV_OSD_COLS);

    // Viewport of the OSD grid inside a width x height target: 16:9 for HD,
    // else `aspect`.
    static void viewport(float width, float height, int style, float aspect, float &x, float &y, float &w, float &h);
    static constexpr float kAnalogAspect = 4.0f / 3.0f;

private:
    // runs: the font pixel runs whatever the platform (rasterize reads them)
    const fpv_draw_data *drawData(const uint8_t *osd, float width, float height, int style, int rows, bool ntscLines,
                                  float aspect, bool runs, int cols);
    // What a look's glyphs are drawn from: a loaded sheet or the built-in atlas.
    struct Source {
        const uint8_t *rgba;
        int texW, texH, glyphW, glyphH;
        const Sheet *sheet;
        int font;  // the built-in atlas's half: 0 analog, 1 HD (bold)
        uint64_t textureId;
        void origin(uint8_t g, int &x, int &y) const;
    };
    Source source(bool hd) const;
    Sheet m_sd, m_hd;  // a font folder's, empty without one
    uint32_t m_sheetRevision = 1;

    bool m_ok = false;
    std::vector<uint8_t> m_atlas;  // RGBA
    DrawBuffer m_buffer;
    struct Key {
        uint8_t osd[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS];
        float width, height, aspect;
        int style, rows, cols;
        uint32_t sheetRevision;
        bool ntscLines, glyphs;
    } m_key{};
    const fpv_draw_data *m_data = nullptr;  // m_buffer holds it, built for m_key, while non-null
};

// Parses a MAX7456 .mcm font into 256 glyphs of 12x18 2-bit pixels written
// into an RGBA atlas region (16 x 16 glyphs) at column offset xOffset.
bool parseMcmFont(const char *text, size_t size, std::vector<uint8_t> &rgba, int atlasW, int xOffset);
// A font sheet from a goggle PNG (any width, 256 rows of 2:3 glyphs), a
// WTFOS raw RGBA .bin (36 x 54 or 24 x 36 glyphs) or a Betaflight .mcm.
// Exposed for the tests.
enum class FontFile { Png, WtfosBin, Mcm };
// The names of Betaflight Configurator's fonts libfpv ships (assets/fonts,
// betaflight-<name>.mcm), "default" first.
std::vector<std::string> shippedOsdFonts();
bool loadFontSheet(const std::string &bytes, FontFile kind, OsdRenderer::Sheet &out, std::string &error);

}  // namespace fpv
