// Local UTF-8 support for the MuJoCo classic renderer (Apache-2.0).
#include "render/classic/render_utf8.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include <fontconfig/fontconfig.h>
#include <ft2build.h>
#include FT_FREETYPE_H
#include "render/classic/glad/glad.h"

namespace {

struct Character {
  unsigned code;
  int size;
};

Character Decode(const char* text, int remaining) {
  if (remaining <= 0 || !text[0]) return {0, 0};
  auto p = reinterpret_cast<const unsigned char*>(text);
  if (*p < 128) return {*p, 1};
  int size = (*p < 0xc2 || *p > 0xf4) ? 0 : (*p < 0xe0 ? 2 : (*p < 0xf0 ? 3 : 4));
  if (!size || size > remaining) return {0xfffd, 1};
  unsigned code = *p & (0x7f >> size);
  for (int i = 1; i < size; ++i) {
    if ((p[i] & 0xc0) != 0x80) return {0xfffd, 1};
    code = (code << 6) | (p[i] & 0x3f);
  }
  if ((size == 3 && code < 0x800) || (size == 4 && code < 0x10000) ||
      code > 0x10ffff || (code >= 0xd800 && code <= 0xdfff)) return {0xfffd, 1};
  return {code, size};
}

struct Glyph {
  unsigned code = 0;
  int height = 0, width = 0, rows = 0, left = 0, bottom = 0, advance = 0;
  std::vector<unsigned char> bitmap;
};

// Cache CPU-side bitmaps per render thread. They also survive GL context recreation.
class Font {
 public:
  Font() {
    if (FT_Init_FreeType(&library_)) return;
    FcPattern* request = FcNameParse(reinterpret_cast<const FcChar8*>("Noto Sans CJK SC:lang=zh-cn"));
    if (!request) return;
    FcConfigSubstitute(nullptr, request, FcMatchPattern);
    FcDefaultSubstitute(request);
    FcResult status;
    FcPattern* match = FcFontMatch(nullptr, request, &status);
    FcPatternDestroy(request);
    if (!match) return;
    FcChar8* path = nullptr;
    int index = 0;
    FcPatternGetInteger(match, FC_INDEX, 0, &index);
    if (FcPatternGetString(match, FC_FILE, 0, &path) == FcResultMatch)
      FT_New_Face(library_, reinterpret_cast<const char*>(path), index, &face_);
    FcPatternDestroy(match);
  }

  ~Font() {
    if (face_) FT_Done_Face(face_);
    if (library_) FT_Done_FreeType(library_);
  }

  const Glyph& Get(unsigned code, int height) {
    auto& g = cache_[(code * 2654435761U + static_cast<unsigned>(height) * 31U) % cache_.size()];
    if (g.code == code && g.height == height) return g;
    g = {};
    g.code = code;
    g.height = height;
    int pixels = std::max(1, height * 9 / 10);
    g.advance = pixels;
    if (!face_) return g;
    if (pixels != current_size_) {
      if (FT_Set_Pixel_Sizes(face_, 0, pixels)) return g;
      current_size_ = pixels;
    }
    auto idx = FT_Get_Char_Index(face_, code);
    if (FT_Load_Glyph(face_, idx, FT_LOAD_RENDER | FT_LOAD_TARGET_MONO | FT_LOAD_MONOCHROME))
      return g;
    auto slot = face_->glyph;
    const auto& b = slot->bitmap;
    g.width = b.width;
    g.rows = b.rows;
    g.left = slot->bitmap_left;
    // MuJoCo positions the raster at the bottom of the text cell.
    g.bottom = (height - pixels) / 2 + pixels / 7 + slot->bitmap_top - g.rows;
    g.advance = static_cast<int>((slot->advance.x + 32) / 64);
    int stride = (g.width + 7) / 8;
    g.bitmap.resize(stride * g.rows);
    for (int row = 0; stride && row < g.rows; ++row) {
      auto src = b.buffer + (b.pitch >= 0 ? (g.rows - 1 - row) * b.pitch : row * (-b.pitch));
      std::memcpy(g.bitmap.data() + row * stride, src, stride);
    }
    return g;
  }

 private:
  FT_Library library_ = nullptr;
  FT_Face face_ = nullptr;
  int current_size_ = 0;
  std::array<Glyph, 512> cache_{};
};

const Glyph& GetGlyph(const mjrContext* con, int font, unsigned code) {
  thread_local Font cjk;
  return cjk.Get(code, font == mjFONT_BIG ? con->charHeightBig : con->charHeight);
}

int Advance(const mjrContext* con, int font, unsigned code) {
  if (code < 127) return font == mjFONT_BIG ? con->charWidthBig[code] : con->charWidth[code];
  return GetGlyph(con, font, code).advance;
}

}  // namespace

int mjr_nextChar(const char* text, int remaining) { return Decode(text, remaining).size; }

int mjr_prevChar(const char* text, int pos) {
  if (pos <= 0) return 0;
  int start = pos - 1;
  while (start > 0 && pos - start < 4 &&
         (static_cast<unsigned char>(text[start]) & 0xc0) == 0x80) --start;
  return Decode(text + start, pos - start).size == pos - start ? start : pos - 1;
}

int mjr_textWidth(const mjrContext* con, int font, const char* text, int bytes) {
  int width = 0;
  for (int i = 0; i < bytes && text[i];) {
    auto c = Decode(text + i, bytes - i);
    width += Advance(con, font, c.code);
    i += c.size;
  }
  return width;
}

int mjr_fitText(const mjrContext* con, int font, const char* text, int bytes, int width) {
  int i = 0;
  while (i < bytes && text[i]) {
    auto c = Decode(text + i, bytes - i);
    width -= Advance(con, font, c.code);
    if (width < 0) break;
    i += c.size;
  }
  return i;
}

void mjr_drawTextRun(const mjrContext* con, int font, const char* text, int bytes) {
  glListBase(font == mjFONT_BIG ? con->baseFontBig :
             (font == mjFONT_SHADOW ? con->baseFontShadow : con->baseFontNormal));
  bool saved_store = false;
  int pos = 0;
  while (pos < bytes && text[pos]) {
    int start = pos;
    while (pos < bytes && text[pos] && static_cast<unsigned char>(text[pos]) < 127) ++pos;
    if (pos > start) glCallLists(pos - start, GL_UNSIGNED_BYTE, text + start);
    if (pos == bytes || !text[pos]) break;
    auto c = Decode(text + pos, bytes - pos);
    pos += c.size;
    const Glyph& g = GetGlyph(con, font, c.code);
    if (!saved_store) {
      glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
      glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
      glPixelStorei(GL_UNPACK_LSB_FIRST, GL_FALSE);
      glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
      glPixelStorei(GL_UNPACK_SKIP_ROWS, 0);
      glPixelStorei(GL_UNPACK_SKIP_PIXELS, 0);
      saved_store = true;
    }
    int shadow = font == mjFONT_SHADOW ? 1 : 0;
    glBitmap(g.width, g.rows, -g.left - shadow, -g.bottom + shadow, g.advance, 0, g.bitmap.data());
  }
  if (saved_store) glPopClientAttrib();
}
