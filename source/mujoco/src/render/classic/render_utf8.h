// Local UTF-8 support for the MuJoCo classic renderer (Apache-2.0).
#ifndef MUJOCO_RENDER_CLASSIC_UTF8_H_
#define MUJOCO_RENDER_CLASSIC_UTF8_H_

#include <mujoco/mjrender.h>

#ifdef __cplusplus
extern "C" {
#endif

// All string offsets are byte offsets at Unicode character boundaries.
int mjr_nextChar(const char* text, int remaining);
int mjr_prevChar(const char* text, int pos);
int mjr_textWidth(const mjrContext* con, int font, const char* text, int bytes);
int mjr_fitText(const mjrContext* con, int font, const char* text, int bytes, int width);
void mjr_drawTextRun(const mjrContext* con, int font, const char* text, int bytes);

#ifdef __cplusplus
}
#endif
#endif
