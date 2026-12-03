// Simplified Chinese MJCF display names added by the MuJoCo zh-CN contributors (Apache-2.0).
#ifndef MUJOCO_MJDISPLAY_ZH_H_
#define MUJOCO_MJDISPLAY_ZH_H_

#include <stdio.h>
#include <mujoco/mujoco.h>

static inline const char* mj_localDisplayName(const mjModel* model, const char* name) {
  if (!name || !name[0] || !model->ntext) return name;
  char key[256];
  int count = snprintf(key, sizeof(key), "ui.zh_CN.%s", name);
  if (count < 0 || (size_t)count >= sizeof(key)) return name;
  int id = mj_name2id(model, mjOBJ_TEXT, key);
  return id < 0 ? name : model->text_data + model->text_adr[id];
}

#endif  // MUJOCO_MJDISPLAY_ZH_H_
