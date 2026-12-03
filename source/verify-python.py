#!/usr/bin/env python3
"""在可用图形会话中检验 Python wheel、中文渲染和项目机械臂。"""
from pathlib import Path
import argparse
import time
import glfw
import mujoco as mj
import mujoco.viewer
import numpy as np

def verify(scene):
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    assert model.nq == 6 and model.nu == 6 and model.joint('shoulder_yaw').id == 2
    assert mj.mj_name2id(model, mj.mjtObj.mjOBJ_TEXT, 'ui.zh_CN.shoulder_yaw') >= 0
    spec=mj.MjSpec.from_string('<mujoco model="中文模型"><worldbody><body name="中文刚体"><geom size=".1"/></body></worldbody></mujoco>')
    assert '中文刚体' in spec.to_xml() and spec.compile().body('中文刚体').id == 1
    for raw, phrase in [('<mujoco><worldbody wrong="1"/></mujoco>','属性'),
                        ('<mujoco><worldbody><geom size="-1"/></worldbody></mujoco>','正数'),
                        ('<mujoco><worldbody></mujoco>','XML')]:
        try: mj.MjModel.from_xml_string(raw)
        except ValueError as err:
            assert phrase in str(err) and any('\u4e00'<=c<='\u9fff' for c in str(err)),str(err)
        else: raise AssertionError('无效模型意外加载成功')
    assert glfw.init()
    glfw.window_hint(glfw.VISIBLE,glfw.FALSE)
    win=glfw.create_window(320,240,'字形验收',None,None)
    assert win
    glfw.make_context_current(win)
    ctx=mj.MjrContext(model,mj.mjtFontScale.mjFONTSCALE_100)
    try:
        mj.mjr_setBuffer(mj.mjtFramebuffer.mjFB_OFFSCREEN,ctx)
        rect=mj.MjrRect(0,0,240,180)
        def draw(word):
            mj.mjr_rectangle(rect,0,0,0,1)
            mj.mjr_text(mj.mjtFont.mjFONT_NORMAL,word,ctx,.05,.4,1,1,1)
            buf=np.empty((180,240,3),dtype=np.uint8)
            mj.mjr_readPixels(buf,None,rect,ctx)
            return buf.max(2)>0
        a,b,c=draw('木'),draw('本'),draw('木本')
        assert (a^b).sum()>5 and c.nonzero()[1].max() > a.nonzero()[1].max()+8
        assert mj.mjr_getError()==0
    finally:
        ctx.free()
        glfw.destroy_window(win)
    with mujoco.viewer.launch_passive(model,data) as gui:
        assert gui.is_running() and gui.m is model and gui.d is data
        box=mj.MjrRect(5,5,160,95)
        gui.set_figures((box,mj.MjvFigure()))
        gui.set_texts((mj.mjtFont.mjFONT_NORMAL,mj.mjtGridPos.mjGRID_BOTTOMLEFT,'中文测试','机械臂'))
        try:
            gui.set_images((box,np.zeros((95,160,2),dtype=np.uint8)))
        except ValueError as err:
            assert '通道' in str(err),str(err)
        else:
            raise AssertionError('查看器意外接受了双通道图像')
        gui.set_images((box,np.zeros((95,160,3),dtype=np.uint8)))
        with gui.lock():
            for _ in range(50):mj.mj_step(model,data)
        gui.sync()
        assert np.isfinite(data.qpos).all() and data.time>0
        gui.clear_images(); gui.clear_texts(); gui.clear_figures()
    time.sleep(.35)
    print('通过：模型与规格接口、中文异常、两个不同汉字及字宽、OpenGL 错误检查、被动查看器同步和 50 步仿真。')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',type=Path,default=Path(__file__).resolve().parents[1]/'examples/arm/scene.xml')
    verify(parser.parse_args().scene.resolve())
