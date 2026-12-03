#!/usr/bin/env python3
"""在独立 X11 显示器和临时工作目录内验证 Linux 安装，可选保存验收截图。"""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile
import time

from PIL import Image, ImageChops, ImageGrab

HERE = Path(__file__).resolve().parent


def verify(install, scene, evidence):
    binaries = install / 'bin'
    if evidence:
        evidence.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='mujoco-zh-test-') as tmp:
        work = Path(tmp)
        (work / 'meshes').symlink_to(scene.parent / 'meshes', target_is_directory=True)
        server_log = (work / 'Xvfb.log').open('w+')
        server = subprocess.Popen([os.getenv('XVFB', 'Xvfb'), '-displayfd', '1', '-screen', '0',
                                   '1920x1200x24', '-nolisten', 'tcp', '-noreset'],
                                  stdout=subprocess.PIPE, stderr=server_log, text=True)
        try:
            display = ':' + server.stdout.readline().strip()
            if len(display) < 2 or server.poll() is not None:
                server_log.seek(0)
                raise RuntimeError('虚拟显示器启动失败：' + server_log.read())
            env = dict(os.environ, DISPLAY=display, WAYLAND_DISPLAY='', XDG_SESSION_TYPE='x11')
            def run(args, allow=(0,)):
                result = subprocess.run(list(map(str, args)), env=env, cwd=work,
                                        capture_output=True, text=True, timeout=40)
                assert result.returncode in allow, (args, result.stdout, result.stderr)
                return result.stdout + result.stderr

            def x(*args):
                return run([os.getenv('XDOTOOL', 'xdotool'), *args])

            def until(test, message):
                end = time.monotonic() + 15
                while time.monotonic() < end:
                    if test():
                        return
                    time.sleep(0.12)
                raise AssertionError(message)

            def shot(name):
                time.sleep(.45)
                img = ImageGrab.grab(xdisplay=display).crop((0, 0, 1280, 800))
                if evidence:
                    img.save(evidence / (name + '.png'))
                return img

            def changed(before, after, rect):
                import math
                diff = ImageChops.difference(before.crop(rect), after.crop(rect)).convert('L')
                return sum(diff.histogram()[20:]) > math.prod(diff.size) * 0.02

            for command in ['compile', 'basic', 'dependencies', 'record', 'testspeed']:
                assert '用法' in run([binaries / command], (0, 1)), command
            (work / '无需网格.xml').write_text('<mujoco model="中文测试"><worldbody><geom type="sphere" size=".1"/></worldbody></mujoco>')
            binary = work / '编译测试.mjb'
            assert '已完成' in run([binaries / 'compile', work / '无需网格.xml', binary])
            assert binary.stat().st_size > 128
            timing = run([binaries / 'compile', scene])
            assert '冷缓存' in timing and '热缓存' in timing
            assert '依赖文件' in run([binaries / 'dependencies', scene])
            assert '仿真耗时' in run([binaries / 'testspeed', binary, 30, 2])
            bad = work / '损坏.xml'
            bad.write_text('<mujoco>\n<worldbody brokenfield="1"/>\n</mujoco>')
            diag = run([binaries / 'compile', bad], (1,))
            assert '属性' in diag and 'brokenfield' in diag, diag
            invalid = work / '尺寸错误.xml'
            invalid.write_text('<mujoco><worldbody><geom name="错误球" type="sphere" size="-1"/></worldbody></mujoco>')
            diag = run([binaries / 'compile', invalid], (1,))
            assert '模型编译失败' in diag and '错误球' in diag, diag
            run([binaries / 'record', scene, '0.04', '25', work / '画面.rgb'])
            assert (work / '画面.rgb').stat().st_size > 4096

            def gui(path, title, interaction):
                proc = subprocess.Popen([str(binaries / 'simulate'), *([str(path)] if path else [])],
                                        env=env, cwd=work, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True)
                try:
                    def locate():
                        if proc.poll() is not None:
                            raise RuntimeError(proc.stdout.read())
                        found = run([os.getenv('XDOTOOL','xdotool'), 'search', '--onlyvisible',
                                     '--name', title], (0, 1))
                        return found.strip()
                    until(locate, '未找到窗口 '+title)
                    window = locate().splitlines()[-1]
                    x('windowfocus', window, 'mousemove', '--window', window, 650, 340)
                    time.sleep(.4)
                    interaction(window)
                    x('key', 'ctrl+q')
                    out = proc.communicate(timeout=15)[0]
                    assert proc.returncode == 0, out
                    assert 'MuJoCo 版本 3.9.0' in out, out
                    if path == scene:
                        assert 'mujoco.elasticity.cable' in out and 'mujoco.sensor.touch_grid' in out, out
                        assert all(word not in out for word in ['错误：','警告：','Traceback']), out
                    return out
                finally:
                    if proc.poll() is None:
                        proc.terminate()
                        proc.wait(timeout=10)

            def exercise(window):
                def click(px, py):
                    x('mousemove', '--window', window, px, py, 'click', '1')
                    time.sleep(.17)
                x('key','space')
                main = shot('01-主界面')
                x('key','F1')
                helpimg = shot('02-快捷键')
                assert changed(main, helpimg, (275, 35, 600, 485))
                x('key','F1','F2','F3','F4')
                plots = shot('03-性能和传感器')
                assert changed(main, plots, (830, 20, 1000, 790))
                x('key','F2','F3','F4')
                click(1070, 20)
                joints = shot('04-关节')
                assert changed(main, joints, (1018, 37, 1254, 200))
                click(1070, 20)
                click(1070, 53)
                controls = shot('05-执行器')
                assert changed(main, controls, (1018, 73, 1254, 220))
                click(60, 50)
                click(178, 50)
                x('key','ctrl+m','ctrl+d','ctrl+p')
                for f in ['mjmodel.xml','mjmodel.mjb','MJMODEL.TXT','MJDATA.TXT','screenshot.png']:
                    until(lambda: (work/f).is_file() and (work/f).stat().st_size>0, f+' 导出失败')
                assert '模型名称' in (work/'MJMODEL.TXT').read_text()
                assert '内存' in (work/'MJDATA.TXT').read_text()
                assert 'shoulder_yaw' in (work/'mjmodel.xml').read_text()
                with Image.open(work/'screenshot.png') as screenshot:
                    screenshot.verify()
                assert '仿真耗时' in run([binaries/'testspeed',work/'mjmodel.mjb',10])
                click(188, 455)
                time.sleep(.7)
                assert '单臂机械臂水平插销' in x('getwindowname',window)
                x('key','Tab','Tab','shift+Tab','shift+Tab')

            gui(scene, '单臂机械臂水平插销', exercise)
            gui(None, 'MuJoCo 模拟器', lambda w: shot('06-空窗口'))
            out = gui(bad, 'MuJoCo 模拟器', lambda w: shot('07-模型错误'))
            assert '属性' in out and 'brokenfield' in out, out
        finally:
            server.terminate()
            server.wait(timeout=10)
            server_log.close()
    print('通过：中文命令帮助、两次编译、模型依赖、速度测试、离屏录制、两类错误诊断、插件和三次图形启动。')
    print('通过：菜单、暂停、快捷键、图表、关节与执行器、重载、五项导出及二进制模型回读。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('install', type=Path, help='含 bin 和 lib 的安装目录')
    parser.add_argument('--scene', type=Path, default=HERE.parent/'examples/arm/scene.xml')
    parser.add_argument('--screenshots', type=Path, help='验收截图保存目录')
    args = parser.parse_args()
    verify(args.install.resolve(), args.scene.resolve(),
           args.screenshots.resolve() if args.screenshots else None)
