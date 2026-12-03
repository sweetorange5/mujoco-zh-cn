#!/usr/bin/env python3
"""使用目标虚拟环境的 Python 解释器，为对应的 3.9.0 wheel 构建中文版查看器。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from importlib.metadata import version
import os
from pathlib import Path
import shutil
import subprocess
import sysconfig
import tempfile

ROOT = Path(__file__).resolve().parent
SRC = ROOT / 'mujoco'
DEPS = ROOT / 'third_party'


def build(output, apply):
    if version('mujoco') != '3.9.0':
        raise SystemExit('目标环境需要安装 mujoco==3.9.0。')
    native = output / 'install'
    libname = 'libmujoco.so.3.9.0'
    if not (native / 'lib' / libname).is_file():
        raise SystemExit('请先运行 build-linux.sh，并传入相同的构建目录。')
    llvm = Path(os.environ.get('LLVM_ROOT', '/usr/lib/llvm-20'))
    if not all((llvm / path).is_file() for path in
               ('bin/clang++', 'lib/libc++.a', 'lib/libc++abi.a', 'lib/libunwind.a')):
        llvm = output / 'toolchain/usr/lib/llvm-20'
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = str(llvm/'lib') + os.pathsep + str(llvm.parent/'x86_64-linux-gnu') + os.pathsep + env.get('LD_LIBRARY_PATH','')
    cxx = str(llvm/'bin/clang++')
    py = SRC/'python/mujoco'
    sim = SRC/'simulate'
    directories = [SRC/'include', sim, py, py/'util', Path(sysconfig.get_path('include')),
                   Path('/usr/include/eigen3'), DEPS/'glfw/include', DEPS/'lodepng',
                   DEPS/'abseil', DEPS/'pybind11/include']
    flags = ['-std=c++17', '-O2', '-fPIC', '-fvisibility=hidden', '-fvisibility-inlines-hidden',
             '-ffunction-sections', '-fdata-sections', '-DmjGLFW_DYNAMIC_SYMBOLS',
             '-DGLFW_INCLUDE_NONE', '-nostdinc++', '-isystem', llvm/'include/c++/v1',
             *['-I'+str(d) for d in directories]]
    sources = [py/'simulate.cc', sim/'simulate.cc', sim/'glfw_adapter.cc',
               sim/'glfw_dispatch.cc', sim/'platform_ui_adapter.cc', DEPS/'lodepng/lodepng.cpp']
    dest = output/'python'
    dest.mkdir(exist_ok=True)
    extension = dest/('_simulate'+sysconfig.get_config_var('EXT_SUFFIX'))
    with tempfile.TemporaryDirectory(dir=dest) as scratch:
        def compile_one(entry):
            i, source = entry
            obj = Path(scratch)/f'{i}.o'
            subprocess.run([cxx,*flags,'-c',source,'-o',obj],env=env,check=True)
            return obj
        with ThreadPoolExecutor(max_workers=int(os.getenv('JOBS','4'))) as pool:
            objs=list(pool.map(compile_one,enumerate(sources)))
        subprocess.run([cxx,'-shared','-nostdlib++','-o',extension,*objs,'-L'+str(native/'lib'),
                        '-Wl,-rpath,$ORIGIN','-lmujoco','-Wl,--exclude-libs,ALL','-Wl,--gc-sections',
                        '-Wl,--start-group',llvm/'lib/libc++.a',llvm/'lib/libc++abi.a',llvm/'lib/libunwind.a',
                        '-Wl,--end-group','-lpthread','-ldl','-lm'],env=env,check=True)
    if apply:
        site=Path(sysconfig.get_path('platlib'))/'mujoco'
        backup=site.parent/'mujoco-3.9.0-before-zh_CN'
        inputs={extension:Path(extension.name),py/'viewer.py':Path('viewer.py'),
                native/'lib'/libname:Path(libname)}
        for plugin in (native/'bin/mujoco_plugin').glob('*.so'):
            inputs[plugin]=Path('plugin')/plugin.name
        # Back up originals before replacing any component; swap each file atomically.
        for rel in inputs.values():
            target=backup/rel
            target.parent.mkdir(parents=True,exist_ok=True)
            if not target.exists():shutil.copy2(site/rel,target)
        for src,rel in inputs.items():
            with tempfile.NamedTemporaryFile(dir=(site/rel).parent,delete=False) as f:
                stage=Path(f.name)
            try:
                shutil.copy2(src,stage)
                stage.replace(site/rel)
            finally:
                stage.unlink(missing_ok=True)
        print('已安装到',site,'；原文件备份位于',backup)
    print('已生成',extension)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build_dir',type=Path,help='build-linux.sh 使用的构建目录')
    parser.add_argument('--install',action='store_true',help='备份原文件并安装到当前 Python 环境')
    args=parser.parse_args()
    build(args.build_dir.resolve(),args.install)
