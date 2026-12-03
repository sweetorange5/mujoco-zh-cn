#!/usr/bin/env bash
# 在单独目录中构建，保留系统安装和已有虚拟环境。
set -euo pipefail
pkg=$(cd -- "$(dirname -- "$0")" && pwd -P)
build=$(realpath -m -- "${1:-$pkg/build}")
mkdir -p -- "$build"

# 官方 Linux Python wheel 使用 libc++；保持相同的 C++ 字符串和容器 ABI。
llvm=${LLVM_ROOT:-/usr/lib/llvm-20}
if [[ ! -x "$llvm/bin/clang++" || ! -f "$llvm/lib/libc++abi.a" || ! -f "$llvm/lib/libc++.a" || ! -f "$llvm/lib/libunwind.a" ]]; then
  . /etc/os-release
  if [[ ${ID:-} != ubuntu || ${VERSION_ID:-} != 22.04 || $(uname -m) != x86_64 ]]; then
    echo '请安装 Clang、libc++、libc++abi 和 libunwind 开发包，并将 LLVM_ROOT 指向其安装目录。' >&2
    exit 1
  fi
  unpack="$build/toolchain"
  mkdir -p -- "$unpack"
  (cd "$pkg/toolchain/ubuntu-22.04-amd64" && sha256sum --quiet -c SHA256SUMS)
  for deb in "$pkg"/toolchain/ubuntu-22.04-amd64/*.deb; do dpkg-deb -x "$deb" "$unpack"; done
  llvm="$unpack/usr/lib/llvm-20"
fi
export LD_LIBRARY_PATH="$llvm/lib:$llvm/../x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
options=()
if [[ ${MUJOCO_WITHOUT_AVX:-0} == 1 ]]; then
  options+=(-DMUJOCO_ENABLE_AVX=OFF -DMUJOCO_ENABLE_AVX_INTRINSICS=OFF)
fi
for dep in ccd lodepng marchingcubecpp miniz qhull tinyobjloader tinyxml2 glfw3; do
  dir=$dep
  if [[ $dep == glfw3 ]]; then dir=glfw; fi
  options+=("-DFETCHCONTENT_SOURCE_DIR_${dep^^}=$pkg/third_party/$dir")
done
cmake -S "$pkg/mujoco" -B "$build/cmake" \
  "-DCMAKE_INSTALL_PREFIX=$build/install" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE=OFF -DCMAKE_BUILD_RPATH_USE_ORIGIN=ON \
  "-DCMAKE_C_COMPILER=$llvm/bin/clang" "-DCMAKE_CXX_COMPILER=$llvm/bin/clang++" \
  "-DCMAKE_CXX_FLAGS=-nostdinc++ -isystem \"$llvm/include/c++/v1\" -nostdlib++" \
  "-DCMAKE_CXX_STANDARD_LIBRARIES=-Wl,--exclude-libs,ALL -Wl,--start-group \"$llvm/lib/libc++.a\" \"$llvm/lib/libc++abi.a\" \"$llvm/lib/libunwind.a\" -Wl,--end-group -lpthread -ldl -lm" \
  -DFETCHCONTENT_FULLY_DISCONNECTED=ON -DMUJOCO_BUILD_TESTS=OFF \
  -DMUJOCO_TEST_PYTHON_UTIL=OFF -DMUJOCO_BUILD_STUDIO=OFF \
  -DMUJOCO_BUILD_SIMULATE=ON -DSIMULATE_BUILD_EXECUTABLE=ON -DMUJOCO_BUILD_EXAMPLES=ON \
  "${options[@]}"
cmake --build "$build/cmake" --parallel "${JOBS:-6}"
cmake --install "$build/cmake"
# 桌面程序从可执行文件旁的 mujoco_plugin 目录加载这四个插件。
mkdir -p -- "$build/install/bin/mujoco_plugin"
for lib in actuator elasticity sdf_plugin sensor; do
  install -m 755 "$build/cmake/lib/lib$lib.so" "$build/install/bin/mujoco_plugin/"
done
printf '已构建并安装到 %s\n' "$build/install"
