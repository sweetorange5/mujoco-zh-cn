Name:           mujoco-zh-cn
Version:        3.9.0
Release:        2
Summary:        MuJoCo simulator with a Simplified Chinese interface and six-axis robot example
Summary(zh_CN): MuJoCo 简体中文模拟器和六轴机械臂示例
# LicenseRef covers the bundled dependencies listed in licenses/README.zh-CN.md.
License:        Apache-2.0 AND OFL-1.1 AND PSF-2.0 AND LicenseRef-MuJoCo-bundled-components
URL:            https://github.com/sweetorange5/mujoco-zh-cn
ExclusiveArch:  x86_64
AutoReqProv:    no
Requires:       /bin/bash, /bin/sh, /usr/bin/tar, /usr/bin/flock, /usr/bin/find
Requires:       /usr/bin/grep, /usr/bin/sha256sum, /usr/bin/gzip
Requires:       libc.so.6(GLIBC_2.34)(64bit), libgcc_s.so.1()(64bit), libstdc++.so.6()(64bit)
Requires:       libfontconfig.so.1()(64bit), libfreetype.so.6()(64bit)
Requires:       libGL.so.1()(64bit), libGLX.so.0()(64bit), libEGL.so.1()(64bit)
Requires:       libX11.so.6()(64bit), libXcursor.so.1()(64bit), libXrandr.so.2()(64bit)
Requires:       libXinerama.so.1()(64bit), libXi.so.6()(64bit), libXext.so.6()(64bit)
Requires:       libX11-xcb.so.1()(64bit), libXrender.so.1()(64bit), libXxf86vm.so.1()(64bit)
Requires:       libxkbcommon.so.0()(64bit), libwayland-client.so.0()(64bit)
Requires:       libwayland-cursor.so.0()(64bit), libwayland-egl.so.1()(64bit)
Recommends:     mesa-dri-drivers
Suggests:       /usr/bin/curl, ca-certificates
# 保留由发布清单校验的预编译文件与 Python 覆盖模块。
%global __os_install_post %{nil}
%global debug_package %{nil}
%global _build_id_links none
%global _binary_payload w7.zstdio

%description
Simplified Chinese community distribution of MuJoCo 3.9.0. Includes the
desktop simulator, native tools, an offline Python runtime, robot model,
trained insertion example and operator guides. Third-party packages and fonts
retain their individual licenses; complete notices are included with the app.

%install
mkdir -p "%{buildroot}"
cp -a -- "$MUJOCO_RPM_PAYLOAD/." "%{buildroot}/"

%files -f %{_sourcedir}/files.list
%defattr(-,root,root,-)

%changelog
* Thu Dec 03 2026 MuJoCo zh-CN project <sweetorange5@users.noreply.github.com> - 3.9.0-2
- Package the Simplified Chinese Linux runtime, examples, desktop launcher and guides.
