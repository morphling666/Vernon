[![CI](https://github.com/morphling666/Vernon/actions/workflows/main.yml/badge.svg?branch=master)](https://github.com/morphling666/Vernon/actions/workflows/main.yml)
Vernon
===
# Powerful Graphics Engine
It is a supler powerful engine which supports 3D modeling, material creation, physics simulation and Robotics control.
Below is some examples of current functionality like generating UV, modeling Pikchu, terrian generation and material Editor.

<img src="./Vernon/assets/screenshot/pikachu_half.png" width="300">
<img src="./Vernon/assets/screenshot/marry_glossy.png" width="300">
<img src="./Vernon/assets/screenshot/ssr.png" width="300">
<img src="./Vernon/assets/screenshot/terrian.png" width="300">
<img src="./Vernon/assets/screenshot/sphere_uv.png" width="300">
<img src="./Vernon/assets/screenshot/material_editor_pbr.png" width="300">
<img src="./Vernon/assets/screenshot/game.png" width="300">

## Prerequisites

This repository uses [Git LFS](https://git-lfs.github.com/) to manage large binary assets (models, textures, etc.). Install it **before** cloning:

```
$ brew install git-lfs      # macOS
$ sudo apt install git-lfs  # Linux
$ choco install git-lfs     # Windows (or download from https://git-lfs.github.com/)
$ git lfs install
```

Then clone as usual:
```
$ git clone git@github.com:morphling666/Vernon.git
```

If you already cloned without Git LFS installed, the asset files will be small placeholder files. Run the following to fetch the actual content:
```
$ git lfs install
$ git lfs pull
```

## Windows Build
If you are using msvc, you can use the following cmd to build.
build library only, note: msbuild should eat ```--config Release/Debug```. 
```
$ mkdir windows_build && cd windows_build
$ cmake ..
$ cmake --build . --target lib --config Release -- /m
```
build robot simulator
```
$ cmake --build . --target veditor --config Release -- /m
```
build tests
```
$ cmake --build . --target tests --config Release -- /m
```
## MACOS/Linux Build
Note: On Linux, you need to install requirements system package first:
```
$ sudo apt install -y build-essential autoconf automake libtool \
    pkg-config libltdl-dev libxkbcommon-dev bison libgl1-mesa-dev \
    libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
    libxtst-dev libxft-dev libxext-dev libva-dev libva-dev libvdpau-dev \
    libudev-dev libx11-dev libx11-xcb-dev libfontenc-dev libice-dev libsm-dev \
    libxau-dev libxaw7-dev libxcomposite-dev libxdamage-dev libxkbfile-dev \
    libxmu-dev libxmuu-dev libxpm-dev libxres-dev libxss-dev libxt-dev \
    libxv-dev libxxf86vm-dev libxcb-glx0-dev libxcb-render0-dev libxcb-render-util0-dev \
    libxcb-xkb-dev libxcb-icccm4-dev libxcb-image0-dev libxcb-keysyms1-dev \
    libxcb-randr0-dev libxcb-shape0-dev libxcb-sync-dev libxcb-xfixes0-dev \
    libxcb-xinerama0-dev libxcb-dri3-dev libxcb-cursor-dev libxcb-dri2-0-dev \
    libxcb-present-dev libxcb-composite0-dev libxcb-ewmh-dev libxcb-res0-dev libxcb-util0-dev
```
Make sure you are using cmake version >= 3.18, and gcc, g++ version >= 9. Then run following cmds:
```
$ mkdir unix_build && cd unix_build
$ cmake ..
$ make lib -j4
```
Enable Sanitizer to debug memory/ub problem:
```
$ mkdir asan_build && cd asan_build
$ cmake -DVERNON_ENABLE_SANITIZERS=ON ..
```
Enable TSanitizer to debug thread problem:
```
$ mkdir tsan_build && cd tsan_build
$ cmake -DVERNON_ENABLE_TSAN=ON ..
```
build robot simulator
```
$ make veditor -j4
```
build tests
```
$ make tests -j4
$ ctest
```

## IOS Build
Simply use cmake and make, build lib only, make sure you have installed sdk
```
$ mkdir ios_build && cd ios_build
$ cmake -DBUILD_TARGET=ios-arm64 -G Xcode ..
$ cmake --build . --config Release --target lib
```

## Jetson Nano Build
Similar with Linux build, use following cmds:
```
$ mkdir jetson_build && cd jetson_build
$ cmake -DEMBEDED_DEVICE=ON ..
$ make veditor
```

## Isaac Lab Eanble
Please confirm you are using high performance NVIDIA GPU and only works on Windows and Linux.
```
$ cmake  -DENABLE_ISAACLAB=ON ..
```
Activate your python venv first and verify isaac lab installed with:
```
$ isaacsim
```
