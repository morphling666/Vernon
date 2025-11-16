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

## Windows Build
If you are using msvc, you can use the following cmd to build.
build library only, note: msbuild should eat ```--config Release/Debug```. 
```
$ mkdir cmake_build && cd cmake_build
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
Simply use cmake and make, build lib only
```
$ mkdir cmake_build && cd cmake_build
$ cmake ..
$ make lib -j4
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
## Isaac Lab Eanble
Please confirm you are using high performance NVIDIA GPU
```
$ cmake  -DENABLE_ISAACLAB=ON ..
```
Activate your python venv first and verify isaac lab installed with:
```
$ isaacsim
```
