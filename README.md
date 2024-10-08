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
### Install the tools
first make sure you have install some version of Visual Studio. Use vcpkg to install package
```
$ git clone https://github.com/microsoft/vcpkg.git
$ .\vcpkg\bootstrap-vcpkg.bat
$ .\vcpkg\vcpkg install eigen3 opencv4 glew glfw3 gtest
```
cmake:
```
$ mkdir build && cd build
$ cmake ..
$ make -j4
```
if you have installed visual studio. you can directly try:
```
$ ./setup.bat build
```
## MACOS Build
### Install the tools
first make sure you have install qt6 opensource version.
```
$ brew install cmake eigen opencv glfw googletest
```

### Download Qt Creator
you can use cmake to build system:
```
$ mkdir build && cd build
$ cmake ..
$ make -j4
```


### Generate binary and run
macos cmake build binary path
```
$ ./build/Vernon.app/Contents/MacOS/Vernon
```

windows cmake build binary path
```
$ ./build/applications/robot_simulator/Release/Editor
```
