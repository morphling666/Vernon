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
first make sure you have install qt6 opensource version. Use vcpkg to install package
```
$ vcpkg install eigen opencv jsoncpp tinyxml2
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
$ brew install eigen opencv jsoncpp tinyxml2
```

### Download Qt Creator
you can use qmake build system or cmake build system
qmake:
```
$ qmake Vernon.pro
$ make -j4
```
cmake:
```
$ mkdir build && cd build
$ cmake ..
$ make -j4
```


### Generate binary and run
qmake build binary path
```
$ ./bin/Vernon.app/Contents/MacOS/Vernon
```
cmake build binary path
```
$ ./build/Vernon.app/Contents/MacOS/Vernon
```

