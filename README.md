[![CI](https://github.com/morphling666/Vernon/actions/workflows/main.yml/badge.svg?branch=master)](https://github.com/morphling666/Vernon/actions/workflows/main.yml)
Vernon
===
# Powerful Graphics Engine
It is a supler powerful engine which supports 3D modeling, material creation, physics simulation and Robotics control.

![image](./backup/modeling.png)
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

