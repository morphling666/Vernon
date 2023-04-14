[![CI](https://github.com/morphling666/Vernon/actions/workflows/main.yml/badge.svg?branch=master)](https://github.com/morphling666/Vernon/actions/workflows/main.yml)
Vernon
===
Powerful Graphics Engine
![image](./backup/modeling.png)
### Install the tools
first make sure you have install qt
```
$ brew install eigen opencv
```

### Download Qt Creator
you can use qmake build system or cmake build system
qmake:
```
$ qmake Metaverse.pro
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
$ ./Metaverse.app/Contents/MacOS/Metaverse
```
cmake build binary path
```
$ build/Vernon
```

