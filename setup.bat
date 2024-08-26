if "%1" == "clean" (
    echo Cleaning...
    msbuild /t:clean build/Vernon.sln
) else if "%1" == "build" (
    echo Building all...
    mkdir build
    cd build
    cmake ..
    cd ..
    msbuild /t:Editor /m:4 /p:Configuration=Release /p:Platform=x64 /p:AdditionalOptions="/bigobj" build/Vernon.sln
) else (
    echo Invalid parameter. Usage: script.bat clean | all
)