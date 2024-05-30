#!/bin/bash

# Exit script on any error
set -e

# Navigate to the project root directory
script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" &> /dev/null && pwd)
project_root=$(cd "$script_dir/.." && pwd)

cd "$project_root"

# Clone vcpkg if it doesn't exist
if [ ! -d "./vcpkg" ]; then
    git clone https://github.com/microsoft/vcpkg.git
    cd vcpkg
    ./bootstrap-vcpkg.sh
    cd ..
fi

# Setup vcpkg environment variables (path might differ based on your setup)
export VCPKG_ROOT=$project_root/vcpkg
export PATH=$VCPKG_ROOT:$PATH

# Install dependencies using vcpkg
vcpkg install jsoncpp tinyxml2 opencv4 eigen3

# Create and navigate to build directory
mkdir -p build
cd build

# Configure the project using CMake
cmake .. -DCMAKE_TOOLCHAIN_FILE=$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake

# Build the project
make

echo "Project successfully built!"