#!/bin/bash

mkdir -p build

# Configure CMake and build
cmake -B build ./ -DPYTHON=false -DCMAKE_BUILD_TYPE=Debug
make -C build -j$(nproc)


# build exec for python

# cmake -B build ./ -DPYTHON=true -DCMAKE_BUILD_TYPE=Release
# make -C build -j