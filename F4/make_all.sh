#!/bin/bash
set -e

make blackpill-f401
make blackpill-f411
make discovery-f407
make generic-pa1

echo "All STM32F4 targets built successfully!"
