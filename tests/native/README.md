# QDog native checks

Run from the repository root with a C++17 compiler and CMake 3.14 or newer.
The executable uses only the standard library and the checked-in QDog sources.

```sh
cmake -S tests/native -B build/native -DCMAKE_BUILD_TYPE=Release
cmake --build build/native --config Release
cd build/native
ctest -C Release --output-on-failure
```

Six in-memory fixtures check endpoint connectivity, clearance over a fitted
floor, height conversion between standing cells and support surfaces, scan
pairing at the timestamp tolerance, acceleration and jerk limits, and a
controller stop after point-cloud expiry. The program exits with status 1
on the first failed check. It does not launch ROS, connect to hardware, or
run the six-terrain benchmark.

The other targets check the upstream LiDAR pairing logic and the new
multilevel graph functions. With Python 3 available, CTest runs
`compare.py` to check each of 14,588 allowed cells against the six
archived fixtures. It compares 26-bit neighbor masks, distances to
unsupported columns, and squared edge penalties. The endpoint test
includes a case in which a later Chebyshev shell contains a closer cell.
