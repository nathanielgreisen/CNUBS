# CNUBS motion library

Standalone C++20 spline and heading functions, with no Qt or editor dependency.

```cmake
add_subdirectory(path/to/motion)
target_link_libraries(your_target PRIVATE cnubs::motion)
```

Include `CNUBS/CNUBS.h`, `CNUBS/heading.h`, or `CNUBS/pathing.h`.
The API uses `Point`, float knots with a `[0, 1]` parameter domain, headings
in degrees, and a sample **count** (101 by default) in `splinePointVector`.
`elaluateDerivative` and `TangantHeadingSetting` retain their current API spelling.

Build independently:

```sh
cmake -S motion -B build-motion
cmake --build build-motion --config Release
```

The desktop visualizer links this library through `src/editor/motion/`.
That adapter converts editor doubles and parameter domains to the motion API,
and retains editor tools for validation, knot editing, higher derivatives,
arc-length sampling, and continuous heading sections. Its public interfaces are
editor implementation details; robot code only needs this motion directory.
