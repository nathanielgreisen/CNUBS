# CNUBS motion library

Standalone C++20 spline and heading functions, with no Qt or editor dependency.

```cmake
add_subdirectory(path/to/motion)
target_link_libraries(your_target PRIVATE cnubs::motion)
```

Include `CNUBS/CNUBS.h`, `CNUBS/heading.h`, or `CNUBS/pathing.h`.
The API uses `Point` coordinates in millimeters and float knots with a `[0, 1]`
parameter domain. Control points, evaluated positions, and lock-heading targets
all use millimeters. Position derivatives use millimeters per parameter unit
raised to the derivative order; they are not time derivatives.
Angle settings constructors accept degrees and store radians. Heading functions
and sampled headings return radians. `splinePointVector` takes a sample **count**
(101 by default).
`evaluatePositionDerivatives` and `TangantHeadingSetting` retain their current API spelling.

Build independently:

```sh
cmake -S motion -B build-motion
cmake --build build-motion --config Release
```

The desktop visualizer links this library through `src/editor/motion/`.
That adapter converts editor inches to motion millimeters, results back to
inches, and editor doubles and parameter domains to the motion API.
Editor UI, saved projects, and existing geometry exports retain their inch units.
The adapter retains editor tools for validation, knot editing, higher derivatives,
arc-length sampling, and continuous heading sections. Its public interfaces are
editor implementation details; robot code only needs this motion directory.
