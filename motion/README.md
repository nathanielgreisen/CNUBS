# CNUBS motion library

This directory is a standalone C++20 library. Copy `motion/` into another
project or add it as a CMake subdirectory. It requires only the C++ standard
library, with no Qt, editor files, display state, or robot hardware.

```cmake
add_subdirectory(path/to/motion)
target_link_libraries(your_application PRIVATE cnubs::motion)
```

```cpp
#include <cnubs/PathDefinition.hpp>
#include <cnubs/HeadingProfile.hpp>

cnubs::PathDefinition path;
const auto position = path.spline.evaluate(0.5);
const cnubs::HeadingProfile heading(path.spline, path.headingPlan);
const auto orientation = heading.evaluate(0.5);
```

`PathDefinition` contains geometry and heading inputs only. `QuarticCNUBS`,
`KnotGenerator`, `ArcLengthTable`, and `HeadingProfile` own the mathematical
calculations. `PathEditing` provides the existing point, knot and heading-section
editing operations; it returns values or success/failure and never manages
widgets, selection, undo history or files.

Build and test this directory independently:

```sh
cmake -S motion -B build-motion -DCNUBS_MOTION_BUILD_TESTS=ON
cmake --build build-motion --config Release
ctest --test-dir build-motion -C Release --output-on-failure
```

When consuming the library, its tests default to off. A standalone build defaults
to enabling tests; set `CNUBS_MOTION_BUILD_TESTS=OFF` to build just the library.

## Dependency boundary

The visualizer depends on the editor library, and the editor depends on this
library. Nothing here includes files from either editor or GUI directories.
Positions use the existing field-inch convention; derivatives are with respect
to the dimensionless path parameter, not time. Field size and screen-coordinate
conversion belong to the visualizer, not to spline samples.

Only the existing step 1 functionality is implemented. Future planning and
tracking stages belong in this library (or other standalone libraries with
explicit dependencies). Hardware and simulation adapters supply measurements
and apply commands outside the mathematical stages. There are no placeholder
implementations of the remaining eight steps.

This extraction preserves the existing spline and heading formulas, shortest-turn
policy, transition blending, and required-stop behavior. Duplicate/near-duplicate knot insertions are rejected without modifying the
curve. Knot validation and interior-knot editing reject non-finite values.
