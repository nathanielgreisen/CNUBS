# CNUBS math - fresh start

The previous math headers, implementations, and motion tests have been removed.

Write the new public headers in `include/cnubs/` and implementations in `src/`.
There are currently no math implementations or motion tests.

`CMakeLists.txt` retains an interface target as a build scaffold. When new `.cpp`
files are ready, change it to a compiled library and list those source files.

The existing editor and visualizer source is retained, but still references the
removed API. They cannot compile until a replacement is implemented and connected.
