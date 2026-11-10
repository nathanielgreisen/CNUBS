# CNUBS

To build, you will have to make a .venv and install some dependencies.
I decided to use Python v3.14.0, so make sure you are using that EXACT version.

`pip install PySide6` - This is for QT application develpoment

`pip install pybind11` - This is needed for using C++ functions in python

I included my .vscode folder because it has some important runtime commands. The project can still be ran without it, but you would have to include some extra flags in your run. The .vscode folder SHOULD work on every device.

Whenever changing the motion library (the C++ backend) make sure you build it before running the actual program in Python, or it will not work. If you need a quick method to build the program, running this from project root works on my mac:
``` c++
cmake -S motion -B build/pybind \
  -DPython_EXECUTABLE="$PWD/.venv/bin/python" \
  -Dpybind11_DIR="$(.venv/bin/python -m pybind11 --cmakedir)"

cmake --build build/pybind --target motion
```