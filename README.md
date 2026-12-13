# CNUBS

To build, you will have to make a .venv and install some dependencies.
I decided to use Python v3.14.0, so make sure you are using around that version.

`pip install PySide6` - This is for QT application development.

`pip install pybind11` - This is needed for using C++ functions in python.

`pip install psutil` - This is needed for automatically formatting data and sending it to an SD card.

I included my .vscode folder because it has some important runtime commands. The project can still be ran without it, but you would have to include some extra flags in your run. The .vscode folder SHOULD work on every device.

Make sure you build the backend before running the python file:
``` sh
cmake -S motion -B build/pybind

cmake --build build/pybind --target motion --config Release
```
