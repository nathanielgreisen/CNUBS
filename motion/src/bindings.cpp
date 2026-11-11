#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "CNUBS/CNUBS.h"
#include "CNUBS/heading.h"

namespace py = pybind11;

PYBIND11_MODULE(motion, m) {
    // Point struct from CNUBS.h
    py::class_<Point>(m, "Point") 
        .def(py::init<float, float>())
        .def_readwrite("x", &Point::x)
        .def_readwrite("y", &Point::y);

    // evaluateSinglePoint() from CNUBS.h
    m.def("evaluateSinglePoint", &evaluateSinglePoint, 
      py::arg("control_points"), py::arg("knots"),
      py::arg("u"), py::arg("degree") = 4);
}