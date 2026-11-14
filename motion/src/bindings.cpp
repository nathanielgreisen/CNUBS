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
      py::arg("u"), py::arg("degree") = cnubsDegree);

    // slight rework of evaluateSpline() to return a vector of Point objects instead of a SplineResult struct
    m.def("evaluateSplineDerivative",
    [](const std::vector<Point>& controlPoints,
       const std::vector<float>& knots,
       float u) {
        const PreparedSpline spline(controlPoints, knots);
        return evaluateSpline(spline, u, 1).values[1];
       },
       py::arg("control_points"), py::arg("knots"), py::arg("u"));

    // ConstantHeadingSetting struct from heading.h
    py::class_<ConstantHeadingSetting>(m, "ConstantHeadingSetting")
        .def(py::init<float>());

    // LinearHeadingSetting struct from heading.h
    py::class_<LinearHeadingSetting>(m, "LinearHeadingSetting")
        .def(py::init<float, float>());

    // TangentHeadingSetting struct from heading.h
    py::class_<TangentHeadingSetting>(m, "TangentHeadingSetting")
        .def(py::init<float>());

    // LockHeadingSetting struct from heading.h
    py::class_<LockHeadingSetting>(m, "LockHeadingSetting")
        .def(py::init<Point>());

    // Heading functions from heading.h
    m.def("constantHeading", &constantHeading);
    m.def("linearHeading", &linearHeading);
    m.def("tangentHeading", &tangentHeading);
    m.def("lockHeading", &lockHeading);
}