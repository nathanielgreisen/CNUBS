#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <stdexcept>
#include <string>
#include "CNUBS/CNUBS.h"
#include "CNUBS/heading.h"
#include "TOPP-RA/trajectory.h"

namespace py = pybind11;

namespace {
    template<typename Heading> void bindSetActivePath(py::module_& m) {
        m.def("setActivePath", [](const PreparedSpline& spline, const Heading& heading) {
            setActivePath(spline, heading);
        },
        py::arg("spline"),
        py::arg("heading"));
    }
} 

PYBIND11_MODULE(motion, m) {
    // Point struct from CNUBS.h
    py::class_<Point>(m, "Point") 
        .def(py::init<float, float>())
        .def_readwrite("x", &Point::x)
        .def_readwrite("y", &Point::y);

    // PreparedSpline struct from CNUBS.h
    py::class_<PreparedSpline>(m, "PreparedSpline")
        .def(py::init<const std::vector<Point>&, const std::vector<float>&>(), 
          py::arg("control_points"), py::arg("knots"));

    // evaluateSinglePoint() from CNUBS.h
    m.def("evaluateSinglePoint", 
    [](const PreparedSpline& spline, float u) {
        return evaluateSpline(spline, u, 0).values[0];
      }, 
      py::arg("spline"), py::arg("u"));

    // slight rework of evaluateSpline() to return a vector of Point objects instead of a SplineResult struct
    m.def("evaluateSplineDerivative",
    [](const PreparedSpline& spline, float u) {
        return evaluateSpline(spline, u, 1).values[1];
       },
       py::arg("spline"), py::arg("u"));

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

    bindSetActivePath<ConstantHeadingSetting>(m);
    bindSetActivePath<LinearHeadingSetting>(m);
    bindSetActivePath<TangentHeadingSetting>(m);
    bindSetActivePath<LockHeadingSetting>(m);

    py::class_<TrajectoryReferenceSample>(m, "TrajectoryReferenceSample")
       .def_readonly("time_ms", &TrajectoryReferenceSample::time_ms)
       .def_readonly("nominal_state", &TrajectoryReferenceSample::nominal_state)
       .def_readonly("nominal_voltage", &TrajectoryReferenceSample::nominal_voltage)
       .def_readonly("feedback_gain", &TrajectoryReferenceSample::feedbackGain);

    m.def("prepareSamples", [](std::uint32_t samplePeriodMs) {
        const auto result = prepareSamples(samplePeriodMs);
        if (const auto* error = std::get_if<PlanningError>(&result)) {
            if (*error == PlanningError::InvalidSamplePeriod) throw std::runtime_error("Sample period must be greater than zero.");
              if (*error == PlanningError::MotorCurrentLimitExceeded) throw std::runtime_error("Trajectory exceeds a motor current limit.");
              if (*error == PlanningError::BatteryCurrentLimitExceeded) throw std::runtime_error("Trajectory exceeds the estimated battery current budget.");
            throw std::runtime_error("Trajectory planning failed (error " + std::to_string(static_cast<int>(*error)) + ").");
        }
        return std::get<std::size_t>(result);
    },
    py::arg("sample_period_ms")
    );

    m.def("getSample", &getSample, py::arg("index"));
}
