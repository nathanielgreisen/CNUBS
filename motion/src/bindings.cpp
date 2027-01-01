#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <stdexcept>
#include <string>
#include "CNUBS/CNUBS.h"
#include "CNUBS/heading.h"
#include "CNUBS/headingProfile.h"
#include "Robot/robotConfig.h"
#include "TOPP-RA/trajectory.h"

namespace py = pybind11;

namespace {
    template<typename Mode>
    void bindHeadingRangeMode(py::class_<HeadingRangeSetting>& binding) {
        binding.def(py::init([](double endU, const Mode& mode) {
            return HeadingRangeSetting{endU, mode};
        }), py::arg("end_u"), py::arg("mode"));
    }

    template<typename Heading> void bindSetActivePath(py::module_& m) {
        m.def("setActivePath", [](const PreparedSpline& spline, const Heading& heading) {
            setActivePath(spline, heading);
        },
        py::arg("spline"),
        py::arg("heading"));
    }

    FunctionArgument readFunctionArgument(py::handle value) {
        if (py::isinstance<py::bool_>(value)) {
            return py::cast<bool>(value);
        }
        if (py::isinstance<py::int_>(value)) {
            return py::cast<std::int64_t>(value);
        }
        if (py::isinstance<py::float_>(value)) {
            return py::cast<double>(value);
        }
        if (py::isinstance<py::str>(value)) {
            return py::cast<std::string>(value);
        }

        throw py::type_error("Function arguments must be bool, int, float, or string");
    }
} 

PYBIND11_MODULE(motion, m) {
    // Point struct from CNUBS.h
    py::class_<Point>(m, "Point") 
        .def(py::init<float, float>())
        .def_readwrite("x", &Point::x)
        .def_readwrite("y", &Point::y);

    // robot model that updates the backend 
    py::class_<WheelSettings>(m, "WheelSettings")
        .def_readwrite("position", &WheelSettings::position)
        .def_readwrite("rolling_angle", &WheelSettings::rollingAngle)
        .def_readwrite("radius", &WheelSettings::radius)
        .def_readwrite("max_speed", &WheelSettings::maxSpeed)
        .def_readwrite("max_acceleration", &WheelSettings::maxAcceleration)
        .def_readwrite("min_acceleration", &WheelSettings::minAcceleration)
        .def_readwrite("k_s", &WheelSettings::kS)
        .def_readwrite("k_v", &WheelSettings::kV)
        .def_readwrite("back_emf", &WheelSettings::backEmf)
        .def_readwrite("resistance", &WheelSettings::resistance)
        .def_readwrite("torque_constant", &WheelSettings::torqueConstant)
        .def_readwrite("reflected_inertia", &WheelSettings::reflectedInertia)
        .def_readwrite("maximum_current", &WheelSettings::maximumCurrent)
        .def_readwrite("friction_transition_speed", &WheelSettings::frictionTransitionSpeed);

    py::class_<DriveSettings>(m, "DriveSettings")
        .def_readwrite("wheels", &DriveSettings::wheels)
        .def_readwrite("maximum_voltage", &DriveSettings::maximumVoltage)
        .def_readwrite("battery_voltage", &DriveSettings::batteryVoltage)
        .def_readwrite("maximum_battery_current", &DriveSettings::maximumBatteryCurrent)
        .def_readwrite("motor_driver_efficiency", &DriveSettings::motorDriverEfficiency)
        .def_readwrite("auxiliary_current", &DriveSettings::auxiliaryCurrent);

    py::class_<RobotModelSettings>(m, "RobotModelSettings")
        .def_readwrite("mass_kg", &RobotModelSettings::massKg)
        .def_readwrite("yaw_inertia_kg_m2", &RobotModelSettings::yawInertiaKgM2);

    py::class_<RobotConfig>(m, "RobotConfig")
        .def_readwrite("drive", &RobotConfig::drive)
        .def_readwrite("model", &RobotConfig::model);

    m.def("makeDefaultRobotConfig", &makeDefaultRobotConfig);
    m.def("makeBigRobotConfig", &makeBigRobotConfig);
    m.def("makeSmallRobotConfig", &makeSmallRobotConfig);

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

    py::class_<SmoothHeadingHandoff>(m, "SmoothHeadingHandoff")
        .def(py::init<>());

    auto headingRange = py::class_<HeadingRangeSetting>(m, "HeadingRangeSetting");
    bindHeadingRangeMode<ConstantHeadingSetting>(headingRange);
    bindHeadingRangeMode<LinearHeadingSetting>(headingRange);
    bindHeadingRangeMode<TangentHeadingSetting>(headingRange);
    bindHeadingRangeMode<LockHeadingSetting>(headingRange);
    bindHeadingRangeMode<SmoothHeadingHandoff>(headingRange);

    // Heading functions from heading.h
    m.def("constantHeading", &constantHeading);
    m.def("linearHeading", &linearHeading);
    m.def("tangentHeading", &tangentHeading);
    m.def("lockHeading", &lockHeading);

    bindSetActivePath<ConstantHeadingSetting>(m);
    bindSetActivePath<LinearHeadingSetting>(m);
    bindSetActivePath<TangentHeadingSetting>(m);
    bindSetActivePath<LockHeadingSetting>(m);

    m.def("setActivePath", [](const PreparedSpline& spline, const std::vector<HeadingRangeSetting>& ranges) {
        setActivePath(spline, ranges);
    },
    py::arg("spline"), py::arg("ranges"));

    m.def("setFunctionFlags", [](const py::dict& flags) {
        std::vector<FunctionMarker> markers;

        for (const auto& [key, value] : flags) {
            const auto data = py::cast<py::dict>(value);
            const auto entries = data["functions"].cast<py::list>();
            FunctionMarker marker{py::cast<int>(key) / 100.0, {}};

            for (const auto& entry : entries) {
                const auto record = py::cast<py::dict>(entry);
                TrajectoryFunction function{
                    record["id"].cast<std::int64_t>(),
                    record["function"].cast<std::string>(),
                    {}
                };

                const auto args = record["args"].cast<py::dict>();
                for (const auto& [name, arg] : args) {
                    function.args.emplace_back(py::cast<std::string>(name), readFunctionArgument(arg));
                }
                marker.functions.push_back(std::move(function));
            }

            markers.push_back(std::move(marker));
        }

        setFunctionFlags(std::move(markers));
    }, py::arg("flags"));

    py::class_<TrajectoryReferenceSample>(m, "TrajectoryReferenceSample")
       .def_readonly("time_ms", &TrajectoryReferenceSample::time_ms)
       .def_readonly("nominal_state", &TrajectoryReferenceSample::nominal_state)
       .def_readonly("nominal_voltage", &TrajectoryReferenceSample::nominal_voltage)
       .def_readonly("feedback_gain", &TrajectoryReferenceSample::feedbackGain)
       .def_readonly("correction_cost", &TrajectoryReferenceSample::correctionCost)
       .def_property_readonly("functions", [](const TrajectoryReferenceSample& sample) {
            py::list functions;
            for (const auto& function : sample.functions) {
                py::dict args;
                for (const auto& [name, value] : function.args) {
                    args[py::str(name)] = py::cast(value);
                }
                py::dict record;
                record["id"] = function.id;
                record["function"] = function.function;
                record["args"] = std::move(args);
                functions.append(std::move(record));
            }
            return functions;
       });

    m.def("prepareSamples", [](std::uint32_t samplePeriodMs, const RobotConfig* config) {
        const auto result = config ? prepareSamples(samplePeriodMs, *config) : prepareSamples(samplePeriodMs);
        if (const auto* error = std::get_if<PlanningError>(&result)) {
            if (*error == PlanningError::InvalidSamplePeriod) throw std::runtime_error("Sample period must be greater than zero.");
            throw std::runtime_error("Trajectory planning failed (error " + std::to_string(static_cast<int>(*error)) + ").");
        }
        return std::get<std::size_t>(result);
    },
    py::arg("sample_period_ms"), py::arg("config") = py::none()
    );

    m.def("getSample", &getSample, py::arg("index"));
}
