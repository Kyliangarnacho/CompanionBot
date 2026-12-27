#include "companionbot_control/hardware_motion.hpp"
#include <pybind11/pybind11.h>
namespace py=pybind11;
using namespace companionbot::follow;
PYBIND11_MODULE(_hardware_runtime,module) {
  // Types are registered by the existing sole follow module.
  py::module_::import("companionbot_follow._native_runtime");
  py::class_<HardwareMotionRuntime>(module,"HardwareMotionRuntime")
    .def(py::init<std::shared_ptr<MotionAuthority>,ProducerConfig,bool>())
    .def("start",&HardwareMotionRuntime::start,py::call_guard<py::gil_scoped_release>())
    .def("close",&HardwareMotionRuntime::close,py::call_guard<py::gil_scoped_release>())
    .def("check_health",&HardwareMotionRuntime::check_health,py::call_guard<py::gil_scoped_release>())
    .def("report_json",&HardwareMotionRuntime::report_json,py::call_guard<py::gil_scoped_release>());
}
