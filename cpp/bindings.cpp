// Makes the C++ state machine usable from Python as module aeb_cpp.
#include <pybind11/pybind11.h>

#include "brake_state_machine.hpp"

// Plain integers in and out, so Python's IntEnums can be passed and compared directly.
PYBIND11_MODULE(aeb_cpp, m) {
    pybind11::class_<aeb::BrakeStateMachine>(m, "BrakeStateMachine")
        .def(pybind11::init<>())
        .def("step", [](aeb::BrakeStateMachine& self, double t, bool visible, int danger,
                        double closing, double ego_speed) {
            return static_cast<int>(
                self.step(t, visible, static_cast<aeb::Danger>(danger), closing, ego_speed));
        })
        .def_property_readonly("state", [](const aeb::BrakeStateMachine& self) {
            return static_cast<int>(self.state());
        });
}
