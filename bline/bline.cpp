// Copyright (c) BLine-Lib contributors.
// Licensed under the BSD 3-Clause License. See LICENSE for details.

// The extension module's entry point.
//
// semiwrap generates one `initWrapper` for the whole module and leaves the
// PYBIND11_MODULE to the project, which is what gives this file somewhere to
// add bindings the autowrapper cannot produce.

#include <string>

#include <semiwrap_init.bline._bline.hpp>

#include <bline/Alerts.hpp>
#include <bline/following/FollowerSession.hpp>

SEMIWRAP_PYBIND11_MODULE(m) {
  initWrapper(m);

  // bline/Alerts.hpp is not autowrapped: cxxheaderparser cannot parse the
  // constrained variadic `detail::RaiseAlert` template. Nothing is lost -- the
  // formatting overload is how the library writes its own diagnostics and has
  // no Python caller -- but the two things a robot program does want from that
  // header are bound here instead.
  //
  // std::string rather than the header's std::string_view: pybind11 would keep
  // a view onto a temporary otherwise.
  m.attr("ALERT_GROUP") = std::string{bline::kAlertGroup};

  m.def("clear_alerts", &bline::ClearAlerts,
        "Clears every alert this library has raised.\n"
        "\n"
        "Alerts persist once raised, which is what you want for a path that\n"
        "failed validation at startup. A program that rebuilds its paths\n"
        "between routines -- or a test that wants to see only what the code\n"
        "under test reported -- can call this to drop the previous set.\n"
        "Alerts raised afterwards reappear normally.");

  // FollowerSession's time source, four logging consumers and rotation
  // override live in a function-local static inside the follower -- one
  // process-wide set of hooks, exactly as in the Java and C++ lines. From
  // Python each one can hold a callable, and that static is destroyed during
  // static teardown, which runs *after* the interpreter has been finalized.
  // Releasing a Python object there is fatal: the process dies on exit with
  // "gilstate_tss_set: failed to set current tstate".
  //
  // Clearing them from atexit drops the references while the interpreter is
  // still alive. A program that sets a hook and never clears it -- which is
  // every robot program, and every test that drives the engine with a fake
  // clock -- then exits cleanly.
  py::module_::import("atexit").attr("register")(py::cpp_function([] {
    using bline::following::FollowerSession;
    FollowerSession::SetTimestampSupplier(nullptr);
    FollowerSession::SetPoseLoggingConsumer(nullptr);
    FollowerSession::SetTranslationListLoggingConsumer(nullptr);
    FollowerSession::SetDoubleLoggingConsumer(nullptr);
    FollowerSession::SetBooleanLoggingConsumer(nullptr);
    FollowerSession::ClearRotationOverride();
  }));
}
