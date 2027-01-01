#include "pywavemap/logging.h"

#include <string>

#include <nanobind/nanobind.h>
#include <wavemap/core/utils/logging.h>

namespace nb = nanobind;

namespace wavemap {
namespace {
int toPythonLevel(logging::Level level) {
  switch (level) {
    case logging::Level::kInfo:
      return 20;  // logging.INFO
    case logging::Level::kWarning:
      return 30;  // logging.WARNING
    case logging::Level::kError:
      return 40;  // logging.ERROR
    case logging::Level::kFatal:
    default:
      return 50;  // logging.CRITICAL
  }
}

void logToPython(logging::Level level, const char* file, int line,
                 const std::string& message) {
  // NOTE: The bindings hold the GIL while they wait for wavemap's worker
  //       threads. Calling Python from these threads would therefore deadlock.
  if (!PyGILState_GetThisThreadState()) {
    logging::logToStderr(level, file, line, message);
    return;
  }

  // NOTE: This function is called from a destructor, so exceptions can't be
  //       passed on to the caller.
  nb::gil_scoped_acquire gil;
  try {
    constexpr const char* kLoggerName = "pywavemap";
    const int py_level = toPythonLevel(level);
    const nb::object logger =
        nb::module_::import_("logging").attr("getLogger")(kLoggerName);
    if (!nb::cast<bool>(logger.attr("isEnabledFor")(py_level))) {
      return;
    }
    // NOTE: Messages can include file paths, which aren't always valid UTF-8.
    const nb::object py_message = nb::steal(PyUnicode_DecodeUTF8(
        message.data(), static_cast<Py_ssize_t>(message.size()), "replace"));
    // NOTE: We create the record ourselves, as Python would otherwise report
    //       the location of the Python code that called wavemap.
    logger.attr("handle")(logger.attr("makeRecord")(
        kLoggerName, py_level, file, line, py_message,
        /*args*/ nb::tuple(), /*exc_info*/ nb::none()));
  } catch (nb::python_error& error) {
    if (error.matches(PyExc_KeyboardInterrupt)) {
      // Raise the interrupt again once we're back in Python
      PyErr_SetInterrupt();
    } else {
      error.discard_as_unraisable("pywavemap's log forwarding");
    }
  }
}
}  // namespace

void setup_logging() {
  logging::setSink(&logToPython);
  // Stop using Python's logging module before the interpreter shuts down
  nb::module_::import_("atexit").attr("register")(
      nb::cpp_function([]() { logging::setSink(nullptr); }));
}
}  // namespace wavemap
