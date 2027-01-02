#include "pywavemap/logging.h"

#include <map>
#include <string>

#include <nanobind/stl/string.h>
#include <wavemap/core/utils/logging.h>

using namespace nb::literals;  // NOLINT

namespace wavemap {
void add_logging_module(nb::module_& m_logging) {
  m_logging.def(
      "set_level",
      [](const std::string& level) {
        static const std::map<std::string, logging::Level> kLevels = {
            {"info", logging::Level::kInfo},
            {"warning", logging::Level::kWarning},
            {"error", logging::Level::kError},
            {"fatal", logging::Level::kFatal}};
        if (const auto it = kLevels.find(level); it != kLevels.end()) {
          logging::setLevel(it->second);
        } else {
          WAVEMAP_LOG(Warning) << "Ignoring unknown logging level \"" << level
                               << "\". Supported levels are \"info\", "
                                  "\"warning\", \"error\" and \"fatal\".";
        }
      },
      "level"_a = "info", "Set pywavemap's logging level.");
}
}  // namespace wavemap
