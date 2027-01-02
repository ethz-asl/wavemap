#include <nanobind/nanobind.h>

#include "pywavemap/convert.h"
#include "pywavemap/indices.h"
#include "pywavemap/logging.h"
#include "pywavemap/maps.h"
#include "pywavemap/measurements.h"
#include "pywavemap/param.h"
#include "pywavemap/pipeline.h"

using namespace wavemap;  // NOLINT
namespace nb = nanobind;

NB_MODULE(_pywavemap_bindings, m) {
  m.doc() =
      "pywavemap\n"
      "*********\n"
      "A fast, efficient and accurate multi-resolution, multi-sensor 3D "
      "occupancy mapping framework.";

  // Forward the C++ library's log messages to Python's logging module
  setup_logging();

  // Bindings and implicit conversions for wavemap's config system
  nb::module_ m_param =
      m.def_submodule("param",
                      "param\n"
                      "=====\n"
                      "Submodule for wavemap's config system.");
  add_param_module(m_param);

  // Bindings for wavemap's index conversion functions
  nb::module_ m_convert = m.def_submodule(
      "convert",
      "convert\n"
      "=======\n"
      "Submodule with common conversion functions for wavemap index types.");
  add_convert_module(m_convert);

  // Bindings for index types
  add_index_bindings(m);

  // Bindings for measurement types
  add_measurement_bindings(m);

  // Bindings for map types
  add_map_bindings(m);

  // Bindings for measurement integration and map update pipelines
  add_pipeline_bindings(m);
}
