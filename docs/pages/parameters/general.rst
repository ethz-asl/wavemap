General
#######
.. highlight:: cpp
.. rstcheck: ignore-directives=doxygenstruct

The settings in the config's ``general`` section control wavemap's general behavior. In the following sections, we cover what options are available depending on which wavemap interface is used.

C++ Library
***********
The behavior of wavemap's C++ library is fully controlled by configuring its individual components, such as the ``map`` and ``measurement_integrators``. Therefore, it does not have a general config.

The only exception is logging, which is configured globally. By default, all messages are printed to `stderr`. The minimum severity level can be changed as follows::

  #include <wavemap/core/utils/logging.h>

  wavemap::logging::setLevel(wavemap::logging::Level::kWarning);

To forward wavemap's messages to your own logging framework, register a function that will be called for each message::

  void myLogSink(wavemap::logging::Level level, const char* file, int line,
                 const std::string& message) {
    // Forward the message to your logger
  }

  wavemap::logging::setSink(myLogSink);

Note that this function might be called from multiple threads at once.

.. _configuration_general_python:

Python API
**********
Just like the C++ library, pywavemap is configured through its individual components and has no general config.

Its messages are forwarded to the ``"pywavemap"`` logger of Python's `logging <https://docs.python.org/3/library/logging.html>`_ module. Unless you configure this module, warnings and errors are printed to `stderr` without their severity or location, and info messages are hidden. To show all messages, including these details, call:

.. code-block:: python

  import logging

  logging.basicConfig(
      format="[%(levelname)s] %(filename)s:%(lineno)d: %(message)s")
  logging.getLogger("pywavemap").setLevel(logging.INFO)

Messages from wavemap's internal worker threads are always printed to `stderr`. They are only logged if an internal check fails, right before the program is aborted.

Note that other Python threads can run while a message is being logged. If you use the same ``Pipeline`` or map from multiple threads, protect it with a lock.

ROS1 Interface
**************
When using wavemap's ROS1 server, the following ``general`` settings are available:

.. doxygenstruct:: wavemap::RosServerConfig
    :project: wavemap_ros1
    :members:
