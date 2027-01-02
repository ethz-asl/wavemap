ROS2 Interface
##############
.. rstcheck: ignore-roles=gh_file

In the sections that follow, we start by providing an overview of the packages that are included in wavemap's ROS2 interface. We then explain how you can interact with wavemap in your own ROS nodes.

Overview of packages
********************
Wavemap's ROS2 interface consists of the following packages:

* ``wavemap``: A wrapper that makes wavemap's C++ library available in colcon workspaces
* ``wavemap_msgs``: Message types to transmit wavemap maps over ROS
* ``wavemap_ros_conversions``: Conversions between ROS and internal wavemap types
* ``wavemap_all``: A meta package that builds all of the above packages

Your own code
*************
We now briefly discuss how to set up your own ROS2 package to use wavemap, before proceeding to code examples.

.. tip::

    An example package that combines the setup steps and code examples that follow can be found :gh_file:`here <interfaces/ros2/wavemap_examples_ros2>`.

Build configuration
===================
For illustration purposes, we will assume your package uses ``wavemap``, ``wavemap_msgs`` and ``wavemap_ros_conversions``.

First, declare them as dependencies in your package's `package.xml`:

.. code-block:: XML

    <depend>wavemap</depend>
    <depend>wavemap_msgs</depend>
    <depend>wavemap_ros_conversions</depend>

Next, import them in your package's `CMakeLists.txt`:

.. code-block:: cmake

    find_package(wavemap REQUIRED)
    find_package(wavemap_msgs REQUIRED)
    find_package(wavemap_ros_conversions REQUIRED)

Finally, link your libraries and executables to them:

.. code-block:: cmake

    target_link_libraries(your_target PUBLIC wavemap_ros_conversions::wavemap_ros_conversions)

The conversions already include wavemap's ``core`` library and messages. If your code also uses wavemap's ``io`` or ``pipeline`` libraries, link to ``wavemap::wavemap_io`` or ``wavemap::wavemap_pipeline`` as well.

We **strongly recommend** to also call the ``set_wavemap_target_properties`` function to ensure your target's compilation options are compatible with those of wavemap:

.. code-block:: cmake

      set_wavemap_target_properties(your_target)

Code examples
=============
Since wavemap's ROS2 interface extends its C++ API, all of the :ref:`C++ API's code examples <cpp-code-examples>` can directly be used in ROS.

Additionally, the following code can be used to receive maps over a ROS topic

.. literalinclude:: ../../../interfaces/ros2/wavemap_examples_ros2/io/receive_map_over_ros.cc
    :language: c++

and maps can be sent over ROS with

.. literalinclude:: ../../../interfaces/ros2/wavemap_examples_ros2/io/send_map_over_ros.cc
    :language: c++

Migrating from ROS1
*******************
The packages have the same names in ROS1 and ROS2, and the conversion functions in ``wavemap_ros_conversions`` have nearly the same signatures. The main differences are:

* ROS2 maps of type ``hashed_wavelet_octree`` and ``hashed_chunked_wavelet_octree`` are transmitted as flat arrays, which are faster to send. This only matters if you access the messages' fields directly instead of using the conversion functions.
* ``convert::rosMsgToMap`` keeps the existing map if a message is invalid, instead of resetting it to a ``nullptr``.
* Config files are loaded with ``convert::yamlFileToParams``, which replaces ``param::convert::toParamMap``.

Acknowledgements
****************
We thank `akhilj95 <https://github.com/akhilj95>`_ and `Forestry-Robotics-UC <https://github.com/Forestry-Robotics-UC>`_, whose `community port <https://github.com/Forestry-Robotics-UC/wavemap2>`_ of wavemap to ROS2 inspired several parts of this interface.
