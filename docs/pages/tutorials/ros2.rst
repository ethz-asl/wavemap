ROS2 Interface
##############
.. rstcheck: ignore-roles=gh_file

In the sections that follow, we start by providing an overview of the packages that are included in wavemap's ROS2 interface. We then discuss how they can be configured to process your own sensor data. Finally, we explain how you can interact with wavemap in your own ROS nodes.

Overview of packages
********************
Wavemap's ROS2 interface consists of the following packages:

* ``wavemap``: A wrapper that makes wavemap's C++ library available in colcon workspaces
* ``wavemap_msgs``: Message types to transmit wavemap maps over ROS
* ``wavemap_ros_conversions``: Conversions between ROS and internal wavemap types
* ``wavemap_ros``: The ROS server, a tool to process bags, and example config and launch files
* ``wavemap_rviz_plugin``: RViz plugin to efficiently visualize and inspect wavemap maps
* ``wavemap_all``: A meta package that builds all of the above packages

Your own data
*************
The only requirements to run wavemap on your own robot are:

1. a source of depth measurements,
2. sensor pose (estimates) for each measurement.

Wavemap's ROS2 server subscribes to depth images and pointclouds, and looks up the sensor's pose at the time of each measurement in the TF tree. It can be started with:

.. code-block:: bash

    ros2 launch wavemap_ros wavemap_server.launch.xml config_file:=/path/to/your/config.yaml

We provide example :gh_file:`config files <interfaces/ros2/wavemap_ros/config>` for several sensors. An overview of all the available settings is provided on the :doc:`parameters page <../parameters/index>`. To use the time of a simulator, also set ``use_sim_time:=true``.

Poses
=====
Wavemap does not estimate the sensor's pose. It therefore has to be used together with an odometry or SLAM system, or a robot that provides its own state estimate. Please make sure that:

* the TF tree connects the sensor's frame to the ``world_frame`` that is set in the config file (``odom`` in our examples),
* poses and measurements are timestamped with the same clock.

Measurements are queued until their pose is available. If you see warnings about dropped measurements, one of these points is usually the cause.

Example sensors
===============
The following launch files start a sensor's driver together with wavemap. We have not been able to test them on real sensors yet, so please `let us know <https://github.com/ethz-asl/wavemap/issues>`_ if something doesn't work as expected.

Ouster LiDARs
-------------
Install the `Ouster driver <https://github.com/ouster-lidar/ouster-ros/tree/ros2>`_, for example with ``sudo apt install ros-jazzy-ouster-ros``. In Lyrical, it currently has to be built from source. Then run:

.. code-block:: bash

    ros2 launch wavemap_ros ouster.launch.xml sensor_hostname:=192.168.1.100

This uses our config for the OS0-128. For other models, set the ``config_file`` argument and update the projection model's settings to match your sensor. The required pose is that of the ``os_sensor`` frame.

.. note::

    If you start the driver yourself, set its ``point_cloud_frame`` parameter to ``os_sensor``. Wavemap's projection model for Ouster LiDARs expects points in this frame, while the driver uses ``os_lidar`` by default.

Livox MID-360
-------------
Build `livox_ros_driver2 <https://github.com/Livox-SDK/livox_ros_driver2>`_ by following its instructions, and source its workspace. Then build (or rebuild) wavemap, such that it can find the driver's message type, and run:

.. code-block:: bash

    ros2 launch wavemap_ros livox_mid360.launch.xml livox_config_file:=/path/to/your/MID360_config.json

The driver's config file contains the IP addresses of the sensor and your computer. The required pose is that of the ``livox_frame`` frame.

RealSense D435
--------------
Install the `RealSense driver <https://github.com/realsenseai/realsense-ros>`_ with ``sudo apt install ros-${ROS_DISTRO}-realsense2-camera``. Next, copy our :gh_file:`config file <interfaces/ros2/wavemap_ros/config/wavemap_realsense_d435.yaml>` and replace its intrinsics with the values that your camera publishes on ``/camera/camera/depth/camera_info``. Then run:

.. code-block:: bash

    ros2 launch wavemap_ros realsense_d435.launch.xml config_file:=/path/to/your/config.yaml

The required pose is that of the ``camera_link`` frame.

Processing bags
===============
Recorded data can be turned into a map with the ``bag_processor``:

.. code-block:: bash

    ros2 run wavemap_ros bag_processor /path/to/your/config.yaml /path/to/your/map.wvmp /path/to/your/bag

It reads the bag directly, as fast as your computer allows, and never drops measurements because processing is too slow. Processing the same data again always yields the same map. The config file is the same as for the server, and the resulting map can be :ref:`viewed in RViz <ros2-visualizing-maps>` by setting the display's ``Source`` to ``File``.

Please note that:

* The transforms have to be recorded as well, on ``/tf`` and ``/tf_static``. Transforms that are published by running nodes are not used.
* Several bags can be specified, for example if the poses were recorded separately. Their messages are merged based on the time at which they were recorded.
* Depth images must be recorded uncompressed, as ``sensor_msgs/msg/Image``. Bags that are compressed with ``ros2 bag`` are supported.

To use topics with different names than in the config file, append remappings such as ``--ros-args -r /ouster/points:=/my_robot/points``.

You can also play a bag with ``ros2 bag play --clock`` while the server is running, if it was started with ``use_sim_time:=true``. This is useful to watch the map being built.

Publishing maps
===============
The server can publish its map to ROS topics, as explained in the documentation on :ref:`ROS map operations <configuration_map_operations_ros>`. In our example configs, it is published on ``/wavemap/map``.

To save bandwidth, only the parts of the map that changed are published. Nodes that start later can request the full map by calling:

.. code-block:: bash

    ros2 service call /wavemap/map_request_full std_srvs/srv/Empty

.. _ros2-visualizing-maps:

Visualizing maps
================
To view the map in RViz, run ``rviz2`` and click `Add` → `By display type` → `wavemap_rviz_plugin` → `WavemapMap`. Then set the display's ``Topic`` to the server's map topic. RViz's ``Fixed Frame`` must be connected to the map's frame through TF.

The map is drawn at its actual resolution, with larger cells for regions that are far from the camera. By default, only occupied cells next to observed free space are shown. Use the settings under ``Render voxels`` to change which cells are shown and how they are colored, or enable ``Render slice`` to see a horizontal cross section that includes free space.

Saved maps can be viewed without running a server, by setting ``Source`` to ``File``.

.. note::

    When the display is added or enabled, it asks the server to publish its full map once. This can take a while for large maps or slow networks, and also sends the map to all other subscribers of the topic.

Saving and loading maps
=======================
The server's map can be written to disk with:

.. code-block:: bash

    ros2 service call /wavemap/save_map wavemap_msgs/srv/FilePath "{file_path: /path/to/your/map.wvmp}"

Saved maps can subsequently be used :ref:`in C++ <cpp-code-examples-read-map>` (with or without ROS) and :ref:`in Python <python-code-examples-read-map>`.

To continue mapping from a saved map, load it with:

.. code-block:: bash

    ros2 service call /wavemap/load_map wavemap_msgs/srv/FilePath "{file_path: /path/to/your/map.wvmp}"

This replaces the server's current map. The saved map must have the same :doc:`type <../parameters/map>` as the map in the server's config. Maps of type ``hashed_wavelet_octree`` and ``hashed_chunked_wavelet_octree`` use the same file format and can be loaded into either.

If ``allow_reset_map_service`` is enabled in the config, the map can be cleared with:

.. code-block:: bash

    ros2 service call /wavemap/reset_map std_srvs/srv/Trigger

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
The packages have the same names in ROS1 and ROS2, and the server uses the same config files, topics and services. The main differences are described below.

Server:

* The path to the config file is passed through the ``config_file`` parameter, instead of loading the file's contents into the ROS parameter server.
* The server exits with an error if its config is invalid.
* Relative topic names, such as ``map``, are resolved in the node's namespace. To publish below the node's own name, as in ROS1, use ``~/map``.
* ``undistort_motion`` can only be used for inputs of ``topic_type`` ``ouster`` or ``livox``. Clouds without the required timestamps are dropped, instead of being used without undistorting them.
* The ``projected_range_image_topic_name`` and ``projected_pointcloud_topic_name`` options have been removed.

Processing bags:

* The ``rosbag_processor`` has been replaced by the ``bag_processor``, which takes its config file, output path and bags as command line arguments, and always saves the map.
* It no longer stays active after processing. To inspect the map, open the saved file in RViz.
* ROS1 bags first have to be converted to ROS2 bags, for example with `rosbags <https://gitlab.com/ternaris/rosbags>`_: ``rosbags-convert --src ros1.bag --dst ros2_bag``.
* Operations that run at a fixed interval, such as thresholding and pruning the map, use the recorded time instead of the computer's clock. The resulting map therefore no longer depends on the processing speed.

RViz plugin:

* The full map is requested automatically, so maps also appear when RViz is started after the server.
* If a file can't be loaded or the server isn't available, this is shown in the display's status.

Messages and conversions:

* Maps of type ``hashed_wavelet_octree`` and ``hashed_chunked_wavelet_octree`` are transmitted as flat arrays, which are faster to send. This only matters if you access the messages' fields directly instead of using the conversion functions.
* ``convert::rosMsgToMap`` keeps the existing map if a message is invalid, instead of resetting it to a ``nullptr``.
* Config files are loaded with ``convert::yamlFileToParams``, which replaces ``param::convert::toParamMap``.

Acknowledgements
****************
We thank `akhilj95 <https://github.com/akhilj95>`_ and `Forestry-Robotics-UC <https://github.com/Forestry-Robotics-UC>`_, whose `community port <https://github.com/Forestry-Robotics-UC/wavemap2>`_ of wavemap to ROS2 inspired several parts of this interface.
