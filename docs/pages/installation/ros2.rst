ROS2 (colcon)
#############
.. highlight:: bash
.. rstcheck: ignore-directives=tab-set-code

Wavemap's ROS2 interface supports `ROS Jazzy <https://docs.ros.org/en/jazzy/Installation.html>`_ on Ubuntu 24.04 and `ROS Lyrical <https://docs.ros.org/en/lyrical/Installation.html>`_ on Ubuntu 26.04. If you use a different operating system or would like to quickly try out wavemap, we recommend running it in Docker.

.. _installation-ros2-docker:

Docker
******
If you have not yet installed Docker on your computer, please follow `these instructions <https://docs.docker.com/engine/install/>`_.

To build a Docker image that contains wavemap's ROS2 packages and RViz, run::

    docker build --tag=wavemap_ros2 --pull --file=tooling/docker/ros2/Dockerfile "https://github.com/ethz-asl/wavemap.git#main"

To use a specific release, replace ``main`` with its tag. The image is based on ROS Jazzy. For ROS Lyrical, add ``--build-arg=ROS_DISTRO=lyrical``.

.. note::

    The code is optimized for the CPU on which the image is built. To use it on a different computer, such as your robot, please build the image there.

Start a container with::

    docker run --rm -it --network=host --ipc=host --volume="$HOME/data:/data" wavemap_ros2

This makes the files in your ``~/data`` directory available under ``/data``, and lets wavemap communicate with ROS nodes that run outside the container. The container is deleted once you exit it, but everything that you save in ``/data`` is kept.

To also use graphical tools such as RViz, allow the container to open windows on your screen::

    xhost +local:docker
    docker run --rm -it --network=host --ipc=host --volume="$HOME/data:/data" --env=DISPLAY --volume=/tmp/.X11-unix:/tmp/.X11-unix wavemap_ros2 rviz2

Large maps are displayed faster with a GPU. Add ``--device=/dev/dri`` for Intel and AMD GPUs. For NVIDIA GPUs, install the `NVIDIA Container Toolkit <https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html>`_ and add ``--gpus=all --env=NVIDIA_DRIVER_CAPABILITIES=all``.

Native install
**************
Start by following ROS2's installation instructions for your system. Then make sure the following tools are installed::

    sudo apt update
    sudo apt install git python3-colcon-common-extensions python3-rosdep

Create a workspace with::

    mkdir -p ~/colcon_ws/src

Next, clone wavemap's code. We recommend using `SSH <https://docs.github.com/en/authentication/connecting-to-github-with-ssh>`_. Alternatively, HTTPS can be used without requiring keys to be set up.

.. tab-set-code::

    .. code-block:: SSH
      :class: no-header

      cd ~/colcon_ws/src
      git clone git@github.com:ethz-asl/wavemap.git

    .. code-block:: HTTPS
      :class: no-header

      cd ~/colcon_ws/src
      git clone https://github.com/ethz-asl/wavemap.git

Make sure rosdep is initialized::

    sudo rosdep init

Then install the remaining system dependencies using::

    cd ~/colcon_ws
    source /opt/ros/${ROS_DISTRO}/setup.bash
    rosdep update
    rosdep install -y --from-paths src --ignore-src

.. note::

    If ``ROS_DISTRO`` isn't set in your terminal, replace it with ``jazzy`` or ``lyrical``.

Build all of wavemap's ROS2 packages with::

    cd ~/colcon_ws
    colcon build --packages-up-to wavemap_all --cmake-args -DCMAKE_BUILD_TYPE=Release

.. warning::

    Colcon doesn't enable compiler optimizations by default. Always set the build type to ``Release``, as above, when building packages that use wavemap. Otherwise, they run much slower.

Finally, load the workspace in each terminal where you'd like to use wavemap::

    source ~/colcon_ws/install/setup.bash
