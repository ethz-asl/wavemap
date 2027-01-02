ROS2 (colcon)
#############
.. highlight:: bash
.. rstcheck: ignore-directives=tab-set-code

Wavemap's ROS2 interface supports `ROS Jazzy <https://docs.ros.org/en/jazzy/Installation.html>`_ on Ubuntu 24.04 and `ROS Lyrical <https://docs.ros.org/en/lyrical/Installation.html>`_ on Ubuntu 26.04.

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
