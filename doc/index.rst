laser_geometry
==============

``laser_geometry`` turns a ``sensor_msgs/msg/LaserScan`` into a ``sensor_msgs/msg/PointCloud2``.
It is a library, with a C++ and a Python class ``LaserProjection``: it has no nodes, topics or parameters.

.. code-block:: console

   $ sudo apt install ros-rolling-laser-geometry

``LaserProjection`` has two functions:

* ``projectLaser()`` is fast and simple: the cloud is in the frame of the laser.
* ``transformLaserScanToPointCloud()`` puts the cloud in another frame, with tf2,
  and corrects the motion of the laser during the scan.
  Use it for moving robots and tilting lasers.

Both are in C++ and in Python.

Follow :doc:`tutorials` to write a node with each one.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   C++ API </generated/index>
   Python API </modules>
   Package information </standards>

1. Projecting a scan
--------------------

.. image:: images/projection.svg
   :alt: Each ray of the scan becomes a point at its range, along its angle.

``projectLaser()`` turns each ray ``i`` of the scan into a point:

* its angle is ``θ = angle_min + i * angle_increment``,
* the point is ``(r cos θ, r sin θ, 0)``, where ``r`` is the range of the ray.

A ray becomes a point only if ``range_min <= r < range_cutoff``.
``range_cutoff`` is ``range_max`` of the scan, or a smaller value that you give.
So NaN, infinite and negative ranges, and ranges equal to ``range_max``, are not in the cloud.

The cloud has the header of the scan, ``height`` 1, and one point for each valid ray: ``width`` is the number of valid rays.
To know which ray made a point, use the ``index`` field.

The sines and cosines are cached: they are computed again only when the number of rays or the angles of the scan change.

.. code-block:: c++

   #include "laser_geometry/laser_geometry.hpp"

   laser_geometry::LaserProjection projector;
   sensor_msgs::msg::PointCloud2 cloud;
   projector.projectLaser(scan, cloud);

   // Only the points closer than 5 m, with the default fields and the distances
   projector.projectLaser(
     scan, cloud, 5.0,
     laser_geometry::channel_option::Default | laser_geometry::channel_option::Distance);

.. code-block:: python

   from laser_geometry import LaserProjection

   projector = LaserProjection()
   cloud = projector.projectLaser(scan)

   # Only the points closer than 5 m, with the default fields and the distances
   cloud = projector.projectLaser(
       scan, range_cutoff=5.0,
       channel_options=LaserProjection.ChannelOption.DEFAULT | LaserProjection.ChannelOption.DISTANCE)

2. Fields of the cloud
----------------------

The cloud always has the fields ``x``, ``y`` and ``z``, as ``float32``, in meters.
The last argument of both functions adds more fields: it is an OR of these options.

In C++ the options are ``laser_geometry::channel_option::Intensity``..., and in Python ``LaserProjection.ChannelOption.INTENSITY``...

* ``Intensity`` / ``INTENSITY``: the field ``intensity`` (float32), the intensity of the ray.
  Only if the scan has one intensity for each range.
* ``Index`` / ``INDEX``: the field ``index`` (int32), the index of the ray in ``ranges``.
* ``Distance`` / ``DISTANCE``: the field ``distances`` (float32), the range of the ray, in meters.
* ``Timestamp`` / ``TIMESTAMP``: the field ``stamps`` (float32), the time of the ray, in seconds after the stamp of the scan: ``i * time_increment``.
* ``Viewpoint`` / ``VIEWPOINT``: the fields ``vp_x``, ``vp_y`` and ``vp_z`` (float32), the position of the laser when it measured the ray.
  Always 0 with ``projectLaser()``: the cloud is in the frame of the laser.
* ``Default`` / ``DEFAULT``: ``Intensity | Index``. Used when you don't give the argument.
* ``None`` / ``NONE``: only ``x``, ``y`` and ``z``.

The fields are in the order of this list.

3. Correcting the motion of the laser
-------------------------------------

A laser measures its rays one after another, not all at once: a scan can take 25 to 100 ms.
If the robot moves or turns during the scan, each ray is measured from a different position.
``projectLaser()`` ignores this: with a transform, all the rays are moved by the transform at the stamp of the scan.

``transformLaserScanToPointCloud()`` moves each ray by the transform at the time it was measured.
In this simulation, a robot drives at 1 m/s and turns at 2 rad/s in a 6 x 4 m room, while its laser makes a 360 degree scan in 0.5 s:

.. image:: images/motion_compensation.svg
   :alt: With projectLaser, the walls are bent and doubled. With transformLaserScanToPointCloud, the points are on the walls.

``transformLaserScanToPointCloud()``:

* looks up two transforms from the frame of the scan to the target frame: at the stamp of the scan, the time of the first ray,
  and at ``stamp + (number of rays - 1) * time_increment``, the time of the last ray,
* projects the scan as ``projectLaser()`` does,
* moves each point by a transform interpolated between those two: linearly for the translation, and with a slerp for the rotation.

So:

* Both transforms must be in the buffer when you call it, a ``tf2::BufferCore`` in C++ or a ``tf2_ros.Buffer`` in Python: it doesn't wait.
  If a transform is missing, it throws a ``tf2::TransformException``, like ``tf2::ExtrapolationException`` when the transform at the last ray is not there yet.
  :doc:`tutorials` shows how to wait for it.
* The target frame must be a fixed frame, like ``odom`` or ``map``: in the frame of the robot, the motion of the robot is not visible.
* The motion is assumed constant during the scan: only the start and the end of the scan are used.
* If ``time_increment`` is not finite, all the rays use the transform at the stamp of the scan, with a warning.
* ``time_increment`` can be negative, for lasers that turn clockwise.
* The cloud has the stamp of the scan, and the target frame.
* The ``Viewpoint`` fields are the position of the laser, in the target frame, for each ray.

.. code-block:: c++

   #include "laser_geometry/laser_geometry.hpp"
   #include "tf2_ros/buffer.hpp"

   laser_geometry::LaserProjection projector;
   sensor_msgs::msg::PointCloud2 cloud;
   // buffer is a tf2_ros::Buffer, filled by a tf2_ros::TransformListener
   projector.transformLaserScanToPointCloud("odom", scan, cloud, buffer);

.. code-block:: python

   from laser_geometry import LaserProjection

   projector = LaserProjection()
   # buffer is a tf2_ros.Buffer, filled by a tf2_ros.TransformListener
   cloud = projector.transformLaserScanToPointCloud('odom', scan, buffer)

In Python, the missing transforms raise the ``tf2_py`` exceptions, like ``tf2_py.ExtrapolationException``.

4. Errors
---------

* A scan with more than one ray and a ``angle_increment`` that is not finite throws ``std::invalid_argument`` in C++, and ``ValueError`` in Python.
* An empty scan gives an empty cloud. ``transformLaserScanToPointCloud()`` doesn't look up any transform for it.
* Intensities whose number differs from the number of ranges are ignored: the cloud has no ``intensity`` field.

5. Known issues
---------------

* The documentation of ``LaserProjection`` in the code names the field ``intensities``: the field is ``intensity``.
* The constants ``LASER_SCAN_INVALID``, ``LASER_SCAN_MIN_RANGE`` and ``LASER_SCAN_MAX_RANGE`` are not used.
