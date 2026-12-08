Tutorial
========

This tutorial writes three nodes that turn the scans of ``/scan`` into point clouds on ``/cloud``:
one in C++ with ``projectLaser()``, one in C++ with ``transformLaserScanToPointCloud()`` and tf2, and one in Python.
A ``ros2 topic pub`` plays the laser.

.. code-block:: console

   $ sudo apt install ros-rolling-laser-geometry ros-rolling-tf2-ros

Open a new terminal for each command that keeps running, and source ROS 2 in each one.

1. Create a package
-------------------

.. code-block:: console

   $ mkdir -p ~/ros2_ws/src
   $ cd ~/ros2_ws/src
   $ ros2 pkg create laser_tutorial --build-type ament_cmake --license Apache-2.0 \
       --dependencies laser_geometry rclcpp sensor_msgs tf2 tf2_ros

2. Project a scan in C++
------------------------

Save this as ``laser_tutorial/src/scan_to_cloud.cpp``:

.. code-block:: c++

   #include <memory>

   #include "laser_geometry/laser_geometry.hpp"
   #include "rclcpp/rclcpp.hpp"
   #include "sensor_msgs/msg/laser_scan.hpp"
   #include "sensor_msgs/msg/point_cloud2.hpp"

   class ScanToCloud : public rclcpp::Node
   {
   public:
     ScanToCloud()
     : Node("scan_to_cloud")
     {
       pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud", 10);
       sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
         "scan", rclcpp::SensorDataQoS(),
         [this](const sensor_msgs::msg::LaserScan & scan) {
           sensor_msgs::msg::PointCloud2 cloud;
           projector_.projectLaser(scan, cloud);
           pub_->publish(cloud);
         });
     }

   private:
     laser_geometry::LaserProjection projector_;
     rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
     rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<ScanToCloud>());
     rclcpp::shutdown();
     return 0;
   }

Keep one ``LaserProjection`` for all the scans: it caches the sines and cosines of the angles.
Lasers publish with the sensor data QoS: subscribe with ``rclcpp::SensorDataQoS()``.

In ``laser_tutorial/CMakeLists.txt``, add before ``ament_package()``:

.. code-block:: cmake

   add_executable(scan_to_cloud src/scan_to_cloud.cpp)
   target_link_libraries(scan_to_cloud
     laser_geometry::laser_geometry
     rclcpp::rclcpp
     ${sensor_msgs_TARGETS}
   )

   install(TARGETS scan_to_cloud
     DESTINATION lib/${PROJECT_NAME})

Build it and start it:

.. code-block:: console

   $ cd ~/ros2_ws
   $ colcon build --packages-select laser_tutorial
   $ source install/setup.bash
   $ ros2 run laser_tutorial scan_to_cloud

Publish a scan with 5 rays, from -90 to 90 degrees.
The fourth ray has no echo (``.inf``), and the fifth one is below ``range_min``:

.. code-block:: console

   $ ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan \
       "{header: {stamp: now, frame_id: laser}, angle_min: -1.5708, angle_max: 1.5708, angle_increment: 0.7854, range_min: 0.1, range_max: 10.0, ranges: [1.0, 2.0, 3.0, .inf, 0.05], intensities: [10.0, 20.0, 30.0, 0.0, 50.0]}"

The cloud has the 3 valid rays, in the frame ``laser``:

.. code-block:: console

   $ ros2 topic echo --once /cloud --field width
   3
   ---
   $ ros2 topic echo --once /cloud --field header.frame_id
   laser
   ---

To see the points, start ``rviz2``, set the fixed frame to ``laser``, and add a ``PointCloud2`` display on ``/cloud``.
Or read them with ``sensor_msgs_py``:

.. code-block:: console

   $ python3 -c "
   import rclpy
   from sensor_msgs.msg import PointCloud2
   from sensor_msgs_py import point_cloud2

   def show(cloud):
       for point in point_cloud2.read_points(cloud):
           print({name: round(point[name].item(), 2) + 0 for name in point.dtype.names})
       rclpy.shutdown()

   rclpy.init()
   node = rclpy.create_node('print_cloud')
   node.create_subscription(PointCloud2, 'cloud', show, 10)
   rclpy.spin(node)"
   {'x': 0.0, 'y': -1.0, 'z': 0.0, 'intensity': 10.0, 'index': 0}
   {'x': 1.41, 'y': -1.41, 'z': 0.0, 'intensity': 20.0, 'index': 1}
   {'x': 3.0, 'y': 0.0, 'z': 0.0, 'intensity': 30.0, 'index': 2}

The first ray points to the right of the laser, along ``-y``. The ``index`` field tells which ray made each point.

3. Transform a moving scan in C++
---------------------------------

This node puts the cloud in the frame ``odom``, and corrects the motion of the laser during the scan.
Save it as ``laser_tutorial/src/scan_to_cloud_tf.cpp``:

.. code-block:: c++

   #include <chrono>
   #include <memory>
   #include <string>

   #include "laser_geometry/laser_geometry.hpp"
   #include "rclcpp/rclcpp.hpp"
   #include "sensor_msgs/msg/laser_scan.hpp"
   #include "sensor_msgs/msg/point_cloud2.hpp"
   #include "tf2/exceptions.hpp"
   #include "tf2_ros/buffer.hpp"
   #include "tf2_ros/transform_listener.hpp"

   using namespace std::chrono_literals;

   class ScanToCloudTf : public rclcpp::Node
   {
   public:
     ScanToCloudTf()
     : Node("scan_to_cloud_tf"),
       buffer_(get_clock()),
       listener_(buffer_)
     {
       target_frame_ = declare_parameter("target_frame", "odom");
       pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud", 10);
       sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
         "scan", rclcpp::SensorDataQoS(),
         [this](const sensor_msgs::msg::LaserScan & scan) {on_scan(scan);});
     }

   private:
     void on_scan(const sensor_msgs::msg::LaserScan & scan)
     {
       if (scan.ranges.empty()) {
         return;
       }

       // The scan needs the transforms at its first and its last ray
       const auto end = rclcpp::Time(scan.header.stamp) +
         rclcpp::Duration::from_seconds((scan.ranges.size() - 1) * scan.time_increment);
       if (!buffer_.canTransform(target_frame_, scan.header.frame_id, end, 100ms)) {
         RCLCPP_WARN(get_logger(), "No transform to %s yet", target_frame_.c_str());
         return;
       }

       sensor_msgs::msg::PointCloud2 cloud;
       try {
         projector_.transformLaserScanToPointCloud(target_frame_, scan, cloud, buffer_);
       } catch (const tf2::TransformException & ex) {
         RCLCPP_WARN(get_logger(), "%s", ex.what());
         return;
       }
       pub_->publish(cloud);
     }

     std::string target_frame_;
     tf2_ros::Buffer buffer_;
     tf2_ros::TransformListener listener_;
     laser_geometry::LaserProjection projector_;
     rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
     rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
   };

   int main(int argc, char ** argv)
   {
     rclcpp::init(argc, argv);
     rclcpp::spin(std::make_shared<ScanToCloudTf>());
     rclcpp::shutdown();
     return 0;
   }

``transformLaserScanToPointCloud()`` doesn't wait for the transforms: ``canTransform()`` waits up to 100 ms for the transform at the last ray.
The ``TransformListener`` receives the transforms in its own thread, so it fills the buffer while ``canTransform()`` waits.

In ``laser_tutorial/CMakeLists.txt``, add:

.. code-block:: cmake

   add_executable(scan_to_cloud_tf src/scan_to_cloud_tf.cpp)
   target_link_libraries(scan_to_cloud_tf
     laser_geometry::laser_geometry
     rclcpp::rclcpp
     ${sensor_msgs_TARGETS}
     tf2::tf2
     tf2_ros::tf2_ros
   )

   install(TARGETS scan_to_cloud_tf
     DESTINATION lib/${PROJECT_NAME})

Build it, stop ``scan_to_cloud``, and start ``scan_to_cloud_tf``:

.. code-block:: console

   $ colcon build --packages-select laser_tutorial
   $ ros2 run laser_tutorial scan_to_cloud_tf

Without a transform from ``laser`` to ``odom``, it warns ``No transform to odom yet``, and publishes nothing.
Publish one: the laser is 1 m ahead in ``odom``, turned 90 degrees to the left.

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --x 1.0 --yaw 1.5708 --frame-id odom --child-frame-id laser

.. code-block:: console

   $ ros2 topic echo --once /cloud --field header.frame_id
   odom
   ---

The first ray, 1 m to the right of the laser, is now at ``x: 2.0, y: 0.0`` in ``odom``.

The static transform doesn't move, so here the result is the same as ``projectLaser()`` followed by a transform.
With a robot that moves, publish the scans with their real ``time_increment``,
and the transform of the robot in ``odom``, often from the odometry: see the image in :doc:`index`.

4. Project a scan in Python
---------------------------

Python only has ``projectLaser()``. Save this as ``laser_tutorial/laser_tutorial/scan_to_cloud.py``:

.. code-block:: python

   #!/usr/bin/env python3
   from laser_geometry import LaserProjection
   import rclpy
   from rclpy.executors import ExternalShutdownException
   from rclpy.node import Node
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import LaserScan, PointCloud2


   class ScanToCloud(Node):

       def __init__(self):
           super().__init__('scan_to_cloud_py')
           self.projector = LaserProjection()
           self.pub = self.create_publisher(PointCloud2, 'cloud', 10)
           self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

       def on_scan(self, scan):
           self.pub.publish(self.projector.projectLaser(scan))


   def main():
       try:
           with rclpy.init():
               rclpy.spin(ScanToCloud())
       except (KeyboardInterrupt, ExternalShutdownException):
           pass


   if __name__ == '__main__':
       main()

In ``laser_tutorial/CMakeLists.txt``, add:

.. code-block:: cmake

   install(PROGRAMS laser_tutorial/scan_to_cloud.py
     DESTINATION lib/${PROJECT_NAME})

In ``laser_tutorial/package.xml``, add after the other dependencies:

.. code-block:: xml

   <exec_depend>rclpy</exec_depend>

Build it, stop ``scan_to_cloud_tf``, and start the Python node:

.. code-block:: console

   $ colcon build --packages-select laser_tutorial
   $ ros2 run laser_tutorial scan_to_cloud.py

It publishes the same cloud as ``scan_to_cloud``:

.. code-block:: console

   $ ros2 topic echo --once /cloud --field width
   3
   ---
