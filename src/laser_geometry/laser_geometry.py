# Copyright (c) 2014, Enrique Fernandez
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import copy
import math

import numpy as np
import rclpy
import rclpy.duration
import rclpy.logging
import rclpy.time
import sensor_msgs_py.point_cloud2 as pc2


class LaserProjection:
    """
    A class to Project Laser Scan.

    This class will project laser scans into point clouds. It caches
    unit vectors between runs (provided the angular resolution of
    your scanner is not changing) to avoid excess computation.

    By default all range values less than the scanner min_range or
    greater than the scanner max_range are removed from the generated
    point cloud, as these are assumed to be invalid.

    If it is important to preserve a mapping between the index of
    range values and points in the cloud, the recommended approach is to
    pre-filter your laser scan message to meet the requirement that all
    ranges are between min and max_range.

    The generated PointClouds have a number of channels which can be enabled
    through the use of ChannelOption:

    - ChannelOption.INTENSITY - Create a channel named "intensity" with the
      intensity of the return for each point.
    - ChannelOption.INDEX - Create a channel named "index" containing the
      index from the original array for each point.
    - ChannelOption.DISTANCE - Create a channel named "distances" containing
      the distance from the laser to each point.
    - ChannelOption.TIMESTAMP - Create a channel named "stamps" containing the
      specific timestamp at which each point was measured.
    - ChannelOption.VIEWPOINT - Create the channels "vp_x", "vp_y" and "vp_z"
      containing the position of the laser, always 0.
    """

    # Deprecated: these constants are not used, they will be removed
    LASER_SCAN_INVALID = -1.0
    LASER_SCAN_MIN_RANGE = -2.0
    LASER_SCAN_MAX_RANGE = -3.0

    class ChannelOption:
        NONE = 0x00  # Enable no channels
        INTENSITY = 0x01  # Enable "intensity" channel
        INDEX = 0x02  # Enable "index"       channel
        DISTANCE = 0x04  # Enable "distances"   channel
        TIMESTAMP = 0x08  # Enable "stamps"      channel
        VIEWPOINT = 0x10  # Enable "viewpoint"   channel
        DEFAULT = (INTENSITY | INDEX)

    def __init__(self):
        self.__angle_min = 0.0
        self.__angle_max = 0.0
        self.__angle_increment = 0.0

        self.__cos_sin_map = np.array([[]])

    def projectLaser(
            self, scan_in,
            range_cutoff=-1.0, channel_options=ChannelOption.DEFAULT):
        """
        Project a sensor_msgs/LaserScan into a sensor_msgs/PointCloud2.

        Project a single laser scan from a linear array into a 3D
        point cloud. The generated cloud will be in the same frame
        as the original laser scan.

        :param scan_in: The input laser scan.
        :param range_cutoff: An additional range cutoff which can be
            applied which is more limiting than max_range in the scan
            (default -1.0, which means max_range).
        :param channel_options: An OR'd set of ChannelOption to include
            (default ChannelOption.DEFAULT).
        :return: The point cloud.
        :raises ValueError: If the scan has more than one ray and a
            non-finite angle_increment.
        """
        fields, points = self.__projectLaser(scan_in, range_cutoff, channel_options)
        return pc2.create_cloud(scan_in.header, fields, points)

    def transformLaserScanToPointCloud(
            self, target_frame, scan_in, tf_buffer,
            range_cutoff=-1.0, channel_options=ChannelOption.DEFAULT):
        """
        Transform a sensor_msgs/LaserScan into a sensor_msgs/PointCloud2 in target_frame.

        Transform a single laser scan from a linear array into a 3D
        point cloud, accounting for movement of the laser over the
        course of the scan. In order for this transform to be
        meaningful at a single point in time, the target_frame must
        be a fixed reference frame.

        The transforms at the first and at the last ray of the scan are
        looked up, and interpolated for each ray. If the scan's
        time_increment is not finite, all rays are projected using the
        transform at the scan stamp.

        :param target_frame: The frame of the resulting point cloud.
        :param scan_in: The input laser scan.
        :param tf_buffer: A tf2_ros.Buffer, or any object with the same
            lookup_transform(target_frame, source_frame, time) method.
        :param range_cutoff: An additional range cutoff which can be
            applied which is more limiting than max_range in the scan
            (default -1.0, which means max_range).
        :param channel_options: An OR'd set of ChannelOption to include
            (default ChannelOption.DEFAULT).
        :return: The point cloud, in target_frame.
        :raises ValueError: If the scan has more than one ray and a
            non-finite angle_increment.
        :raises tf2.TransformException: If a transform is not available.
        """
        n_intervals = max(len(scan_in.ranges) - 1, 0)
        start_time = rclpy.time.Time.from_msg(scan_in.header.stamp)
        # Without a valid increment the end of the scan is unknown, so project all rays
        # at the scan stamp
        valid_time_increment = math.isfinite(scan_in.time_increment)
        if not valid_time_increment and n_intervals > 0:
            rclpy.logging.get_logger('laser_geometry').warning(
                'LaserScan has a non-finite time_increment, motion during the scan '
                "won't be compensated", once=True)
        end_time = start_time
        if n_intervals > 0 and valid_time_increment:
            end_time = start_time + rclpy.duration.Duration(
                nanoseconds=int(round(n_intervals * scan_in.time_increment * 1e9)))

        # Enforce the index field to find the time of each point
        requested_index = bool(channel_options & self.ChannelOption.INDEX)
        fields, points = self.__projectLaser(
            scan_in, range_cutoff, channel_options | self.ChannelOption.INDEX)

        # An empty scan has no points to transform, so it doesn't need TF to be available
        if scan_in.ranges:
            start = tf_buffer.lookup_transform(
                target_frame, scan_in.header.frame_id, start_time).transform
            end = start
            if n_intervals > 0:
                end = tf_buffer.lookup_transform(
                    target_frame, scan_in.header.frame_id, end_time).transform

        names = [f.name for f in fields]
        idx_index = names.index('index')
        idx_vpx = names.index('vp_x') if 'vp_x' in names else -1

        if points:
            data = np.array(points, dtype=np.float64)
            ratio = data[:, idx_index] / n_intervals if n_intervals > 0 \
                else np.zeros(len(points))
            origin = _interpolate(
                _translation(start), _translation(end), ratio)
            rotation = _slerp(_rotation(start), _rotation(end), ratio)
            data[:, 0:3] = _rotate(rotation, data[:, 0:3]) + origin
            if idx_vpx != -1:
                data[:, idx_vpx:idx_vpx + 3] = \
                    _rotate(rotation, data[:, idx_vpx:idx_vpx + 3]) + origin
            points = [
                [int(v) if j == idx_index else v for j, v in enumerate(row)]
                for row in data.tolist()]

        # If the user didn't request the index field, strip the one added above
        if not requested_index:
            fields = fields[:idx_index] + fields[idx_index + 1:]
            for field in fields[idx_index:]:
                field.offset -= 4
            points = [row[:idx_index] + row[idx_index + 1:] for row in points]

        header = copy.deepcopy(scan_in.header)
        header.frame_id = target_frame
        return pc2.create_cloud(header, fields, points)

    def __projectLaser(self, scan_in, range_cutoff, channel_options):
        N = len(scan_in.ranges)

        # A single ray only needs angle_min, but several rays can't be placed
        # without a valid increment
        if N > 1 and not np.isfinite(scan_in.angle_increment):
            raise ValueError(
                'LaserScan with multiple rays has a non-finite angle_increment')

        ranges = np.array(scan_in.ranges)

        if (self.__cos_sin_map.shape[1] != N or
                self.__angle_min != scan_in.angle_min or
                self.__angle_max != scan_in.angle_max or
                self.__angle_increment != scan_in.angle_increment):

            rclpy.logging.get_logger('project_laser').debug(
                    'No precomputed map given. Computing one.')

            self.__angle_min = scan_in.angle_min
            self.__angle_max = scan_in.angle_max
            self.__angle_increment = scan_in.angle_increment

            # A single ray only needs angle_min, its increment may be non-finite
            angle_increment = scan_in.angle_increment if N > 1 else 0.0
            angles = scan_in.angle_min + np.arange(N) * angle_increment
            self.__cos_sin_map = np.array([np.cos(angles), np.sin(angles)])

        output = ranges * self.__cos_sin_map

        # Set the fields of the output cloud accordingly
        fields = [pc2.PointField() for _ in range(3)]

        fields[0].name = 'x'
        fields[0].offset = 0
        fields[0].datatype = pc2.PointField.FLOAT32
        fields[0].count = 1

        fields[1].name = 'y'
        fields[1].offset = 4
        fields[1].datatype = pc2.PointField.FLOAT32
        fields[1].count = 1

        fields[2].name = 'z'
        fields[2].offset = 8
        fields[2].datatype = pc2.PointField.FLOAT32
        fields[2].count = 1

        idx_intensity = idx_index = idx_distance = idx_timestamp = -1
        idx_vpx = idx_vpy = idx_vpz = -1

        offset = 12

        # Intensities that don't match the ranges can't be associated with the
        # rays, so leave them out
        if (channel_options & self.ChannelOption.INTENSITY and N > 0 and
                len(scan_in.intensities) == N):
            field_size = len(fields)
            fields.append(pc2.PointField())
            fields[field_size].name = 'intensity'
            fields[field_size].datatype = pc2.PointField.FLOAT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_intensity = field_size

        if channel_options & self.ChannelOption.INDEX:
            field_size = len(fields)
            fields.append(pc2.PointField())
            fields[field_size].name = 'index'
            fields[field_size].datatype = pc2.PointField.INT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_index = field_size

        if channel_options & self.ChannelOption.DISTANCE:
            field_size = len(fields)
            fields.append(pc2.PointField())
            fields[field_size].name = 'distances'
            fields[field_size].datatype = pc2.PointField.FLOAT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_distance = field_size

        if channel_options & self.ChannelOption.TIMESTAMP:
            field_size = len(fields)
            fields.append(pc2.PointField())
            fields[field_size].name = 'stamps'
            fields[field_size].datatype = pc2.PointField.FLOAT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_timestamp = field_size

        if channel_options & self.ChannelOption.VIEWPOINT:
            field_size = len(fields)
            fields.extend([pc2.PointField() for _ in range(3)])
            fields[field_size].name = 'vp_x'
            fields[field_size].datatype = pc2.PointField.FLOAT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_vpx = field_size
            field_size += 1

            fields[field_size].name = 'vp_y'
            fields[field_size].datatype = pc2.PointField.FLOAT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_vpy = field_size
            field_size += 1

            fields[field_size].name = 'vp_z'
            fields[field_size].datatype = pc2.PointField.FLOAT32
            fields[field_size].offset = offset
            fields[field_size].count = 1
            offset += 4
            idx_vpz = field_size

        if range_cutoff < 0:
            range_cutoff = scan_in.range_max
        else:
            range_cutoff = min(range_cutoff, scan_in.range_max)

        points = []
        for i in range(N):
            ri = scan_in.ranges[i]
            if np.isfinite(ri) and ri <= range_cutoff and ri >= scan_in.range_min:
                point = output[:, i].tolist()
                point.append(0)

                if idx_intensity != -1:
                    point.append(scan_in.intensities[i])

                if idx_index != -1:
                    point.append(i)

                if idx_distance != -1:
                    point.append(scan_in.ranges[i])

                if idx_timestamp != -1:
                    point.append(0.0 if i == 0 else i * scan_in.time_increment)

                if idx_vpx != -1 and idx_vpy != -1 and idx_vpz != -1:
                    point.extend([0 for _ in range(3)])

                points.append(point)

        return fields, points


def _translation(transform):
    t = transform.translation
    return np.array([t.x, t.y, t.z])


def _rotation(transform):
    q = transform.rotation
    return np.array([q.x, q.y, q.z, q.w])


def _interpolate(start, end, ratio):
    return start + np.outer(ratio, end - start)


def _slerp(q0, q1, ratio):
    """Interpolate the quaternions (x, y, z, w) q0 and q1 for each ratio."""
    q0 = q0 / np.linalg.norm(q0)
    q1 = q1 / np.linalg.norm(q1)
    dot = np.dot(q0, q1)
    # Take the shortest path
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        q = q0 + np.outer(ratio, q1 - q0)
        return q / np.linalg.norm(q, axis=1)[:, np.newaxis]
    theta = np.arccos(dot)
    w0 = np.sin((1.0 - ratio) * theta) / np.sin(theta)
    w1 = np.sin(ratio * theta) / np.sin(theta)
    return np.outer(w0, q0) + np.outer(w1, q1)


def _rotate(q, v):
    """Rotate each vector of v by the matching quaternion (x, y, z, w) of q."""
    u = q[:, 0:3]
    w = q[:, 3:4]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)
