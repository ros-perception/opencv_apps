# Software License Agreement (BSD License)
#
# Copyright (c) 2026, Kei Okada.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Kei Okada nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


# the 2D map of the example of SLAM (launch/laser_odometry_slam.launch.xml: laser_odometry, pointcloud_to_laserscan
# and slam_toolbox) in the simulated points of Livox Mid-360 of test/publish_livox_sim.py, in a room with pillars:
# slam_toolbox publishes /map with the walls; needs pointcloud_to_laserscan and slam_toolbox, otherwise skipped by
# CMakeLists.txt

import os
import sys
import unittest

import launch.actions
import launch_ros.actions
from nav_msgs.msg import OccupancyGrid
from opencv_apps_test import description, include, MessagesTest, TEST_DIR
import pytest


@pytest.mark.launch_test
def generate_test_description():
    return description(
        # one pass of the motion in 30 s, as the time goes back at each loop; the 2D scan of the simulator is not used
        launch.actions.ExecuteProcess(cmd=[sys.executable, os.path.join(TEST_DIR, 'publish_livox_sim.py'),
                                           '--frames', '300', '--ros-args', '-r', 'scan:=sim_scan'],
                                      output='screen'),
        # the LiDAR at base_link, 0.5 m above the floor
        launch_ros.actions.Node(package='tf2_ros', executable='static_transform_publisher',
                                arguments=['--frame-id', 'base_link', '--child-frame-id', 'lidar']),
        include('laser_odometry_slam', points='points', base_frame='base_link'),
    )


def has_walls(msg):
    # the walls of the room of 9 m x 8 m (34 m, 680 cells of 5 cm) and the pillars, of which a half at least
    return msg.header.frame_id == 'map' and sum(1 for v in msg.data if v == 100) > 300


class TestLaserOdometrySlam(MessagesTest, unittest.TestCase):

    TOPICS = ['laser_odometry/odom']
    CHECKS = {'map': (OccupancyGrid, has_walls)}
