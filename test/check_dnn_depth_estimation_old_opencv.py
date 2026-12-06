#!/usr/bin/env python3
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

# The test of test-dnn_depth_estimation_old_opencv.test (ROS 1, as test/ros2/test_dnn_depth_estimation_old_opencv.py of
# ROS 2): dnn_depth_estimation with Depth Anything V2 Metric by OpenCV older than 4.10, which cannot read (ReduceMean
# by 4.5.4) or run (4.6) the model: an error of the OpenCV version once, not retried for every image but when the
# parameters change, and no depth

import time
import unittest

import rospy
import rostest
from dynamic_reconfigure.msg import Config, IntParameter
from dynamic_reconfigure.srv import Reconfigure
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import Image

NODE = '/dnn_depth_estimation'


class TestDNNDepthEstimationOldOpenCV(unittest.TestCase):

    TIMEOUT = 240.0  # with the download of the model (99 MB) at the first time, within time-limit 300 of the test

    def setUp(self):
        self.logs = []
        self.depths = []
        rosout = rospy.Subscriber('/rosout', Log, self.logs.append, queue_size=100)
        # the logs of the node from the start of its work, which the subscriber of the output below starts
        self.wait(30.0, lambda: rosout.get_num_connections() > 0 and rospy.get_param(NODE + '/model', None))
        # the subscriber of the output, without which the node does not subscribe the images
        rospy.Subscriber(NODE + '/depth', Image, self.depths.append, queue_size=10)

    def all_errors(self):
        return [log.msg for log in self.logs if log.name == NODE and log.level == Log.ERROR]

    def errors(self):
        return [msg for msg in self.all_errors() if 'needs OpenCV 4.10 or later' in msg]

    def wait(self, duration, until=lambda: False):
        end_time = time.time() + duration
        while time.time() < end_time and not until() and not rospy.is_shutdown():
            time.sleep(0.1)

    def test_error(self):
        self.wait(self.TIMEOUT, lambda: self.errors())
        self.assertEqual(len(self.errors()), 1, [log.msg for log in self.logs])
        self.assertIn('use_cuda:=true', self.errors()[0])
        # the images of 10 s (10 Hz): the model is not read again for them
        self.wait(10.0)
        self.assertEqual(len(self.errors()), 1, self.errors())
        # and no other error for them, e.g. that the model is not loaded
        self.assertEqual(len(self.all_errors()), 1, self.all_errors())
        self.assertEqual(self.depths, [])
        # the model is tried again (and fails again) when the parameters, e.g. input_width, change
        rospy.wait_for_service(NODE + '/set_parameters', timeout=10.0)
        set_parameters = rospy.ServiceProxy(NODE + '/set_parameters', Reconfigure)
        set_parameters(Config(ints=[IntParameter(name='input_width', value=392)]))
        self.wait(30.0, lambda: len(self.errors()) >= 2)
        self.assertEqual(len(self.errors()), 2, self.errors())
        self.assertEqual(len(self.all_errors()), 2, self.all_errors())


if __name__ == '__main__':
    rospy.init_node('check_dnn_depth_estimation_old_opencv')
    rostest.rosrun('opencv_apps', 'dnn_depth_estimation_old_opencv_test', TestDNNDepthEstimationOldOpenCV)
