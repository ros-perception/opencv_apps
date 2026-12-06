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


# dnn_depth_estimation with Depth Anything V2 Metric by OpenCV older than 4.10, which cannot read (ReduceMean by 4.5.4
# of humble) or run (4.6 of jazzy) the model: an error of the OpenCV version once, not retried for every image but when
# the parameters change, and no depth

import os
import sys
import time
import unittest

import launch.actions
from opencv_apps_test import description, include, TEST_DIR
import pytest
import rclpy
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

MODEL = ('https://huggingface.co/k-okada/depth-anything-v2-metric-small-onnx/resolve/'
         '5494458701c7274fa82af484e2f2d226c948b54d/depth_anything_v2_metric_hypersim_vits_518.onnx')
# the level of the errors: the constants of byte of rcl_interfaces are bytes on humble, but the level is an int
ERROR = ord(Log.ERROR) if isinstance(Log.ERROR, bytes) else Log.ERROR


@pytest.mark.launch_test
def generate_test_description():
    return description(
        launch.actions.ExecuteProcess(cmd=[sys.executable, os.path.join(TEST_DIR, 'publish_rgbd.py')],
                                      output='screen'),
        include('dnn_depth_estimation', image='image', model=MODEL, input_width='518', input_height='518',
                metric_depth='true'),
    )


class TestDNNDepthEstimationOldOpenCV(unittest.TestCase):

    TIMEOUT = 120.0  # with the download of the model (99 MB) at the first time, within TIMEOUT 180 of the launch test

    def test_error(self):
        rclpy.init()
        try:
            node = rclpy.create_node('test_dnn_depth_estimation_old_opencv')
            logs = []
            node.create_subscription(Log, '/rosout', lambda msg: logs.append(msg), 100)
            depths = []
            # the subscriber of the output, without which the node does not subscribe the images
            node.create_subscription(Image, '/dnn_depth_estimation/depth', lambda msg: depths.append(msg), 10)

            def all_errors():
                return [log.msg for log in logs if log.name == 'dnn_depth_estimation' and log.level == ERROR]

            def errors():
                return [msg for msg in all_errors() if 'needs OpenCV 4.10 or later' in msg]

            end_time = time.time() + self.TIMEOUT
            while time.time() < end_time and not errors():
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual(len(errors()), 1, [log.msg for log in logs])
            self.assertIn('use_cuda:=true', errors()[0])
            # the images of 10 s (10 Hz): the model is not read again for them
            end_time = time.time() + 10.0
            while time.time() < end_time:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual(len(errors()), 1, errors())
            # and no other error for them, e.g. that the model is not loaded
            self.assertEqual(len(all_errors()), 1, all_errors())
            self.assertEqual(depths, [])
            # the model is tried again (and fails again) when the parameters, e.g. input_width, change
            client = node.create_client(SetParameters, '/dnn_depth_estimation/set_parameters')
            self.assertTrue(client.wait_for_service(timeout_sec=10.0))
            future = client.call_async(SetParameters.Request(
                parameters=[Parameter('input_width', value=392).to_parameter_msg()]))
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            self.assertTrue(future.result().results[0].successful)
            end_time = time.time() + 30.0
            while time.time() < end_time and len(errors()) < 2:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual(len(errors()), 2, errors())
            self.assertEqual(len(all_errors()), 2, all_errors())
        finally:
            rclpy.shutdown()
