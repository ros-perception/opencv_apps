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


# ROS2 version of test/test-simple-compressed-example.test

import os
import unittest

import launch_ros.actions
from opencv_apps_test import camera, description, GUI, TopicsTest, VSLAM_VIDEO
import pytest


@pytest.mark.launch_test
def generate_test_description():
    return description(
        camera(VSLAM_VIDEO),
        launch_ros.actions.Node(
            package='image_transport', executable='republish', name='republish',
            parameters=[{'in_transport': 'raw', 'out_transport': 'compressed'}],
            # republish of humble takes the transports as its arguments, not as the parameters
            arguments=['raw', 'compressed'] if os.environ.get('ROS_DISTRO') == 'humble' else [],
            remappings=[('in', 'image'), ('out/compressed', 'image/compressed')]),
        launch_ros.actions.Node(
            package='opencv_apps', executable='simple_compressed_example', name='simple_compressed_example',
            parameters=[{'debug_view': GUI}]),
    )


class TestSimpleCompressedExample(TopicsTest, unittest.TestCase):

    TOPICS = ['/image_converter/output_video/compressed']
