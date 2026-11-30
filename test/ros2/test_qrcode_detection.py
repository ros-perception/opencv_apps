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


# test of qrcode_detection

import os
import unittest

from opencv_apps.msg import DetectionArrayStamped
from opencv_apps_test import camera, CODES_VIDEO, description, image_view, include, MessagesTest
import pytest


# OpenCV of Ubuntu 22.04 (humble) is built without quirc, so its QRCodeDetector detects but does not decode
DECODES = os.environ.get('ROS_DISTRO') != 'humble'


@pytest.mark.launch_test
def generate_test_description():
    return description(
        camera(CODES_VIDEO),
        include('qrcode_detection', image='image'),
        image_view('qrcode_detection/image', name='qrcode_detection_view'),
    )


class TestQRCodeDetection(MessagesTest, unittest.TestCase):

    TOPICS = ['qrcode_detection/detections', 'qrcode_detection/image']
    # the QR code of test/make_codes_video.py
    CHECKS = {'qrcode_detection/detections': (DetectionArrayStamped, lambda msg: any(
        d.label == 'QR_CODE' and d.data == ('opencv_apps' if DECODES else '') and len(d.corners) == 4
        for d in msg.detections))}
