"""Offline dependency smoke; --packages-only does not validate the ROS ABI."""
import argparse
from importlib.metadata import version

import cv2
import numpy as np
import onnxruntime as ort


def verify_packages():
    image = np.arange(72, dtype=np.uint8).reshape(4, 6, 3)
    ok, encoded = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError("OpenCV PNG encoding failed")
    np.testing.assert_array_equal(cv2.imdecode(encoded, cv2.IMREAD_COLOR), image)
    if "CPUExecutionProvider" not in ort.get_available_providers():
        raise RuntimeError("ONNX Runtime CPU execution provider unavailable")
    for name in ("numpy", "opencv-python", "onnxruntime"):
        print(f"{name}={version(name)}")
    return image


def verify_ros(image):
    from cv_bridge import CvBridge

    bridge = CvBridge()
    message = bridge.cv2_to_imgmsg(image, encoding="bgr8")
    np.testing.assert_array_equal(bridge.imgmsg_to_cv2(message, desired_encoding="bgr8"), image)
    # Force a native OpenCV/CvBridge color conversion, not just passthrough bytes.
    rgb = bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
    np.testing.assert_array_equal(rgb, cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
    print("cv_bridge BGR/RGB roundtrip: PASS")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--packages-only", action="store_true")
    args = parser.parse_args()
    image = verify_packages()
    if args.packages_only:
        print("ROS ABI: NOT_RUN (packages-only)")
    else:
        verify_ros(image)
