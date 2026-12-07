"""Publish the selected ZED left image when the demonstration recorder subscribes."""
import argparse
import time
import pyzed.sl as sl
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


VLA_IMAGE_WIDTH = 320


class ZedRGB(Node):
    def __init__(self, serial, preview=None):
        super().__init__('vla_zed_' + str(serial))
        self.serial = serial
        self.preview = preview
        self.publisher = self.create_publisher(CompressedImage, f'/vla/zed_{serial}/jpeg', qos_profile_sensor_data)
        self.camera = None
        self.retry_after = 0.
        self.mat = sl.Mat()
        self.runtime = sl.RuntimeParameters()
        self.create_timer(1/30, self.tick)

    def close_camera(self):
        if self.camera is not None:
            self.camera.close()
            self.camera = None

    def tick(self):
        recording = self.publisher.get_subscription_count() > 0
        if self.preview is None and not recording:
            self.close_camera()
            return
        if self.camera is None:
            if time.monotonic() < self.retry_after:
                return
            self.retry_after = time.monotonic()+3
            camera = sl.Camera()
            params = sl.InitParameters()
            params.set_from_serial_number(self.serial)
            params.camera_fps = 30
            if self.preview is not None:
                # Orin's acquisition latency is lower at 60 Hz, keep both outputs at 30 Hz.
                params.camera_resolution = sl.RESOLUTION.SVGA
                params.camera_fps = 60
                params.grab_compute_capping_fps = 30.
            params.depth_mode = sl.DEPTH_MODE.NONE
            status = camera.open(params)
            if status != sl.ERROR_CODE.SUCCESS:
                self.get_logger().warning(f'ZED {self.serial} open: {status}')
                camera.close()
                return
            self.camera = camera
        if self.camera.grab(self.runtime) != sl.ERROR_CODE.SUCCESS:
            self.close_camera()
            return
        ns = self.camera.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
        if self.camera.retrieve_image(self.mat, sl.VIEW.LEFT) != sl.ERROR_CODE.SUCCESS:
            return
        bgra = self.mat.get_data()
        size = (VLA_IMAGE_WIDTH, round(VLA_IMAGE_WIDTH * bgra.shape[0] / bgra.shape[1]))
        if self.preview is not None:
            # Forward the same left exposure to the existing RTP receiver.
            raw = bgra.tobytes()
            self.preview.send(raw)
            if not recording:
                return
            from io import BytesIO
            from PIL import Image
            encoded = BytesIO()
            rgb = Image.frombytes('RGB', (bgra.shape[1], bgra.shape[0]), raw, 'raw', 'BGRX')
            rgb.resize(size, Image.LANCZOS).save(encoded, format='JPEG', quality=87)
            jpeg = encoded.getvalue()
        else:
            import cv2
            bgr = cv2.resize(bgra, size, interpolation=cv2.INTER_AREA)
            ok, compressed = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 87])
            if not ok:
                return
            jpeg = compressed.tobytes()
        msg = CompressedImage(format='jpeg', data=jpeg)
        msg.header.frame_id = f'zed_{self.serial}_left'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
        self.publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('serial', type=int)
    parser.add_argument('--rtp-host')
    parser.add_argument('--rtp-port', type=int, default=5002)
    args = parser.parse_args()
    preview = None
    if args.rtp_host:
        from zed_preview import RtpPreview
        preview = RtpPreview(args.rtp_host, args.rtp_port)
    else:
        import cv2
        cv2.setNumThreads(1)
    rclpy.init()
    node = ZedRGB(args.serial, preview)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_camera()
        if preview is not None:
            preview.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
