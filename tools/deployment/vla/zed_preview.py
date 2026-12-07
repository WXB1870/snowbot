"""Keep the Orin operator's existing H.264/RTP preview from the shared SDK frame."""
from ipaddress import IPv4Address
import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst


class RtpPreview:
    def __init__(self, host, port):
        if not 0 < port < 65536:
            raise ValueError('Invalid RTP port')
        Gst.init(None)
        self.pipeline = Gst.parse_launch(
            'appsrc name=camera is-live=true format=time do-timestamp=true '
            'block=false max-buffers=2 leaky-type=downstream '
            'caps=video/x-raw,format=BGRA,width=960,height=600,framerate=30/1 '
            '! videoconvert ! video/x-raw,format=I420 '
            '! x264enc tune=zerolatency speed-preset=ultrafast bitrate=1000 key-int-max=30 '
            '! h264parse config-interval=1 ! rtph264pay config-interval=1 pt=96 '
            f'! udpsink host={IPv4Address(host)} port={port} sync=false async=false')
        self.source = self.pipeline.get_by_name('camera')
        self.bus = self.pipeline.get_bus()
        if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError('RTP preview could not start')

    def send(self, raw):
        error = self.bus.pop_filtered(Gst.MessageType.ERROR)
        if error:
            raise RuntimeError(str(error.parse_error()))
        if len(raw) != 960 * 600 * 4:
            raise ValueError('Unexpected ZED SVGA frame dimensions')
        if self.source.emit('push-buffer', Gst.Buffer.new_wrapped(raw)) != Gst.FlowReturn.OK:
            raise RuntimeError('RTP preview write failed')

    def close(self):
        self.pipeline.set_state(Gst.State.NULL)
