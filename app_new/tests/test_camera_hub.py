import queue
import unittest

from app_new.core.camera_hub import CameraHub


class FakeCamera:
    def __init__(self, host, port, topic, mode, frame_queue, **kwargs):
        self.host = host
        self.port = port
        self.topic = topic
        self.mode = mode
        self.frame_queue = frame_queue
        self.frame_handler = kwargs.get("frame_handler")
        self.connected = False
        self.last_error = None
        self.size = None
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True
        self.connected = False

    def fps(self):
        return 10.0

    def mbps(self):
        return 1.25

    def emit(self, payload=b"\xff\xd8frame\xff\xd9"):
        self.connected = True
        self.frame_handler(1.0, payload, self.mode)


class CameraHubTests(unittest.TestCase):
    def setUp(self):
        self.created = []

        def factory(*args, **kwargs):
            camera = FakeCamera(*args, **kwargs)
            self.created.append(camera)
            return camera

        self.hub = CameraHub(
            [
                {
                    "vehicle_id": "CAR-1",
                    "host": "10.0.0.1",
                    "port": 8080,
                    "topic": "/image_raw",
                    "width": 480,
                    "quality": 75,
                },
                {
                    "vehicle_id": "CAR-2",
                    "host": "10.0.0.2",
                    "port": 8080,
                    "topic": "/image_raw",
                },
            ],
            camera_factory=factory,
        )
        self.hub.start()

    def tearDown(self):
        self.hub.stop()

    def test_builds_one_original_stream_per_vehicle(self):
        self.assertEqual(len(self.created), 2)
        self.assertTrue(all(camera.started for camera in self.created))
        self.assertEqual(
            [(camera.host, camera.port, camera.topic) for camera in self.created],
            [
                ("10.0.0.1", 8080, "/image_raw"),
                ("10.0.0.2", 8080, "/image_raw"),
            ],
        )

    def test_broadcast_and_latest_frame_replay(self):
        subscriber = self.hub.subscribe("CAR-1")
        self.created[0].emit()
        timestamp, payload, mode = subscriber.get(timeout=1)
        self.assertEqual(timestamp, 1.0)
        self.assertTrue(payload.startswith(b"\xff\xd8"))
        self.assertEqual(mode, "jpeg")

        late_subscriber = self.hub.subscribe("CAR-1")
        _, replay_payload, replay_mode = late_subscriber.get_nowait()
        self.assertEqual(replay_payload, payload)
        self.assertEqual(replay_mode, "jpeg")

    def test_state_tracks_original_stream_metrics(self):
        self.created[1].emit()
        state = self.hub.state("CAR-2")
        self.assertTrue(state["connected"])
        self.assertEqual(state["fps"], 10.0)
        self.assertEqual(state["mbps"], 1.25)

    def test_unknown_vehicle_is_rejected(self):
        with self.assertRaises(KeyError):
            self.hub.subscribe("missing")


if __name__ == "__main__":
    unittest.main()
