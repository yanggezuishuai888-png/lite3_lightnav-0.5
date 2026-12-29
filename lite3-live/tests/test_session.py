"""Offline protocol checks for the live LightNav client."""
from contextlib import nullcontext
import json
import time
import unittest
from unittest.mock import Mock, patch

from lite3_lightnav.cloud_stream import CloudStream, Frame

CONFIG = {"max_pixels_per_frame": 384*288, "video_fps": 10,
          "session_modes": {"vln": ["explicit"]}}
PLAN = {"waypoints": [[0.1, 0, 0]], "is_stop": False, "fps": 10, "horizon": 1}


def response(status, data=None, session=None):
    headers = {"X-Request-Id": "request-1"}
    if session is not None:
        headers["X-Session-ID"] = session
    r = Mock(status=status, getheader=headers.get)
    r.read.return_value = b"" if data is None else json.dumps(data).encode()
    return nullcontext(r)


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.http = Mock()
        factory = patch("lite3_lightnav.cloud_stream.HTTPSConnection", return_value=self.http)
        factory.start()
        self.addCleanup(factory.stop)
        self.stream = CloudStream("test-key", "walk")

    def send(self, n=0):
        now = time.monotonic()
        frame = Frame(n+1, now, "mono8", 16, 16, 16, bytes([n])*256)
        return self.stream.predict(frame, self.stream.episode, now+2)

    def test_resend_and_reset(self):
        self.http.getresponse.side_effect = [
            response(200, CONFIG), response(200, PLAN, "vln_first"),
            response(409, {"missing": [0]}), response(200, PLAN),
            response(204), response(200, CONFIG), response(200, PLAN, "vln_next"),
            response(404)]
        self.stream.prepare(0)
        self.send()
        self.assertEqual(self.send(1).timings["attempts"], 2)
        self.stream.prepare(1)
        self.assertEqual(self.send(2).frame_index, 0)
        self.stream.close()
        self.stream.close()
        calls = self.http.request.call_args_list
        self.assertEqual([c.args[0] for c in calls],
                         ["GET","POST","POST","POST","DELETE","GET","POST","DELETE"])
        headers = [c.kwargs["headers"] for c in calls]
        self.assertEqual([h.get("X-Session-ID") for h in headers],
                         [None,"NEW_SESSION","vln_first","vln_first",None,None,"NEW_SESSION",None])
        self.assertNotEqual(headers[1]["X-Logical-Request-ID"], headers[2]["X-Logical-Request-ID"])
        self.assertEqual(headers[2], headers[3])
        bodies = [json.loads(c.kwargs["body"]) for c in calls if c.args[0]=="POST"]
        self.assertEqual([b["frame_indices"] for b in bodies], [[0],[1],[0,1],[0]])
        self.assertEqual(bodies[2]["frames"], bodies[0]["frames"]+bodies[1]["frames"])
        self.assertEqual(calls[4].args[1], "/v1/navigation/sessions/vln_first")
        self.assertEqual(calls[7].args[1], "/v1/navigation/sessions/vln_next")

    def test_no_upload_without_explicit_mode(self):
        self.http.getresponse.side_effect = [response(200, dict(CONFIG, session_modes={}))]
        with self.assertRaisesRegex(RuntimeError, "未上传"):
            self.stream.prepare(0)
        self.assertEqual(self.http.request.call_count, 1)

    def test_never_replay_ambiguous_first_frame(self):
        for sid in (None, "", "NEW_SESSION", "..", "invalid/id", "a, b"):
            with self.subTest(sid=sid):
                self.http.reset_mock()
                self.http.getresponse.side_effect = [response(200, CONFIG), response(200, PLAN, sid)]
                self.stream.prepare(0)
                with self.assertRaisesRegex(RuntimeError, "X-Session-ID"):
                    self.send()
                self.stream.close()
                self.assertEqual(self.http.request.call_count, 2)

    def test_error_is_not_a_missing_frame_retry(self):
        self.http.getresponse.side_effect = [
            response(200, CONFIG), response(200, PLAN, "vln_1"),
            response(409, {"error":"session_instruction_conflict","missing":[0]}),
            response(204)]
        self.stream.prepare(0)
        self.send()
        with self.assertRaisesRegex(RuntimeError, "session_instruction_conflict"):
            self.send(1)
        self.assertEqual(self.http.request.call_count, 3)
        self.stream.close()
        self.assertEqual(self.http.request.call_args.args[0], "DELETE")
