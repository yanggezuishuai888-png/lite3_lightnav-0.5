"""Exercise both replay CLIs without a network, user data, or ROS."""
import csv
from contextlib import nullcontext
from io import StringIO
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "lightnav-full")]
import lightnav_full as full
import lightnav_test as clip

CONFIG = {"video_fps": 10, "max_pixels_per_frame": 122880,
          "session_modes": {"vln": ["explicit"]}}
PLAN = {"waypoints": [[0.15, 0, 0]], "is_stop": False, "fps": 10, "horizon": 1}


def reply(data, status=200, sid=None):
    response = Mock(status=status)
    headers = {"X-Session-ID": sid} if sid else {}
    response.getheader.side_effect = headers.get
    response.read.return_value = json.dumps(data).encode() if data else b""
    return nullcontext(response)


class OfflineReplay(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.src = Path(temp.name)
        self.dst = self.src / "results"
        with (self.src / "frames.csv").open("w", newline="") as fp:
            writer = csv.writer(fp)
            writer.writerow(full.INDEX_COLUMNS)
            for i, slot in enumerate([0, 1, 3, 4]):
                writer.writerow([i, slot, 100000000 * slot, slot / 10])
                (self.src / f"frame{i:04d}.jpg").write_bytes(b"\xff\xd8\xff" + bytes([i]))
        self.http = Mock()
        for ctx in [patch("lightnav_core.client.HTTPSConnection", return_value=self.http),
                    patch.dict("os.environ", LIGHT_API_KEY="lr-test"),
                    patch("sys.stdout", new_callable=StringIO)]:
            ctx.start()
            self.addCleanup(ctx.stop)

    def cli(self, module, *opts):
        argv = ["test", "replay", str(self.src), "--out", str(self.dst), *opts]
        with patch.object(sys, "argv", argv):
            module.main()

    def test_clip_recovers_and_stops(self):
        self.http.getresponse.side_effect = [
            reply(CONFIG), reply(PLAN, sid="example"), reply({"missing": [0]}, 409),
            reply(dict(PLAN, is_stop=True, waypoints=[[0, 0, 0]])), reply(None, 204)]
        self.cli(clip)
        calls = self.http.request.call_args_list
        self.assertEqual([c.args[0] for c in calls], ["GET","POST","POST","POST","DELETE"])
        self.assertEqual([c.kwargs["headers"]["X-Session-ID"] for c in calls[1:4]],
                         ["NEW_SESSION","example","example"])
        self.assertEqual(calls[2].kwargs["headers"], calls[3].kwargs["headers"])
        self.assertEqual(json.loads(calls[3].kwargs["body"])["frame_indices"], [0,1])
        self.assertEqual(calls[-1].args[1], "/v1/navigation/sessions/example")
        self.assertEqual(len(list(self.dst.glob("vln-*.json"))), 2)

    def test_full_splits_on_gap_and_resumes(self):
        self.http.getresponse.side_effect = [
            reply(CONFIG), reply(PLAN, sid="first"), reply(PLAN), reply(None, 204),
            reply(PLAN, sid="second"), reply(None, 204),
            reply(CONFIG), reply(PLAN, sid="third"), reply(None, 204)]
        self.cli(full, "--limit", "3")
        self.cli(full, "--resume")
        self.cli(full, "--resume")  # already complete
        calls = self.http.request.call_args_list
        self.assertEqual([c.args[1].split("/")[-1] for c in calls if c.args[0]=="DELETE"],
                         ["first","second","third"])
        with (self.dst / "summary.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r["cloud_frame"] for r in rows], ["0","1","0","0"])
        self.assertEqual([r["episode_start"] for r in rows], ["0","0","2","3"])

    def test_missing_session_mode_blocks_upload(self):
        self.http.getresponse.side_effect = [reply(dict(CONFIG, session_modes={}))]
        with self.assertRaises(SystemExit), patch("sys.stderr", new_callable=StringIO):
            self.cli(full)
        self.assertEqual(self.http.request.call_count, 1)

    def test_error_releases_known_session(self):
        self.http.getresponse.side_effect = [
            reply(CONFIG), reply(PLAN, sid="first"), reply({"error":"conflict"}, 409),
            reply(None, 204)]
        with self.assertRaises(SystemExit), patch("sys.stderr", new_callable=StringIO):
            self.cli(clip)
        self.assertEqual(self.http.request.call_args.args,
                         ("DELETE", "/v1/navigation/sessions/first"))
