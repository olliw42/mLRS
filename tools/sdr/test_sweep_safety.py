"""Offline sweep regression tests: no radios, subprocesses or simulator."""

import json
import signal
import unittest
from contextlib import nullcontext
from unittest.mock import Mock, call, mock_open, patch

import rf_bridge as bridge
import sitl_sweep as sweep

BENCH = ["--two-80db-cables", "--eth", "private-a", "A", "--usb", "private-b", "B"]
OFF = "TX off usb 1\nTX off eth 1\n"


class BridgeSafety(unittest.TestCase):
    def setUp(self):
        self.handlers = {}
        self.enterContext(patch.object(signal, "signal", self.handlers.__setitem__))
        self.put = self.enterContext(patch.object(bridge, "put"))
        self.device = self.enterContext(patch.object(bridge, "device"))
        self.device.side_effect = lambda uri, serial, *_: nullcontext((0, 0, serial))
        self.pool = self.enterContext(patch.object(bridge, "ThreadPoolExecutor"))
        self.enterContext(patch("sys.argv", ["bridge", *BENCH, "--seconds", "7"]))

    def test_cancel_during_setup(self):
        def cancel(uri, serial, *_):
            self.handlers[signal.SIGTERM]()
            return nullcontext((0, 0, serial))

        self.device.side_effect = cancel
        with self.assertRaises(SystemExit) as exc:
            bridge.main()
        self.assertNotEqual(exc.exception.code, 0)
        self.assertNotIn(call("A", 0), self.put.call_args_list)

    def test_cancel_between_enables(self):
        def cancel(serial, value):
            if not value:
                self.handlers[signal.SIGINT]()

        self.put.side_effect = cancel
        with self.assertRaises(SystemExit) as exc:
            bridge.main()
        self.assertNotIn(call("B", 0), self.put.call_args_list)
        self.assertNotIn(exc.exception.code, (0, bridge.BYTE_MISMATCH))

    def test_shutdown_attempts_both_even_on_error(self):
        self.put.side_effect = [OSError(), None]
        with self.assertRaises(OSError):
            bridge.power_down("A", "B")
        self.assertEqual(self.put.call_args_list, [call("A", 1), call("B", 1)])


class SweepSafety(unittest.TestCase):
    def setUp(self):
        self.enterContext(
            patch("sys.argv", ["sweep", *BENCH, "out", "868-19", "868-31"])
        )
        self.enterContext(patch.object(signal, "signal"))
        self.mkdir = self.enterContext(patch("pathlib.Path.mkdir"))
        self.logs = self.enterContext(patch("pathlib.Path.open", mock_open()))
        self.read = self.enterContext(patch("pathlib.Path.read_text", return_value=OFF))
        self.spawn = self.enterContext(patch.object(sweep.sp, "Popen"))
        self.enterContext(patch.object(sweep.os, "killpg"))
        self.enterContext(
            patch.object(sweep.sp, "run", return_value=Mock(returncode=0))
        )
        conn = self.enterContext(patch.object(sweep.mavutil, "mavlink_connection"))
        heartbeat = conn.return_value.__enter__.return_value.wait_heartbeat.return_value
        heartbeat.get_srcSystem.return_value = 1
        heartbeat.base_mode = 0

    def test_existing_directory_rejected(self):
        def existing(*args, exist_ok=False, **kwargs):
            if not exist_ok:
                raise FileExistsError

        self.mkdir.side_effect = existing
        with self.assertRaises(SystemExit) as exc:
            sweep.main()
        self.assertNotEqual(exc.exception.code, 0)
        self.mkdir.assert_called_once()
        self.spawn.assert_not_called()

    def test_only_verified_mismatch_can_continue(self):
        for status, log, count in [
            (bridge.BYTE_MISMATCH, OFF, 2),
            (bridge.BYTE_MISMATCH, "TX off usb 1\n" * 2, 1),
            (0, "TX off eth 1\n", 1),
            (1, OFF, 1),
            (130, OFF, 1),
        ]:
            with self.subTest(status=status, log=log):
                self.spawn.reset_mock()
                self.spawn.return_value.returncode = status
                self.read.return_value = log
                with self.assertRaises(SystemExit) as exc:
                    sweep.main()
                self.assertEqual(exc.exception.code, 1)
                self.assertEqual(self.spawn.call_count, count)

    def test_link_evidence(self):
        for stats, shutdown, passed in [
            ("{}", OFF, False),
            ("{'qgc': 2}", "TX off eth 1\n" * 2, False),
            ("{'qgc': 2}", OFF, True),
        ]:
            with self.subTest(stats=stats, shutdown=shutdown):
                self.read.side_effect = [
                    OFF,
                    f"2.0 [(1,), (2,)] Counter({stats})\n" + shutdown,
                ]
                link = Mock(returncode=0)
                link.poll.return_value = None
                line = 'RESULT {"landed": true, "circle": true, "rtl": true}\n'
                self.spawn.side_effect = [
                    Mock(returncode=0),
                    link,
                    Mock(stdout=[line], returncode=0),
                ]
                args = Mock(output=sweep.Path("out"), eth=BENCH[2:4], usb=BENCH[5:])
                result = sweep.run(args, "868-19")
                self.assertIs(result["pass"], passed)
                if stats == "{}":
                    self.assertEqual(result["qgc"], 0)

    def test_missing_qgc_records_failure_and_stops(self):
        self.read.side_effect = [OFF, "2.0 [(1,), (2,)] Counter()\n" + OFF]
        link = Mock(returncode=0)
        link.poll.return_value = None
        line = 'RESULT {"landed": true, "circle": true, "rtl": true}\n'
        self.spawn.side_effect = [
            Mock(returncode=0),
            link,
            Mock(stdout=[line], returncode=0),
        ]
        with self.assertRaises(SystemExit) as exc:
            sweep.main()
        self.assertEqual(exc.exception.code, 1)
        result = json.loads(self.logs().write.call_args.args[0])
        self.assertFalse(result["pass"])
        self.assertEqual(result["qgc"], 0)
        link.send_signal.assert_called_once_with(signal.SIGUSR1)

    def test_parent_cancel_waits_for_shutdown(self):
        test = self.spawn.return_value
        test.wait.side_effect = [KeyboardInterrupt, 130]
        with self.assertRaises(SystemExit) as exc:
            sweep.main()
        self.assertEqual(exc.exception.code, 1)
        test.terminate.assert_called_once()
        test.wait.assert_called_with(timeout=20)
        self.spawn.assert_called_once()

    def test_cancel_during_launch_and_again_in_cleanup(self):
        handlers = {}
        signal.signal.side_effect = handlers.__setitem__
        child = Mock()

        def launch(*args, **kwargs):
            handlers[signal.SIGTERM]()
            return child

        self.spawn.side_effect = launch
        child.terminate.side_effect = lambda: handlers[signal.SIGINT]()
        with self.assertRaises(SystemExit):
            sweep.main()
        child.terminate.assert_called_once()
        child.wait.assert_called_once_with(timeout=20)
        self.spawn.assert_called_once()
