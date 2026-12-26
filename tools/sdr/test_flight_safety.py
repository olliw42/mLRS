"""Offline safety checks. No simulator, radio, or vehicle required."""

import socket
import unittest
from contextlib import closing
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import circle_flight as cf


def message(kind, component=1, **fields):
    return SimpleNamespace(
        get_type=lambda: kind,
        get_srcSystem=lambda: 1,
        get_srcComponent=lambda: component,
        **fields,
    )


def heartbeat(armed, mode=6):
    return message(
        "HEARTBEAT",
        type=2,
        autopilot=3,
        base_mode=129 if armed else 1,
        custom_mode=mode,
    )


class State(unittest.TestCase):
    def setUp(self):
        self.identity = self.enterContext(
            patch.object(cf, "local_identity", return_value=123)
        )
        self.enterContext(patch.object(cf, "flight_link"))
        self.clock = self.enterContext(
            patch.object(cf.time, "monotonic", return_value=100)
        )
        self.f = cf.Flight()

    def test_refuse_initially_armed(self):
        with self.assertRaises(RuntimeError):
            self.f.handle(heartbeat(True))
        self.f.m.mav.command_long_send.assert_not_called()

    def test_refuse_second_arm_and_wrong_fc(self):
        self.f.arm_requested = True
        self.f.handle(heartbeat(True, 4))
        with self.assertRaises(RuntimeError):
            self.f.command(400, (1, 0, 0, 0, 0, 0, 0))
        self.f.m.mav.command_long_send.assert_not_called()
        wrong = heartbeat(False)
        wrong.autopilot = 12
        with self.assertRaises(RuntimeError):
            self.f.handle(wrong)

    def test_no_rc_after_identity_change(self):
        self.f.throttle = MagicMock()
        self.f.handle(heartbeat(False))
        self.identity.return_value = 456
        with self.assertRaises(RuntimeError):
            self.f.pump()
        self.f.throttle.assert_not_called()

    def test_refuse_changed_owner_and_stale_arm(self):
        self.f.handle(heartbeat(False, 4))
        self.identity.return_value = 456
        with self.assertRaises(RuntimeError):
            self.f.command(400, (1, 0, 0, 0, 0, 0, 0))
        self.identity.return_value = 123
        self.clock.return_value += 10
        with self.assertRaises(RuntimeError):
            self.f.command(400, (1, 0, 0, 0, 0, 0, 0))
        self.f.m.mav.command_long_send.assert_not_called()

    def test_fresh_rtl_landing_only(self):
        f = self.f
        f.handle(heartbeat(False))
        ground = message("EXTENDED_SYS_STATE", landed_state=1)
        pos = message("GLOBAL_POSITION_INT", lat=10000, lon=20000, relative_alt=20)
        f.handle(ground)
        f.handle(pos)
        self.assertFalse(f.landed(100))
        self.clock.return_value += 1
        f.handle(heartbeat(False))
        f.handle(pos)
        self.assertFalse(f.landed(100))
        f.handle(ground)
        self.assertTrue(f.landed(100))
        self.clock.return_value += 10
        f.handle(heartbeat(False))
        f.handle(ground)
        self.assertFalse(f.landed(100))
        f.handle(message("GLOBAL_POSITION_INT", component=2, relative_alt=0))
        self.assertFalse(f.landed(100))
        f.handle(pos)
        self.assertTrue(f.landed(100))
        pos.relative_alt = 10000
        self.assertFalse(f.landed(100))
        pos.relative_alt = 0
        f.handle(heartbeat(False, 9))
        self.assertFalse(f.landed(100))
        self.clock.return_value += 10
        f.handle(heartbeat(False))
        f.handle(pos)
        self.assertFalse(f.landed(100))


class Safety(unittest.TestCase):
    def test_same_address_new_owner(self):
        peer = ("127.0.0.1", 40000)
        pinned = (peer, 1, "10", "11")
        for identity in ((peer, 2, "10", "11"), (peer, 1, "12", "11")):
            with (
                patch.object(cf, "sitl_identity", return_value=identity),
                self.assertRaises(RuntimeError),
            ):
                cf.checked_peer(pinned)

    def test_ownership_needs_executable_command_and_both_sockets(self):
        proc = MagicMock()
        proc.name = "123"
        proc.stat.return_value.st_uid = cf.os.getuid()
        node = proc / "exe"
        node.readlink.return_value = cf.Path("/opt/arducopter")
        node.read_bytes.return_value = b"arducopter\0--model\0+\0--serial0\0udpclient:127.0.0.1:14680\0--serial1\0none\0--serial2\0none\0-I0\0"
        node.iterdir.return_value = ["socket:[11]", "socket:[12]"]
        with (
            patch.object(cf, "PROC") as root,
            patch.object(cf.os, "readlink", side_effect=lambda fd: fd),
        ):
            root.glob.return_value = [proc]
            self.assertEqual(cf._owner({"11", "12"}), 123)
            with self.assertRaises(RuntimeError):
                cf._owner({"11", "13"})
            node.readlink.return_value = cf.Path("/opt/router")
            with self.assertRaises(RuntimeError):
                cf._owner({"11", "12"})
            node.readlink.return_value = cf.Path("/opt/arducopter")
            node.read_bytes.return_value = b"arducopter\0--model\0+\0"
            with self.assertRaises(RuntimeError):
                cf._owner({"11", "12"})

    def test_linux_socket_table(self):
        with socket.socket(type=socket.SOCK_DGRAM) as sock:
            sock.bind(("127.0.0.1", 0))
            sock.connect(("127.0.0.1", 12345))
            self.assertIn(
                (
                    sock.getsockname(),
                    sock.getpeername(),
                    str(cf.os.fstat(sock.fileno()).st_ino),
                ),
                cf._udp_rows(),
            )

    def test_sitl_requires_unique_connected_peer_and_same_rc_owner(self):
        rows = [
            (("127.0.0.1", 40000), ("127.0.0.1", 14680), "11"),
            (("0.0.0.0", 5501), ("0.0.0.0", 0), "12"),
        ]
        with (
            patch.object(cf, "_udp_rows", return_value=rows),
            patch.object(cf, "_owner", return_value=123) as owner,
        ):
            self.assertEqual(cf.sitl_identity()[0], ("127.0.0.1", 40000))
            self.assertEqual(owner.call_args.args[0], {"11", "12"})
            rows.append((("127.0.0.1", 40001), ("127.0.0.1", 14680), "13"))
            with self.assertRaises(RuntimeError):
                cf.sitl_identity()[0]
            rows.pop()
            rows[0] = (("127.0.0.2", 40000), ("127.0.0.1", 14680), "11")
            with self.assertRaises(RuntimeError):
                cf.sitl_identity()[0]

    def test_only_fixed_peer_receives_and_supplies_data(self):
        with (
            socket.socket(type=socket.SOCK_DGRAM) as peer,
            socket.socket(type=socket.SOCK_DGRAM) as other,
        ):
            peer.bind(("127.0.0.1", 14681))
            other.bind(("127.0.0.1", 0))
            with closing(cf.flight_link()) as link:
                local = ("127.0.0.1", 14551)
                self.assertEqual(link.port.getsockname(), local)
                other.sendto(b"wrong", local)
                peer.sendto(b"right", local)
                self.assertEqual(link.recv(), b"right")
                link.write(b"test")
                peer.settimeout(0.2)
                self.assertEqual(peer.recvfrom(100), (b"test", local))
                other.setblocking(False)
                with self.assertRaises(BlockingIOError):
                    other.recv(100)
