"""Public inventory contract with a temporary Linux filesystem, no hardware."""

import json
from pathlib import Path
import tempfile
import unittest

from robotending.arm.can_bus import CanBus, DEFAULT_PORT


class InventoryTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.sys, self.dev = self.root / "sys", self.root / "dev"
        self.dev.mkdir()
        self.bus = CanBus(self.root / "state/selection.json", sys_root=self.sys, dev_root=self.dev)

    def network(self, name, kind="280", flags="0x1"):
        path = self.sys / "class/net" / name
        path.mkdir(parents=True)
        (path / "type").write_text(kind)
        (path / "flags").write_text(flags)

    def serial(self, name="ttyACM0", vendor="2e88", product="4603"):
        usb = self.sys / "devices" / name
        usb.mkdir(parents=True)
        (usb / "idVendor").write_text(vendor)
        (usb / "idProduct").write_text(product)
        tty = self.sys / "class/tty" / name
        tty.mkdir(parents=True)
        (tty / "device").symlink_to(usb, target_is_directory=True)
        device = self.dev / name
        device.touch()
        aliases = self.dev / "serial/by-id"
        aliases.mkdir(parents=True, exist_ok=True)
        alias = aliases / f"usb-HDSC-{name}"
        alias.symlink_to(device)
        return alias, device

    def test_only_can_links_and_recognized_usb_bridge_are_listed(self):
        self.network("can0")
        self.network("can1", flags="0x80")
        self.network("ethernet", kind="1")
        alias, _ = self.serial()
        self.serial("ttyUSB0", vendor="1234")
        devices = self.bus.devices()
        self.assertEqual([item.transport for item in devices], ["socketcan", "socketcan", "dm-serial"])
        self.assertTrue(devices[0].available)
        self.assertEqual(devices[1].state, "down")
        self.assertEqual(devices[2].endpoint, str(alias))

    def test_permission_denied_and_hot_unplug_cannot_be_selected(self):
        alias, device = self.serial()
        bus = CanBus(self.bus.path, sys_root=self.sys, dev_root=self.dev, access=lambda *_: False)
        self.assertEqual(bus.devices()[0].state, "permission_denied")
        with self.assertRaisesRegex(ValueError, "权限"):
            bus.require(f"dm-serial:{alias}")
        device.unlink()
        self.assertEqual(self.bus.devices(), [])
        with self.assertRaisesRegex(ValueError, "拔出"):
            self.bus.require(f"dm-serial:{alias}")

    def test_selection_survives_restart_and_is_not_silently_reassigned(self):
        self.assertEqual(self.bus.load(), ("dm-serial", DEFAULT_PORT))
        self.network("can0")
        device = self.bus.require("socketcan:can0")
        self.bus.save(device)
        self.assertEqual(self.bus.load(), ("socketcan", "can0"))
        (self.sys / "class/net/can0/type").unlink()
        self.assertEqual(self.bus.load(), ("socketcan", "can0"))
        self.assertEqual(self.bus.load("/dev/custom"), ("dm-serial", "/dev/custom"))
        self.assertEqual(json.loads(self.bus.path.read_text())["id"], device.id)

    def test_unlisted_down_or_malformed_selection_is_rejected(self):
        self.network("can0", flags="0x0")
        for value in (None, "", "x" * 513, "socketcan:can0", "dm-serial:/etc/passwd"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.bus.require(value)
        self.assertFalse(self.bus.path.exists())


if __name__ == "__main__":
    unittest.main()
