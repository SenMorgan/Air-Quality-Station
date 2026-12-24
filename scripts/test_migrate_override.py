"""Tests of migrate_override.py with invented values: python -m unittest scripts/test_migrate_override.py"""

import contextlib
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import migrate_override as mig  # noqa: E402

VALUES = {
    "ssid": "inventedNet",
    "wifi": "inventedWifiPw1",
    "host": "broker.invalid",
    "port": "1884",
    "hostname": "inventedHostName",
    "old_login": "inventedSharedLogin",
    "old_pw": "inventedOldPw2",
    "new_pw": "inventedNewPw3",
    "ota": "inventedOtaPw4",
}

OLD = """[env:d1_mini-OTA]
upload_flags =
    --port=8266
    --host_port=41000
    --auth={ota}

[env]
build_flags =
    '-DPIO_FRAMEWORK_ARDUINO_MMU_CACHE16_IRAM48'
    '-DDIGITAL_INPUTS_ENABLED=1'
    '-DWIFI_SSID="{ssid}"'
    '-DWIFI_PASSWD="{wifi}"'
    '-DMQTT_SERVER="{host}"'
    '-DMQTT_SERVER_PORT={port}'
    '-DHOSTNAME="{hostname}"'
    '-DMQTT_LOGIN="{old_login}"'
    '-DMQTT_PASSWORD="{old_pw}"'
    '-DOTA_HOSTNAME="{hostname}"'
    '-DOTA_PASSWORD="{ota}"'
    -DSOME_UNKNOWN_FLAG=7

; New broker login for this device: not active yet
;   user: air-quality-station
;   password: {new_pw}
"""


class MigrateTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = os.path.join(self.tmp.name, "platformio_override.ini")
        self.backup = os.path.join(self.tmp.name, ".rollback", "platformio_override.1.3.0.ini")
        self.write(self.path, OLD.format(**VALUES))

    def write(self, path, text):
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write(text)

    def read(self, path=None):
        with open(path or self.path, encoding="utf-8", newline="") as f:
            return f.read()

    def run_tool(self, *extra):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            code = mig.main(["--file", self.path, "--backup", self.backup, *extra])
        return code, out.getvalue()

    def active_lines(self):
        return [line.strip() for line in self.read().splitlines()
                if line.strip() and not line.strip().startswith(";")]

    def test_renames_settings_and_keeps_values(self):
        self.assertEqual(0, self.run_tool()[0])
        lines = self.active_lines()
        self.assertIn(f"'-DWIFI_SSID=\"{VALUES['ssid']}\"'", lines)
        self.assertIn(f"'-DWIFI_PASSWORD=\"{VALUES['wifi']}\"'", lines)
        self.assertIn("'-DMQTT_HOST=\"broker.invalid\"'", lines)
        self.assertIn("'-DMQTT_PORT=1884'", lines)
        for old in ("WIFI_PASSWD", "MQTT_SERVER", "MQTT_LOGIN", "MQTT_USER"):
            self.assertFalse([line for line in lines if old in line], old)

    def test_new_broker_password_becomes_active(self):
        self.run_tool()
        passwords = [line for line in self.active_lines() if "MQTT_PASSWORD" in line]
        self.assertEqual([f"'-DMQTT_PASSWORD=\"{VALUES['new_pw']}\"'"], passwords)

    def test_old_login_stays_as_a_commented_pair(self):
        self.run_tool()
        comments = [line.strip() for line in self.read().splitlines() if line.strip().startswith(";")]
        self.assertIn(";   user: inventedSharedLogin", comments)
        self.assertIn(";   password: inventedOldPw2", comments)
        self.assertFalse([line for line in self.active_lines() if "inventedSharedLogin" in line])

    def test_drops_hostname_settings(self):
        self.run_tool()
        self.assertNotIn("HOSTNAME", self.read())

    def test_drops_the_mmu_flag(self):
        self.run_tool()
        self.assertNotIn("MMU_CACHE16", self.read())

    def test_moves_build_flags_to_override_section(self):
        self.run_tool()
        lines = self.active_lines()
        self.assertEqual("[override]", lines[0])
        self.assertNotIn("[env]", lines)
        self.assertIn("build_flags =", lines)

    def test_ota_settings_move_to_override_keys(self):
        self.run_tool()
        lines = self.active_lines()
        self.assertIn("ota_password = inventedOtaPw4", lines)
        self.assertIn("ota_host = air-quality-station.local", lines)
        self.assertFalse([line for line in lines if line.startswith("--") or "OTA_PASSWORD" in line])

    def test_upload_flags_with_inline_comments_are_dropped(self):
        text = OLD.format(**VALUES).replace("--port=8266", "--port=8266      ; the device").replace(
            "--auth=" + VALUES["ota"], "--auth=" + VALUES["ota"] + "   # same as below")
        self.write(self.path, text)
        self.assertEqual(0, self.run_tool()[0])
        self.assertEqual(0, self.run_tool("--check")[0])
        self.assertFalse([line for line in self.active_lines() if line.startswith("--")])

    def test_keeps_digital_inputs_and_unknown_flags(self):
        self.run_tool()
        lines = self.active_lines()
        self.assertIn("'-DDIGITAL_INPUTS_ENABLED=1'", lines)
        self.assertIn("-DSOME_UNKNOWN_FLAG=7", lines)

    def test_writes_a_backup_once_and_never_overwrites_it(self):
        original = self.read()
        self.run_tool()
        self.assertEqual(original, self.read(self.backup))
        self.write(self.path, original.replace("inventedNet", "anotherNet"))
        code, _ = self.run_tool()
        self.assertNotEqual(0, code)
        self.assertEqual(original, self.read(self.backup))
        self.assertIn("anotherNet", self.read())

    def test_output_contains_names_but_no_values(self):
        _, out = self.run_tool()
        _, check = self.run_tool("--check")
        self.assertIn("WIFI_PASSWORD", out)
        for name, value in VALUES.items():
            self.assertNotIn(value, out + check, name)

    def test_check_mode_reports_match_per_setting(self):
        self.run_tool()
        code, out = self.run_tool("--check")
        self.assertEqual(0, code)
        self.assertEqual(
            ["WIFI_SSID MATCH", "WIFI_PASSWORD MATCH", "MQTT_HOST MATCH", "MQTT_PORT MATCH",
             "MQTT_PASSWORD MATCH", "OTA_PASSWORD MATCH", "OTA_AUTH MATCH", "ROLLBACK_LOGIN MATCH",
             "MQTT_USER_ABSENT True"],
            out.split("\n")[:-1])

    def test_check_mode_fails_on_a_changed_value(self):
        self.run_tool()
        self.write(self.path, self.read().replace("inventedWifiPw1", "typo"))
        code, out = self.run_tool("--check")
        self.assertEqual(1, code)
        self.assertIn("WIFI_PASSWORD MISMATCH", out)

    def test_auth_that_differs_from_the_password_is_a_mismatch(self):
        self.write(self.path, OLD.format(**VALUES).replace("--auth=" + VALUES["ota"], "--auth=" + "other"))
        self.run_tool()
        code, out = self.run_tool("--check")
        self.assertEqual(1, code)
        self.assertIn("OTA_AUTH MISMATCH", out)

    def test_second_run_is_a_no_op(self):
        self.run_tool()
        converted = self.read()
        code, _ = self.run_tool()
        self.assertEqual(0, code)
        self.assertEqual(converted, self.read())

    def test_keeps_crlf_line_endings(self):
        self.write(self.path, OLD.format(**VALUES).replace("\n", "\r\n"))
        self.run_tool()
        text = self.read()
        self.assertEqual(text.count("\n"), text.count("\r\n"))

    def test_without_a_new_login_block_nothing_is_changed(self):
        text = OLD.format(**VALUES).split("; New broker")[0]
        self.write(self.path, text)
        code, _ = self.run_tool()
        self.assertNotEqual(0, code)
        self.assertEqual(text, self.read())

    def test_value_that_cannot_be_carried_over_is_refused(self):
        text = OLD.format(**dict(VALUES, ota="has$dollar"))
        self.write(self.path, text)
        code, out = self.run_tool()
        self.assertNotEqual(0, code)
        self.assertIn("OTA_PASSWORD", out)
        self.assertNotIn("has$dollar", out)
        self.assertEqual(text, self.read())

    def test_unexpected_section_is_refused(self):
        text = OLD.format(**VALUES) + "\n[env:something]\nfoo = 1\n"
        self.write(self.path, text)
        code, _ = self.run_tool()
        self.assertNotEqual(0, code)
        self.assertEqual(text, self.read())


if __name__ == "__main__":
    unittest.main()
