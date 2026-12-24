"""Converts a 1.x platformio_override.ini to the 2.0 layout.

    python scripts/migrate_override.py            convert (the original goes to .rollback/)
    python scripts/migrate_override.py --check    compare the result with the backup

The file holds credentials, so this script never prints a value or a line of the file: only setting
names and MATCH/MISMATCH or True/False.

What it does:
  [env] build_flags            -> [override] build_flags, settings renamed
  [env:d1_mini-OTA] --auth     -> dropped, the tracked file builds --auth from ota_password
  OTA_PASSWORD                 -> ota_password (same value)
  the commented "New broker login for this device" pair (lines "user:" and "password:")
                               -> the active MQTT_PASSWORD; the previous login and password are
                                  left as a commented pair for a rollback
"""

import argparse
import os
import re
import sys

SLUG = "air-quality-station"
MARKER = "New broker login for this device"
ROLLBACK_MARKER = "Previous broker login, only for a rollback to 1.x"
RENAMED = {"WIFI_PASSWD": "WIFI_PASSWORD", "MQTT_SERVER": "MQTT_HOST", "MQTT_SERVER_PORT": "MQTT_PORT"}
# Moved to the tracked file, or gone: the host name and the login are the slug
DROPPED = {"HOSTNAME", "OTA_HOSTNAME", "MQTT_LOGIN", "PIO_FRAMEWORK_ARDUINO_MMU_CACHE16_IRAM48"}
# Characters that do not survive the interpolation, the command line and the C string
UNSAFE = re.compile(r"""[\s'"$%\\;#]""")

SECTION = re.compile(r"^\[([^\]]+)\]\s*$")
DEFINE = re.compile(r"""^(\s*)('?)-D\s*([A-Za-z_]\w*)(?:=(.*?))?\2\s*$""")
UPLOAD_FLAG = re.compile(r"^--(port|host_port|auth)=(\S+)$")


class Refused(Exception):
    """The file cannot be converted safely. The message carries names and line numbers only."""


def is_comment(line):
    return line.lstrip().startswith((";", "#"))


def without_inline_comment(line):
    return re.sub(r"\s+[;#].*$", "", line.strip())


def unquote(value):
    if value is not None and len(value) >= 2 and value[0] == value[-1] == '"':
        return value[1:-1]
    return value


def comment_pair(lines, marker):
    """(index of the marker line, user, password, index after the password line) or None."""
    for start, line in enumerate(lines):
        if not (is_comment(line) and marker in line):
            continue
        user = None
        for index in range(start + 1, len(lines)):
            if not is_comment(lines[index]):
                break
            body = lines[index].lstrip(" \t;#")
            if body.startswith("user:"):
                user = body[len("user:"):].strip()
            elif body.startswith("password:") and user is not None:
                return start, user, body[len("password:"):].strip(), index + 1
        raise Refused(f"the comment block '{marker}' has no 'user:' and 'password:' lines")
    return None


def parse(text):
    """Settings of either layout: {name: value}, plus AUTH from the upload flags."""
    settings = {}
    section = None
    for line in text.splitlines():
        stripped = without_inline_comment(line)
        if not stripped or is_comment(line):
            continue
        header = SECTION.match(stripped)
        if header:
            section = header.group(1)
            continue
        define = DEFINE.match(line)
        if define:
            settings[define.group(3)] = unquote(define.group(4))
        elif section == "override" and "=" in stripped:
            key, value = (part.strip() for part in stripped.split("=", 1))
            if key == "ota_password":
                settings["OTA_PASSWORD"] = settings["AUTH"] = value
        elif stripped.startswith("--auth="):
            settings["AUTH"] = stripped[len("--auth="):]
    return settings


def convert(text):
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = text.splitlines()

    pair = comment_pair(lines, MARKER)
    if pair is None:
        raise Refused(f"no commented block '{MARKER}': the new broker password is unknown")
    start, user, new_password, end = pair
    if user != SLUG:
        raise Refused(f"the user of the new broker login is not {SLUG}")

    old = parse(text)
    for name, value in (("MQTT_PASSWORD (new)", new_password), ("OTA_PASSWORD", old.get("OTA_PASSWORD"))):
        if not value or UNSAFE.search(value):
            raise Refused(f"{name} is empty or has a character that cannot be carried over")
    for name in ("MQTT_LOGIN", "MQTT_PASSWORD"):
        if not old.get(name):
            raise Refused(f"{name} is missing")

    rollback = [f"; {ROLLBACK_MARKER}",
                f";   user: {old['MQTT_LOGIN']}",
                f";   password: {old['MQTT_PASSWORD']}"]
    lines[start:end] = rollback

    out = []
    section = None
    key = None
    for number, line in enumerate(lines, 1):
        stripped = line.strip()
        if not stripped or is_comment(line):
            out.append(line)
            continue
        header = SECTION.match(stripped)
        if header:
            section, key = header.group(1), None
            if section == "env":
                out += ["[override]",
                        f"ota_password = {old['OTA_PASSWORD']}",
                        f"ota_host = {SLUG}.local"]
            elif section != "env:d1_mini-OTA":
                raise Refused(f"line {number}: unexpected section")
            continue
        if section == "env:d1_mini-OTA":
            if re.match(r"^upload_flags\s*=$", stripped):
                key = "upload_flags"
                continue
            if key == "upload_flags" and UPLOAD_FLAG.match(without_inline_comment(line)):
                continue
            raise Refused(f"line {number}: unexpected line in [env:d1_mini-OTA]")
        if section != "env":
            raise Refused(f"line {number}: line outside of a known section")
        if re.match(r"^build_flags\s*=$", stripped):
            key = "build_flags"
            out.append(line)
            continue
        define = DEFINE.match(line)
        if key != "build_flags" or not define or '\\"' in line:
            raise Refused(f"line {number}: not a build flag of the expected form")
        indent, quote, name, value = define.groups()
        if name in DROPPED or name == "OTA_PASSWORD":
            continue
        if name == "MQTT_PASSWORD":
            value = f'"{new_password}"'
        name = RENAMED.get(name, name)
        assignment = name if value is None else f"{name}={value}"
        out.append(f"{indent}{quote}-D{assignment}{quote}")

    if "[override]" not in out:
        raise Refused("no [env] section")
    result = newline.join(out)
    return result + newline if text.endswith("\n") else result


def read(path):
    with open(path, encoding="utf-8-sig", newline="") as f:
        return f.read()


def is_converted(text):
    return any(line.strip() == "[override]" for line in text.splitlines())


def migrate(path, backup):
    text = read(path)
    if is_converted(text):
        print("already converted, nothing to do")
        return 0
    result = convert(text)          # before anything is written
    if os.path.exists(backup):
        if read(backup) != text:
            raise Refused("a backup exists and differs from the file: not overwriting either")
    else:
        os.makedirs(os.path.dirname(os.path.abspath(backup)), exist_ok=True)
        with open(backup, "w", encoding="utf-8", newline="") as f:
            f.write(text)
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(result)
    names = sorted(name for name in parse(result) if name != "AUTH")
    print("converted, settings: " + " ".join(names))
    return 0


def check(path, backup):
    before_text, after_text = read(backup), read(path)
    before, after = parse(before_text), parse(after_text)
    new = comment_pair(before_text.splitlines(), MARKER)
    rollback = comment_pair(after_text.splitlines(), ROLLBACK_MARKER)
    pairs = [("WIFI_SSID", before.get("WIFI_SSID"), after.get("WIFI_SSID")),
             ("WIFI_PASSWORD", before.get("WIFI_PASSWD"), after.get("WIFI_PASSWORD")),
             ("MQTT_HOST", before.get("MQTT_SERVER"), after.get("MQTT_HOST")),
             ("MQTT_PORT", before.get("MQTT_SERVER_PORT"), after.get("MQTT_PORT")),
             ("MQTT_PASSWORD", new and new[2], after.get("MQTT_PASSWORD")),
             ("OTA_PASSWORD", before.get("OTA_PASSWORD"), after.get("OTA_PASSWORD")),
             ("OTA_AUTH", before.get("AUTH"), after.get("OTA_PASSWORD")),
             ("ROLLBACK_LOGIN", (before.get("MQTT_LOGIN"), before.get("MQTT_PASSWORD")),
              rollback and (rollback[1], rollback[2]))]
    failed = False
    for name, expected, actual in pairs:
        match = bool(expected) and expected == actual
        failed = failed or not match
        print(f"{name} {'MATCH' if match else 'MISMATCH'}")
    absent = "MQTT_USER" not in after and "MQTT_LOGIN" not in after
    print(f"MQTT_USER_ABSENT {absent}")
    return 1 if failed or not absent else 0


def main(argv=None):
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--file", default=os.path.join(root, "platformio_override.ini"))
    parser.add_argument("--backup", default=os.path.join(root, ".rollback", "platformio_override.1.3.0.ini"))
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args(argv)
    try:
        return (check if args.check else migrate)(args.file, args.backup)
    except Refused as error:
        print(f"REFUSED: {error}")
        return 2
    except OSError as error:
        print(f"REFUSED: cannot access {os.path.basename(error.filename or '')}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
