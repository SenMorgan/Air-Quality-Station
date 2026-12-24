# PlatformIO pre-script: stop an OTA upload whose flags lack the fixed host port or the password.
# A firewall can allow host port 41000 for the connection back from the device, and an upload section in
# platformio_override.ini could replace the tracked upload_flags. Prints flag names only.

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)
from SCons.Script import COMMAND_LINE_TARGETS  # noqa: E402


def _flags():
    flags = []
    for value in (env.GetProjectOption("upload_flags", []), env.get("UPLOAD_FLAGS", [])):  # noqa: F821
        flags += value.split() if isinstance(value, str) else [str(item) for item in value]
    return flags


if env.subst("$UPLOAD_PROTOCOL") == "espota" and "upload" in COMMAND_LINE_TARGETS:  # noqa: F821
    flags = _flags()
    if "--host_port=41000" not in flags or not any(f.startswith("--auth=") and len(f) > 7 for f in flags):
        print("OTA upload flags must contain --host_port=41000 (rule 10.6) and --auth=...; "
              "remove upload_flags from platformio_override.ini")
        env.Exit(1)  # noqa: F821
