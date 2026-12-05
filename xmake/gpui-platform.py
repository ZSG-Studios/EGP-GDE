"""Probe host GPUI compiler/link inputs only for an explicitly selected build."""
import argparse
import sys
sys.dont_write_bytecode = True
from paths import data_root
import json
from pathlib import Path
import shlex
import subprocess


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True)
    p.add_argument("--output", required=True)
    p.add_argument("--data-root")
    a = p.parse_args()
    root = Path(a.root).resolve()
    data = data_root(root, a.data_root)
    output = Path(a.output).resolve()
    if not output.is_relative_to(data):
        raise ValueError("GPUI platform receipt must stay beneath .egp-data")
    output.parent.mkdir(parents=True, exist_ok=True)
    required = ["x11", "cairo", "pangocairo", "gdk-pixbuf-2.0", "gio-2.0"]
    optional = {"libcurl": "GPUI_HAVE_CURL", "webkit2gtk-4.1": "GPUI_HAVE_WEBKITGTK",
                "alsa": "GPUI_HAVE_ALSA", "xcursor": "GPUI_HAVE_XCURSOR", "xi": "GPUI_HAVE_XI"}
    result = {"commands": [], "missing_required": [], "optional_unavailable": [], "defines": [],
              "cflags": [], "ldflags": [], "packages": list(required)}

    def run(args):
        o = subprocess.run(args, capture_output=True, text=True)
        result["commands"].append({"command": args, "exit": o.returncode, "stdout": o.stdout, "stderr": o.stderr})
        return o

    try:
        for name in required:
            if run(["pkg-config", "--exists", name]).returncode:
                result["missing_required"].append(name)
        if result["missing_required"]:
            result["exit"] = 1
            output.write_text(json.dumps(result, indent=2) + "\n")
            raise SystemExit("GPUI requires installed pkg-config development inputs: " + ", ".join(result["missing_required"]))
        for name, define in optional.items():
            if run(["pkg-config", "--exists", name]).returncode == 0:
                result["packages"].append(name)
                result["defines"].append(define + "=1")
            else:
                result["optional_unavailable"].append(name)
        for key, flag in [("cflags", "--cflags"), ("ldflags", "--libs")]:
            o = run(["pkg-config", flag, *result["packages"]])
            if o.returncode:
                raise RuntimeError(o.stderr)
            result[key] = shlex.split(o.stdout)
        result["exit"] = 0
        content = json.dumps(result, indent=2) + "\n"
        if not output.is_file() or output.read_text() != content:
            output.write_text(content)
        print(json.dumps(result))
    except OSError as error:
        result.update(exit=1, error=str(error))
        output.write_text(json.dumps(result, indent=2) + "\n")
        raise SystemExit(f"GPUI platform tool missing: {error}")


if __name__ == "__main__":
    main()
