#!/usr/bin/env python3
"""Copy the released VIO config and launch file for one run.

Changes: output_path (a folder of the authors' computer), the path of the VIO config in the launch file, and the
optional 'key=value' overrides of the VIO config. Nothing else.
Usage: make_config.py <released yaml> <released launch> <output folder> [key=value ...]
"""
import re
import shutil
import sys
from pathlib import Path


def main():
    source, launch, folder = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    text = source.read_text(encoding="utf-8")
    changes = dict(item.split("=", 1) for item in sys.argv[4:])
    changes["output_path"] = '"%s"' % folder
    for key, value in changes.items():
        text, count = re.subn(r"(?m)^%s:[^\n#]*" % re.escape(key), "%s: %s " % (key, value), text)
        if count != 1:
            sys.exit("key %s found %d times in %s" % (key, count, source))
    (folder / "vio.yaml").write_text(text, encoding="utf-8")
    for calib in source.parent.glob("*cam*.yaml"):
        shutil.copy(calib, folder / calib.name)
    text = launch.read_text(encoding="utf-8")
    released = "$(find groundfusion2)/../config/realsense/" + source.name
    if text.count(released) != 1:
        sys.exit("path of the VIO config not found once in %s" % launch)
    (folder / "run.launch").write_text(text.replace(released, str(folder / "vio.yaml")), encoding="utf-8")


if __name__ == "__main__":
    main()
