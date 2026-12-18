"""Render the system unit as the unprivileged owner of a built A10 release."""
import os
from pathlib import Path
import pwd
import re
import sys


def render(release, user, home):
    if not re.fullmatch(r"[a-z_][a-z0-9_-]*", user) or user == "root":
        raise ValueError("Use the non-root account that owns this deployment")
    for path in (release, home):
        if not re.fullmatch(r"/[A-Za-z0-9_./-]+", str(path)) or ".." in path.parts:
            raise ValueError("Expected an absolute, literal systemd path")
    if home == Path("/") or not release.is_relative_to(home) or release == home:
        raise ValueError("Place the deployment under the service account's home")
    template = Path(__file__).with_name("la77-net-wrench-a10.service.in").read_text()
    return (template.replace("@USER@", user).replace("@HOME@", str(home))
            .replace("@RELEASE@", str(release)))


if __name__ == "__main__":
    owner = pwd.getpwuid(os.getuid())
    release = Path(__file__).resolve().parents[1]
    if not owner.pw_uid or release.stat().st_uid != owner.pw_uid:
        sys.exit("Run as the non-root deployment owner")
    for relative in ("start-a10.sh", "start-cpu27.sh", "start.sh", "stream.json",
                     "a10/node.yaml", "a10/compensation.json", "a10/coverage.json",
                     "a10/model.urdf", "a10/left-calibration.json", "a10/right-calibration.json",
                     ".work/install/setup.bash", ".work/install/la77_net_wrench/lib/la77_net_wrench/net_wrench"):
        if not (release / relative).is_file():
            sys.exit(f"Missing deployment file {relative}")
    print(render(release, owner.pw_name, Path(owner.pw_dir)), end="")
