"""Build a separate candidate overlay; never modify the source distribution."""
from pathlib import Path
import argparse
import hashlib
import json

BASE = Path(__file__).resolve().parent
LOCK = {
    "robot_autonomy/core/flows.py": "3f58b1d731a6904253828a217a98007b4f2d8a76106a019f60aa7360ec2b4df1",
    "deployment/executor_process.py": "09f2561121e979f6b513386901b5ce1956f9cd1c8988c693486c2444b066f334",
    "deployment/admittance_exec.py": "2b09eece28854198a2c08407cd43373ed54a235917f875d1cfeaf1c6f4136798",
    "deployment/node.py": "fe34231ad4602b7fddd02a0dc8c1b98ec5316c44a26f469736b57a62d0d38ba2",
}


def replace(s, old, new, n=1):
    if s.count(old) != n:
        raise ValueError("unmatched anchor " + old)
    return s.replace(old, new)


def stage(motion, autonomy, output):
    if output.exists():
        raise FileExistsError(output)
    files = {}
    for name, digest in LOCK.items():
        raw = ((motion if name.startswith("deployment/") else autonomy) / name).read_bytes()
        if hashlib.sha256(raw).hexdigest() != digest:
            raise ValueError("baseline changed: " + name)
        files[name] = raw.decode()
    name = "robot_autonomy/core/flows.py"
    files[name] = replace(files[name], '    ports.rt.set_pump(True, "")',
                          '    from .rpz_preseat import prespin\n    prespin(ports.rt)', 2)
    name = "deployment/admittance_exec.py"
    s = files[name]
    # The cold path must not leave the old CONTACT valve thread reachable.
    start = s.index('            #', s.index("record.update(contact=True, contact_distance_m=offset)"))
    stop = s.index("    def _open_valve", start)
    if s[start:stop].count('thread.start()') != 1:
        raise ValueError("contact logic changed")
    s = s[:start] + '            # Only record contact. Wait for the seated stop.\n\n' + s[stop:]
    files[name] = s
    name = "deployment/executor_process.py"
    s = replace(files[name], '        self.force_lock = threading.Lock()',
                '        from deployment.rpz_preseat import bind_feedback\n'
                '        bind_feedback(self)\n        self.force_lock = threading.Lock()')
    s = replace(s, '            session.prepare()',
                '            from deployment.rpz_preseat import ready, after_final\n'
                '            ready(session.host, session)\n            session.prepare()\n'
                '            ready(session.host, session)')
    s = replace(s, '                    session.cycle()',
                '                    from deployment.rpz_preseat import check_plc, check_pair\n'
                '                    check_pair(self)\n'
                '                    check_plc(self.rpz_plc, session.host.now_ns(), session.sides)\n'
                '                    session.cycle()')
    s = replace(s, '            target = self.sender.execute(None, None, None, None, online=Online())',
                '            target = self.sender.execute(None, None, None, None, online=Online())\n'
                '            after_final(session)')
    files[name] = replace(s, '            fallback, target = True, None',
                          '            error, target = "PRESEAT_TARE_INCONCLUSIVE", None')
    name = "deployment/node.py"
    files[name] = replace(files[name], "        from deployment.admittance_exec import retreat_rows",
                          "        from deployment.admittance_exec import retreat_rows\n"
                          "        if not self.admittance_enabled or self.vacuum_relaxed() or self.mode == 'mock':\n"
                          "            raise RuntimeError('PRESEAT_REQUIRES_STRICT_ROLLING_FORCE')")
    cfg = (motion / "deployment/force_control.json").read_text(encoding="utf8")
    right = json.loads(cfg)["sides"]["right"]["cup"]
    if right == "rpz_right_b8_cup":
        cfg = replace(cfg, right, "rpz_right_a10_cup")
    if json.loads(cfg)["sides"]["right"]["cup"] != "rpz_right_a10_cup":
        raise ValueError("unexpected right tool")
    files["deployment/force_control.json"] = cfg
    for prefix in ("deployment/", "robot_autonomy/core/"):
        for filename in ("rpz_preseat.py", "preseat.json"):
            files[prefix + filename] = (BASE / filename).read_text(encoding="utf8")
    for name, text in files.items():
        if name.endswith(".py"):
            compile(text, name, "exec")
    output.mkdir(parents=True)
    for name, text in files.items():
        dest = output / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(text.encode())
    print("Staged", len(files), "files outside production")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for arg in ("motion", "autonomy", "output"):
        p.add_argument(arg, type=Path)
    a = p.parse_args()
    stage(a.motion, a.autonomy, a.output)
