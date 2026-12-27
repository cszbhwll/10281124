"""Run after building the unified simulator. No connection to the board."""
import os
from pathlib import Path
import re
import subprocess
import sys

TASKS = ("156+123+516+231", "123+123+123+123", "165+132+516+123",
         "246+321+624+213", "612+312+261+321", "435+231+354+312")
ACTION = re.compile(r"car: (tt|rough|stash|stack) (to|from) box=(\d) target=(\d)")
TIMES = re.compile(r"  race ([12]) -> ok, legs=24 t=(\d+) starts=\d+ overlap=0")


def expected(code):
    first, rough1, second, rough2 = code.split("+")
    base = dict(zip(first, rough1))
    for batch, (colors, rough) in enumerate(((first,rough1),(second,rough2))):
        stash = "".join(base[c] for c in colors)
        for site, direction, targets in (("tt","to",colors), ("rough","from",rough),
                                         ("rough","to",rough), ("stack" if batch else "stash","from",stash)):
            for box, target in zip("132",targets):
                yield site, direction, box, target


def main():
    sim = Path(sys.argv[1] if len(sys.argv)>1 else "sim_car" + (".exe" if os.name=="nt" else ""))
    total = 0
    for code in TASKS:
        run = subprocess.run([str(sim.resolve()), "--integrated"], stdout=subprocess.PIPE,
                             env=dict(os.environ,CAR_TASK=code,CAR_TRACE="1"),timeout=60)
        log = run.stdout.decode("utf-8", errors="replace")
        if run.returncode:
            print("\n".join(row for row in log.splitlines() if row.startswith(("FAIL","  race"))))
            raise SystemExit("Integrated tests failed for " + code)
        times = TIMES.findall(log)
        if [z for z,_ in times] != ["1","2"]:
            raise SystemExit("Missing race completion for " + code)
        for zone, elapsed in times:
            header = "  race " + zone + " -> ok, legs=24"
            segment = log.split(header,1)[0].rsplit("> race "+zone,1)[-1]
            if ACTION.findall(segment) != list(expected(code)) or int(elapsed) >= 180000:
                raise SystemExit("Check route, color, ring, slot or deadline for "+code+" zone "+zone)
            print(f"{code} zone={zone} legs=24 elapsed={int(elapsed)/1000:.3f}s")
            total += 1
    print(f"PASS {total} timed simulated courses")


if __name__ == "__main__":
    main()
