#!/usr/bin/env python3
USAGE = """Короткі команди проєкту. Запускати з кореня репозиторію в Ubuntu/WSL.

  ./run.py build                      зібрати пакет у ~/kvadro_ws
  ./run.py fly base                   політ без перешкод (Т2)
  ./run.py fly obstacles scene:=obstacles     статична і динамічна перешкоди (Т3, Т4)
  ./run.py study                      польоти зі згладжуванням off і once (Т5; full = base)
  ./run.py test                       модульні тести з покриттям
  ./run.py report                     таблиці й графіки з усіх журналів у results/
"""
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WS = Path(os.environ.get("KVADRO_WS", "~/kvadro_ws")).expanduser()
ARDU_WS = next((p for p in (os.environ.get("ARDU_WS"), "/opt/ardu_ws", "~/ardu_ws", "~/ros2_ws")
                if p and (Path(p).expanduser() / "install" / "setup.bash").exists()), None)


def sh(command):
    if ARDU_WS is None:
        sys.exit("не знайдено робочий простір ArduPilot; задайте ARDU_WS=/шлях/до/ardu_ws")
    env = (f"source /opt/ros/humble/setup.bash && "
           f"source {Path(ARDU_WS).expanduser()}/install/setup.bash && ")
    if (WS / "install" / "setup.bash").exists():
        env += f"source {WS}/install/setup.bash && "
    return subprocess.call(["bash", "-c", env + command], cwd=ROOT)


def build():
    WS.mkdir(parents=True, exist_ok=True)
    return sh(f"cd {WS} && colcon build --base-paths '{ROOT}' --packages-select kvadro")


def fly(run="base", *extra):
    code = sh(f"ros2 launch kvadro kvadro.launch.py run:={run} results:=\"{ROOT / 'results'}\" "
              + " ".join(extra))
    export = sh(f"python3 tools/bag_export.py results/{run}")
    return code or export


def study(*extra):
    for mode in ("off", "once"):
        if fly(f"smooth_{mode}", f"smoothing:={mode}", *extra):
            print(f"політ smooth_{mode} завершився з помилкою")
    return 0


def test():
    return subprocess.call(
        [sys.executable, "-m", "coverage", "run", "--branch", "--source=kvadro",
         "--omit=kvadro/nodes/*", "-m", "unittest", "discover", "-s", "test", "-v"], cwd=ROOT
    ) or subprocess.call([sys.executable, "-m", "coverage", "report", "-m"], cwd=ROOT)


def report():
    return subprocess.call([sys.executable, str(ROOT / "tools" / "report.py"),
                            str(ROOT / "results"), str(ROOT / "docs")])


if __name__ == "__main__":
    commands = {"build": build, "fly": fly, "study": study, "test": test, "report": report}
    if len(sys.argv) < 2 or sys.argv[1] not in commands:
        sys.exit(USAGE)
    sys.exit(commands[sys.argv[1]](*sys.argv[2:]))
