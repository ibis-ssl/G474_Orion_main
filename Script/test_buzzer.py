# 空の機器ヘッダーを用意し、テスト内の代替関数でブザー制御を検証する。
from pathlib import Path
import subprocess
import tempfile

with tempfile.TemporaryDirectory() as tmp:
    for name in ("buzzer_control", "actuator", "can_ibis", "management", "robot_packet"):
        (Path(tmp) / (name + ".h")).touch()
    binary = Path(tmp) / "buzzer_test"
    source = Path(__file__).resolve().parents[1] / "Tests/test_buzzer.c"
    subprocess.run(["cc", "-I", tmp, str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
