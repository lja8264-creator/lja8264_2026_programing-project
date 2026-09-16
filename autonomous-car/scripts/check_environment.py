"""Phase 1 checks; standard library only, no simulator connection or changes."""

import importlib.util
import platform
import shutil
import sys
from pathlib import Path


def main():
    root = Path(__file__).resolve().parents[1]
    os_info = platform.freedesktop_os_release()
    checks = {
        "Ubuntu 24.04": os_info.get("ID") == "ubuntu"
        and os_info.get("VERSION_ID") == "24.04",
        "Python 3.12 (ROS 2 Jazzy용)": sys.version_info[:2] == (3, 12),
        "프로젝트 .venv 활성화": Path(sys.prefix) == root / ".venv"
        and sys.prefix != sys.base_prefix,
        "Git": shutil.which("git") is not None,
        "pip": importlib.util.find_spec("pip") is not None,
        "pytest": importlib.util.find_spec("pytest") is not None,
        "프로젝트 소스": (root / "src/autonomous_car/__init__.py").is_file(),
    }
    print(f"실행 Python: {sys.executable}")
    for label, passed in checks.items():
        print(f"[{'PASS' if passed else 'FAIL'}] {label}")
    print(f"[INFO] VS Code: {shutil.which('code') or '선택 사항, 미설치'}")
    print("Phase 1 통과" if all(checks.values()) else "실패 항목은 docs/phase-01.md 참고")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
