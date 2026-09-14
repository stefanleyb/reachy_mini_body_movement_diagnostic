"""Console helpers — self-contained (no cross-folder imports).

Small ANSI + prompt helpers so the runner can be interactive without pulling in
the face-following diagnostic package.
"""

from __future__ import annotations

import sys
import time
from typing import Optional

BOLD = "\033[1m"
DIM = "\033[2m"
GREEN = "\033[32m"
YELLOW = "\033[33m"
RED = "\033[31m"
CYAN = "\033[36m"
RESET = "\033[0m"


def _supports_color() -> bool:
    return sys.stdout.isatty()


def c(text: str, color: str) -> str:
    if not _supports_color():
        return text
    return f"{color}{text}{RESET}"


def banner(text: str, color: str = CYAN) -> None:
    line = "=" * max(48, len(text) + 4)
    print()
    print(c(line, color))
    print(c(f"  {text}", color))
    print(c(line, color))


def bell(enabled: bool, count: int = 1) -> None:
    if not enabled:
        return
    for _ in range(count):
        sys.stdout.write("\a")
        sys.stdout.flush()
        time.sleep(0.12)


def ask(prompt: str, default: Optional[str] = None) -> str:
    suffix = f" [{default}]" if default is not None else ""
    resp = input(c(f"{prompt}{suffix}: ", YELLOW)).strip()  # EOFError propagates
    if not resp and default is not None:
        return default
    return resp


def ask_yes_no(prompt: str, default: Optional[bool] = None) -> bool:
    d = None if default is None else ("y" if default else "n")
    tries = 0
    while True:
        try:
            resp = ask(f"{prompt} (y/n)", d).lower()
        except EOFError:
            if default is not None:
                return default
            raise
        if resp in ("y", "yes"):
            return True
        if resp in ("n", "no"):
            return False
        tries += 1
        if tries >= 3:
            raise EOFError("no valid y/n answer")
        print(c("  please answer y or n", RED))


def press_enter(prompt: str) -> None:
    try:
        input(c(f"{prompt} ", YELLOW))
    except EOFError:
        pass
