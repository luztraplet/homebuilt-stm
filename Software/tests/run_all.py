"""
Run every test_*.py in this folder (plain assert functions, also pytest compatible).

    python Software/tests/run_all.py            all tests
    python Software/tests/run_all.py sim        only files whose name contains 'sim'
"""

import importlib
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))        # Software/ so that "import stm" works
sys.path.insert(0, str(HERE))


def main():
    pattern = sys.argv[1] if len(sys.argv) > 1 else ""
    failed = []
    n_run = 0
    for path in sorted(HERE.glob("test_*.py")):
        if pattern not in path.name:
            continue
        mod = importlib.import_module(path.stem)
        for name in sorted(dir(mod)):
            if not name.startswith("test_"):
                continue
            fn = getattr(mod, name)
            t0 = time.time()
            n_run += 1
            try:
                fn()
                print(f"  ok    {path.stem}.{name}  ({time.time() - t0:.1f} s)")
            except Exception:
                failed.append(f"{path.stem}.{name}")
                print(f"  FAIL  {path.stem}.{name}")
                traceback.print_exc()
    print(f"\n{n_run - len(failed)} of {n_run} passed")
    if failed:
        print("failed: " + ", ".join(failed))
        sys.exit(1)


if __name__ == "__main__":
    main()
