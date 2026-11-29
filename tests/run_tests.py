"""Standard test entry point used by make test and the autograder."""
import os
from pathlib import Path
import sys
import unittest


def main():
    tests = Path(__file__).resolve().parent
    # Normalize imports and subprocess paths for direct or make invocation.
    os.chdir(tests.parent)
    sys.path.insert(0, str(tests))
    suite = unittest.defaultTestLoader.discover(str(tests), pattern="test_*.py")
    if suite.countTestCases() == 0:
        print("No tests found in tests/test_*.py", file=sys.stderr)
        return 1
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
