import sys

from driving_lab.main import main


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(f"driving-lab: {exc}")
