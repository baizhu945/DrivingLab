"""Run the example feedback controller as a newline-delimited JSON service."""

import json
import sys

from line_follower import control


def main():
    for line in sys.stdin:
        request = json.loads(line)
        action = control(float(request["t"]), request["observation"])
        print(json.dumps(action, allow_nan=False, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
