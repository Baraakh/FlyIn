"""Fly-in: route a fleet of drones through a network of zones."""

import sys

from flyin.app import FlyInApp


if __name__ == "__main__":
    sys.exit(FlyInApp().run(sys.argv[1:]))
