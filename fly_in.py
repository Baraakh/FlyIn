"""Fly-in: route a fleet of drones through a network of zones."""

import sys

from flyin.app import FlyInApp


def main() -> int:
    """Run the command line application.

    Returns:
        The process exit status.
    """
    return FlyInApp().run(sys.argv[1:])


if __name__ == "__main__":
    sys.exit(main())
