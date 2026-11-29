"""Pi entry point for vision, serial observations, and projectile solving.

Run from the repository root. Arguments are identical to fire_serial_bridge.py.
Optional --align-base uses the same serial connection for visual base turning.
Forward approach, search scanning and serpentine execution remain unimplemented.
"""

from vision.fire_serial_bridge import main


if __name__ == '__main__':
    main()

