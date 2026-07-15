#!/usr/bin/env python3
"""Executable wrapper for the official PICO -> AgiBot G2 teleoperator."""

from galaxis_pico_g2_teleop.hardware.g2_teleop_controller import main


if __name__ == "__main__":
    raise SystemExit(main())
