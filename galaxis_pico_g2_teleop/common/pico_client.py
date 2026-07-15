"""PICO PC Service client used by the Galaxis G2 teleoperation stack."""

from __future__ import annotations

import importlib
from dataclasses import dataclass
from typing import Any

import numpy as np


@dataclass(frozen=True)
class PicoFrame:
    """One read-only snapshot from the PICO tracking service.

    Poses use ``[x, y, z, qx, qy, qz, qw]`` and values are copied so a caller
    never observes the binding's mutable cache while processing a frame.
    """

    timestamp_ns: int
    headset_pose: np.ndarray
    left_controller_pose: np.ndarray
    right_controller_pose: np.ndarray
    left_grip: float
    right_grip: float
    left_trigger: float
    right_trigger: float
    left_axis: np.ndarray
    right_axis: np.ndarray
    buttons: dict[str, bool]


class PicoClient:
    """Read PICO tracking and controller data through the installed SDK binding."""

    def __init__(self, sdk: Any | None = None) -> None:
        self._sdk = sdk or importlib.import_module("xrobotoolkit_sdk")
        self._closed = False
        self._sdk.init()
        print("PICO tracking SDK initialized.")

    def read_frame(self) -> PicoFrame:
        sdk = self._sdk
        return PicoFrame(
            timestamp_ns=int(sdk.get_time_stamp_ns()),
            headset_pose=np.asarray(sdk.get_headset_pose(), dtype=float).copy(),
            left_controller_pose=np.asarray(
                sdk.get_left_controller_pose(), dtype=float
            ).copy(),
            right_controller_pose=np.asarray(
                sdk.get_right_controller_pose(), dtype=float
            ).copy(),
            left_grip=float(sdk.get_left_grip()),
            right_grip=float(sdk.get_right_grip()),
            left_trigger=float(sdk.get_left_trigger()),
            right_trigger=float(sdk.get_right_trigger()),
            left_axis=np.asarray(sdk.get_left_axis(), dtype=float).copy(),
            right_axis=np.asarray(sdk.get_right_axis(), dtype=float).copy(),
            buttons={
                "A": bool(sdk.get_A_button()),
                "B": bool(sdk.get_B_button()),
                "X": bool(sdk.get_X_button()),
                "Y": bool(sdk.get_Y_button()),
                "left_menu": bool(sdk.get_left_menu_button()),
                "right_menu": bool(sdk.get_right_menu_button()),
                "left_axis_click": bool(sdk.get_left_axis_click()),
                "right_axis_click": bool(sdk.get_right_axis_click()),
            },
        )

    def get_pose_by_name(self, name: str) -> np.ndarray:
        getters = {
            "left_controller": self._sdk.get_left_controller_pose,
            "right_controller": self._sdk.get_right_controller_pose,
            "headset": self._sdk.get_headset_pose,
        }
        try:
            return np.asarray(getters[name](), dtype=float).copy()
        except KeyError as exc:
            raise ValueError(f"invalid XR pose name: {name}") from exc

    def get_key_value_by_name(self, name: str) -> float:
        getters = {
            "left_trigger": self._sdk.get_left_trigger,
            "right_trigger": self._sdk.get_right_trigger,
            "left_grip": self._sdk.get_left_grip,
            "right_grip": self._sdk.get_right_grip,
        }
        try:
            return float(getters[name]())
        except KeyError as exc:
            raise ValueError(f"invalid XR analog input name: {name}") from exc

    def get_timestamp_ns(self) -> int:
        return int(self._sdk.get_time_stamp_ns())

    def close(self) -> None:
        if not self._closed:
            self._sdk.close()
            self._closed = True

    def __enter__(self) -> "PicoClient":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()
