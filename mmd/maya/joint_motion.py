"""Edit joint limits and springs through Maya's undoable attribute commands."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from enum import Enum
from typing import Literal

from mmd.maya.rigid_body_info import (
    JOINT_MOTION_SETTINGS,
    TYPE_JOINT,
    JointInfo,
    RangeKind,
    angle_to_radians,
    describe_axis,
)


class MotionPreset(Enum):
    CUSTOM = "Custom"
    WELDED = "Welded"
    TRANSLATION = "Translation only"
    ROTATION = "Rotation only"

    def allows_axis(self, *, angular: bool) -> bool:
        return self in (
            MotionPreset.CUSTOM,
            MotionPreset.ROTATION if angular else MotionPreset.TRANSLATION,
        )


class AxisMotion(Enum):
    LOCKED = RangeKind.FIXED, False
    LIMITED = RangeKind.LIMITED, False
    LIMITED_SPRING = RangeKind.LIMITED, True
    FREE = RangeKind.FREE, False
    FREE_SPRING = RangeKind.FREE, True

    @property
    def kind(self) -> RangeKind:
        return self.value[0]

    @property
    def spring(self) -> bool:
        return self.value[1]

    @property
    def label(self) -> str:
        return self.kind.value.capitalize() + (" + spring" if self.spring else "")


@dataclass(frozen=True)
class AxisEdit:
    """One edit to a linear or angular axis."""

    angular: bool
    axis: int
    field: Literal["motion", "lower", "upper", "stiffness"]
    value: AxisMotion | float
    angle_unit: str


MOTION_ATTRIBUTES = {
    "linear_min": "jointLinearMin",
    "linear_max": "jointLinearMax",
    "angular_min": "jointAngularMin",
    "angular_max": "jointAngularMax",
    "linear_stiffness": "jointLinearStiffness",
    "angular_stiffness": "jointAngularStiffness",
}
_LIMITS = ("linear_min", "linear_max", "angular_min", "angular_max")
_MAX_BULLET_VALUE = 3.4028234663852886e38


def _settings(text: str) -> dict:
    try:
        settings = json.loads(text)
    except ValueError:
        return {}
    return settings if isinstance(settings, dict) else {}


def _custom_limits(settings: dict) -> list:
    limits = settings.get("limits", [])
    if (
        isinstance(limits, list)
        and len(limits) == len(_LIMITS)
        and all(
            isinstance(values, list)
            and len(values) == 3
            and all(
                type(value) in (float, int) and math.isfinite(value) for value in values
            )
            for values in limits
        )
    ):
        return limits
    return []


def _radians_to_scene(value: float, unit: str) -> float:
    return value if unit.lower().startswith("rad") else math.degrees(value)


def _preset_limits(preset: MotionPreset) -> tuple[float, float, float, float]:
    # Reversed bounds mean Free. Keep angular endpoints inside Bullet's
    # normalization interval, in radians.
    linear = 1.0 if preset is MotionPreset.TRANSLATION else 0.0
    angular = 1.0 if preset is MotionPreset.ROTATION else 0.0
    return linear, -linear, angular, -angular


def _canonical_limits(joint: JointInfo) -> list[list[float]]:
    return [
        [
            angle_to_radians(value, joint.angle_unit)
            if member.startswith("angular")
            else value
            for value in getattr(joint, member)
        ]
        for member in _LIMITS
    ]


def motion_preset(joint: JointInfo) -> MotionPreset:
    """Identify a preset applied by the panel whose limits still match."""
    settings = _settings(joint.motion_settings)
    try:
        preset = MotionPreset(settings.get("preset"))
    except ValueError:
        return MotionPreset.CUSTOM
    if preset is MotionPreset.CUSTOM or not _custom_limits(settings):
        return MotionPreset.CUSTOM
    freedom = joint.freedom
    for angular, lower, upper, axes in (
        (False, joint.linear_min, joint.linear_max, freedom.linear),
        (True, joint.angular_min, joint.angular_max, freedom.angular),
    ):
        if preset.allows_axis(angular=angular):
            if any(axis.kind is RangeKind.FIXED for axis in axes):
                return MotionPreset.CUSTOM
        elif any((*lower, *upper)):
            return MotionPreset.CUSTOM
    return preset


def _edit_preset(
    joint: JointInfo,
    preset: MotionPreset,
    settings: dict,
    vectors: dict[str, list[float]],
) -> None:
    current = motion_preset(joint)
    if current is preset:
        return
    if preset is MotionPreset.CUSTOM:
        bounds = settings.pop("limits")
        settings.pop("preset")
    else:
        if current is MotionPreset.CUSTOM:
            settings["limits"] = _canonical_limits(joint)
        settings["preset"] = preset.value
        bounds = [[value] * 3 for value in _preset_limits(preset)]
    for member, values in zip(_LIMITS, bounds, strict=True):
        vectors[member] = (
            [_radians_to_scene(value, joint.angle_unit) for value in values]
            if member.startswith("angular")
            else values
        )


def _edit_axis(
    joint: JointInfo, edit: AxisEdit, settings: dict, vectors: dict[str, list[float]]
) -> None:
    if edit.axis not in range(3):
        raise ValueError("Invalid joint axis.")
    axis = edit.axis
    group = "angular" if edit.angular else "linear"
    lower = vectors[f"{group}_min"]
    upper = vectors[f"{group}_max"]
    stiffness = vectors[f"{group}_stiffness"]
    summary = getattr(joint.freedom, group)[axis]
    kind = summary.kind
    unit = joint.angle_unit

    if edit.field == "motion":
        if not isinstance(edit.value, AxisMotion):
            raise ValueError("Invalid joint axis motion.")
        motion = edit.value
        if motion.value == (kind, summary.spring):
            return
        if motion.kind is not kind:
            preset = motion_preset(joint)
            if not preset.allows_axis(angular=edit.angular) or (
                preset is not MotionPreset.CUSTOM and motion.kind is RangeKind.FIXED
            ):
                raise ValueError("Switch to Custom to change which axes can move.")
            if motion.kind is RangeKind.FIXED:
                lower[axis] = upper[axis] = 0.0
            elif motion.kind is RangeKind.FREE:
                endpoint = _radians_to_scene(1.0, unit) if edit.angular else 1.0
                lower[axis], upper[axis] = endpoint, -endpoint
            else:
                endpoint = _radians_to_scene(math.pi / 6, unit) if edit.angular else 1.0
                lower[axis], upper[axis] = -endpoint, endpoint

        saved = settings.get("springs")
        if not isinstance(saved, dict):
            saved = {}
        key = group + "XYZ"[axis]
        if motion.spring and stiffness[axis] == 0.0:
            previous = saved.get(key, 1.0)
            stiffness[axis] = (
                previous
                if type(previous) in (float, int)
                and math.isfinite(previous)
                and previous
                else 1.0
            )
        elif not motion.spring and stiffness[axis] != 0.0:
            saved[key] = stiffness[axis]
            settings["springs"] = saved
            stiffness[axis] = 0.0
        return

    if edit.field in ("lower", "upper"):
        if not motion_preset(joint).allows_axis(angular=edit.angular):
            raise ValueError("The selected preset locks this axis.")
        if edit.angular and edit.angle_unit != unit:
            raise ValueError(
                "The scene angle unit changed. Re-enter the angle in the current unit."
            )
        if not isinstance(edit.value, (float, int)):
            raise ValueError("Enter a numeric joint limit.")
        value = float(edit.value)
        solver_value = angle_to_radians(value, unit) if edit.angular else value
        if not abs(solver_value) <= _MAX_BULLET_VALUE:
            raise ValueError("The limit exceeds the solver's numeric range.")
        (lower if edit.field == "lower" else upper)[axis] = value
        low, high = lower[axis], upper[axis]
        if edit.angular:
            low, high = angle_to_radians(low, unit), angle_to_radians(high, unit)
        if (
            kind is not RangeKind.LIMITED
            or describe_axis(low, high, 0.0, edit.angular).kind is not RangeKind.LIMITED
        ):
            raise ValueError(
                "Limited axes need a lower bound below their upper bound after angle wrapping."
            )
        return

    if kind is RangeKind.FIXED:
        raise ValueError("Unlock the axis to edit its spring.")
    if edit.field == "stiffness":
        if not isinstance(edit.value, (float, int)):
            raise ValueError("Enter a numeric spring stiffness.")
        value = float(edit.value)
        if stiffness[axis] == 0.0 or not 0.0 < abs(value) <= _MAX_BULLET_VALUE:
            raise ValueError(
                "An enabled spring needs nonzero stiffness. Select a motion without a spring to turn it off."
            )
        stiffness[axis] = value
    else:
        raise ValueError("Invalid joint axis edit.")


def edit_joint_motion(node: str, edit: MotionPreset | AxisEdit) -> JointInfo:
    """Apply one gesture to the live joint and return its motion values."""
    from maya import cmds

    if not cmds.objExists(node) or cmds.nodeType(node) != TYPE_JOINT:
        raise ValueError("The joint no longer exists.")
    settings_plug = f"{node}.{JOINT_MOTION_SETTINGS}"
    has_settings = cmds.objExists(settings_plug)

    def read() -> JointInfo:
        return JointInfo(
            node=node,
            angle_unit=cmds.currentUnit(query=True, angle=True),
            motion_settings=(cmds.getAttr(settings_plug) or "") if has_settings else "",
            **{
                member: tuple(cmds.getAttr(f"{node}.{attr}")[0])
                for member, attr in MOTION_ATTRIBUTES.items()
            },
        )

    joint = read()
    settings = _settings(joint.motion_settings)
    old_settings = json.dumps(settings)
    vectors = {member: list(getattr(joint, member)) for member in MOTION_ATTRIBUTES}
    if isinstance(edit, MotionPreset):
        _edit_preset(joint, edit, settings, vectors)
    else:
        _edit_axis(joint, edit, settings, vectors)
    new_settings = json.dumps(settings, allow_nan=False)
    write_settings = old_settings != new_settings
    writes = {}
    for member, attr in MOTION_ATTRIBUTES.items():
        old = getattr(joint, member)
        values = vectors[member]
        if tuple(values) == old:
            continue
        children = cmds.attributeQuery(attr, node=node, listChildren=True)
        for child, value, previous in zip(children, values, old, strict=True):
            if value != previous:
                writes[f"{node}.{child}"] = value
    if write_settings and has_settings:
        writable = (*writes, settings_plug)
    else:
        writable = tuple(writes)
    if not writes and not write_settings:
        return joint

    if cmds.lockNode(node, query=True, lock=True)[0]:
        raise RuntimeError(f"Node is locked: {node}")
    for plug in writable:
        if not cmds.getAttr(plug, settable=True):
            raise RuntimeError(f"Attribute is locked or connected: {plug}")
    if not cmds.undoInfo(query=True, state=True):
        raise RuntimeError("Enable Maya undo before editing joint motion.")

    changed = False
    try:
        cmds.undoInfo(openChunk=True, chunkName="Edit joint motion")
        try:
            if write_settings:
                if not has_settings:
                    cmds.addAttr(
                        node,
                        longName=JOINT_MOTION_SETTINGS,
                        dataType="string",
                        hidden=True,
                    )
                    has_settings = changed = True
                cmds.setAttr(settings_plug, new_settings, type="string")
                changed = True
            for plug, value in writes.items():
                cmds.setAttr(plug, value)
                changed = True
        finally:
            cmds.undoInfo(closeChunk=True)
    except RuntimeError:
        if changed:
            cmds.undo()
        raise
    return read()
