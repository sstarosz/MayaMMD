"""The Physics section of the MayaMMD panel: rigid bodies and joints.

A scene-wide list of rigid bodies and joints, grouped by model, next to an attribute
inspector, in the shape Maya's own Shape Editor uses (items on the left,
details on the right).  The panel renders the
:class:`~mmd.maya.model_context.PhysicsInfo` it is handed, reports the row
the user picked, and asks its owner to edit attributes, refresh or delete.
The owner also invokes the joint motion command defined here. The widgets
can render and emit edits offscreen without running Maya commands.

The list can be grouped four ways (:class:`Grouping`): PMX order — the index
MMD users know from PMX Editor — or by collision group, physics mode, or bone,
which answer "what does this group collide with / who drives what" questions
the flat list cannot. Bodies and joints have separate tabs with counts.

The inspector is built like the Attribute Editor: a pinned bold node title,
then collapsible sections of typed attribute controls, labels right-aligned,
values left-aligned in fields. Every section shares one label column width,
and reference rows reserve space beside the field for navigation. Every
row is one entry in a declarative table (``_BODY_SECTIONS`` /
``_JOINT_SECTIONS``); :func:`attribute_control` supplies the shared editors.

``PhysicsPanel`` is embedded by the tool widget through
:class:`~mmd.ui.collapsible_section.CollapsibleSection`; this module owns no
Maya UI.
"""

from __future__ import annotations

import json
import logging
import math
from collections import Counter
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from enum import Enum
from functools import partial
from typing import Any, Literal, cast

from PySide6 import QtCore, QtGui, QtWidgets

from mmd.maya.model_context import (
    BODY_DRAW_MODE_LABELS,
    BULLET_MAX_VALUE,
    COLLISION_GROUP_COUNT,
    CONNECTED,
    FAILED,
    JOINT_DRAW_MODE_LABELS,
    JOINT_MOTION_SETTINGS,
    LOCKED,
    MISSING,
    REFERENCED,
    TARGET_BODIES,
    TARGET_JOINTS,
    TYPE_JOINT,
    UNREADABLE,
    AxisRange,
    DrawModeResult,
    JointInfo,
    JointStatus,
    PhysicsInfo,
    RangeKind,
    RigidBodyInfo,
    angle_to_radians,
    describe_axis,
    has_effective_stiffness,
    refresh_joint_bodies,
)
from mmd.ui.collapsible_section import SectionHeader
from mmd.ui.maya_styles import MAYA_TAB_STYLE

log = logging.getLogger(__name__)

MAYA_SELECTION_BLUE = "#5285A6"  # Maya's selection colour (viewport, outliner)
PANEL_BACKGROUND = "#444444"
FIELD_BACKGROUND = "#292929"
LABEL_COLOR = "#C9C9C9"
VALUE_COLOR = "#D8D8D8"
HEADER_COLOR = "#DDDDDD"
WARNING_COLOR = "#D9A441"
SEPARATOR_COLOR = "#454545"

COLUMNS = ("#", "Name", "Detail")
INDEX_COLUMN = 0
"""The ``#`` column: PMX index, width fixed to the widest index."""
NAME_COLUMN = 1
DEFAULT_INDEX_WIDTH = 48
DEFAULT_NAME_WIDTH = 170
DEFAULT_DETAIL_WIDTH = 150
MIN_SECTION_PIXELS = 28
CELL_PADDING = 6
"""Horizontal space a cell adds around its text (item + header padding)."""
INITIAL_SPLIT_SIZES = (300, 250)
MIN_TREE_HEIGHT = 140

_NodeRole = int(QtCore.Qt.ItemDataRole.UserRole)
_GuideRole = _NodeRole + 1
_LocalNameRole = _GuideRole + 1
_RootRole = _LocalNameRole + 1
"""A model heading carries its root's full DAG path under this role."""

_STYLESHEET = f"""
    QTreeWidget {{
        background-color: #363636;
        border: none;
        outline: none;
        show-decoration-selected: 1;
    }}
    QTreeWidget::item {{
        padding: 4px 4px;
        border: none;
    }}
    QTreeWidget::item:hover {{
        background-color: #404040;
    }}
    QTreeWidget::item:selected {{
        background-color: {MAYA_SELECTION_BLUE};
    }}
    QTreeWidget::branch {{
        background: transparent;
        border: none;
    }}
"""


# ── Grouping ───────────────────────────────────────────────────────────────


# ── Attribute controls ─────────────────────────────────────────────────────

# Keep in sync with kGroupColors in rigid_body_shape_geometry_override.cpp.
GROUP_COLORS = (
    (1.00, 0.25, 0.25),
    (1.00, 0.55, 0.15),
    (1.00, 0.85, 0.15),
    (0.45, 1.00, 0.25),
    (0.70, 0.25, 0.70),
    (0.20, 0.90, 1.00),
    (0.30, 0.45, 1.00),
    (0.65, 0.30, 1.00),
    (1.00, 0.30, 0.85),
    (0.90, 0.20, 0.50),
    (0.60, 0.40, 0.25),
    (0.55, 0.55, 0.55),
    (0.30, 0.70, 0.50),
    (0.90, 0.75, 0.40),
    (0.40, 0.60, 0.80),
    (0.80, 0.50, 0.60),
)

# Enum labels, kept in the order the Maya nodes declare them.  Kept here (and
# not read from the scene) so the panel's render path needs no ``cmds``.
GROUP_LABELS = {group: f"Group {group}" for group in range(16)}
COLLIDER_LABELS = {1: "Box", 2: "Sphere", 3: "Capsule"}
PHYSICS_MODE_LABELS = {0: "FollowBone", 1: "Physics", 2: "PhysicsBone"}

BODY_SCALARS = {
    "Mass": ("mass", "bodyMass", 10.0),
    "Move Attenuation": ("linear_damping", "bodyLinearDamping", 1.0),
    "Rotation Damping": ("angular_damping", "bodyAngularDamping", 1.0),
    "Repulsion": ("restitution", "bodyRestitution", 1.0),
    "Friction": ("friction", "bodyFriction", 1.0),
}
BODY_VECTORS = {
    "Shape Size": ("shape_size", "bodyShapeSize"),
    "Rest Translate": ("rest_translate", "bodyRestTranslate"),
    "Rest Rotate": ("rest_rotate", "bodyRestRotate"),
}


def group_color(group: int, body: RigidBodyInfo | None = None) -> QtGui.QColor:
    """Viewport base colour, including disabled/kinematic adjustments."""
    rgb = GROUP_COLORS[group if 0 <= group < 16 else 0]
    if body is not None:
        if not body.enabled:
            rgb = (0.45, 0.45, 0.45)
        elif body.is_kinematic:
            rgb = (rgb[0] * 0.6, rgb[1] * 0.6, rgb[2] * 0.6)
    return QtGui.QColor.fromRgbF(*rgb)


def _group_icon(group: int, body: RigidBodyInfo | None = None) -> QtGui.QIcon:
    pixmap = QtGui.QPixmap(14, 14)
    pixmap.fill(group_color(group, body))
    return QtGui.QIcon(pixmap)


class _ScrollThroughComboBox(QtWidgets.QComboBox):
    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        # Qt's default also focuses the field on wheel, even when it is ignored.
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event: QtGui.QWheelEvent) -> None:
        event.ignore()


class _ScrollThroughSlider(QtWidgets.QSlider):
    def wheelEvent(self, event: QtGui.QWheelEvent) -> None:
        event.ignore()


class PrecisionSpinBox(QtWidgets.QDoubleSpinBox):
    """Three display decimals, with round-trip precision while editing."""

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        # Qt's default also focuses the field on wheel, even when it is ignored.
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event: QtGui.QWheelEvent) -> None:
        event.ignore()

    def textFromValue(self, value: float) -> str:
        if self.hasFocus():
            # repr is the shortest decimal that round-trips to this double.
            return repr(value).replace(".", self.locale().decimalPoint())
        return self._number_locale().toString(
            0.0 if abs(value) < 0.0005 else value, "f", 3
        )

    def valueFromText(self, text: str) -> float:
        # Qt may interpret the rounded display when focus/steps change. That
        # display must never replace the underlying, higher-precision value.
        if text == self.textFromValue(self.value()):
            return self.value()
        locale = self._number_locale()
        value, ok = cast(
            "tuple[float, bool]", locale.toDouble(self._decimal_text(text, locale))
        )
        return value if ok else self.value()

    def validate(
        self, text: str, position: int
    ) -> tuple[QtGui.QValidator.State, str, int]:
        locale = self._number_locale()
        validator = QtGui.QDoubleValidator(self.minimum(), self.maximum(), 323)
        validator.setLocale(locale)
        validator.setNotation(QtGui.QDoubleValidator.Notation.ScientificNotation)
        state, _, _ = validator.validate(self._decimal_text(text, locale), position)
        return state, text, position

    def _number_locale(self) -> QtCore.QLocale:
        # A single comma or dot is always a decimal separator in these fields.
        locale = self.locale()
        locale.setNumberOptions(
            locale.numberOptions()
            | QtCore.QLocale.NumberOption.OmitGroupSeparator
            | QtCore.QLocale.NumberOption.RejectGroupSeparator
        )
        return locale

    @staticmethod
    def _decimal_text(text: str, locale: QtCore.QLocale) -> str:
        decimal = locale.decimalPoint()
        return text.replace(".", decimal).replace(",", decimal)

    def focusInEvent(self, event: QtGui.QFocusEvent) -> None:
        self.lineEdit().setText(
            repr(self.value()).replace(".", self.locale().decimalPoint())
        )
        super().focusInEvent(event)

    def focusOutEvent(self, event: QtGui.QFocusEvent) -> None:
        # Interpret edited text before replacing it with the rounded display.
        super().focusOutEvent(event)
        self.lineEdit().setText(self.textFromValue(self.value()))


def _numeric_field(
    value: float, parent: QtWidgets.QWidget, *, compact: bool = False
) -> QtWidgets.QDoubleSpinBox:
    field = PrecisionSpinBox(parent)
    field.setRange(-1e100, 1e100)
    # Keep the full double range, including tiny values. Display precision is
    # independent: reducing setDecimals would round the stored value itself.
    field.setDecimals(323)
    field.setSingleStep(0.01)
    field.setButtonSymbols(QtWidgets.QAbstractSpinBox.ButtonSymbols.NoButtons)
    field.setKeyboardTracking(False)
    field.setAlignment(QtCore.Qt.AlignmentFlag.AlignLeft)
    field.setValue(value)
    field.setMinimumWidth(0)
    if compact:
        field.setMaximumWidth(field.fontMetrics().horizontalAdvance("-1234.000") + 16)
    field.setSizePolicy(
        QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Fixed
    )
    return field


class ScalarControl(QtWidgets.QWidget):
    """Numeric entry and slider; a drag commits once, on release."""

    def __init__(
        self,
        value: float,
        maximum: float,
        commit: Callable,
        parent: QtWidgets.QWidget,
        *,
        minimum: float | None = None,
    ) -> None:
        super().__init__(parent)
        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        self.field = _numeric_field(value, self)
        if minimum is not None:
            # Keep legacy values visible without changing the scene on display.
            self.field.setMinimum(min(minimum, value))
        self.slider = _ScrollThroughSlider(QtCore.Qt.Orientation.Horizontal, self)
        self.slider.setRange(0, 1000)
        self._low = min(0.0, value) if minimum is None else minimum
        self._high = max(maximum, value) if minimum is None else maximum
        self._sync_slider()
        layout.addWidget(self.field, 1)
        layout.addWidget(self.slider, 2)
        last_committed = self.field.value()

        def changed(value: float) -> None:
            nonlocal last_committed
            if minimum is not None and value < minimum:
                self.field.setValue(last_committed)
                self._sync_slider()
                return
            if value != last_committed:
                last_committed = value
                if minimum is not None:
                    self.field.setMinimum(minimum)
                commit(value)

        def entered() -> None:
            if minimum is None:
                self._low = min(self._low, self.field.value())
                self._high = max(self._high, self.field.value())
            self._sync_slider()
            changed(self.field.value())

        def slid(position: int) -> None:
            self.field.setValue(self._low + position / 1000 * (self._high - self._low))
            if not self.slider.isSliderDown():
                changed(self.field.value())

        self.field.editingFinished.connect(entered)
        self.slider.valueChanged.connect(slid)
        self.slider.sliderReleased.connect(lambda: changed(self.field.value()))

    def _sync_slider(self) -> None:
        with QtCore.QSignalBlocker(self.slider):
            self.slider.setValue(
                round(
                    (self.field.value() - self._low) / (self._high - self._low) * 1000
                )
            )


class CollisionMaskControl(QtWidgets.QWidget):
    """Checked means this body collides with the numbered group."""

    def __init__(
        self, body: RigidBodyInfo, commit: Callable, parent: QtWidgets.QWidget
    ) -> None:
        super().__init__(parent)
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        self.checkboxes = []
        for group in range(16):
            check = QtWidgets.QCheckBox(str(group), self)
            check.setIcon(_group_icon(group))
            check.setChecked(
                group < len(body.collision_mask) and body.collision_mask[group]
            )
            check.setToolTip(f"Collide with group {group} when checked")
            check.toggled.connect(
                lambda checked, group=group: commit(f"bodyMaskGroup{group}", checked)
            )
            layout.addWidget(check, group // 4, group % 4)
            self.checkboxes.append(check)


def attribute_control(
    source: RigidBodyInfo | JointInfo,
    section: str,
    name: str,
    parent: QtWidgets.QWidget,
    commit: Callable,
) -> QtWidgets.QWidget | None:
    """Build an editor for stored attributes; derived information has no editor."""
    if name in ("Local Name", "Universal Name"):
        return _name_control(source, name, parent, commit)
    if isinstance(source, RigidBodyInfo):
        return _body_control(source, section, name, parent, commit)
    return _joint_control(source, name, parent, commit)


def _name_control(
    source: RigidBodyInfo | JointInfo,
    name: str,
    parent: QtWidgets.QWidget,
    commit: Callable,
) -> QtWidgets.QWidget:
    """An editable name field; the plug name depends on the node kind."""
    prefix = "body" if isinstance(source, RigidBodyInfo) else "joint"
    attr = prefix + ("NameLocal" if name == "Local Name" else "NameUniversal")
    text = source.name_local if name == "Local Name" else source.name_universal
    field = QtWidgets.QLineEdit(text, parent)
    field.setAlignment(QtCore.Qt.AlignmentFlag.AlignLeft)
    field.editingFinished.connect(lambda: commit(attr, field.text()))
    return field


def _body_control(
    body: RigidBodyInfo,
    section: str,
    name: str,
    parent: QtWidgets.QWidget,
    commit: Callable,
) -> QtWidgets.QWidget | None:
    if name == "Mode":
        return _readonly_enum(
            body.physics_mode,
            PHYSICS_MODE_LABELS,
            parent,
            "Physics mode determines bone and solver connections at import. "
            "Read-only: change the mode in the PMX file and re-import the model.",
        )
    if name == "Enabled":
        check = QtWidgets.QCheckBox(parent)
        check.setChecked(body.enabled)
        check.toggled.connect(lambda checked: commit("bodyEnabled", checked))
        return check
    if section == "Collision Mask":
        return CollisionMaskControl(body, commit, parent)
    if name in BODY_SCALARS:
        member, attr, maximum = BODY_SCALARS[name]
        control = ScalarControl(
            getattr(body, member),
            maximum,
            lambda value: commit(attr, value),
            parent,
            minimum=0.0 if attr == "bodyRestitution" else None,
        )
        if attr == "bodyRestitution":
            control.setToolTip(
                "Bounciness: 0 means no bounce; 1 means full restitution. "
                "The slider covers 0–1; higher values can be entered numerically. "
                "Negative edits are not allowed; existing values are shown unchanged."
            )
        return control
    if name in BODY_VECTORS:
        return _vector_control(body, BODY_VECTORS[name], name, parent, commit)
    enums = {
        "Collision Group": ("bodyGroupId", body.group, GROUP_LABELS),
        "Collider": ("bodyColliderType", body.collider_type, COLLIDER_LABELS),
        "Draw Mode": ("drawMode", body.draw_mode, BODY_DRAW_MODE_LABELS),
    }
    if name in enums:
        attr, value, choices = enums[name]
        return _enum_control(value, attr, choices, parent, commit, body)
    return None


def _joint_control(
    joint: JointInfo,
    name: str,
    parent: QtWidgets.QWidget,
    commit: Callable,
) -> QtWidgets.QWidget | None:
    if name == "Status":
        return _readonly_enum(
            joint.status.value,
            {status.value: status.value for status in JointStatus},
            parent,
            "Read-only: status is derived from the connected bodies, "
            "their enabled states, and their physics modes.",
        )
    if name == "Draw Mode":
        return _enum_control(
            joint.draw_mode, "drawMode", JOINT_DRAW_MODE_LABELS, parent, commit
        )
    return None


def _vector_control(
    source: RigidBodyInfo,
    mapping: tuple[str, str],
    name: str,
    parent: QtWidgets.QWidget,
    commit: Callable,
) -> QtWidgets.QWidget:
    """Three numeric fields that commit together when editing finishes."""
    member, attr = mapping
    widget = QtWidgets.QWidget(parent)
    layout = QtWidgets.QHBoxLayout(widget)
    layout.setContentsMargins(0, 0, 0, 0)
    layout.setSpacing(4)
    fields = [_numeric_field(value, widget) for value in getattr(source, member)]
    last_committed = tuple(field.value() for field in fields)

    def entered() -> None:
        nonlocal last_committed
        values = tuple(field.value() for field in fields)
        if values != last_committed:
            last_committed = values
            commit(attr, values)

    for axis, field in zip("XYZ", fields, strict=True):
        field.setToolTip(f"{name} {axis}")
        layout.addWidget(field)
        field.editingFinished.connect(entered)
    return widget


def _readonly_enum(
    value: int | str,
    choices: dict,
    parent: QtWidgets.QWidget,
    explanation: str,
) -> QtWidgets.QComboBox:
    combo = _ScrollThroughComboBox(parent)
    for key, label in choices.items():
        combo.addItem(label, key)
    if value not in choices:
        combo.addItem(f"Unknown ({value})", value)
    combo.setCurrentIndex(combo.findData(value))
    combo.setEnabled(False)
    combo.setProperty("readOnlyEnum", True)
    combo.setMinimumWidth(0)
    combo.setSizePolicy(
        QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Fixed
    )
    combo.setToolTip(explanation + "\nStates: " + ", ".join(choices.values()))
    return combo


def _enum_control(
    value: int,
    attr: str,
    choices: dict[int, str],
    parent: QtWidgets.QWidget,
    commit: Callable,
    body: RigidBodyInfo | None = None,
) -> QtWidgets.QWidget:
    combo = _ScrollThroughComboBox(parent)
    combo.setMinimumWidth(0)
    combo.setSizePolicy(
        QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Fixed
    )
    for index, label in choices.items():
        if body is not None and attr == "bodyGroupId":
            combo.addItem(_group_icon(index, body), label, index)
        else:
            combo.addItem(label, index)
    if value not in choices:
        combo.addItem(f"Unknown ({value})", value)
    combo.setCurrentIndex(combo.findData(value))
    combo.activated.connect(lambda _index: commit(attr, combo.currentData()))
    return combo


def draw_mode_summary(
    values: Sequence[int], labels: Mapping[int, str], *, empty: str
) -> str:
    """One caption for a model-wide draw-mode value set.

    A uniform value is shown as its label, differing values as
    ``Mixed — Off 1 · Wire 2`` with the per-mode counts, and an empty set as
    ``empty`` — the panel never claims one mode the model does not have.
    """
    if not values:
        return empty
    counts = Counter(values)
    if len(counts) == 1:
        value = values[0]
        return labels.get(value, f"Unknown ({value})")
    return "Mixed — " + " · ".join(
        f"{labels.get(value, f'Unknown ({value})')} {count}"
        for value, count in sorted(counts.items())
    )


def model_draw_mode_control(
    parent: QtWidgets.QWidget,
    *,
    summary: str,
    labels: Mapping[int, str],
    enabled: bool,
    commit: Callable[[int], None],
) -> QtWidgets.QComboBox:
    """Display the aggregate value and offer only valid modes for this node type."""
    combo = _ScrollThroughComboBox(parent)
    combo.setMinimumWidth(0)
    combo.setSizePolicy(
        QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Fixed
    )
    if not enabled:
        combo.addItem(summary)
        combo.setEnabled(False)
        return combo

    if summary not in labels.values():
        combo.addItem(summary)
        model = cast(QtGui.QStandardItemModel, combo.model())
        caption = model.item(0)
        if caption is not None:
            caption.setEnabled(False)

    for value, label in labels.items():
        combo.addItem(label, value)
    combo.setCurrentIndex(combo.findText(summary))
    combo.setToolTip(
        f"{summary}\nApplies to every row of this type in the model, including filtered rows. "
        "Skips referenced nodes, locked nodes and locked or connected attributes."
    )

    def activated(index: int) -> None:
        data = combo.itemData(index)
        if isinstance(data, int):
            commit(data)

    combo.activated.connect(activated)
    return combo


# ── Panel ──────────────────────────────────────────────────────────────────


class Grouping(Enum):
    """How the list orders and groups its rows."""

    PMX_ORDER = "PMX order"
    """PMX index order — the numbering PMX Editor shows."""

    COLLISION_GROUP = "Collision group"
    """By PMX collision group; a joint follows the group of its body A."""

    PHYSICS_MODE = "Physics mode"
    """Follow bone / physics / physics + bone; a joint follows its body A."""

    BONE = "Bone"
    """By the bone that drives the body; a joint follows its body A."""


_NO_BONE = "(no bone)"  # untranslated, like the inspector's em dash
_NO_BODY = "(no body)"

_GroupRow = tuple[int, str, str, str, str]
"""``(index, name, detail, node, guide)`` for one list row."""
_Group = tuple[str, list[_GroupRow]]
_Section = tuple[str, list[_Group]]
"""``(title, [(bucket title, rows)])`` — an empty bucket title means "flat"."""


def grouped_rows(info: PhysicsInfo, grouping: Grouping) -> list[_Section]:
    """The panel's sections/buckets/rows for ``grouping``.

    Pure: no Qt, no scene, so the layout rules are directly testable.
    """
    bodies = [_body_row(body) for body in info.bodies]
    joints = [_joint_row(joint) for joint in info.joints]
    return [
        (
            f"Rigid Bodies ({len(bodies)})",
            _buckets(info, grouping, info.bodies, bodies),
        ),
        (f"Joints ({len(joints)})", _buckets(info, grouping, info.joints, joints)),
    ]


def _buckets(
    info: PhysicsInfo,
    grouping: Grouping,
    rows: Sequence[RigidBodyInfo | JointInfo],
    rendered: Sequence[_GroupRow],
) -> list[_Group]:
    """Group ``rendered`` rows by ``grouping``'s key, in a stable order."""
    if grouping is Grouping.PMX_ORDER:
        return [("", list(rendered))]
    buckets: dict[tuple[object, ...], tuple[str, list[_GroupRow]]] = {}
    for row, rendered_row in zip(rows, rendered, strict=False):
        key, label = _bucket(info, grouping, row)
        buckets.setdefault(key, (label, []))[1].append(rendered_row)
    return [
        (f"{buckets[key][0]} ({len(buckets[key][1])})", buckets[key][1])
        for key in sorted(buckets)
    ]


def _bucket(
    info: PhysicsInfo, grouping: Grouping, row: RigidBodyInfo | JointInfo
) -> tuple[tuple[object, ...], str]:
    """``((sort key), bucket title)`` for one row."""
    if isinstance(row, JointInfo):
        # A joint has no group / mode / bone of its own: it belongs where its
        # body A belongs, which is the end MMD treats as the anchor.
        body = info.body(row.body_a_index)
        if body is None:
            return ((-1,), _NO_BODY)
        return _bucket(info, grouping, body)
    if grouping is Grouping.COLLISION_GROUP:
        return ((row.group,), f"Group {row.group}")
    if grouping is Grouping.PHYSICS_MODE:
        return ((row.physics_mode,), row.physics_mode_label or str(row.physics_mode))
    if grouping is Grouping.BONE:
        name = row.bone or _NO_BONE
        return ((name.lower(),), name)
    return ((), "")


def _body_row(body: RigidBodyInfo) -> _GroupRow:
    detail = f"{body.collider_label} · G{body.group} · {body.physics_mode_label}"
    return (body.index, body.name, detail, body.node, body.guide)


def _joint_row(joint: JointInfo) -> _GroupRow:
    bodies = f"{joint.body_a or '(missing body)'} → {joint.body_b or '(missing body)'}"
    detail = bodies if joint.status.is_active else f"{bodies} · {joint.status.value}"
    return (joint.index, joint.name, detail, joint.node, joint.guide)


def _joint_tooltip(joint: JointInfo) -> str:
    return (
        f"Body A: {joint.body_a_index}: {joint.body_a or '(missing body)'}\n"
        f"Body B: {joint.body_b_index}: {joint.body_b or '(missing body)'}\n"
        f"Status: {joint.status.value}"
    )


# ── Value formatting ───────────────────────────────────────────────────────


def _number(value: float) -> str:
    """A float the way Maya's Channel Box shows it: short, and never ``-0``."""
    # PMX stores float32 values, so raw printing gives noise like 0.0881798.
    text = f"{0.0 if value == 0 else value:.5g}"
    return "0" if text == "-0" else text


def _vector(values: Sequence[float]) -> str:
    """``x, y, z``."""
    return ", ".join(_number(value) for value in values)


def _node_label(path: str) -> str:
    """The last DAG path component — what the Outliner calls the node."""
    return path.rsplit("|", 1)[-1] if path else ""


def _axis(axis: AxisRange) -> str:
    """How Bullet reads one limit axis, with its spring."""
    text = {
        RangeKind.FIXED: "locked",
        RangeKind.LIMITED: "limited",
        RangeKind.FREE: "free",
    }[axis.kind]
    return f"{text} · spring" if axis.spring else text


def _axes(ranges: Sequence[AxisRange]) -> str:
    """``X limited · Y locked · Z free``."""
    return " · ".join(
        f"{name} {_axis(axis)}" for name, axis in zip("XYZ", ranges, strict=False)
    )


def _groups(values: Sequence[int]) -> str:
    return ", ".join(str(value) for value in values) or "none"


def _plural(count: int, singular: str, plural: str) -> str:
    """``1 joint`` / ``2 joints``."""
    return f"{count} {singular if count == 1 else plural}"


_SKIP_REASON_TEXT = {
    MISSING: "no longer in the scene",
    REFERENCED: "in a referenced file (left untouched)",
    LOCKED: "locked",
    CONNECTED: "driven by a connection",
    UNREADABLE: "cannot be read",
    FAILED: "Maya rejected the write",
}


def draw_mode_result_text(result: DrawModeResult) -> tuple[str, str]:
    """``(status line, tooltip)`` reporting one finished draw-mode batch.

    The status line stays short (counts and the first skipped names); the
    tooltip repeats every skip with its full DAG path and reason, and is also
    what the log receives.
    """
    if result.target == TARGET_BODIES:
        singular, plural = "rigid body", "rigid bodies"
        labels = BODY_DRAW_MODE_LABELS
    else:
        singular, plural = "joint", "joints"
        labels = JOINT_DRAW_MODE_LABELS
    mode = labels.get(result.mode, str(result.mode))
    parts: list[str] = []
    if result.applied_count:
        parts.append(
            f"Applied {mode} to {_plural(result.applied_count, singular, plural)}"
        )
    if result.unchanged_count:
        parts.append(
            f"{_plural(result.unchanged_count, singular, plural)} already {mode}"
        )
    if result.skipped_count:
        names = ", ".join(f"{row.label} ({row.reason})" for row in result.skipped[:3])
        if result.skipped_count > 3:
            names += ", …"
        parts.append(f"skipped {result.skipped_count}: {names}")
    if not parts:
        return (f"No {plural} in this model.", "")
    tooltip = "\n".join(
        f"{row.label} — {_SKIP_REASON_TEXT.get(row.reason, row.reason)}: {row.node}"
        for row in result.skipped
    )
    return (" · ".join(parts) + ".", tooltip)


# ── Inspector field tables ─────────────────────────────────────────────────

_BodyRow = tuple[str, Callable[[RigidBodyInfo], str]]
_JointRow = tuple[str, Callable[[JointInfo], str]]
_BodySection = tuple[str, tuple[_BodyRow, ...]]
_JointSection = tuple[str, tuple[_JointRow, ...]]

_BODY_SECTIONS: tuple[_BodySection, ...] = (
    (
        "Body",
        (
            ("Local Name", lambda body: body.name_local or "—"),
            ("Universal Name", lambda body: body.name_universal),
            ("Collision Group", lambda body: str(body.group)),
            ("Collider", lambda body: body.collider_label),
            ("Shape Size", lambda body: _vector(body.shape_size)),
            ("Enabled", lambda body: "yes" if body.enabled else "no"),
        ),
    ),
    (
        "Follows",
        (("Bone", lambda body: body.bone or "(no bone)"),),
    ),
    (
        "Rest Pose",
        (
            ("Rest Translate", lambda body: _vector(body.rest_translate)),
            ("Rest Rotate", lambda body: _vector(body.rest_rotate)),
        ),
    ),
    (
        "Physics",
        (
            ("Mode", lambda body: body.physics_mode_label),
            ("Mass", lambda body: _number(body.mass)),
            ("Move Attenuation", lambda body: _number(body.linear_damping)),
            ("Rotation Damping", lambda body: _number(body.angular_damping)),
            ("Repulsion", lambda body: _number(body.restitution)),
            ("Friction", lambda body: _number(body.friction)),
        ),
    ),
    (
        "Collision Mask",
        (("Collides With", lambda body: _groups(body.collides_with)),),
    ),
    (
        "Display",
        (
            ("Draw Mode", lambda body: body.draw_mode_label),
            ("Guide", lambda body: _node_label(body.guide) or "—"),
        ),
    ),
)

_JOINT_SECTIONS: tuple[_JointSection, ...] = (
    (
        "Joint",
        (
            ("Local Name", lambda joint: joint.name_local or "—"),
            ("Universal Name", lambda joint: joint.name_universal),
            ("Status", lambda joint: joint.status.value),
        ),
    ),
    (
        "Bodies",
        (
            (
                "Body A",
                lambda joint: (
                    f"{joint.body_a_index}: {joint.body_a}"
                    if joint.body_a
                    else "(missing body)"
                ),
            ),
            (
                "Body B",
                lambda joint: (
                    f"{joint.body_b_index}: {joint.body_b}"
                    if joint.body_b
                    else "(missing body)"
                ),
            ),
        ),
    ),
    (
        "Freedom",
        (
            ("Motion", lambda joint: joint.freedom.summary),
            ("Linear", lambda joint: _axes(joint.freedom.linear)),
            ("Angular", lambda joint: _axes(joint.freedom.angular)),
        ),
    ),
    (
        "Limits",
        (
            ("Linear Min", lambda joint: _vector(joint.linear_min)),
            ("Linear Max", lambda joint: _vector(joint.linear_max)),
            ("Angular Min", lambda joint: _vector(joint.angular_min)),
            ("Angular Max", lambda joint: _vector(joint.angular_max)),
        ),
    ),
    (
        "Stiffness",
        (
            ("Linear", lambda joint: _vector(joint.linear_stiffness)),
            ("Angular", lambda joint: _vector(joint.angular_stiffness)),
        ),
    ),
    (
        "Display",
        (
            ("Draw Mode", lambda joint: joint.draw_mode_label),
            ("Frame", lambda joint: _node_label(joint.guide) or "—"),
        ),
    ),
)


# ── Applying an editor's write ─────────────────────────────────────────────

_BODY_MEMBERS: dict[str, str] = {
    "bodyNameLocal": "name_local",
    "bodyNameUniversal": "name_universal",
    "drawMode": "draw_mode",
    "bodyEnabled": "enabled",
    "bodyGroupId": "group",
    "bodyColliderType": "collider_type",
    "bodyPhysicsMode": "physics_mode",
    **{attr: member for member, attr in BODY_VECTORS.values()},
    **{attr: member for member, attr, _ in BODY_SCALARS.values()},
}

_MOTION_ATTRIBUTES = {
    "linear_min": "jointLinearMin",
    "linear_max": "jointLinearMax",
    "angular_min": "jointAngularMin",
    "angular_max": "jointAngularMax",
    "linear_stiffness": "jointLinearStiffness",
    "angular_stiffness": "jointAngularStiffness",
}

_JOINT_MEMBERS: dict[str, str] = {
    "jointNameLocal": "name_local",
    "jointNameUniversal": "name_universal",
    "drawMode": "draw_mode",
    **{attr: member for member, attr in _MOTION_ATTRIBUTES.items()},
}

_BODY_ENUM_LABELS: dict[str, tuple[str, dict[int, str]]] = {
    "bodyColliderType": ("collider_label", COLLIDER_LABELS),
    "bodyPhysicsMode": ("physics_mode_label", PHYSICS_MODE_LABELS),
    "drawMode": ("draw_mode_label", BODY_DRAW_MODE_LABELS),
}

_JOINT_ENUM_LABELS: dict[str, tuple[str, dict[int, str]]] = {
    "drawMode": ("draw_mode_label", JOINT_DRAW_MODE_LABELS),
}


def _with_enum_label(
    changes: dict[str, Any],
    attribute: str,
    value: object,
    table: dict[str, tuple[str, dict[int, str]]],
) -> None:
    """Keep the cached label of an enum field in step with its new value."""
    entry = table.get(attribute)
    if entry is None:
        return
    member, labels = entry
    changes[member] = (
        labels.get(value, str(value)) if isinstance(value, int) else str(value)
    )


def _edited_body(
    body: RigidBodyInfo, attribute: str, value: object
) -> RigidBodyInfo | None:
    """``body`` with one written attribute applied, or ``None`` if unknown."""
    changes: dict[str, Any] = {}
    if attribute.startswith("bodyMaskGroup"):
        mask = list(body.collision_mask)
        mask.extend([True] * (COLLISION_GROUP_COUNT - len(mask)))
        mask[int(attribute.removeprefix("bodyMaskGroup"))] = bool(value)
        changes["collision_mask"] = tuple(mask)
    elif attribute in _BODY_MEMBERS:
        changes[_BODY_MEMBERS[attribute]] = value
    else:
        return None
    _with_enum_label(changes, attribute, value, _BODY_ENUM_LABELS)
    return replace(body, **changes)


def _edited_joint(joint: JointInfo, attribute: str, value: object) -> JointInfo | None:
    """``joint`` with one written attribute applied, or ``None`` if unknown."""
    member = _JOINT_MEMBERS.get(attribute)
    if member is None:
        return None
    changes: dict[str, Any] = {member: value}
    _with_enum_label(changes, attribute, value, _JOINT_ENUM_LABELS)
    return replace(joint, **changes)


# ── Inspector ──────────────────────────────────────────────────────────────

LABEL_COLUMN_PADDING = 4
"""Room after the widest label before the value field starts."""

_MODEL_LABELS = ("Body Draw Mode", "Joint Draw Mode")
"""The model-wide Display rows; their labels join the shared label column."""


def _label_column_width(font: QtGui.QFont) -> int:
    """The label column width every section shares.

    Widest label of *all* tables, so switching from a body to a joint (or to a
    model's Display controls) never shifts the value fields' left edge.
    """
    metrics = QtGui.QFontMetrics(font)
    labels = [
        name
        for sections in (_BODY_SECTIONS, _JOINT_SECTIONS)
        for _, rows in sections
        for name, _ in rows
    ]
    labels.extend(_MODEL_LABELS)
    return (
        max(metrics.horizontalAdvance(name) for name in labels) + LABEL_COLUMN_PADDING
    )


def _reference_icon() -> QtGui.QIcon:
    """Draw an arrow entering a frame for the reference buttons."""
    pixmap = QtGui.QPixmap(36, 36)
    pixmap.setDevicePixelRatio(2)
    pixmap.fill(QtCore.Qt.GlobalColor.transparent)
    outline = QtGui.QPainterPath()
    outline.moveTo(6, 6)
    outline.lineTo(6, 3.5)
    outline.lineTo(15, 3.5)
    outline.lineTo(15, 14.5)
    outline.lineTo(6, 14.5)
    outline.lineTo(6, 12)
    outline.moveTo(2, 9)
    outline.lineTo(10, 9)
    outline.moveTo(7.5, 6.5)
    outline.lineTo(10, 9)
    outline.lineTo(7.5, 11.5)
    with QtGui.QPainter(pixmap) as painter:
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        painter.setPen(QtGui.QPen(QtGui.QColor(VALUE_COLOR), 1.4))
        painter.drawPath(outline)
    return QtGui.QIcon(pixmap)


# Joint motion presets and editors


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


_LIMITS = ("linear_min", "linear_max", "angular_min", "angular_max")


def _settings(text: str) -> dict:
    try:
        settings = json.loads(text)
    except ValueError:
        return {}
    return settings if isinstance(settings, dict) else {}


def _preset_history(settings: dict) -> dict:
    limits = settings.get("limits")
    if isinstance(limits, dict):
        return limits
    # Earlier versions saved only the Custom limits.
    return {MotionPreset.CUSTOM.value: limits} if isinstance(limits, list) else {}


def _saved_limits(history: dict, preset: MotionPreset) -> list[list[float]]:
    limits = history.get(preset.value)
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
    if preset is MotionPreset.CUSTOM or not _saved_limits(
        _preset_history(settings), MotionPreset.CUSTOM
    ):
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
    history = _preset_history(settings)
    history[current.value] = _canonical_limits(joint)
    settings["limits"] = history
    settings["preset"] = preset.value
    bounds = _saved_limits(history, preset) or [
        [value] * 3 for value in _preset_limits(preset)
    ]
    for member, values in zip(_LIMITS, bounds, strict=True):
        vectors[member] = (
            [_radians_to_scene(value, joint.angle_unit) for value in values]
            if member.startswith("angular")
            else values
        )


def _switch_range(
    settings: dict,
    key: str,
    bounds: tuple[float, float],
    kinds: tuple[RangeKind, RangeKind],
    *,
    angular: bool,
) -> tuple[float, float]:
    """Save an axis's bounds under its old mode and return those of its new mode.

    Angular bounds are in radians. The default applies when the axis has no
    usable saved bounds for the new mode.
    """
    old, new = kinds
    ranges = settings.get("ranges")
    if not isinstance(ranges, dict):
        ranges = {}
    if all(math.isfinite(value) for value in bounds):
        ranges[f"{key} {old.value}"] = list(bounds)
        settings["ranges"] = ranges

    saved = ranges.get(f"{key} {new.value}")
    if (
        isinstance(saved, list)
        and len(saved) == 2
        and all(type(value) in (float, int) for value in saved)
        and all(abs(value) <= BULLET_MAX_VALUE for value in saved)
        and describe_axis(saved[0], saved[1], 0.0, angular).kind is new
    ):
        return saved[0], saved[1]
    if new is RangeKind.FIXED:
        return 0.0, 0.0
    if new is RangeKind.FREE:
        return 1.0, -1.0
    endpoint = math.pi / 6 if angular else 1.0
    return -endpoint, endpoint


def _move_limit(
    lower: float, upper: float, value: float, *, edits_lower: bool
) -> tuple[float, float]:
    """Set one limit. If it reaches the other, move both and keep the width."""
    if edits_lower:
        return value, upper + (value - lower) if value >= upper else upper
    return lower + (value - upper) if value <= lower else lower, value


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
        key = group + "XYZ"[axis]
        if motion.value == (kind, summary.spring):
            return
        if motion.kind is not kind:
            preset = motion_preset(joint)
            if not preset.allows_axis(angular=edit.angular) or (
                preset is not MotionPreset.CUSTOM and motion.kind is RangeKind.FIXED
            ):
                raise ValueError("Switch to Custom to change which axes can move.")
            low, high = lower[axis], upper[axis]
            if edit.angular:
                low, high = angle_to_radians(low, unit), angle_to_radians(high, unit)
            low, high = _switch_range(
                settings,
                f"{preset.value} {key}",
                (low, high),
                (kind, motion.kind),
                angular=edit.angular,
            )
            if edit.angular:
                low, high = _radians_to_scene(low, unit), _radians_to_scene(high, unit)
            lower[axis], upper[axis] = low, high

        saved = settings.get("springs")
        if not isinstance(saved, dict):
            saved = {}
        if motion.spring and not has_effective_stiffness(stiffness[axis]):
            previous = saved.get(key, 1.0)
            stiffness[axis] = (
                previous
                if type(previous) in (float, int) and has_effective_stiffness(previous)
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
        if kind is not RangeKind.LIMITED:
            raise ValueError("Set the axis to Limited to edit its limits.")
        low, high = _move_limit(
            lower[axis],
            upper[axis],
            float(edit.value),
            edits_lower=edit.field == "lower",
        )
        lower[axis], upper[axis] = low, high
        if edit.angular:
            low, high = angle_to_radians(low, unit), angle_to_radians(high, unit)
        if not (abs(low) <= BULLET_MAX_VALUE and abs(high) <= BULLET_MAX_VALUE):
            raise ValueError("The limit exceeds the solver's numeric range.")
        if describe_axis(low, high, 0.0, edit.angular).kind is not RangeKind.LIMITED:
            raise ValueError(
                "The minimum must stay below the maximum after angles wrap to "
                "±180°. To move the range, change the other limit first."
                if edit.angular
                else "The minimum must stay below the maximum."
            )
        return

    if kind is RangeKind.FIXED:
        raise ValueError("Unlock the axis to edit its spring.")
    if edit.field == "stiffness":
        if not isinstance(edit.value, (float, int)):
            raise ValueError("Enter a numeric spring stiffness.")
        value = float(edit.value)
        # A negative spring pushes away from rest. Imported ones are kept, but
        # the panel does not create them.
        if value <= 0.0:
            raise ValueError(
                "Enter a stiffness above zero. To turn the spring off, use the "
                "axis's dropdown in the Freedom section."
            )
        if not summary.spring or not has_effective_stiffness(value):
            raise ValueError(
                "Enter a stiffness that is finite and nonzero at Bullet's precision."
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
                for member, attr in _MOTION_ATTRIBUTES.items()
            },
        )

    joint = read()
    settings = _settings(joint.motion_settings)
    old_settings = json.dumps(settings)
    vectors = {member: list(getattr(joint, member)) for member in _MOTION_ATTRIBUTES}
    if isinstance(edit, MotionPreset):
        _edit_preset(joint, edit, settings, vectors)
    else:
        _edit_axis(joint, edit, settings, vectors)
    new_settings = json.dumps(settings, allow_nan=False)
    write_settings = old_settings != new_settings
    writes = {}
    for member, attr in _MOTION_ATTRIBUTES.items():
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


class _JointMotionEditors:
    """Keep the Freedom, Limits, and Stiffness editors in sync after a scene edit."""

    def __init__(
        self, joint: JointInfo, commit: Callable[[MotionPreset | AxisEdit], None]
    ) -> None:
        self._commit = commit
        self._refreshers: list[Callable[[], None]] = []
        self.set_joint(joint)

    def set_joint(self, joint: JointInfo) -> None:
        self._joint = joint
        self._freedom = joint.freedom
        self._preset = motion_preset(joint)
        for refresh in self._refreshers:
            refresh()

    def preset(self, parent: QtWidgets.QWidget) -> QtWidgets.QComboBox:
        combo = _ScrollThroughComboBox(parent)
        combo.setMaximumWidth(
            combo.fontMetrics().horizontalAdvance("Custom · rotates and translates")
            + 32
        )
        for preset in MotionPreset:
            combo.addItem(preset.value, preset)
        combo.setToolTip(
            "Welded locks all axes at zero. Translation only opens the linear "
            "axes and Rotation only opens the angular axes. Open axes can be "
            "limited or free. Each preset remembers its limits. "
            "Custom also allows independent axis edits."
        )
        combo.activated.connect(lambda index: self._commit(combo.itemData(index)))

        def refresh() -> None:
            custom = combo.findData(MotionPreset.CUSTOM)
            combo.setItemText(
                custom,
                f"Custom · {self._freedom.summary}"
                if self._preset is MotionPreset.CUSTOM
                else MotionPreset.CUSTOM.value,
            )
            combo.setCurrentIndex(combo.findData(self._preset))

        self._refreshers.append(refresh)
        return combo

    def axes(self, parent: QtWidgets.QWidget, *, angular: bool) -> QtWidgets.QWidget:
        row, layout = self._row(parent)
        group = "angular" if angular else "linear"
        for axis, letter in enumerate("XYZ"):
            axis_name = f"{group.capitalize()} {letter}"
            combo = _ScrollThroughComboBox(row)
            combo.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Fixed
            )
            combo.setMaximumWidth(
                combo.fontMetrics().horizontalAdvance(AxisMotion.LIMITED_SPRING.label)
                + 32
            )
            combo.setAccessibleName(f"{axis_name} mode")
            combo.activated.connect(
                lambda index, axis=axis, combo=combo: self._edit(
                    angular, axis, "motion", combo.itemData(index)
                )
            )

            def refresh(axis=axis, axis_name=axis_name, combo=combo) -> None:
                summary = getattr(self._freedom, group)[axis]
                current = AxisMotion((summary.kind, summary.spring))
                choices = [
                    motion
                    for motion in AxisMotion
                    if self._preset is MotionPreset.CUSTOM
                    or (
                        (motion.kind is not RangeKind.FIXED)
                        == self._preset.allows_axis(angular=angular)
                    )
                ]
                if choices != [combo.itemData(index) for index in range(combo.count())]:
                    combo.clear()
                    for motion in choices:
                        combo.addItem(motion.label, motion)
                combo.setCurrentIndex(combo.findData(current))
                combo.setEnabled(len(choices) > 1)
                combo.setToolTip(
                    f"{axis_name}: {current.label}. "
                    "Custom allows locking and unlocking individual axes. "
                    "Each mode restores the axis's previous limits, and "
                    "selecting a spring restores its previous stiffness."
                )

            self._refreshers.append(refresh)
            layout.addWidget(combo, 1)
        layout.addStretch()
        return row

    def limits(
        self, parent: QtWidgets.QWidget, *, angular: bool, upper: bool
    ) -> QtWidgets.QWidget:
        row, layout = self._row(parent)
        group = "angular" if angular else "linear"
        bound: Literal["lower", "upper"] = "upper" if upper else "lower"
        suffix = "max" if upper else "min"
        for axis, letter in enumerate("XYZ"):
            field = _numeric_field(0.0, row, compact=True)
            field.setAccessibleName(
                f"{group.capitalize()} {letter} {'maximum' if upper else 'minimum'}"
            )
            field.editingFinished.connect(
                partial(self._edit_number, field, angular, axis, bound)
            )

            def refresh(axis=axis, field=field) -> None:
                field.setValue(getattr(self._joint, f"{group}_{suffix}")[axis])
                field.setToolTip(
                    f"{field.accessibleName()} ({self._joint.angle_unit})"
                    if angular
                    else field.accessibleName()
                )
                summary = getattr(self._freedom, group)[axis]
                field.setEnabled(
                    summary.kind is RangeKind.LIMITED
                    and self._preset.allows_axis(angular=angular)
                )

            self._refreshers.append(refresh)
            layout.addWidget(field, 1)
        layout.addStretch()
        return row

    def stiffness(
        self, parent: QtWidgets.QWidget, *, angular: bool
    ) -> QtWidgets.QWidget:
        row, layout = self._row(parent)
        group = "angular" if angular else "linear"
        for axis, letter in enumerate("XYZ"):
            stiffness = _numeric_field(0.0, row, compact=True)
            stiffness.setAccessibleName(f"{group.capitalize()} {letter} stiffness")
            stiffness.setToolTip(stiffness.accessibleName())
            stiffness.editingFinished.connect(
                partial(self._edit_number, stiffness, angular, axis, "stiffness")
            )

            def refresh(axis=axis, stiffness=stiffness) -> None:
                summary = getattr(self._freedom, group)[axis]
                stiffness.setValue(
                    getattr(self._joint, f"{group}_stiffness")[axis]
                    if summary.spring
                    else 0.0
                )
                stiffness.setEnabled(summary.spring)

            self._refreshers.append(refresh)
            layout.addWidget(stiffness, 1)
        layout.addStretch()
        return row

    @staticmethod
    def _row(
        parent: QtWidgets.QWidget,
    ) -> tuple[QtWidgets.QWidget, QtWidgets.QHBoxLayout]:
        row = QtWidgets.QWidget(parent)
        layout = QtWidgets.QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        return row, layout

    def _edit(
        self,
        angular: bool,
        axis: int,
        field: Literal["motion", "lower", "upper", "stiffness"],
        value: AxisMotion | float,
    ) -> None:
        self._commit(AxisEdit(angular, axis, field, value, self._joint.angle_unit))

    def _edit_number(
        self,
        control: QtWidgets.QDoubleSpinBox,
        angular: bool,
        axis: int,
        field: Literal["lower", "upper", "stiffness"],
    ) -> None:
        if not control.isEnabled():
            return
        group = "angular" if angular else "linear"
        suffix = {"lower": "min", "upper": "max", "stiffness": "stiffness"}[field]
        if control.value() != getattr(self._joint, f"{group}_{suffix}")[axis]:
            self._edit(angular, axis, field, control.value())


class _ValueField(QtWidgets.QLabel):
    """A read-only descriptive field, aligned like names in the editors."""

    def __init__(self, text: str, parent: QtWidgets.QWidget) -> None:
        super().__init__(text, parent)
        self.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        self.setToolTip(text)
        self.setStyleSheet(
            f"color: {VALUE_COLOR};"
            f" background-color: {FIELD_BACKGROUND};"
            " border: none; border-radius: 2px; padding: 2px 6px;"
        )
        self.setMinimumHeight(self.fontMetrics().height() + 8)
        self.setAlignment(
            QtCore.Qt.AlignmentFlag.AlignLeft | QtCore.Qt.AlignmentFlag.AlignVCenter
        )
        self.setTextInteractionFlags(
            QtCore.Qt.TextInteractionFlag.TextSelectableByMouse
        )
        # A long value must shrink, never widen its column: the labels and
        # fields line up across sections only while those columns stay fixed.
        self.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Ignored,
            QtWidgets.QSizePolicy.Policy.Preferred,
        )


class _InspectorSection(QtWidgets.QWidget):
    """One Attribute-Editor-style block: collapsible header + label/value grid."""

    def __init__(
        self,
        title: str,
        rows: Sequence[tuple[str, str]],
        parent: QtWidgets.QWidget,
        label_width: int,
        source: RigidBodyInfo | JointInfo | None,
        commit: Callable[[str, object], None] | None,
        factories: Mapping[
            tuple[str, str], Callable[[QtWidgets.QWidget], QtWidgets.QWidget | None]
        ]
        | None = None,
        navigation: Mapping[str, QtWidgets.QToolButton] | None = None,
    ) -> None:
        super().__init__(parent)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        # Same custom-painted header as the tool panel sections: a Maya-styled
        # QToolButton would render smaller here than the AE's own titles.
        self.header = SectionHeader(title, parent=self)
        layout.addWidget(self.header)

        self.body = QtWidgets.QWidget(self)
        self.body.setObjectName("physicsAttributeSection")
        self.body.setStyleSheet(
            "QWidget#physicsAttributeSection { background-color: #494949; }"
        )
        content = QtWidgets.QGridLayout(self.body)
        content.setContentsMargins(8, 3, 8, 3)
        content.setHorizontalSpacing(6)
        content.setVerticalSpacing(2)
        content.setColumnStretch(1, 1)
        self._names = [name for name, _ in rows]
        self._values = [value for _, value in rows]
        for row, (name, value) in enumerate(rows):
            button = navigation.get(name) if navigation else None
            key = QtWidgets.QLabel(name, self.body)
            key.setStyleSheet(f"color: {LABEL_COLOR};")
            key.setAlignment(
                QtCore.Qt.AlignmentFlag.AlignRight
                | QtCore.Qt.AlignmentFlag.AlignVCenter
            )
            key.setFixedWidth(label_width)
            key.setObjectName("attributeLabel")
            content.addWidget(key, row, 0)
            factory = factories.get((title, name)) if factories else None
            if factory is not None:
                control = factory(self.body)
            elif source is not None and commit is not None:
                control = attribute_control(source, title, name, self.body, commit)
            else:
                control = None
            if control is None:
                control = _ValueField(value, self.body)
            control.setObjectName(name)
            if title == "Collision Mask":
                key.setToolTip(
                    "Checked groups collide with this body; unchecked groups are ignored."
                )
                key.setAlignment(
                    QtCore.Qt.AlignmentFlag.AlignRight
                    | QtCore.Qt.AlignmentFlag.AlignTop
                )
            if button is None:
                content.addWidget(control, row, 1)
            else:
                reference_row = QtWidgets.QHBoxLayout()
                reference_row.setSpacing(6)
                reference_row.addWidget(control, 1)
                reference_row.addWidget(button, 0, QtCore.Qt.AlignmentFlag.AlignVCenter)
                content.addLayout(reference_row, row, 1)
        layout.addWidget(self.body)
        self.header.toggled.connect(self.body.setVisible)

    @property
    def values(self) -> list[str]:
        """The rendered value texts, in row order."""
        return list(self._values)

    def update_values(self, values: Sequence[str]) -> None:
        """Replace the rendered values, keeping the live editors in place."""
        self._values = list(values)
        for name, text in zip(self._names, self._values, strict=True):
            field = self.body.findChild(_ValueField, name)
            if field is not None:
                field.setText(text)
                field.setToolTip(text)
            enum = self.body.findChild(QtWidgets.QComboBox, name)
            if enum is not None and enum.property("readOnlyEnum"):
                enum.setCurrentIndex(enum.findText(text))


class PhysicsInspector(QtWidgets.QWidget):
    """Attribute controls under a fixed node title and above a scrolling body.

    Signals:
        attributeEdited: one stored attribute changed by an editor.
        displayModeRequested: ``(model snapshot, target, mode)`` from the model-wide
            Display controls; the owner performs the batch write.
    """

    attributeEdited = QtCore.Signal(str, str, object)
    jointMotionEdited = QtCore.Signal(str, object)
    displayModeRequested = QtCore.Signal(object, str, int)
    referenceRequested = QtCore.Signal(str, str)

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(3)
        self._header = QtWidgets.QLabel(self)
        self._header.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        self._header.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Fixed
        )
        font = self._header.font()
        font.setBold(True)
        self._header.setFont(font)
        self._header.setStyleSheet(f"color: {HEADER_COLOR}; padding: 4px 6px;")
        outer.addWidget(self._header)
        self._status = QtWidgets.QLabel(self)
        self._status.setTextFormat(QtCore.Qt.TextFormat.PlainText)
        self._status.setWordWrap(True)
        self._status.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred
        )
        self._status.setStyleSheet(f"color: {LABEL_COLOR}; padding: 0 6px;")
        self._status.hide()
        outer.addWidget(self._status)
        self.scroll_area = QtWidgets.QScrollArea(self)
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        self.scroll_area.setHorizontalScrollBarPolicy(
            QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff
        )
        outer.addWidget(self.scroll_area, 1)
        self._body = QtWidgets.QWidget(self)
        self._body.setObjectName("physicsInspectorBody")
        self._body.setStyleSheet(
            f"QWidget#physicsInspectorBody {{ background-color: {PANEL_BACKGROUND}; }}"
        )
        self._layout = QtWidgets.QVBoxLayout(self._body)
        self._layout.setContentsMargins(6, 2, 6, 4)
        self._layout.setSpacing(2)
        self._layout.setSizeConstraint(
            QtWidgets.QLayout.SizeConstraint.SetMinAndMaxSize
        )
        self.scroll_area.setWidget(self._body)
        self._sections: list[_InspectorSection] = []
        self._joint_motion: _JointMotionEditors | None = None
        self._title = ""
        self._header.clear()
        self._header.hide()
        self.showMessage("")

    # ── Public API ────────────────────────────────────────────────────────

    @property
    def sections(self) -> dict[str, list[str]]:
        """``section title -> value texts`` for what is currently shown."""
        return {section.header.text(): section.values for section in self._sections}

    @property
    def title(self) -> str:
        """The node name shown above the sections (``""`` when empty)."""
        return self._title

    @property
    def status_text(self) -> str:
        """The last batch report shown under the title (``""`` when none)."""
        return self._status.text() if not self._status.isHidden() else ""

    @property
    def status_tooltip(self) -> str:
        """The detailed (full paths and reasons) form of the status line."""
        return self._status.toolTip()

    def showStatus(self, message: str, tooltip: str = "") -> None:
        """Show one line reporting the last model-wide batch write."""
        self._status.setText(message)
        self._status.setToolTip(tooltip)
        self._status.setVisible(bool(message))

    def showMessage(self, message: str) -> None:
        """Show a single greyed-out line (empty state)."""
        self._clear()
        self._clear_status()
        self._title = ""
        self._header.clear()
        self._header.hide()
        if message:
            label = QtWidgets.QLabel(message, self._body)
            label.setWordWrap(True)
            label.setStyleSheet(f"color: {LABEL_COLOR};")
            self._layout.addWidget(label)
        self._layout.addStretch()

    def showBody(self, body: RigidBodyInfo) -> None:
        """Render every PMX field of ``body``."""
        self._render(
            body.node or body.name,
            [
                (title, [(name, getter(body)) for name, getter in rows])
                for title, rows in _BODY_SECTIONS
            ],
            body,
            navigation={
                "Bone": self._reference_button(
                    body.node,
                    "bodyJoint",
                    body.bone_node,
                    "Show bone in Attribute Editor",
                )
            },
        )

    def showJoint(self, joint: JointInfo) -> None:
        """Render every PMX field of ``joint``, plus its derived freedom."""
        motion = _JointMotionEditors(
            joint, lambda edit: self.jointMotionEdited.emit(joint.node, edit)
        )
        self._render(
            joint.node or joint.name,
            [
                (title, [(name, getter(joint)) for name, getter in rows])
                for title, rows in _JOINT_SECTIONS
            ],
            joint,
            factories={
                ("Freedom", "Motion"): motion.preset,
                ("Freedom", "Linear"): partial(motion.axes, angular=False),
                ("Freedom", "Angular"): partial(motion.axes, angular=True),
                ("Limits", "Linear Min"): partial(
                    motion.limits, angular=False, upper=False
                ),
                ("Limits", "Linear Max"): partial(
                    motion.limits, angular=False, upper=True
                ),
                ("Limits", "Angular Min"): partial(
                    motion.limits, angular=True, upper=False
                ),
                ("Limits", "Angular Max"): partial(
                    motion.limits, angular=True, upper=True
                ),
                ("Stiffness", "Linear"): partial(motion.stiffness, angular=False),
                ("Stiffness", "Angular"): partial(motion.stiffness, angular=True),
            },
            navigation={
                "Body A": self._reference_button(
                    joint.node,
                    "jointBodyA",
                    joint.body_a_node,
                    "Show Body A in Rigid Bodies",
                ),
                "Body B": self._reference_button(
                    joint.node,
                    "jointBodyB",
                    joint.body_b_node,
                    "Show Body B in Rigid Bodies",
                ),
            },
        )
        self._joint_motion = motion
        motion.set_joint(joint)

    def _reference_button(
        self, node: str, attribute: str, target: str, action: str
    ) -> QtWidgets.QToolButton:
        button = QtWidgets.QToolButton(self._body)
        button.setObjectName(attribute + "Navigation")
        button.setIcon(_reference_icon())
        button.setIconSize(QtCore.QSize(18, 18))
        button.setAutoRaise(True)
        side = max(24, button.fontMetrics().height() + 8)
        button.setFixedSize(side, side)
        button.setAccessibleName(action)
        button.setToolTip(
            f"{action}\n{target}" if target else f"{action}\nReference unavailable"
        )
        button.setEnabled(bool(target))
        button.clicked.connect(lambda: self.referenceRequested.emit(node, attribute))
        return button

    def showModel(self, info: PhysicsInfo, target: str = TARGET_BODIES) -> None:
        """Render the active tab's model-wide statistics and draw-mode control."""
        if not info.root:
            self.showMessage("")
            return
        name, nodes, labels, empty = {
            TARGET_BODIES: (
                "Body Draw Mode",
                info.bodies,
                BODY_DRAW_MODE_LABELS,
                "No rigid bodies",
            ),
            TARGET_JOINTS: (
                "Joint Draw Mode",
                info.joints,
                JOINT_DRAW_MODE_LABELS,
                "No joints",
            ),
        }[target]
        summary = draw_mode_summary(
            [node.draw_mode for node in nodes], labels, empty=empty
        )
        factories = {
            ("Display", name): partial(
                model_draw_mode_control,
                summary=summary,
                labels=labels,
                enabled=bool(nodes),
                commit=partial(self.displayModeRequested.emit, info, target),
            )
        }
        totals = [("Model", info.root), ("Solver", info.solver or "Missing solver")]
        sections = [("Display", [(name, summary)]), ("Entire model", totals)]
        if target == TARGET_BODIES:
            enabled = sum(body.enabled for body in info.bodies)
            totals.extend(
                [
                    ("Rigid bodies", str(len(info.bodies))),
                    ("Enabled", str(enabled)),
                    ("Disabled", str(len(info.bodies) - enabled)),
                ]
            )
            modes = Counter(
                body.physics_mode_label
                or PHYSICS_MODE_LABELS.get(body.physics_mode, str(body.physics_mode))
                for body in info.bodies
            )
            groups = Counter(body.group for body in info.bodies)
            sections.extend(
                [
                    (
                        "Physics modes",
                        [(key, str(modes[key])) for key in sorted(modes)]
                        or [(empty, "0")],
                    ),
                    (
                        "Collision groups",
                        [(f"Group {key}", str(groups[key])) for key in sorted(groups)]
                        or [(empty, "0")],
                    ),
                ]
            )
        else:
            totals.append(("Joints", str(len(info.joints))))
            statuses = Counter(joint.status.value for joint in info.joints)
            sections.append(
                (
                    "Joint status",
                    [(key.capitalize(), str(statuses[key])) for key in sorted(statuses)]
                    or [(empty, "0")],
                )
            )
        self._render(
            info.root,
            sections,
            header=_node_label(info.root),
            factories=factories,
        )

    def update_after_edit(
        self, source: RigidBodyInfo | JointInfo, attribute: str
    ) -> None:
        """Refresh the values shown for ``source`` after an in-place edit.

        The tree can also edit Local Name. Keep its inspector field in sync
        while preserving focus and the other controls.
        """
        self._header.setText(source.name)
        if attribute in ("bodyNameLocal", "jointNameLocal"):
            field = self._sections[0].findChild(QtWidgets.QLineEdit, "Local Name")
            if field is not None and field.text() != source.name_local:
                field.setText(source.name_local)
        if isinstance(source, RigidBodyInfo):
            self._update_sections(_BODY_SECTIONS, source)
            self._refresh_group_icons(source)
        else:
            self._update_sections(_JOINT_SECTIONS, source)
            if self._joint_motion is not None:
                self._joint_motion.set_joint(source)

    def _update_sections(
        self,
        tables: Sequence[tuple[str, Sequence[tuple[str, Callable[..., str]]]]],
        source: RigidBodyInfo | JointInfo,
    ) -> None:
        for section, (_, rows) in zip(self._sections, tables, strict=True):
            section.update_values([getter(source) for _, getter in rows])

    def _refresh_group_icons(self, body: RigidBodyInfo) -> None:
        """Re-shade the collision-group swatches for the body's new state."""
        combo = self.findChild(QtWidgets.QComboBox, "Collision Group")
        if combo is None:
            return
        for index in range(combo.count()):
            combo.setItemIcon(index, _group_icon(combo.itemData(index), body))

    # ── Internals ─────────────────────────────────────────────────────────

    def _clear(self) -> None:
        """Drop every rendered widget.

        Hide old rows immediately so they cannot paint over replacements.
        Keep their parent until deferred deletion: unparenting promotes them
        to top-level windows, which can briefly flash inside Maya.
        """
        while self._layout.count():
            item = self._layout.takeAt(0)
            if item is None:
                continue
            widget = item.widget()
            if widget is not None:
                widget.hide()
                widget.deleteLater()
        self._sections.clear()
        self._joint_motion = None

    def _clear_status(self) -> None:
        """Drop the previous batch report; a re-render must not show stale news."""
        self._status.clear()
        self._status.setToolTip("")
        self._status.hide()

    def _render(
        self,
        title: str,
        sections: Sequence[tuple[str, Sequence[tuple[str, str]]]],
        source: RigidBodyInfo | JointInfo | None = None,
        *,
        header: str | None = None,
        factories: Mapping[
            tuple[str, str], Callable[[QtWidgets.QWidget], QtWidgets.QWidget | None]
        ]
        | None = None,
        navigation: Mapping[str, QtWidgets.QToolButton] | None = None,
    ) -> None:
        same_node = title == self._title
        collapsed = (
            {
                section.header.text(): section.header.isChecked()
                for section in self._sections
            }
            if same_node
            else {}
        )
        scroll = self.scroll_area.verticalScrollBar().value() if same_node else 0
        self._clear()
        self._clear_status()
        self._title = title
        header_text = header
        if header_text is None:
            header_text = source.name if source is not None else ""
        self._header.setText(header_text)
        self._header.setToolTip(title)
        self._header.show()
        label_width = _label_column_width(self._body.font())
        commit = (
            (lambda attr, value: self.attributeEdited.emit(source.node, attr, value))
            if source is not None
            else None
        )
        for name, rows in sections:
            section = _InspectorSection(
                name,
                rows,
                self._body,
                label_width,
                source,
                commit,
                factories,
                navigation,
            )
            section.header.setChecked(collapsed.get(name, True))
            self._sections.append(section)
            self._layout.addWidget(section)
        self._layout.addStretch()
        self._layout.activate()
        self.scroll_area.verticalScrollBar().setValue(scroll)


# ── Panel ──────────────────────────────────────────────────────────────────


class _LocalNameDelegate(QtWidgets.QStyledItemDelegate):
    """Edit a stored PMX Local Name and let the scene confirm the new label."""

    renameRequested = QtCore.Signal(str, str)

    def createEditor(self, parent, option, index):
        if index.data(_LocalNameRole) is None:
            return None
        editor = QtWidgets.QLineEdit(parent)
        editor.setPlaceholderText("Local Name")
        return editor

    def updateEditorGeometry(self, editor, option, index) -> None:
        # The tree's item padding is for display text. The line edit has its own.
        editor.setGeometry(option.rect)

    def setEditorData(self, editor, index) -> None:
        editor.setText(index.data(_LocalNameRole))
        editor.selectAll()

    def setModelData(self, editor, model, index) -> None:
        if editor.text() != index.data(_LocalNameRole):
            self.renameRequested.emit(
                index.siblingAtColumn(INDEX_COLUMN).data(_NodeRole), editor.text()
            )


class _PhysicsTree(QtWidgets.QTreeWidget):
    """Draw disclosure triangles explicitly, independent of Maya's stylesheet."""

    def keyPressEvent(self, event: QtGui.QKeyEvent) -> None:
        if event.key() == QtCore.Qt.Key.Key_F2:
            item = self.currentItem()
            if item is not None and item.data(NAME_COLUMN, _LocalNameRole) is not None:
                self.editItem(item, NAME_COLUMN)
            event.accept()
            return
        super().keyPressEvent(event)

    def drawBranches(self, painter, rect, index) -> None:
        if not self.model().hasChildren(index):
            return
        center = QtCore.QPoint(
            rect.right() - self.indentation() // 2, rect.center().y()
        )
        if self.isExpanded(index):
            points = [(-4, -2), (4, -2), (0, 3)]
        else:
            points = [(-2, -4), (-2, 4), (3, 0)]
        painter.save()
        painter.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        painter.setPen(QtCore.Qt.PenStyle.NoPen)
        painter.setBrush(QtGui.QColor(LABEL_COLOR))
        painter.drawPolygon(
            QtGui.QPolygon([center + QtCore.QPoint(x, y) for x, y in points])
        )
        painter.restore()


class PhysicsPanel(QtWidgets.QWidget):
    """Scene-wide rigid-body / joint list plus selection-driven inspector.

    A model heading is selectable too: it shows the model-wide Display
    controls instead of a body or joint, which is where one draw mode is
    applied to the whole model.

    Signals:
        selectionChanged: full DAG path of the picked row's data node
            (``""`` = nothing selected).
        deleteRequested: full DAG paths of the rows to delete (their guide
            transforms, or their data node when there is no guide).
        displayModeRequested: ``(model snapshot, target, mode)`` from the
            model-wide Display controls.
    """

    selectionChanged = QtCore.Signal(str)
    deleteRequested = QtCore.Signal(list)
    attributeEdited = QtCore.Signal(str, str, object)
    jointMotionEdited = QtCore.Signal(str, object)
    displayModeRequested = QtCore.Signal(object, str, int)
    referenceRequested = QtCore.Signal(str, str)

    def __init__(self, parent: QtWidgets.QWidget | None = None) -> None:
        super().__init__(parent)
        self.setStyleSheet(_STYLESHEET)

        self._info = PhysicsInfo()
        self._models: tuple[PhysicsInfo, ...] = ()
        self._items: list[QtWidgets.QTreeWidgetItem] = []
        self._groups: list[QtWidgets.QTreeWidgetItem] = []
        self._syncing = False
        self._details_node = ""
        self._details_root = ""
        self._fitting = False
        # Once the user drags a separator their layout wins: auto-fitting must
        # never undo a deliberate resize.
        self._user_sized_columns = False
        self._active_tab = 0
        self._tab_states: dict[int, tuple] = {}

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(2)
        self.tabs = QtWidgets.QTabBar(self)
        self.tabs.setDocumentMode(True)
        self.tabs.setDrawBase(False)
        self.tabs.setStyleSheet(MAYA_TAB_STYLE)
        self.tabs.setExpanding(False)
        self.tabs.addTab("Rigid Bodies (0)")
        self.tabs.addTab("Joints (0)")
        self.tabs.currentChanged.connect(self._switch_tab)
        layout.addWidget(self.tabs)
        layout.addLayout(self._build_controls())

        splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal, self)
        splitter.setChildrenCollapsible(False)
        splitter.addWidget(self._build_list_column())
        self._inspector = PhysicsInspector(self)
        self._inspector.attributeEdited.connect(self.attributeEdited)
        self._inspector.jointMotionEdited.connect(self.jointMotionEdited)
        self._inspector.displayModeRequested.connect(self.displayModeRequested.emit)
        self._inspector.referenceRequested.connect(self.referenceRequested.emit)
        splitter.addWidget(self._inspector)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        splitter.setSizes(list(INITIAL_SPLIT_SIZES))
        layout.addWidget(splitter, 1)

        self._footer = QtWidgets.QLabel(self)
        self._footer.setWordWrap(True)
        layout.addWidget(self._footer)

        self.showModel(PhysicsInfo())

    # ── Construction ──────────────────────────────────────────────────────

    def _build_controls(self) -> QtWidgets.QHBoxLayout:
        controls = QtWidgets.QHBoxLayout()
        controls.setContentsMargins(0, 0, 0, 0)
        controls.setSpacing(4)

        self._filter = QtWidgets.QLineEdit(self)
        self._filter.setPlaceholderText("Filter")
        self._filter.setClearButtonEnabled(True)
        self._filter.setToolTip("Filter rigid bodies and joints by any column")
        self._filter.textChanged.connect(self._apply_filter)
        controls.addWidget(self._filter, 1)

        self._grouping = QtWidgets.QComboBox(self)
        self._grouping.setToolTip("How the rigid bodies and joints are grouped")
        for grouping in Grouping:
            self._grouping.addItem(grouping.value, grouping)
        self._grouping.currentIndexChanged.connect(self._rebuild)
        controls.addWidget(self._grouping)
        reveal = QtWidgets.QPushButton("Reveal Selected", self)
        reveal.setToolTip("Expand and scroll to the selected physics row")
        reveal.clicked.connect(self.revealSelected)
        controls.addWidget(reveal)
        return controls

    def _build_list_column(self) -> QtWidgets.QWidget:
        column = QtWidgets.QWidget(self)
        layout = QtWidgets.QVBoxLayout(column)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(3)
        layout.addWidget(self._build_tree(), 1)

        # Delete sits directly under its list: the button acts on the rows
        # above it, not on the filter.
        row = QtWidgets.QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.addStretch(1)
        self._delete_button = QtWidgets.QPushButton("Delete", column)
        self._delete_button.setToolTip(
            "Delete the selected rigid bodies / joints from the scene"
        )
        self._delete_button.clicked.connect(self._request_delete)
        self._delete_button.setEnabled(False)
        row.addWidget(self._delete_button)
        layout.addLayout(row)
        return column

    def _build_tree(self) -> QtWidgets.QTreeWidget:
        self._tree = _PhysicsTree(self)
        self._tree.setColumnCount(len(COLUMNS))
        self._tree.setHeaderLabels(list(COLUMNS))
        self._tree.headerItem().setToolTip(
            NAME_COLUMN, "Double-click a name or press F2 to edit its PMX Local Name"
        )
        self._tree.setRootIsDecorated(True)
        self._tree.setIndentation(14)
        self._tree.setUniformRowHeights(True)
        self._tree.setMinimumHeight(MIN_TREE_HEIGHT)
        self._tree.setAlternatingRowColors(False)
        self._tree.setSelectionMode(
            QtWidgets.QAbstractItemView.SelectionMode.ExtendedSelection
        )
        self._tree.setTextElideMode(QtCore.Qt.TextElideMode.ElideRight)
        delegate = _LocalNameDelegate(self._tree)
        delegate.renameRequested.connect(self._request_rename)
        self._tree.setItemDelegate(delegate)
        self._tree.setEditTriggers(
            QtWidgets.QAbstractItemView.EditTrigger.DoubleClicked
        )

        header = self._tree.header()
        header.setDefaultAlignment(QtCore.Qt.AlignmentFlag.AlignLeft)
        self._tree.headerItem().setTextAlignment(
            INDEX_COLUMN,
            QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter,
        )
        # Every column stays draggable: the names used to be Stretch, which
        # made its separator immovable and pushed the Detail column out of view.
        header.setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Interactive)
        header.setStretchLastSection(True)
        header.setMinimumSectionSize(MIN_SECTION_PIXELS)
        header.setSectionsMovable(False)
        header.setHighlightSections(False)
        # Widths are applied in showEvent / on rebuild, once the tree has its
        # real width: setting them while it is still 0px wide makes Qt shrink
        # every section to its minimum, which elided the index to "…".
        self._tree.installEventFilter(self)
        header.installEventFilter(self)

        self._tree.currentItemChanged.connect(self._on_current_changed)
        self._tree.itemSelectionChanged.connect(self._update_delete_button)
        shortcut = QtGui.QShortcut(
            QtGui.QKeySequence(QtCore.Qt.Key.Key_Delete), self._tree
        )
        shortcut.setContext(QtCore.Qt.ShortcutContext.WidgetShortcut)
        shortcut.activated.connect(self._request_delete)
        return self._tree

    # ── Public API ────────────────────────────────────────────────────────

    @property
    def info(self) -> PhysicsInfo:
        """The data currently shown."""
        return self._info

    @property
    def tree(self) -> QtWidgets.QTreeWidget:
        """The list widget (for tests and future row styling)."""
        return self._tree

    @property
    def inspector(self) -> PhysicsInspector:
        """The detail widget."""
        return self._inspector

    @property
    def filter_edit(self) -> QtWidgets.QLineEdit:
        """The filter box."""
        return self._filter

    @property
    def grouping_box(self) -> QtWidgets.QComboBox:
        """The grouping selector."""
        return self._grouping

    @property
    def delete_button(self) -> QtWidgets.QPushButton:
        """The Delete button."""
        return self._delete_button

    @property
    def grouping(self) -> Grouping:
        """The selected grouping."""
        return self._grouping.currentData()

    @property
    def selected_node(self) -> str:
        """Full DAG path of the current row's data node, or ``""``."""
        item = self._tree.currentItem()
        return str(item.data(0, _NodeRole) or "") if item is not None else ""

    @property
    def selected_root(self) -> str:
        """Full DAG path of the current model heading, or ``""``."""
        item = self._tree.currentItem()
        return str(item.data(0, _RootRole) or "") if item is not None else ""

    def selected_paths(self) -> list[str]:
        """Guide (or data node) paths of every selected row, de-duplicated."""
        paths: list[str] = []
        for item in self._tree.selectedItems():
            path = str(item.data(0, _GuideRole) or item.data(0, _NodeRole) or "")
            if path and path not in paths:
                paths.append(path)
        return paths

    def showModel(self, info: PhysicsInfo) -> None:
        """Convenience wrapper for a scene containing one model."""
        self.showScene([info] if info.root else [])

    def showDrawModeResult(self, result: DrawModeResult) -> None:
        """Report what a model-wide draw-mode batch did, in the inspector."""
        self._inspector.showStatus(*draw_mode_result_text(result))

    def showScene(self, models: Sequence[PhysicsInfo]) -> None:
        """Show every model, preserving browsing state across scene refreshes."""
        self._models = tuple(models)
        self._update_snapshot()
        for index, (title, _) in enumerate(
            grouped_rows(self._info, Grouping.PMX_ORDER)
        ):
            self.tabs.setTabText(index, title)
        self._details_node = ""
        self._details_root = ""
        self._rebuild()
        if not self.selected_node and not self.selected_root:
            self._inspector.showMessage(self._placeholder())
        self._update_footer()

    def _update_snapshot(self) -> None:
        # Flatten only for path lookup/counts. PMX indices are model-local;
        # grouping must always use the original per-model snapshots.
        self._info = PhysicsInfo(
            bodies=tuple(row for model in self._models for row in model.bodies),
            joints=tuple(row for model in self._models for row in model.joints),
            warnings=tuple(
                f"{model.root.rsplit('|', 1)[-1]}: {warning}"
                for model in self._models
                for warning in model.warnings
            ),
        )

    def syncSelection(self, nodes: Sequence[str]) -> None:
        """Highlight the row for any of ``nodes`` (the Maya selection).

        Unknown nodes clear the list selection instead of leaving a stale row
        highlighted; a multi-node selection highlights every row it recognises.
        """
        for node in nodes:
            row = self._info.row_at(node) or self._row_under(node)
            if row is not None:
                self.tabs.setCurrentIndex(int(isinstance(row, JointInfo)))
                break
        matches = [
            index
            for index in map(self._index_of, nodes)
            if index is not None and not self._items[index].isHidden()
        ]
        if not matches:
            self._clear_current()
            return
        self._syncing = True
        try:
            self._tree.clearSelection()
            for index in matches:
                self._items[index].setSelected(True)
            # NoUpdate: plain setCurrentItem() also *selects*, which would
            # collapse a multi-row match back to a single row.
            self._tree.setCurrentItem(
                self._items[matches[0]],
                0,
                QtCore.QItemSelectionModel.SelectionFlag.NoUpdate,
            )
        finally:
            self._syncing = False
        self._show_details(str(self._items[matches[0]].data(0, _NodeRole) or ""))
        self._update_delete_button()

    def applyAttributeEdit(self, node: str, attribute: str, value: object) -> None:
        """Update our snapshot and row after a successful write, retaining editors."""
        source = self._info.row_at(node)
        if source is None:
            return
        updated: RigidBodyInfo | JointInfo | None = (
            _edited_body(source, attribute, value)
            if isinstance(source, RigidBodyInfo)
            else _edited_joint(source, attribute, value)
        )
        if updated is not None and updated != source:
            self._apply_edited_row(updated, attribute)

    def applyJointMotionEdit(self, motion: JointInfo) -> None:
        """Refresh motion controls and the Freedom summary after a scene write."""
        source = self._info.row_at(motion.node)
        if isinstance(source, JointInfo):
            updated = replace(
                source,
                angle_unit=motion.angle_unit,
                motion_settings=motion.motion_settings,
                **{member: getattr(motion, member) for member in _MOTION_ATTRIBUTES},
            )
            self._apply_edited_row(updated, "jointMotionSettings")

    def _apply_edited_row(
        self, updated: RigidBodyInfo | JointInfo, attribute: str
    ) -> None:
        node = updated.node
        if not node:
            return
        if isinstance(updated, RigidBodyInfo):
            self._models = tuple(
                replace(
                    model,
                    bodies=tuple(
                        updated if row.node == node else row for row in model.bodies
                    ),
                )
                for model in self._models
            )
            # A body's state is part of every joint's status, too.
            self._models = tuple(refresh_joint_bodies(model) for model in self._models)
        else:
            self._models = tuple(
                replace(
                    model,
                    joints=tuple(
                        updated if row.node == node else row for row in model.joints
                    ),
                )
                for model in self._models
            )
        self._update_snapshot()
        index = self._index_of(node)
        if index is not None:
            row = (
                _body_row(updated)
                if isinstance(updated, RigidBodyInfo)
                else _joint_row(updated)
            )
            self._items[index].setData(NAME_COLUMN, _LocalNameRole, updated.name_local)
            self._items[index].setText(NAME_COLUMN, row[1])
            self._items[index].setText(2, row[2])
            self._items[index].setToolTip(
                2, _joint_tooltip(updated) if isinstance(updated, JointInfo) else row[2]
            )
        if self._details_root:
            self._show_root_details(self._details_root, refresh=True)
        elif self._details_node == node:
            self._inspector.update_after_edit(updated, attribute)
        regroup = (
            attribute == "bodyGroupId" and self.grouping is Grouping.COLLISION_GROUP
        ) or (attribute == "bodyPhysicsMode" and self.grouping is Grouping.PHYSICS_MODE)
        if regroup:
            scroll = self._tree.verticalScrollBar().value()
            self._rebuild()
            self._tree.verticalScrollBar().setValue(scroll)
        if self._filter.text():
            self._apply_filter(self._filter.text())
        self._update_footer()

    def revealSelected(self) -> None:
        """Explicitly reveal selection without moving the view on every click."""
        item = self._tree.currentItem()
        if item is None or not item.data(0, _NodeRole):
            return
        self._filter.clear()
        parent = item.parent()
        while parent is not None:
            parent.setExpanded(True)
            parent = parent.parent()
        self._tree.scrollToItem(item)

    def revealBody(self, node: str) -> bool:
        """Select and reveal the rigid body with this exact data-node path."""
        if not node or not any(body.node == node for body in self._info.bodies):
            return False
        self.tabs.setCurrentIndex(0)
        self._filter.clear()
        if not self._select_node(node, emit=False):
            return False
        self.revealSelected()
        return True

    # ── Tree building ─────────────────────────────────────────────────────

    def _switch_tab(self, index: int) -> None:
        self._tab_states[self._active_tab] = (
            self.selected_node,
            [str(item.data(0, _NodeRole)) for item in self._tree.selectedItems()],
            self.selected_root,
            self._tree.verticalScrollBar().value(),
            {self._group_key(group): group.isExpanded() for group in self._groups},
        )
        self._active_tab = index
        self._clear_current()
        self._rebuild(preserve_root=False)
        current, selected, root, scroll, expanded = self._tab_states.get(
            index, ("", [], "", 0, {})
        )
        if not self._select_node(current, emit=False):
            self._select_root(root, emit=False)
        with QtCore.QSignalBlocker(self._tree):
            for item in self._items:
                item.setSelected(
                    str(item.data(0, _NodeRole)) in selected and not item.isHidden()
                )
            for group in self._groups:
                group.setExpanded(expanded.get(self._group_key(group), True))
        self._tree.verticalScrollBar().setValue(scroll)
        self._update_delete_button()

    def _rebuild(self, *_args: object, preserve_root: bool = True) -> None:
        previous = self.selected_node
        previous_root = self.selected_root if preserve_root else ""
        selected = {item.data(0, _NodeRole) for item in self._tree.selectedItems()}
        scroll = self._tree.verticalScrollBar().value()
        expanded = {
            self._group_key(group): group.isExpanded() for group in self._groups
        }
        self._syncing = True
        try:
            self._tree.clear()
            self._items.clear()
            self._groups.clear()
            self._tree.setRootIsDecorated(True)
            for model in self._models:
                _, buckets = grouped_rows(model, self.grouping)[self._active_tab]
                root = self._add_heading(
                    None,
                    model.root.rsplit("|", 1)[-1],
                    strong=True,
                    root=model.root,
                )
                root.setToolTip(0, model.root)
                self._groups.append(root)
                for bucket_title, rows in buckets:
                    parent = root
                    if bucket_title:
                        parent = self._add_heading(root, bucket_title, strong=False)
                        self._groups.append(parent)
                    self._add_rows(parent, rows)
            for group in self._groups:
                group.setExpanded(expanded.get(self._group_key(group), True))
        finally:
            self._syncing = False
        self._fit_index_column()
        restored = bool(previous) and self._select_node(previous, emit=False)
        if not restored and previous_root:
            restored = self._select_root(previous_root, emit=False)
        if not restored and (previous or previous_root):
            self._details_node = ""
            self._details_root = ""
            self._inspector.showMessage(self._placeholder())
        self._apply_filter(self._filter.text())
        with QtCore.QSignalBlocker(self._tree):
            for item in self._items:
                item.setSelected(
                    item.data(0, _NodeRole) in selected and not item.isHidden()
                )
        self._tree.verticalScrollBar().setValue(scroll)
        self._update_delete_button()

    @staticmethod
    def _group_key(group: QtWidgets.QTreeWidgetItem) -> tuple[str, ...]:
        parts = []
        while group is not None:
            parts.append(group.toolTip(0) or group.text(0))
            group = group.parent()
        return tuple(reversed(parts))

    def _add_heading(
        self,
        parent: QtWidgets.QTreeWidgetItem | None,
        title: str,
        *,
        strong: bool,
        root: str = "",
    ) -> QtWidgets.QTreeWidgetItem:
        """A model heading (``strong``, with ``root``) or a grouping bucket."""
        item = (
            QtWidgets.QTreeWidgetItem(self._tree)
            if parent is None
            else QtWidgets.QTreeWidgetItem(parent)
        )
        # Span the narrow index column: a heading could never fit in it.
        item.setText(0, title)
        item.setFirstColumnSpanned(True)
        if strong:
            font = item.font(0)
            font.setBold(True)
            item.setFont(0, font)
            if root:
                item.setData(0, _RootRole, root)
        else:
            item.setForeground(0, QtGui.QBrush(QtGui.QColor(LABEL_COLOR)))
        return item

    def _add_rows(
        self, parent: QtWidgets.QTreeWidgetItem | None, rows: Sequence[_GroupRow]
    ) -> None:
        for index, name, detail, node, guide in rows:
            item = QtWidgets.QTreeWidgetItem(
                parent if parent is not None else self._tree
            )
            item.setText(INDEX_COLUMN, str(index))
            item.setTextAlignment(
                INDEX_COLUMN,
                QtCore.Qt.AlignmentFlag.AlignRight
                | QtCore.Qt.AlignmentFlag.AlignVCenter,
            )
            item.setText(NAME_COLUMN, name)
            item.setTextAlignment(
                NAME_COLUMN,
                QtCore.Qt.AlignmentFlag.AlignLeft
                | QtCore.Qt.AlignmentFlag.AlignVCenter,
            )
            item.setText(2, detail)
            item.setToolTip(NAME_COLUMN, node or name)
            source = self._info.row_at(node)
            if source is not None:
                item.setFlags(item.flags() | QtCore.Qt.ItemFlag.ItemIsEditable)
                item.setData(NAME_COLUMN, _LocalNameRole, source.name_local)
            item.setToolTip(
                2, _joint_tooltip(source) if isinstance(source, JointInfo) else detail
            )
            item.setData(0, _NodeRole, node)
            item.setData(0, _GuideRole, guide)
            self._items.append(item)

    def _fit_index_column(self) -> None:
        """Widen the index column so multi-digit indices are never elided.

        The width comes from Qt (``resizeColumnToContents``) because only Qt
        knows how much space the indent, the branch indicator and the item
        padding take; a hand-computed width elided ``10`` and beyond to ``…``,
        which is what made the numbers look like they stopped at 9.
        """
        self._tree.resizeColumnToContents(INDEX_COLUMN)
        self._set_column_width(
            INDEX_COLUMN,
            max(
                DEFAULT_INDEX_WIDTH, self._tree.columnWidth(INDEX_COLUMN) + CELL_PADDING
            ),
        )

    def _fit_columns(self) -> None:
        """Give the columns sensible widths for the space available.

        Run whenever the panel is resized, so the Detail column is never
        squeezed out; a layout the user dragged by hand wins over this.
        """
        if self._user_sized_columns:
            return
        available = max(self._tree.viewport().width(), 240)
        index_width = max(DEFAULT_INDEX_WIDTH, self._tree.columnWidth(INDEX_COLUMN))
        remaining = max(available - index_width, 2 * MIN_SECTION_PIXELS)
        name_width = max(int(remaining * 0.40), MIN_SECTION_PIXELS)
        self._set_column_width(INDEX_COLUMN, index_width)
        self._set_column_width(1, name_width)
        # The last column stretches, so it only needs a floor.
        self._set_column_width(
            len(COLUMNS) - 1, max(remaining - name_width, DEFAULT_DETAIL_WIDTH)
        )

    def _set_column_width(self, column: int, width: int) -> None:
        """Set one column's width (programmatic, not a user resize)."""
        self._tree.setColumnWidth(column, width)

    def eventFilter(self, watched: QtCore.QObject, event: QtCore.QEvent) -> bool:
        """Keep the columns fitted, and notice when the user takes over.

        Two things need watching on the tree itself:
        * its **resize**, because it sits in a splitter and also changes width
          when the divider moves or the inspector appears — not only when the
          panel does, which left the Name column sized for a different viewport;
        * a **mouse release on the header**, which is what ends a separator
          drag.  Watching the resize signal instead latched on Qt's own
          deferred notifications and froze the layout.
        """
        header = self._tree.header()
        if watched is self._tree and event.type() == QtCore.QEvent.Type.Resize:
            if not self._fitting:
                self._fitting = True
                try:
                    self._fit_columns()
                finally:
                    self._fitting = False
        elif (
            watched is header and event.type() == QtCore.QEvent.Type.MouseButtonRelease
        ):
            self._user_sized_columns = True
        return super().eventFilter(watched, event)

    # ── Events ────────────────────────────────────────────────────────────

    def showEvent(self, event: QtGui.QShowEvent) -> None:
        super().showEvent(event)
        # First real geometry: size the columns now, not at construction.
        self._fit_columns()
        self._fit_index_column()

    def resizeEvent(self, event: QtGui.QResizeEvent) -> None:
        super().resizeEvent(event)
        # The dock resizes the panel after it is shown; keep the Detail column
        # visible until the user takes over the layout.
        self._fit_columns()
        self._fit_index_column()

    # ── Filtering ─────────────────────────────────────────────────────────

    def _apply_filter(self, text: str) -> None:
        needle = text.strip().lower()
        for item in self._items:
            match = not needle or any(
                needle in item.text(column).lower() for column in range(len(COLUMNS))
            )
            item.setHidden(not match)
        # Headings last, deepest first: a heading hides when nothing under it
        # survived the filter.
        for group in reversed(self._groups):
            visible = self._visible_count(group)
            group.setHidden(bool(needle) and (not group.childCount() or visible == 0))
            if needle and visible:
                group.setExpanded(True)
        current = self._tree.currentItem()
        if needle and current is not None and current.isHidden():
            self._clear_current()

    @classmethod
    def _visible_count(cls, item: QtWidgets.QTreeWidgetItem) -> int:
        """Rows under ``item`` that the filter left visible."""
        if item.childCount() == 0:
            return int(not item.isHidden())
        return sum(
            cls._visible_count(item.child(index)) for index in range(item.childCount())
        )

    def _clear_current(self) -> None:
        """Drop the highlight without emitting a selection change."""
        selection = self._tree.selectionModel()
        if selection is not None:
            self._syncing = True
            try:
                selection.clear()
            finally:
                self._syncing = False
        self._details_node = ""
        self._details_root = ""
        self._inspector.showMessage(self._placeholder())
        self._update_delete_button()

    # ── Selection ─────────────────────────────────────────────────────────

    def _index_of(self, node: str) -> int | None:
        """Index into :attr:`_items` of the row standing for ``node``."""
        if not node:
            return None
        under_guide = None
        for index, item in enumerate(self._items):
            own = str(item.data(0, _NodeRole) or "")
            guide = str(item.data(0, _GuideRole) or "")
            # A selection can land on the data node, on the guide, or on
            # anything under the guide; all of them mean the same row.
            if node in (own, guide):
                return index
            if under_guide is None and guide and node.startswith(f"{guide}|"):
                under_guide = index
        return under_guide

    def _select_node(self, node: str, emit: bool = True) -> bool:
        """Make the row for ``node`` current; ``False`` when there is none."""
        index = self._index_of(node)
        if index is None:
            return False
        item = self._items[index]
        if item.isHidden():
            return False
        self._syncing = not emit
        try:
            self._tree.clearSelection()
            item.setSelected(True)
            self._tree.setCurrentItem(item)
        finally:
            self._syncing = False
        if not emit:
            self._show_details(node)
        self._update_delete_button()
        return True

    def _select_root(self, root: str, emit: bool = True) -> bool:
        """Make the model heading for ``root`` current; ``False`` when absent."""
        if not root:
            return False
        item = next(
            (
                group
                for group in self._groups
                if str(group.data(0, _RootRole) or "") == root
            ),
            None,
        )
        if item is None or item.isHidden():
            return False
        self._syncing = not emit
        try:
            self._tree.clearSelection()
            item.setSelected(True)
            self._tree.setCurrentItem(item)
        finally:
            self._syncing = False
        if not emit:
            self._show_root_details(root)
        self._update_delete_button()
        return True

    def _on_current_changed(
        self,
        current: QtWidgets.QTreeWidgetItem | None,
        _previous: QtWidgets.QTreeWidgetItem | None,
    ) -> None:
        if self._syncing:
            return
        root = str(current.data(0, _RootRole) or "") if current is not None else ""
        if root and current is not None:
            # A model heading is not a scene selection: drop any row highlight
            # (and with it Delete) and show the model-wide Display controls.
            self._select_only(current)
            self._show_root_details(root)
            return
        node = str(current.data(0, _NodeRole) or "") if current is not None else ""
        if node:
            self._show_details(node)
            self.selectionChanged.emit(node)
        elif current is not None:
            self._details_node = ""
            self._details_root = ""
            self._inspector.showMessage(self._placeholder())

    def _select_only(self, item: QtWidgets.QTreeWidgetItem) -> None:
        """Make ``item`` the only highlighted tree item, without signals."""
        self._syncing = True
        try:
            self._tree.clearSelection()
            item.setSelected(True)
        finally:
            self._syncing = False
        self._update_delete_button()

    def _show_root_details(self, root: str, *, refresh: bool = False) -> None:
        """Render the model-wide inspector for ``root``."""
        if root == self._details_root and not refresh:
            return
        info = next((model for model in self._models if model.root == root), None)
        self._details_node = ""
        self._details_root = root
        if info is None:
            self._inspector.showMessage("This model is no longer part of the scene.")
            return
        target = TARGET_JOINTS if self._active_tab else TARGET_BODIES
        self._inspector.showModel(info, target)

    def _show_details(self, node: str) -> None:
        # Maya reports selection changes far more often than rows change, and
        # rebuilding the inspector costs a few dozen widget allocations.
        if node == self._details_node:
            return
        row = self._info.row_at(node) or self._row_under(node)
        self._details_node = node
        self._details_root = ""
        if isinstance(row, RigidBodyInfo):
            self._inspector.showBody(row)
        elif isinstance(row, JointInfo):
            self._inspector.showJoint(row)
        else:
            # The scene changed under us (node deleted, refresh pending).
            self._inspector.showMessage("This node is no longer part of the model.")

    def _row_under(self, node: str) -> RigidBodyInfo | JointInfo | None:
        """The row whose data node or guide contains ``node``."""
        for body in self._info.bodies:
            if any(path and node.startswith(f"{path}|") for path in body.paths):
                return body
        for joint in self._info.joints:
            if any(path and node.startswith(f"{path}|") for path in joint.paths):
                return joint
        return None

    def _request_rename(self, node: str, name: str) -> None:
        row = self._info.row_at(node)
        if row is not None:
            attribute = (
                "bodyNameLocal" if isinstance(row, RigidBodyInfo) else "jointNameLocal"
            )
            self.attributeEdited.emit(node, attribute, name)

    def _request_delete(self) -> None:
        paths = self.selected_paths()
        if paths:
            self.deleteRequested.emit(paths)

    def _update_delete_button(self) -> None:
        if hasattr(self, "_delete_button"):
            self._delete_button.setEnabled(bool(self.selected_paths()))

    # ── Footer ────────────────────────────────────────────────────────────

    def _update_footer(self) -> None:
        if self._info.warnings:
            self._footer.show()
            self._footer.setStyleSheet(f"color: {WARNING_COLOR};")
            self._footer.setText(" · ".join(self._info.warnings))
            return
        self._footer.setStyleSheet(f"color: {LABEL_COLOR};")
        self._footer.setText(self._idle_message())
        self._footer.setVisible(self._info.is_empty)

    def _idle_message(self) -> str:
        bodies, joints = self._info.counts
        if not bodies and not joints:
            return "The scene has no rigid bodies or joints."
        return (
            f"{_plural(bodies, 'rigid body', 'rigid bodies')} · "
            f"{_plural(joints, 'joint', 'joints')}"
        )

    def _placeholder(self) -> str:
        """What the inspector says when no row is selected."""
        if self._info.is_empty:
            return self._idle_message()
        return ""
