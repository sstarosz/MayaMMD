"""Apply model-level physics display edits in one Maya undo step."""

from __future__ import annotations

from dataclasses import dataclass, replace

from mmd.maya.rigid_body_info import TYPE_BODY_SHAPE, TYPE_JOINT, PhysicsInfo

TARGET_BODIES = "bodies"
TARGET_JOINTS = "joints"
BODY_DRAW_MODE_LABELS = {0: "Off", 1: "Wire", 2: "Solid", 3: "WireSolid"}
JOINT_DRAW_MODE_LABELS = {0: "Off", 1: "Hub", 2: "Ranges"}

APPLIED = "applied"
UNCHANGED = "unchanged"
SKIPPED = "skipped"
MISSING = "missing"
REFERENCED = "referenced"
LOCKED = "locked"
CONNECTED = "connected"
UNREADABLE = "unreadable"
FAILED = "Maya rejected the write"
UNDO_UNAVAILABLE = "undo unavailable"


@dataclass(frozen=True)
class DrawModeRow:
    """Outcome for one shape, identified by its full DAG path."""

    index: int
    name: str = ""
    node: str = ""
    outcome: str = APPLIED
    reason: str = ""

    @property
    def label(self) -> str:
        return self.name or self.node or f"#{self.index}"


@dataclass(frozen=True)
class DrawModeResult:
    """Outcomes for the selected model and node type, in panel order."""

    model_root: str
    target: str
    mode: int
    rows: tuple[DrawModeRow, ...] = ()

    @property
    def applied_count(self) -> int:
        return sum(row.outcome == APPLIED for row in self.rows)

    @property
    def unchanged_count(self) -> int:
        return sum(row.outcome == UNCHANGED for row in self.rows)

    @property
    def skipped(self) -> tuple[DrawModeRow, ...]:
        return tuple(row for row in self.rows if row.outcome == SKIPPED)

    @property
    def skipped_count(self) -> int:
        return len(self.skipped)


def _classify(node: str, node_type: str, mode: int) -> tuple[str, str]:
    """Check the live value, node lock, plug lock, reference and incoming driver."""
    from maya import cmds

    plug = f"{node}.drawMode"
    try:
        if not cmds.objExists(node):
            return SKIPPED, MISSING
        if cmds.nodeType(node) != node_type:
            return SKIPPED, "node type changed"
        if cmds.getAttr(plug) == mode:
            return UNCHANGED, ""
        if cmds.referenceQuery(node, isNodeReferenced=True):
            return SKIPPED, REFERENCED
        if cmds.lockNode(node, query=True, lock=True)[0] or cmds.getAttr(
            plug, lock=True
        ):
            return SKIPPED, LOCKED
        if cmds.listConnections(plug, source=True, destination=False):
            return SKIPPED, CONNECTED
        if not cmds.getAttr(plug, settable=True):
            return SKIPPED, "attribute is not settable"
    except (RuntimeError, ValueError, TypeError, IndexError):
        return SKIPPED, UNREADABLE
    return APPLIED, ""


def apply_draw_mode(info: PhysicsInfo, target: str, mode: int) -> DrawModeResult:
    """Apply a mode to the model's displayed inventory, checking each live plug."""
    from maya import cmds

    labels = {
        TARGET_BODIES: BODY_DRAW_MODE_LABELS,
        TARGET_JOINTS: JOINT_DRAW_MODE_LABELS,
    }
    if target not in labels or mode not in labels[target]:
        raise ValueError(f"Invalid draw mode {mode} for {target!r}")

    model_root = info.root
    node_type = TYPE_BODY_SHAPE if target == TARGET_BODIES else TYPE_JOINT
    rows = info.bodies if target == TARGET_BODIES else info.joints
    outcomes: list[DrawModeRow] = []
    pending: list[int] = []
    for row in rows:
        if model_root and row.node.startswith(model_root + "|"):
            outcome, reason = _classify(row.node, node_type, mode)
        else:
            outcome, reason = SKIPPED, "outside selected model"
        if outcome == APPLIED:
            pending.append(len(outcomes))
        outcomes.append(DrawModeRow(row.index, row.name, row.node, outcome, reason))

    if pending:
        try:
            if not cmds.undoInfo(query=True, state=True):
                raise RuntimeError("Undo is disabled")
            cmds.undoInfo(openChunk=True, chunkName="Set physics draw mode")
        except RuntimeError:
            for index in pending:
                outcomes[index] = replace(
                    outcomes[index], outcome=SKIPPED, reason=UNDO_UNAVAILABLE
                )
        else:
            try:
                for index in pending:
                    entry = outcomes[index]
                    try:
                        cmds.setAttr(f"{entry.node}.drawMode", mode)
                    except (RuntimeError, ValueError, TypeError) as exc:
                        outcomes[index] = replace(
                            entry, outcome=SKIPPED, reason=str(exc) or FAILED
                        )
            finally:
                cmds.undoInfo(closeChunk=True)

    return DrawModeResult(model_root, target, mode, tuple(outcomes))
