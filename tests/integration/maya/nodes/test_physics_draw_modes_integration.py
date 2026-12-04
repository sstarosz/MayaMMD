"""
test_physics_draw_modes_integration.py

Integration tests for the model-wide ``drawMode`` batch writer
(``mmd.maya.physics_draw_modes``) inside Maya.

The tests build hand-made PMX-shaped models — a ``pmxRigidBodyNode`` solver with
solver-wired ``pmxRigidBodyShape`` bodies and ``pmxRigidBodyJoint`` joints — so
they need no PMX file or built ``.mll`` beyond the plugin that registers the node
types.

Covered:
- one body batch writes every body and leaves joints alone;
- one joint batch writes every joint and leaves bodies alone;
- a second model is untouched by the first model's batch;
- a locked node is skipped and named while the rest are written;
- one undo restores the whole batch, and redo applies it again;
- container visibility (the Rigid Bodies / Joints toggles) never changes.
"""

from pathlib import Path
from tempfile import TemporaryDirectory

from maya import cmds

from mmd.maya.physics_draw_modes import (
    LOCKED,
    REFERENCED,
    TARGET_BODIES,
    TARGET_JOINTS,
    apply_draw_mode,
)
from mmd.maya.rigid_body_info import read_physics
from tests.integration.test_helpers import (
    assert_eq,
    setup_test_environment,
)

_TYPE_SOLVER = "pmxRigidBodyNode"
_TYPE_BODY = "pmxRigidBodyShape"
_TYPE_JOINT = "pmxRigidBodyJoint"


def _model(
    name: str,
    body_modes: tuple[int, ...] = (0, 0, 0),
    joint_modes: tuple[int, ...] = (0, 0),
) -> tuple[str, list[str], list[str]]:
    """Build a model root with a solver and solver-wired bodies/joints.

    The wiring mirrors what ``pmxRigidBody`` / ``pmxRigidBodyConstraint``
    create: ``shape.solver`` into ``solver.bodyShapes[]``, ``shape.body`` into
    ``solver.bodies[]``, and the joint's ``solver`` / ``joint`` into the two
    joint arrays.  Container visibility starts as Bodies visible / Joints
    hidden so a write that touches it is visible in the assertions.
    """
    root = cmds.createNode("transform", name=f"{name}_Root")
    physics = cmds.createNode("transform", name=f"{name}_RigidBodies", parent=root)
    solver = cmds.createNode(
        _TYPE_SOLVER, name=f"{name}_RigidBodySolver", parent=physics
    )
    bodies = cmds.createNode("transform", name=f"{name}_Bodies", parent=physics)
    joints = cmds.createNode("transform", name=f"{name}_Joints", parent=physics)
    cmds.setAttr(f"{bodies}.visibility", True)
    cmds.setAttr(f"{joints}.visibility", False)

    shapes: list[str] = []
    for index, mode in enumerate(body_modes):
        guide = cmds.createNode("transform", name=f"{name}_body{index}", parent=bodies)
        shape = cmds.createNode(
            _TYPE_BODY, name=f"{name}_body{index}Shape", parent=guide
        )
        cmds.setAttr(f"{shape}.bodyNameLocal", f"{name}_body{index}", type="string")
        cmds.setAttr(f"{shape}.bodyNameUniversal", f"{name}_body{index}", type="string")
        cmds.setAttr(f"{shape}.bodyEnabled", True)
        cmds.setAttr(f"{shape}.drawMode", mode)
        cmds.connectAttr(f"{shape}.solver", f"{solver}.bodyShapes[{index}]")
        cmds.connectAttr(f"{shape}.body", f"{solver}.bodies[{index}]")
        shapes.append(shape)

    joint_nodes: list[str] = []
    for index, mode in enumerate(joint_modes):
        guide = cmds.createNode("transform", name=f"{name}_joint{index}", parent=joints)
        joint = cmds.createNode(
            _TYPE_JOINT, name=f"{name}_joint{index}Node", parent=guide
        )
        cmds.setAttr(f"{joint}.jointNameLocal", f"{name}_joint{index}", type="string")
        cmds.setAttr(
            f"{joint}.jointNameUniversal", f"{name}_joint{index}", type="string"
        )
        cmds.setAttr(f"{joint}.jointRestTranslate", 0.0, 0.0, 0.0, type="double3")
        cmds.setAttr(f"{joint}.jointRestRotate", 0.0, 0.0, 0.0, type="double3")
        cmds.setAttr(f"{joint}.drawMode", mode)
        body_a = shapes[index % len(shapes)]
        body_b = shapes[(index + 1) % len(shapes)]
        cmds.connectAttr(f"{body_a}.message", f"{joint}.jointBodyA")
        cmds.connectAttr(f"{body_b}.message", f"{joint}.jointBodyB")
        cmds.connectAttr(f"{joint}.solver", f"{solver}.jointShapes[{index}]")
        cmds.connectAttr(f"{joint}.joint", f"{solver}.joints[{index}]")
        joint_nodes.append(joint)

    return cmds.ls(root, long=True)[0], shapes, joint_nodes


def _modes(nodes: list[str]) -> list[int]:
    """The current ``drawMode`` of every node, in the given order."""
    return [int(cmds.getAttr(f"{node}.drawMode")) for node in nodes]


def test_body_batch_writes_every_body_and_is_one_undo():
    """Every body gets the mode; joints and visibility are untouched; one undo."""
    setup_test_environment()
    root, shapes, joints = _model("Miku", (0, 1, 2), (2, 0))

    result = apply_draw_mode(read_physics(root), TARGET_BODIES, 3)

    assert_eq(result.applied_count, 3, "all bodies written")
    assert_eq(result.unchanged_count, 0, "no body was already at the target")
    assert_eq(result.skipped_count, 0, "no body skipped")
    assert_eq(_modes(shapes), [3, 3, 3], "every body holds the new mode")
    assert_eq(_modes(joints), [2, 0], "joints keep their own modes")
    assert_eq(cmds.getAttr("Miku_Bodies.visibility"), True, "bodies stay visible")
    assert_eq(cmds.getAttr("Miku_Joints.visibility"), False, "joints stay hidden")

    cmds.undo()
    assert_eq(_modes(shapes), [0, 1, 2], "one undo restores every body")
    cmds.redo()
    assert_eq(_modes(shapes), [3, 3, 3], "redo applies the batch again")
    return True


def test_short_model_name_resolves_to_batch_scope():
    """A short root name yields a canonical snapshot accepted by the writer."""
    setup_test_environment()
    root, shapes, _joints = _model("ShortName", (0, 1), (0,))
    info = read_physics(root.rsplit("|", 1)[-1])
    assert_eq(info.root, root, "snapshot root is a full DAG path")
    result = apply_draw_mode(info, TARGET_BODIES, 3)
    assert_eq(result.applied_count, 2, "short-root snapshot targets both bodies")
    assert_eq(result.skipped_count, 0)
    assert_eq(_modes(shapes), [3, 3])
    cmds.undo()
    assert_eq(_modes(shapes), [0, 1], "the batch still restores individual values")
    return True


def test_joint_batch_writes_every_joint():
    """The joint target writes every joint in one chunk and leaves bodies alone."""
    setup_test_environment()
    root, shapes, joints = _model("Miku", (1, 1, 1), (0, 1))

    result = apply_draw_mode(read_physics(root), TARGET_JOINTS, 2)

    assert_eq(result.applied_count, 2, "both joints written")
    assert_eq(result.skipped_count, 0, "no joint skipped")
    assert_eq(_modes(joints), [2, 2], "every joint holds the new mode")
    assert_eq(_modes(shapes), [1, 1, 1], "bodies keep their own modes")

    cmds.undo()
    assert_eq(_modes(joints), [0, 1], "one undo restores every joint")
    cmds.redo()
    assert_eq(_modes(joints), [2, 2], "redo applies the joint batch again")
    return True


def test_only_the_requested_model_changes():
    """A batch on one model never reaches another model's nodes."""
    setup_test_environment()
    root_a, shapes_a, joints_a = _model("Miku", (0, 0), (0,))
    _root_b, shapes_b, joints_b = _model("Rin", (1, 1), (1,))

    result = apply_draw_mode(read_physics(root_a), TARGET_BODIES, 3)

    assert_eq(result.applied_count, 2, "both of the first model's bodies written")
    assert_eq(result.skipped_count, 0, "no node skipped")
    assert_eq(_modes(shapes_a), [3, 3], "the requested model changed")
    assert_eq(_modes(joints_a), [0], "its joints did not")
    assert_eq(_modes(shapes_b), [1, 1], "the other model's bodies did not")
    assert_eq(_modes(joints_b), [1], "the other model's joints did not")

    cmds.undo()
    assert_eq(_modes(shapes_a), [0, 0], "one undo restores only the batch")
    assert_eq(_modes(shapes_b), [1, 1], "the other model is still untouched")
    return True


def test_locked_node_is_skipped_and_named():
    """Both a locked shape and a locked plug are skipped in a partial edit."""
    setup_test_environment()
    root, shapes, _joints = _model("Miku", (0, 0, 0, 1), (0,))
    locked = shapes[1]
    cmds.setAttr(f"{locked}.drawMode", lock=True)
    cmds.lockNode(shapes[3], lock=True)

    result = apply_draw_mode(read_physics(root), TARGET_BODIES, 2)

    assert_eq(result.applied_count, 2, "the writable bodies changed")
    assert_eq(result.skipped_count, 2, "both locks were respected")
    assert_eq(result.skipped[0].name, "Miku_body1", "the skipped node is named")
    assert_eq(result.skipped[0].reason, LOCKED, "the skip reason is locked")
    assert_eq(result.skipped[1].reason, LOCKED, "the node lock is reported")
    assert_eq(_modes(shapes), [2, 0, 2, 1], "the locked bodies kept their values")
    assert_eq(cmds.getAttr(f"{shapes[0]}.drawMode"), 2, "first body written")
    assert_eq(cmds.getAttr(f"{shapes[2]}.drawMode"), 2, "third body written")

    cmds.undo()
    assert_eq(_modes(shapes), [0, 0, 0, 1], "one undo restores both written bodies")
    cmds.redo()
    assert_eq(_modes(shapes), [2, 0, 2, 1], "redo reapplies only the writable ones")
    return True


def test_nested_model_has_separate_display_inventory():
    """A nested model with a cross-model solver connection retains its modes."""
    setup_test_environment()
    outer, outer_shapes, _ = _model("Miku", (1, 2), (0,))
    inner, inner_shapes, _ = _model("Rin", (0, 0), (2,))
    cmds.parent(inner, outer)
    roots = [outer, outer + inner]
    cmds.connectAttr(f"{inner_shapes[0]}.solver", "Miku_RigidBodySolver.bodyShapes[3]")

    info = read_physics(outer, model_roots=roots)
    assert_eq([row.draw_mode for row in info.bodies], [1, 2])
    result = apply_draw_mode(info, TARGET_BODIES, 3)
    assert_eq(result.applied_count, 2)
    assert_eq(_modes(outer_shapes), [3, 3])
    assert_eq(_modes(inner_shapes), [0, 0])
    return True


def test_referenced_bodies_keep_their_values():
    """The batch leaves a referenced model free of reference edits."""
    setup_test_environment()
    with TemporaryDirectory() as temp:
        path = (Path(temp) / "model.ma").as_posix()
        _model("Rin", (0, 1), (0,))
        cmds.file(rename=path)
        cmds.file(save=True, type="mayaAscii")
        setup_test_environment()
        cmds.file(path, reference=True, namespace="rig")
        try:
            reference = cmds.referenceQuery("rig:Rin_Root", referenceNode=True)
            edits = cmds.referenceQuery(reference, editStrings=True)
            result = apply_draw_mode(read_physics("|rig:Rin_Root"), TARGET_BODIES, 2)
            assert_eq([row.reason for row in result.skipped], [REFERENCED, REFERENCED])
            assert_eq(_modes(["rig:Rin_body0Shape", "rig:Rin_body1Shape"]), [0, 1])
            assert_eq(cmds.referenceQuery(reference, editStrings=True), edits)
        finally:
            setup_test_environment()
    return True


_TESTS = [
    (
        "Body Draw Mode Batch (one undo, visibility untouched)",
        test_body_batch_writes_every_body_and_is_one_undo,
    ),
    ("Joint Draw Mode Batch", test_joint_batch_writes_every_joint),
    (
        "Short Model Name Resolves To Batch Scope",
        test_short_model_name_resolves_to_batch_scope,
    ),
    (
        "Nested Models Keep Separate Draw Modes",
        test_nested_model_has_separate_display_inventory,
    ),
    (
        "Referenced Draw Modes Keep Their Values",
        test_referenced_bodies_keep_their_values,
    ),
    ("Draw Mode Batch Only Touches Its Model", test_only_the_requested_model_changes),
    (
        "Locked Draw Mode Node Is Skipped And Named",
        test_locked_node_is_skipped_and_named,
    ),
]
