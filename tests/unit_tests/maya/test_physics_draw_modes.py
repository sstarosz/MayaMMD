"""Fake-scene tests for the model-wide ``drawMode`` batch writer."""

from __future__ import annotations

import unittest
from unittest.mock import patch

from tests.unit_tests.maya.maya_stub import install_maya_stub

install_maya_stub(profile="headless")

from maya import cmds

from mmd.maya import physics_draw_modes as pdm
from mmd.maya.rigid_body_info import JointInfo, PhysicsInfo, RigidBodyInfo

ROOT = "|Miku_Root"

_BODY = "|Miku_Root|Miku_RigidBodies|{name}|pmxRigidBodyShape{index}"
_JOINT = "|Miku_Root|Miku_RigidBodies|{name}|pmxRigidBodyJoint{index}"


def _body(index: int, name: str, mode: int = 0) -> RigidBodyInfo:
    return RigidBodyInfo(
        index=index,
        node=_BODY.format(index=index + 1, name=name),
        name_local=name,
        draw_mode=mode,
    )


def _joint(index: int, name: str, mode: int = 0) -> JointInfo:
    return JointInfo(
        index=index,
        node=_JOINT.format(index=index + 1, name=name),
        name_local=name,
        draw_mode=mode,
    )


def _info(
    bodies: tuple[RigidBodyInfo, ...] = (),
    joints: tuple[JointInfo, ...] = (),
) -> PhysicsInfo:
    return PhysicsInfo(root=ROOT, bodies=bodies, joints=joints)


class _FakeScene:
    """Just enough Maya for the writer: values, locks, links and undo calls."""

    def __init__(self) -> None:
        self.nodes: set[str] = set()
        self.values: dict[str, int] = {}
        self.locked: set[str] = set()
        self.connected: set[str] = set()
        self.referenced: set[str] = set()
        self.unreadable: set[str] = set()
        self.fail: set[str] = set()
        self.undo_open_error = False
        self.writes: list[tuple[str, int]] = []
        self.undo_calls: list[dict[str, object]] = []

    def add(self, node: str, mode: int = 0) -> str:
        self.nodes.add(node)
        self.values[node] = mode
        return node

    # ── cmds stand-ins ────────────────────────────────────────────────────

    def obj_exists(self, node: str) -> bool:
        return node in self.nodes

    def get_attr(self, plug: str, **kwargs: object) -> object:
        node = plug.rpartition(".")[0]
        if kwargs.get("lock"):
            return node in self.locked
        if kwargs.get("settable"):
            return node not in self.locked and node not in self.connected
        if node in self.unreadable or node not in self.values:
            raise RuntimeError(f"Cannot read {plug}")
        return self.values[node]

    def set_attr(self, plug: str, value: int) -> None:
        node = plug.rpartition(".")[0]
        if node in self.fail:
            raise RuntimeError(f"Cannot write {plug}")
        self.values[node] = int(value)
        self.writes.append((node, int(value)))

    def list_connections(self, plug: str, **_kwargs: object) -> list[str]:
        node = plug.rpartition(".")[0]
        return [f"{node}.source"] if node in self.connected else []

    def reference_query(self, node: str, **_kwargs: object) -> bool:
        return node in self.referenced

    def undo_info(self, **kwargs: object) -> bool | None:
        if kwargs.get("query"):
            return True
        if self.undo_open_error and kwargs.get("openChunk"):
            raise RuntimeError("Undo queue is disabled")
        self.undo_calls.append(dict(kwargs))
        return None


class _BatchTest(unittest.TestCase):
    def setUp(self) -> None:
        self.scene = _FakeScene()

    def apply(
        self,
        info: PhysicsInfo,
        target: str = pdm.TARGET_BODIES,
        mode: int = 1,
    ) -> pdm.DrawModeResult:
        with (
            patch.object(
                cmds,
                "nodeType",
                return_value=pdm.TYPE_BODY_SHAPE
                if target == pdm.TARGET_BODIES
                else pdm.TYPE_JOINT,
            ),
            patch.object(cmds, "lockNode", return_value=[False]),
            patch.object(cmds, "objExists", side_effect=self.scene.obj_exists),
            patch.object(cmds, "getAttr", side_effect=self.scene.get_attr),
            patch.object(cmds, "setAttr", side_effect=self.scene.set_attr),
            patch.object(
                cmds, "listConnections", side_effect=self.scene.list_connections
            ),
            patch.object(
                cmds, "referenceQuery", side_effect=self.scene.reference_query
            ),
            patch.object(cmds, "undoInfo", side_effect=self.scene.undo_info),
        ):
            return pdm.apply_draw_mode(info, target, mode)


class TestApply(_BatchTest):
    def test_applies_one_mode_to_every_body_in_pmx_order(self) -> None:
        bodies = tuple(_body(index, f"body{index}") for index in (4, 0, 2))
        for body in bodies:
            self.scene.add(body.node, mode=0)

        result = self.apply(_info(bodies), mode=3)

        self.assertEqual([row.index for row in result.rows], [4, 0, 2])
        self.assertEqual(result.applied_count, 3)
        self.assertEqual(result.unchanged_count, 0)
        self.assertEqual(result.skipped_count, 0)

        self.assertEqual(self.scene.writes, [(body.node, 3) for body in bodies])
        self.assertEqual(
            self.scene.undo_calls,
            [
                {"openChunk": True, "chunkName": "Set physics draw mode"},
                {"closeChunk": True},
            ],
        )

    def test_writes_only_the_draw_mode_attribute(self) -> None:
        body = _body(0, "hip")
        self.scene.add(body.node, mode=0)

        self.apply(_info((body,)), mode=1)

        self.assertEqual(self.scene.writes, [(body.node, 1)])

    def test_already_at_target_changes_nothing_and_opens_no_chunk(self) -> None:
        bodies = tuple(_body(index, f"body{index}", mode=2) for index in range(3))
        for body in bodies:
            self.scene.add(body.node, mode=2)

        result = self.apply(_info(bodies), mode=2)

        self.assertEqual(result.applied_count, 0)
        self.assertEqual(result.unchanged_count, 3)

        self.assertEqual(self.scene.writes, [])
        self.assertEqual(self.scene.undo_calls, [])

    def test_partially_applied_counts_split(self) -> None:
        first = _body(0, "hip", mode=1)
        second = _body(1, "hair", mode=2)
        for body in (first, second):
            self.scene.add(body.node, mode=body.draw_mode)

        result = self.apply(_info((first, second)), mode=1)

        self.assertEqual(
            [row.label for row in result.rows if row.outcome == pdm.APPLIED], ["hair"]
        )
        self.assertEqual(
            [row.label for row in result.rows if row.outcome == pdm.UNCHANGED], ["hip"]
        )
        self.assertEqual(self.scene.writes, [(second.node, 1)])

    def test_joint_batch_leaves_bodies_alone(self) -> None:
        body = _body(0, "hip", mode=0)
        joint = _joint(0, "link", mode=0)
        self.scene.add(body.node, mode=0)
        self.scene.add(joint.node, mode=0)

        result = self.apply(_info((body,), (joint,)), pdm.TARGET_JOINTS, mode=2)

        self.assertEqual([row.label for row in result.rows], ["link"])
        self.assertEqual(self.scene.writes, [(joint.node, 2)])
        self.assertEqual(self.scene.values[body.node], 0)


class TestClassification(_BatchTest):
    def _scene_with_one_of_each(self) -> PhysicsInfo:
        missing = _body(0, "missing", mode=0)
        locked = _body(1, "locked", mode=0)
        connected = _body(2, "connected", mode=0)
        referenced = _body(3, "referenced", mode=0)
        unreadable = _body(4, "unreadable", mode=0)
        applied = _body(5, "applied", mode=0)
        for body in (locked, connected, referenced, unreadable, applied):
            self.scene.add(body.node, mode=0)
        self.scene.locked.add(locked.node)
        self.scene.connected.add(connected.node)
        self.scene.referenced.add(referenced.node)
        self.scene.unreadable.add(unreadable.node)
        return _info((missing, locked, connected, referenced, unreadable, applied))

    def test_every_skip_reason_is_classified(self) -> None:
        result = self.apply(self._scene_with_one_of_each(), mode=2)

        reasons = {row.label: row.reason for row in result.skipped}
        self.assertEqual(
            reasons,
            {
                "missing": pdm.MISSING,
                "locked": pdm.LOCKED,
                "connected": pdm.CONNECTED,
                "referenced": pdm.REFERENCED,
                "unreadable": pdm.UNREADABLE,
            },
        )
        self.assertEqual(
            [row.label for row in result.rows if row.outcome == pdm.APPLIED],
            ["applied"],
        )
        self.assertEqual(result.skipped_count, 5)
        self.assertEqual(result.unchanged_count, 0)
        self.assertEqual(self.scene.writes, [(_body(5, "applied").node, 2)])

    def test_referenced_node_at_target_is_reported_unchanged(self) -> None:
        body = _body(0, "referenced", mode=2)
        self.scene.add(body.node, mode=2)
        self.scene.referenced.add(body.node)

        result = self.apply(_info((body,)), mode=2)

        self.assertEqual(result.unchanged_count, 1)
        self.assertEqual(result.skipped_count, 0)


class TestUndoGrouping(_BatchTest):
    def test_failed_write_still_closes_the_chunk(self) -> None:
        good = _body(0, "good", mode=0)
        bad = _body(1, "bad", mode=0)
        for body in (good, bad):
            self.scene.add(body.node, mode=0)
        self.scene.fail.add(bad.node)

        result = self.apply(_info((good, bad)), mode=1)

        self.assertEqual(
            [row.label for row in result.rows if row.outcome == pdm.APPLIED], ["good"]
        )
        self.assertEqual([row.label for row in result.skipped], ["bad"])
        self.assertIn("Cannot write", result.skipped[0].reason)
        self.assertEqual(
            self.scene.undo_calls,
            [
                {"openChunk": True, "chunkName": "Set physics draw mode"},
                {"closeChunk": True},
            ],
        )

        self.assertEqual(self.scene.values[good.node], 1)
        self.assertEqual(self.scene.values[bad.node], 0)

    def test_unavailable_undo_queue_skips_writes(self) -> None:
        body = _body(0, "hip", mode=0)
        self.scene.add(body.node, mode=0)
        self.scene.undo_open_error = True

        result = self.apply(_info((body,)), mode=1)

        self.assertEqual(result.applied_count, 0)
        self.assertEqual(result.skipped[0].reason, pdm.UNDO_UNAVAILABLE)
        self.assertEqual(self.scene.undo_calls, [])
        self.assertEqual(self.scene.values[body.node], 0)


class TestValidation(_BatchTest):
    def test_unknown_target_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            self.apply(_info(), target="meshes")

    def test_body_mode_outside_the_body_enum_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            self.apply(_info(), pdm.TARGET_BODIES, mode=4)

    def test_joint_mode_outside_the_joint_enum_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            self.apply(_info(), pdm.TARGET_JOINTS, mode=3)

    def test_model_without_rows_returns_an_empty_result(self) -> None:
        result = self.apply(_info(), mode=1)

        self.assertEqual(result.rows, ())


if __name__ == "__main__":
    unittest.main()
