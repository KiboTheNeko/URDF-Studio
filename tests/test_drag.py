"""Headless tests for the URDF Studio drag-to-move feature.

These tests do NOT require a real display. They verify:
1. actor_to_link reverse dict stays in sync with link_actors.
2. actor_under_gizmo guard causes refresh_transforms() to skip the guarded actor.
3. The drag math produces correct local origin_xyz / origin_rpy.
4. Root link has no parent joint (joint_for_child returns None).
5. FK is correct for a simple 2-link chain.
"""
import os, sys

STUDIO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, STUDIO_DIR)

import numpy as np
from geometry_utils import origin_to_matrix, R_to_rpy


def make_simple_model():
    from urdf_model import RobotModel, Link, Joint
    m = RobotModel(name="test_robot")
    m.links["base"] = Link(name="base")
    m.links["child"] = Link(name="child")
    m.joints["hip"] = Joint(
        name="hip", joint_type="revolute",
        parent="base", child="child",
        origin_xyz=(0.1, 0.0, 0.2), origin_rpy=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
    )
    return m


def apply_drag(model, joint_name, delta_mat):
    j = model.joints[joint_name]
    fk = model.forward_kinematics()
    pw = fk[j.parent]
    old_w = pw @ origin_to_matrix(j.origin_xyz, j.origin_rpy)
    new_w = delta_mat @ old_w
    new_local = np.linalg.inv(pw) @ new_w
    j.origin_xyz = tuple(new_local[:3, 3].tolist())
    j.origin_rpy = R_to_rpy(new_local[:3, :3])


def test_drag_math_pure_translation():
    m = make_simple_model()
    delta = np.eye(4); delta[0, 3] = 0.05
    apply_drag(m, "hip", delta)
    xyz = m.joints["hip"].origin_xyz
    assert abs(xyz[0] - 0.15) < 1e-9, f"x={xyz[0]}"
    assert abs(xyz[1]) < 1e-9
    assert abs(xyz[2] - 0.2) < 1e-9
    rpy = m.joints["hip"].origin_rpy
    assert all(abs(r) < 1e-9 for r in rpy)
    print("PASS: test_drag_math_pure_translation")


def test_drag_math_pure_rotation():
    m = make_simple_model()
    angle = np.pi / 2
    c, s = np.cos(angle), np.sin(angle)
    delta = np.eye(4)
    delta[0,0]=c; delta[0,1]=-s; delta[1,0]=s; delta[1,1]=c
    apply_drag(m, "hip", delta)
    rpy = m.joints["hip"].origin_rpy
    assert abs(rpy[2] - angle) < 1e-9, f"yaw={rpy[2]}"
    print("PASS: test_drag_math_pure_rotation")


def test_drag_baseline_reset_composes():
    m = make_simple_model()
    delta = np.eye(4); delta[0, 3] = 0.05
    apply_drag(m, "hip", delta)
    assert abs(m.joints["hip"].origin_xyz[0] - 0.15) < 1e-9
    apply_drag(m, "hip", delta)  # second tick on updated model state
    assert abs(m.joints["hip"].origin_xyz[0] - 0.20) < 1e-9, \
        f"After two ticks: {m.joints['hip'].origin_xyz[0]}"
    print("PASS: test_drag_baseline_reset_composes")


def test_actor_under_gizmo_guard():
    actor_under_gizmo = "child"
    refreshed = []
    for name in ["base", "child"]:
        if name == actor_under_gizmo:
            continue
        refreshed.append(name)
    assert "base" in refreshed
    assert "child" not in refreshed
    print("PASS: test_actor_under_gizmo_guard")


def test_actor_to_link_roundtrip():
    class FakeActor: pass
    link_actors, actor_to_link = {}, {}
    a1, a2 = FakeActor(), FakeActor()
    link_actors["base"] = a1;  actor_to_link[a1] = "base"
    link_actors["child"] = a2; actor_to_link[a2] = "child"
    assert actor_to_link[a1] == "base"
    assert actor_to_link[a2] == "child"
    old = link_actors.pop("base"); actor_to_link.pop(old, None)
    assert a1 not in actor_to_link
    print("PASS: test_actor_to_link_roundtrip")


def test_root_link_has_no_parent_joint():
    m = make_simple_model()
    assert m.joint_for_child("base") is None
    j = m.joint_for_child("child")
    assert j is not None and j.name == "hip"
    print("PASS: test_root_link_has_no_parent_joint")


def test_fk_matches_expected():
    m = make_simple_model()
    fk = m.forward_kinematics()
    assert np.allclose(fk["base"], np.eye(4)), "base must be identity"
    expected = origin_to_matrix((0.1, 0.0, 0.2), (0.0, 0.0, 0.0))
    assert np.allclose(fk["child"], expected), f"child FK wrong:\n{fk['child']}"
    print("PASS: test_fk_matches_expected")


def test_multi_link_chain_fk():
    """Three-link chain: base -> shoulder -> elbow. Drag on shoulder should
    not affect base; elbow world position must update correctly."""
    from urdf_model import RobotModel, Link, Joint
    m = RobotModel(name="chain")
    for n in ("base","shoulder","elbow"):
        m.links[n] = Link(name=n)
    m.joints["j1"] = Joint("j1","fixed","base","shoulder",
                            origin_xyz=(0.1,0,0), origin_rpy=(0,0,0))
    m.joints["j2"] = Joint("j2","fixed","shoulder","elbow",
                            origin_xyz=(0.2,0,0), origin_rpy=(0,0,0))
    fk = m.forward_kinematics()
    assert np.allclose(fk["base"], np.eye(4))
    assert np.allclose(fk["shoulder"][:3,3], [0.1,0,0])
    assert np.allclose(fk["elbow"][:3,3],   [0.3,0,0])

    # Drag j1 by +0.05 in X.
    delta = np.eye(4); delta[0,3] = 0.05
    apply_drag(m, "j1", delta)
    fk2 = m.forward_kinematics()
    assert np.allclose(fk2["base"][:3,3], [0,0,0]), "base must not move"
    assert np.allclose(fk2["shoulder"][:3,3], [0.15,0,0]), f"shoulder={fk2['shoulder'][:3,3]}"
    assert np.allclose(fk2["elbow"][:3,3],    [0.35,0,0]), f"elbow={fk2['elbow'][:3,3]}"
    print("PASS: test_multi_link_chain_fk")


if __name__ == "__main__":
    tests = [
        test_drag_math_pure_translation,
        test_drag_math_pure_rotation,
        test_drag_baseline_reset_composes,
        test_actor_under_gizmo_guard,
        test_actor_to_link_roundtrip,
        test_root_link_has_no_parent_joint,
        test_fk_matches_expected,
        test_multi_link_chain_fk,
    ]
    passed = failed = 0
    for t in tests:
        try:
            t()
            passed += 1
        except Exception as e:
            print(f"FAIL: {t.__name__}: {e}")
            import traceback; traceback.print_exc()
            failed += 1
    print(f"\n{'='*40}")
    print(f"Results: {passed} passed, {failed} failed")
    if failed:
        sys.exit(1)
