from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from sci_sim.cli import main
from sci_sim.teleop.diagnostics import CollisionTracker
from sci_sim.teleop.eef_controller import EEFController
from sci_sim.teleop.input import RawInput
from sci_sim.teleop.mapping import ControlState, InputMapper, MappedInput


def test_four_arm_buttons_wrap_once_per_press_and_preserve_initial_arm():
    mapper = InputMapper(arm_count=4, active_arm=1)
    for _ in range(11):
        assert mapper.update(RawInput(), .05).active_arm == 1
    for expected in (2, 3, 0, 1):
        assert mapper.update(RawInput(buttons=frozenset({"Y"})), .05).active_arm == expected
        assert mapper.update(RawInput(buttons=frozenset({"Y"})), .05).active_arm == expected
        mapper.update(RawInput(), .05)
    for expected in (0, 3, 2, 1):
        assert mapper.update(RawInput(buttons=frozenset({"X"})), .05).active_arm == expected
        mapper.update(RawInput(), .05)


def _four_arm_env():
    agents = []
    for i in range(4):
        robot = SimpleNamespace(
            get_qpos=lambda i=i: np.array([[i, i + .5]]),
            get_active_joints=lambda: [SimpleNamespace(name="j0"), SimpleNamespace(name="j1")],
            pose=SimpleNamespace(p=np.array([[i, 0, 0]]), q=np.array([[1, 0, 0, 0]])),
        )
        agents.append(SimpleNamespace(
            robot=robot, arm_joint_names=["j0", "j1"],
            tcp=SimpleNamespace(pose=SimpleNamespace(
                p=np.array([[i, 0, 1]]), q=np.array([[1, 0, 0, 0]]),
            )),
        ))
    return SimpleNamespace(
        agent=SimpleNamespace(agents=agents, agents_dict=dict(enumerate(agents))),
        station_tasks=["slide_cleaning", "spin_coating"],
        origins=[np.array([-2, 0, 0]), np.zeros(3)],
        active_index=0,
    )


def test_switch_to_coating_uses_its_frame_and_preserves_other_arm_commands():
    env = _four_arm_env()
    controller = EEFController(env)
    controller.target_joints[0] = np.array([.1, .6])
    controller.gripper_values[0] = .37
    controller.set_active_arm(3)
    assert controller.agent is env.agent.agents[3]
    assert controller.station_index == 1
    np.testing.assert_allclose(controller.target_world_pose().p, [3, 0, 1])
    controller._update_gripper(
        MappedInput(active_arm=3, state=ControlState.NORMAL, close_gripper=True), .25,
    )
    action = controller.action()
    np.testing.assert_allclose(action[0], [.1, .6, .37])
    np.testing.assert_allclose(action[3], [3, 3.5, .2])
    controller.set_active_arm(0)
    np.testing.assert_allclose(controller.action()[3], action[3])
    assert env.active_index == 0
    assert controller.status_dict()["station_task"] == "slide_cleaning"


def test_collision_diagnostics_include_coating_arms_and_distinct_robot_names():
    entities = [object() for _ in range(4)]
    bodies = [SimpleNamespace(entity=e, name=f"robot{i}/finger") for i, e in enumerate(entities)]
    fixture = SimpleNamespace(entity=object(), name="fixture")
    contacts = [
        SimpleNamespace(bodies=[body, fixture], points=[SimpleNamespace(impulse=[.1, 0, 0])])
        for body in bodies
    ]
    agents = [SimpleNamespace(robot=SimpleNamespace(
        get_links=lambda body=body: [SimpleNamespace(_bodies=[body])],
    )) for body in bodies]
    env = SimpleNamespace(
        agent=SimpleNamespace(agents=agents), active_agents=agents[:2],
        scene=SimpleNamespace(px=SimpleNamespace(timestep=1 / 240), get_contacts=lambda: contacts),
    )
    tracker = CollisionTracker()
    events = tracker.update(env)
    assert len(events) == 4
    assert len({(event.body_a, event.body_b) for event in events}) == 4
    assert tracker.update(env) == []


@pytest.mark.parametrize("args", [["--task", "film"], ["--layout", "film_line"]])
def test_xbox_cli_loads_interactive_four_arm_line(monkeypatch, args):
    env = Mock()
    factory = Mock(return_value=env)
    session = Mock(return_value={})
    monkeypatch.setattr("sci_sim.cli.make_env", factory)
    monkeypatch.setattr("sci_sim.teleop.session.run_xbox", session)
    monkeypatch.setattr("sci_sim.teleop.input.XboxInput.require_dependency", lambda: None)
    assert main(["xbox", *args]) == 0
    task, config = factory.call_args.args
    assert task == "slide_cleaning"
    assert config.layout == "film_line"
    assert config.interactive
    env.reset.assert_called_once()
    env.close.assert_called_once()
