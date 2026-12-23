"""Exercise launch selection without a running simulator or a ROS graph."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext


@pytest.fixture
def owl(tmp_path, monkeypatch):
    src = Path(__file__).resolve().parents[1] / "launch/owl_harmonic.launch.py"
    spec = spec_from_file_location("owl_harmonic", src)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    config = tmp_path / "config"
    model = tmp_path / "models/rmf_owl/guarded.sdf"
    model.parent.mkdir(parents=True)
    model.touch()
    for name, data in [
        ("gbplanner/uav/rmf_owl/planner_control_interface_config.yaml", {"init_motion": []}),
        ("sim/uav/uav_controller.yaml", {"uav_controller": {"ros__parameters": {
            key: 1.0 for key in ("goal_tolerance", "goal_yaw_tolerance", "odometry_timeout",
                                 "path_topic", "stop_topic")}}}),
        ("rviz/ui.rviz", {"Panels": ["owl"], "Visualization Manager": {"Views": {"Current": {}}}}),
    ]:
        path = config / name
        path.parent.mkdir(exist_ok=True, parents=True)
        path.write_text(yaml.safe_dump(data))
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(tmp_path))
    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    monkeypatch.setattr(module, "IncludeLaunchDescription", lambda source, **kw: dict(kw["launch_arguments"]))
    return module


def setup_scene(owl, **options):
    context = LaunchContext()
    context.launch_configurations.update(options)
    for arg in owl.generate_launch_description().entities[:-1]:
        arg.execute(context)
    return owl._launch_owl(context)


def test_owl_handoff_and_tilt_guards(owl):
    for scene in ("default", "forest_trail"):
        sim, _, pci = setup_scene(owl, scene=scene)
        assert sim["model"].endswith("/models/rmf_owl/guarded.sdf")
        settings = pci["parameters"][0]
        assert settings["goal_speed_tolerance"] == 0.1
        assert settings["tilt_limit_rad"] == pytest.approx(0.5235987756)


def test_legacy_overlay_requires_rebuild_only_for_local_sim(owl):
    sim, _, _ = setup_scene(owl)
    Path(sim["model"]).unlink()
    with pytest.raises(RuntimeError, match="Rebuild"):
        setup_scene(owl)
    external, _, _ = setup_scene(owl, start_sim="false")
    assert "model" not in external


def test_forest_does_not_change_default(owl):
    default, planner, _ = setup_scene(owl)
    sim, forest, _ = setup_scene(owl, scene="forest_trail")
    assert "world" not in default and "sim_name" not in default
    assert sim["world"].endswith("/worlds/forest_trail.sdf")
    assert sim["sim_name"] == "forest_trail"
    assert (sim["x"], sim["y"], sim["z"]) == ("2.0", "26.0", "1.5")
    base = planner["parameters"]
    selected = forest["parameters"]
    assert base[:-1] == selected[:-1]
    assert not any(k.startswith("BoundedSpaceParams") for k in base[-1])
    assert "pointcloud_queue_size" not in base[-1]
    assert setup_scene(owl, scene="forest_trail")[2]["parameters"][0]["integrated_cloud_timeout"] == 1.5
    assert selected[-1] == {**base[-1],
                            "pointcloud_queue_size": 1,
                            "BoundedSpaceParams.Global.min_val": [-29.0, -33.0, -0.5],
                            "BoundedSpaceParams.Global.max_val": [29.0, 33.0, 2.0]}


def test_single_forest_display_and_cleanup(owl, monkeypatch):
    monkeypatch.setattr(owl, "OnShutdown", lambda on_shutdown: on_shutdown[0])
    monkeypatch.setattr(owl, "RegisterEventHandler", lambda action: action)
    sim, _, _, cleanup, rviz = setup_scene(owl, scene="forest_trail", rviz="true")
    path = Path(rviz["arguments"][1])
    try:
        assert sim["start_rviz"] == "false" and rviz["executable"] == "rviz2"
        config = yaml.safe_load(path.read_text())
        assert config["Panels"] == ["owl"]
        view = config["Visualization Manager"]["Views"]["Current"]
        assert view["Focal Point"] == {"X": 0.0, "Y": 0.0, "Z": 0.0}
    finally:
        cleanup.execute(LaunchContext())
    assert not path.exists()
    assert len(setup_scene(owl, scene="forest_trail", rviz="true", start_sim="false")) == 3
