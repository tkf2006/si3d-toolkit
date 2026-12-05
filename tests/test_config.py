"""Preflight must not guess missing paths or depend on the caller's directory."""

from si3d.config import load_config, preflight


def test_relative_inputs_resolve_from_declared_project_root(tmp_path, monkeypatch):
    config_dir = tmp_path / "project" / "configs"
    config_dir.mkdir(parents=True)
    input_file = config_dir.parent / "sample.ply"
    input_file.write_text("fixture", encoding="utf-8")
    source = config_dir / "sample.yaml"
    source.write_text("""project_root: ..
task: inspect_dataset
inputs:
  cloud: sample.ply
required_inputs: [cloud]
""", encoding="utf-8")
    monkeypatch.chdir(tmp_path)
    config = load_config(source)
    assert config.path("sample.ply") == input_file.resolve()
    assert preflight(config) == []


def test_unconfigured_input_is_reported(tmp_path):
    source = tmp_path / "sample.yaml"
    source.write_text("""project_root: .
task: rgbd_to_cloud
inputs:
  depth: null
required_inputs: [depth]
""", encoding="utf-8")
    assert preflight(load_config(source)) == ["inputs.depth: not configured"]
