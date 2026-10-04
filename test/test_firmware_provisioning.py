"""Provisioning rejects stale source/artifacts and wrong-board build properties."""

import importlib.util
import json
from pathlib import Path

import pytest


def fixture(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location(
        "provision_firmware", Path(__file__).resolve().parents[1] / "tools/provision-firmware.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    sketch = tmp_path / "firmware/robot_io/sketch"
    sketch.mkdir(parents=True)
    (sketch / "sketch.ino").write_text("void setup() {}")
    monkeypatch.setattr(module, "ROOT", tmp_path)
    monkeypatch.setattr(module, "SKETCH", sketch)
    work = tmp_path / "build"
    output = work / "output"
    output.mkdir(parents=True)
    core = work / "core"
    variant = core / "variants/arduino_ventuno_q_stm32h5f5xx"
    variant.mkdir(parents=True)
    for path in (
        work / "loader.elf",
        work / "remoteocd",
        variant / "flash_sketch.cfg",
        output / "sketch.ino.elf-zsk.bin",
    ):
        path.write_bytes(b"fixture")
    props = {
        "version": "1.0.0",
        "build.variant": variant.name,
        "build.boot_mode": "immediate",
        "build.fqbn": "arduino:zephyr:ventunoq:wait_linux_boot=no",
        "runtime.platform.path": str(core),
        "runtime.tools.remoteocd.path": str(work),
        "upload.artifacts.loader": str(work / "loader.elf"),
        "upload.artifacts.sketch": str(output / "sketch.ino.elf-zsk.bin"),
    }
    (work / "properties.txt").write_text("\n".join(f"{k}={v}" for k, v in props.items()))
    (work / "manifest.json").write_text(json.dumps(module.build_record(work)))
    return module, work, sketch, props


@pytest.mark.parametrize("change", ["source", "artifact", "board", "boot"])
def test_stale_or_wrong_firmware_cannot_be_uploaded(tmp_path, monkeypatch, change):
    module, work, sketch, props = fixture(tmp_path, monkeypatch)
    assert module.verify_build(work)[1] == "upload"
    if change == "source":
        (sketch / "sketch.ino").write_text("changed")
    elif change == "artifact":
        (work / "loader.elf").write_bytes(b"changed")
    else:
        props["build.variant" if change == "board" else "build.boot_mode"] = "wrong"
        (work / "properties.txt").write_text("\n".join(f"{k}={v}" for k, v in props.items()))
    with pytest.raises(ValueError):
        module.verify_build(work)
