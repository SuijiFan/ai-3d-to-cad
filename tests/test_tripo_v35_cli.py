"""Offline unit tests for the cross-AI headless Tripo 3.5 CLI (tripo_v35.py)."""

from __future__ import annotations

import importlib.util
import io
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

_BUNDLED_TRIPO_V35 = Path(__file__).resolve().parents[1] / "tripo_prod" / "tripo_v35.py"
_EXTERNAL_TRIPO_V35 = Path.home() / ".gemini" / "config" / "skills" / "tripo-3d" / "scripts" / "tripo_v35.py"
TRIPO_V35_PATH = _BUNDLED_TRIPO_V35 if _BUNDLED_TRIPO_V35.is_file() else _EXTERNAL_TRIPO_V35


def _load_tripo_v35():
    if not TRIPO_V35_PATH.is_file():
        raise unittest.SkipTest(f"tripo_v35.py not found at {TRIPO_V35_PATH}")
    spec = importlib.util.spec_from_file_location("tripo_v35", TRIPO_V35_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _assert_raises_msg(exc_type, pattern: str, fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except exc_type as exc:
        if not re.search(pattern, str(exc), re.IGNORECASE):
            raise AssertionError(f"Expected message matching {pattern!r}, got: {exc}") from exc
        return
    raise AssertionError(f"Expected {exc_type.__name__} to be raised")


def test_retired_v25_model_blocked(tmp_path: Path):
    mod = _load_tripo_v35()
    img = tmp_path / "front.png"
    img.write_bytes(b"PNGDATA")
    parser = mod.build_parser()
    args = parser.parse_args(["image", "--image", str(img), "--model", "v2.5-20250123"])
    _assert_raises_msg(mod.GuardrailError, "retired", mod.validate_and_build_generation_payload, "image", args, "file_tok")


def test_h35_quad_and_smart_low_poly_blocked(tmp_path: Path):
    mod = _load_tripo_v35()
    img = tmp_path / "front.png"
    img.write_bytes(b"PNGDATA")
    parser = mod.build_parser()
    args_q = parser.parse_args(["image", "--image", str(img), "--quad"])
    _assert_raises_msg(mod.GuardrailError, "P2-20260801", mod.validate_and_build_generation_payload, "image", args_q, "file_tok")

    args_slp = parser.parse_args(["text", "--prompt", "a mug", "--smart-low-poly"])
    _assert_raises_msg(mod.GuardrailError, "does not support", mod.validate_and_build_generation_payload, "text", args_slp, None)


def test_h35_generate_parts_forces_no_texture_no_pbr(tmp_path: Path):
    mod = _load_tripo_v35()
    img = tmp_path / "front.png"
    img.write_bytes(b"PNGDATA")
    parser = mod.build_parser()

    args = parser.parse_args(["image", "--image", str(img), "--generate-parts"])
    ep, payload, _ = mod.validate_and_build_generation_payload("image", args, "file_tok")
    assert ep == "/generation/image-to-model"
    assert payload["generate_parts"] is True
    assert payload["texture"] is False
    assert payload["pbr"] is False

    args_conflict = parser.parse_args(["image", "--image", str(img), "--generate-parts", "--texture"])
    _assert_raises_msg(
        mod.GuardrailError,
        "texture=false",
        mod.validate_and_build_generation_payload,
        "image",
        args_conflict,
        "file_tok",
    )


def test_h35_face_limit_over_2m_upgrades_detailed(tmp_path: Path):
    mod = _load_tripo_v35()
    img = tmp_path / "front.png"
    img.write_bytes(b"PNGDATA")
    parser = mod.build_parser()
    args = parser.parse_args(["image", "--image", str(img), "--face-limit", "3000000"])
    _, payload, notices = mod.validate_and_build_generation_payload("image", args, "file_tok")
    assert payload["face_limit"] == 3000000
    assert payload["geometry_quality"] == "detailed"
    assert any("detailed" in n for n in notices)


def test_upscale_rejected_on_legacy_models(tmp_path: Path):
    mod = _load_tripo_v35()
    img = tmp_path / "front.png"
    img.write_bytes(b"PNGDATA")
    parser = mod.build_parser()
    args = parser.parse_args(["image", "--image", str(img), "--model", "v3.1-20260211", "--upscale"])
    _assert_raises_msg(
        mod.GuardrailError,
        "only supported on H3.5",
        mod.validate_and_build_generation_payload,
        "image",
        args,
        "file_tok",
    )


def test_multiview_dry_run_view_key_and_delight_and_secret_redaction(tmp_path: Path):
    f_img = tmp_path / "front.png"
    b_img = tmp_path / "back.png"
    f_img.write_bytes(b"FRONT")
    b_img.write_bytes(b"BACK")

    dummy_key = "tsk_" + "test_unit_secret_987654"
    env = os.environ.copy()
    env["TRIPO_API_KEY"] = dummy_key

    proc = subprocess.run(
        [
            sys.executable,
            str(TRIPO_V35_PATH),
            "multiview",
            "--front",
            str(f_img),
            "--back",
            str(b_img),
            "--upscale",
            "--delight",
            "--dry-run",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert dummy_key not in proc.stdout
    assert dummy_key not in proc.stderr
    data = json.loads(proc.stdout)
    assert data["code"] == 0
    assert data["dry_run"] is True
    assert data["credential_stored"] is False
    assert data["url"] == "https://openapi.tripo3d.ai/v3/generation/multiview-to-model"
    p = data["payload"]
    assert p["model"] == "v3.5-20261108"
    assert p["upscale"] is True
    assert p["delight"] is True
    assert p["texture_version"] == "v3.5-20260815"
    assert p["inputs"] == [{"front": "<file_token:front.png>"}, {"back": "<file_token:back.png>"}]


def test_task_json_idempotent_resume_skips_resubmit(tmp_path: Path):
    mod = _load_tripo_v35()
    f_img = tmp_path / "front.png"
    b_img = tmp_path / "back.png"
    f_img.write_bytes(b"FRONT")
    b_img.write_bytes(b"BACK")
    out_glb = tmp_path / "out.glb"
    out_glb.write_bytes(b"GLB_CONTENT")
    task_json = tmp_path / "tripo-task.json"

    parser = mod.build_parser()
    args = parser.parse_args(
        [
            "multiview",
            "--front",
            str(f_img),
            "--back",
            str(b_img),
            "--upscale",
            "--task-json",
            str(task_json),
            "--out",
            str(out_glb),
        ]
    )
    ref_infos = [("front", mod.inspect_input_ref(str(f_img))), ("back", mod.inspect_input_ref(str(b_img)))]
    ref_hashes = {k: v for k, v in ref_infos}
    ep, base_payload, _ = mod.validate_and_build_generation_payload("multiview", args, [{"front": "<x>"}])
    sig = mod._stable_param_signature(ep, base_payload, ref_hashes)

    task_json.write_text(
        json.dumps(
            {
                "task_id": "existing-task-uuid-1234",
                "status": "success",
                "input_signature": sig,
                "glb_path": str(out_glb.resolve()),
                "glb_bytes": out_glb.stat().st_size,
                "glb_sha256": mod.sha256_file(out_glb),
            }
        ),
        encoding="utf-8",
    )

    dummy_key = "tsk_" + "test_unit_secret_987654"
    buf = io.StringIO()
    with (
        mock.patch.dict(os.environ, {"TRIPO_API_KEY": dummy_key}),
        mock.patch.object(mod.TripoV3Client, "create_generation", side_effect=AssertionError("Must not resubmit!")),
        mock.patch.object(mod.TripoV3Client, "wait_for_task", side_effect=AssertionError("Should reuse verified local file!")),
        mock.patch.object(sys, "stdout", buf),
    ):
        rc = mod._execute_generation_task("multiview", args, ref_infos, ref_hashes)

    assert rc == 0
    res = json.loads(buf.getvalue())
    assert res["task_id"] == "existing-task-uuid-1234"
    assert res["reused_local_file"] is True


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_retired_v25_model_blocked(tp)
        print("PASS test_retired_v25_model_blocked")
        test_h35_quad_and_smart_low_poly_blocked(tp)
        print("PASS test_h35_quad_and_smart_low_poly_blocked")
        test_h35_generate_parts_forces_no_texture_no_pbr(tp)
        print("PASS test_h35_generate_parts_forces_no_texture_no_pbr")
        test_h35_face_limit_over_2m_upgrades_detailed(tp)
        print("PASS test_h35_face_limit_over_2m_upgrades_detailed")
        test_upscale_rejected_on_legacy_models(tp)
        print("PASS test_upscale_rejected_on_legacy_models")
        test_multiview_dry_run_view_key_and_delight_and_secret_redaction(tp)
        print("PASS test_multiview_dry_run_view_key_and_delight_and_secret_redaction")
        test_task_json_idempotent_resume_skips_resubmit(tp)
        print("PASS test_task_json_idempotent_resume_skips_resubmit")
