#!/usr/bin/env python3
"""Zero-dependency headless Tripo v3 / H3.5 (v3.5-20261108) CLI for all local AI agents.

Supports:
- Credential reuse from TRIPO_API_KEY env var or Blender's encrypted api_key.enc
  without ever printing or storing plaintext keys on disk.
- Official Tripo v3 REST endpoints: balance, upload, text, image, multiview,
  post (segment, complete, decimate, texture, convert), status, wait, download.
- Pre-flight guardrails against retired v2.5 models and incompatible parameter combos.
- Idempotent --task-json resume/polling so retries never double-charge credits.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import mimetypes
import os
from pathlib import Path
import re
import sys
import time
import urllib.error
import urllib.request
import uuid
from typing import Any, Dict, List, Optional, Tuple


DEFAULT_API_BASE = "https://openapi.tripo3d.ai/v3"
DEFAULT_MODEL = "v3.5-20261108"
DEFAULT_TEXTURE_VERSION = "v3.5-20260815"
MAX_UPLOAD_BYTES = 20 * 1024 * 1024  # 20 MB Tripo /v3/files limit
BLENDER_VERSIONS = ("5.3", "5.2", "5.1", "5.0", "4.5", "4.4", "4.3", "4.2")
TERMINAL_STATUSES = {"success", "failed", "cancelled", "banned", "expired"}
RETRY_SAFE_FAILED_STATUSES = {"failed", "cancelled", "banned", "expired"}
RETIRED_MODEL_PREFIXES = ("v2.5", "v2.0", "v1.4", "turbo-v1")

KEY_REDACT_RE = re.compile(r"tsk_[A-Za-z0-9_\-]+")


class TripoCliError(RuntimeError):
    """Base error for tripo_v35 CLI."""


class GuardrailError(TripoCliError):
    """Raised when a parameter combination violates Tripo v3 / H3.5 API rules."""


def redact_secrets(text: str) -> str:
    """Redact any Tripo API key tokens from text before logging or raising."""
    return KEY_REDACT_RE.sub("[REDACTED_KEY]", text or "")


def _blender_addon_dirs() -> List[Path]:
    appdata = os.getenv("APPDATA")
    bases: List[Path] = []
    if appdata:
        bases.append(Path(appdata))
    home_roaming = Path.home() / "AppData" / "Roaming"
    if home_roaming not in bases:
        bases.append(home_roaming)

    dirs: List[Path] = []
    for base in bases:
        for ver in BLENDER_VERSIONS:
            dirs.append(base / "Blender Foundation" / "Blender" / ver / "scripts" / "addons" / "tripo-3d-for-blender")
    return dirs


def decrypt_blender_api_key(enc_path: Path) -> str:
    """Decrypt Tripo Blender addon's XOR+SHA256 api_key.enc in memory only."""
    machine_id = f"{os.getenv('COMPUTERNAME', '')}{os.getenv('USERNAME', '')}"
    if not machine_id:
        machine_id = "default_key"
    key = hashlib.sha256(machine_id.encode("utf-8")).digest()
    encoded_data = enc_path.read_bytes().strip()
    encrypted_data = base64.b64decode(encoded_data)
    decrypted = bytearray(b ^ key[i % len(key)] for i, b in enumerate(encrypted_data))
    api_key = decrypted.decode("utf-8").strip()
    if not api_key.startswith("tsk_"):
        raise TripoCliError(f"Decrypted credential from {enc_path} does not start with 'tsk_'.")
    return api_key


def load_tripo_api_key() -> Tuple[str, str]:
    """Load Tripo API key from TRIPO_API_KEY env var or Blender's api_key.enc."""
    env_key = (os.getenv("TRIPO_API_KEY") or "").strip()
    if env_key:
        if not env_key.startswith("tsk_"):
            raise TripoCliError("TRIPO_API_KEY environment variable must start with 'tsk_'.")
        return env_key, "env:TRIPO_API_KEY"

    for addon_dir in _blender_addon_dirs():
        enc_path = addon_dir / "api_key.enc"
        if enc_path.is_file():
            api_key = decrypt_blender_api_key(enc_path)
            return api_key, f"blender_enc:{enc_path.parent.parent.parent.parent.name}"

    raise TripoCliError(
        "No Tripo API credential found. Set TRIPO_API_KEY or configure api_key.enc in Blender's tripo-3d-for-blender addon."
    )


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


class TripoV3Client:
    """Minimal stdlib HTTP client for Tripo OpenAPI v3."""

    def __init__(self, api_key: str, base_url: Optional[str] = None, timeout_sec: float = 60.0):
        self.api_key = api_key
        self.base_url = (base_url or os.getenv("TRIPO_API_BASE") or DEFAULT_API_BASE).rstrip("/")
        self.timeout_sec = timeout_sec

    def _request_json(
        self,
        method: str,
        endpoint: str,
        payload: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        url = f"{self.base_url}{endpoint}"
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Accept": "application/json",
            "User-Agent": "tripo-v35-cli/1.0",
        }
        data: Optional[bytes] = None
        if payload is not None:
            data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            headers["Content-Type"] = "application/json"

        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_sec) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
        except urllib.error.HTTPError as e:
            err_body = redact_secrets(e.read().decode("utf-8", errors="replace"))
            raise TripoCliError(f"HTTP {e.code} on {method} {endpoint}: {err_body}") from None
        except urllib.error.URLError as e:
            raise TripoCliError(f"Network error on {method} {endpoint}: {redact_secrets(str(e.reason))}") from None

        try:
            parsed = json.loads(raw)
        except json.JSONDecodeError:
            raise TripoCliError(f"Non-JSON response from {endpoint}: {redact_secrets(raw[:500])}") from None

        if isinstance(parsed, dict) and parsed.get("code", 0) != 0:
            raise TripoCliError(f"Tripo API error on {endpoint}: {redact_secrets(json.dumps(parsed, ensure_ascii=False))}")
        return parsed

    def upload_file(self, file_path: Path) -> str:
        if not file_path.is_file():
            raise FileNotFoundError(f"Upload file not found: {file_path}")
        size = file_path.stat().st_size
        if size > MAX_UPLOAD_BYTES:
            raise GuardrailError(f"File exceeds 20 MB Tripo /v3/files limit ({size} bytes): {file_path}")

        ctype, _ = mimetypes.guess_type(str(file_path))
        if not ctype:
            ctype = "application/octet-stream"
        boundary = f"----TripoBoundary{uuid.uuid4().hex}"
        file_bytes = file_path.read_bytes()

        body = bytearray()
        body.extend(f"--{boundary}\r\n".encode("utf-8"))
        body.extend(
            f'Content-Disposition: form-data; name="file"; filename="{file_path.name}"\r\n'.encode("utf-8")
        )
        body.extend(f"Content-Type: {ctype}\r\n\r\n".encode("utf-8"))
        body.extend(file_bytes)
        body.extend(f"\r\n--{boundary}--\r\n".encode("utf-8"))

        url = f"{self.base_url}/files"
        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": f"multipart/form-data; boundary={boundary}",
            "Accept": "application/json",
            "User-Agent": "tripo-v35-cli/1.0",
        }
        req = urllib.request.Request(url, data=bytes(body), headers=headers, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=max(self.timeout_sec, 120.0)) as resp:
                raw = resp.read().decode("utf-8", errors="replace")
        except urllib.error.HTTPError as e:
            err_body = redact_secrets(e.read().decode("utf-8", errors="replace"))
            raise TripoCliError(f"HTTP {e.code} on POST /files: {err_body}") from None
        except urllib.error.URLError as e:
            raise TripoCliError(f"Network error on POST /files: {redact_secrets(str(e.reason))}") from None

        parsed = json.loads(raw)
        if parsed.get("code", 0) != 0 or "file_token" not in parsed.get("data", {}):
            raise TripoCliError(f"Unexpected /files response: {redact_secrets(raw)}")
        return str(parsed["data"]["file_token"])

    def get_balance(self) -> Dict[str, Any]:
        return self._request_json("GET", "/account/balance")

    def get_task(self, task_id: str) -> Dict[str, Any]:
        return self._request_json("GET", f"/tasks/{task_id}")

    def create_generation(self, endpoint: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        return self._request_json("POST", endpoint, payload=payload)

    def wait_for_task(self, task_id: str, timeout_sec: float = 900.0, quiet: bool = False) -> Dict[str, Any]:
        start = time.monotonic()
        interval = 2.0
        while True:
            resp = self.get_task(task_id)
            data = resp.get("data", {})
            status = str(data.get("status", "")).lower()
            progress = data.get("progress", 0)
            left = data.get("running_left_time")
            if not quiet:
                left_txt = f", est {left}s" if left is not None else ""
                print(f"[tripo_v35] task={task_id} status={status} progress={progress}%{left_txt}", file=sys.stderr)
            if status in TERMINAL_STATUSES:
                return resp
            if time.monotonic() - start >= timeout_sec:
                raise TripoCliError(f"Timed out waiting for task {task_id} after {timeout_sec}s (last status={status}).")
            if isinstance(left, (int, float)) and left > 0:
                interval = max(2.0, min(15.0, float(left) * 0.5))
            else:
                interval = min(10.0, interval * 1.5)
            time.sleep(interval)

    @staticmethod
    def download_signed_url(url: str, dest: Path, timeout_sec: float = 180.0) -> Tuple[int, str]:
        """Download signed output URL WITHOUT sending Authorization header."""
        dest.parent.mkdir(parents=True, exist_ok=True)
        req = urllib.request.Request(url, headers={"User-Agent": "tripo-v35-cli/1.0"}, method="GET")
        tmp_dest = dest.with_suffix(dest.suffix + ".part")
        h = hashlib.sha256()
        total = 0
        try:
            with urllib.request.urlopen(req, timeout=timeout_sec) as resp, tmp_dest.open("wb") as out_f:
                while True:
                    chunk = resp.read(256 * 1024)
                    if not chunk:
                        break
                    out_f.write(chunk)
                    h.update(chunk)
                    total += len(chunk)
        except urllib.error.HTTPError as e:
            if tmp_dest.exists():
                tmp_dest.unlink(missing_ok=True)
            raise TripoCliError(f"HTTP {e.code} downloading asset URL") from None
        except urllib.error.URLError as e:
            if tmp_dest.exists():
                tmp_dest.unlink(missing_ok=True)
            raise TripoCliError(f"Network error downloading asset URL: {redact_secrets(str(e.reason))}") from None

        os.replace(tmp_dest, dest)
        return total, h.hexdigest()


def _looks_like_local_path(value: str) -> bool:
    if value.startswith(("http://", "https://", "file_")):
        return False
    if re.match(r"^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$", value, re.IGNORECASE):
        return False
    if any(sep in value for sep in ("/", "\\", ":")):
        return True
    ext = Path(value).suffix.lower()
    return ext in {".png", ".jpg", ".jpeg", ".webp", ".bmp", ".glb", ".gltf", ".obj", ".stl", ".fbx"}


def inspect_input_ref(value: str) -> Dict[str, Any]:
    """Validate input reference and compute local sha256 without uploading."""
    if value.startswith(("http://", "https://")):
        return {"kind": "url", "value": value, "sha256": None}
    p = Path(value)
    if p.is_file():
        size = p.stat().st_size
        if size > MAX_UPLOAD_BYTES:
            raise GuardrailError(f"File exceeds 20 MB Tripo /v3/files limit ({size} bytes): {p}")
        return {"kind": "local_file", "path": str(p.resolve()), "name": p.name, "sha256": sha256_file(p)}
    if _looks_like_local_path(value):
        raise FileNotFoundError(f"Input file not found: {value}")
    return {"kind": "token_or_task", "value": value, "sha256": None}


def materialize_input_ref(info: Dict[str, Any], client: Optional[TripoV3Client], dry_run: bool) -> str:
    if info["kind"] in ("url", "token_or_task"):
        return str(info["value"])
    if dry_run:
        return f"<file_token:{info['name']}>"
    assert client is not None
    return client.upload_file(Path(info["path"]))


def validate_and_build_generation_payload(
    mode: str,
    args: argparse.Namespace,
    resolved_inputs: Any,
) -> Tuple[str, Dict[str, Any], List[str]]:
    """Apply Tripo 3.5 (H3.5) guardrails and build a valid v3 JSON payload."""
    notices: List[str] = []
    model = str(args.model)
    model_lower = model.lower()

    if any(model_lower.startswith(pfx) for pfx in RETIRED_MODEL_PREFIXES):
        raise GuardrailError(
            f"Model '{model}' is retired as of 2026-12-01 and returns HTTP 400. "
            f"Use '{DEFAULT_MODEL}' (H3.5 high-poly) or 'P2-20260801' (native quad low-poly)."
        )

    is_h35 = model_lower.startswith("v3.5")
    payload: Dict[str, Any] = {"model": model}

    if mode == "text":
        endpoint = "/generation/text-to-model"
        if not (args.prompt or "").strip():
            raise GuardrailError("--prompt cannot be empty for text generation.")
        payload["prompt"] = args.prompt.strip()
        if getattr(args, "negative_prompt", None):
            payload["negative_prompt"] = args.negative_prompt
    elif mode == "image":
        endpoint = "/generation/image-to-model"
        payload["input"] = resolved_inputs
    elif mode == "multiview":
        endpoint = "/generation/multiview-to-model"
        payload["inputs"] = resolved_inputs
    else:
        raise ValueError(f"Unsupported generation mode: {mode}")

    # H3.5 topology constraints
    if is_h35 and (getattr(args, "quad", False) or getattr(args, "smart_low_poly", False)):
        raise GuardrailError(
            f"H3.5 ('{model}') does not support --quad or --smart-low-poly. "
            "Use '--model P2-20260801 --quad' for native quad low-poly, or run 'tripo_prod optimize --quad-remesh' afterwards."
        )
    if getattr(args, "quad", False):
        payload["quad"] = True
    if getattr(args, "smart_low_poly", False):
        payload["smart_low_poly"] = True

    # Upscale guardrail
    upscale = getattr(args, "upscale", None)
    if upscale is True:
        if not is_h35:
            raise GuardrailError(
                f"--upscale is only supported on H3.5 ('{DEFAULT_MODEL}'). Passing upscale=true on '{model}' returns HTTP 400."
            )
        payload["upscale"] = True
    elif upscale is False and is_h35:
        payload["upscale"] = False

    # Geometry quality & face limit
    geo_q = getattr(args, "geometry_quality", None)
    face_limit = getattr(args, "face_limit", None)
    if face_limit is not None:
        if face_limit < 1000 or face_limit > 5000000:
            raise GuardrailError(f"--face-limit must be between 1000 and 5000000 (got {face_limit}).")
        if face_limit > 2000000 and not is_h35:
            raise GuardrailError(f"--face-limit > 2000000 is only supported on H3.5 ('{DEFAULT_MODEL}').")
        if face_limit > 2000000 and geo_q != "detailed":
            geo_q = "detailed"
            notices.append("Auto-upgraded geometry_quality='detailed' because face_limit > 2,000,000 (H3.5 Ultra limit: 5M).")
        payload["face_limit"] = int(face_limit)
    if geo_q is not None:
        payload["geometry_quality"] = geo_q

    # generate_parts mutual exclusion with texture/pbr
    generate_parts = bool(getattr(args, "generate_parts", False))
    texture = getattr(args, "texture", None)
    pbr = getattr(args, "pbr", None)
    delight = getattr(args, "delight", None)

    if generate_parts:
        if texture is True or pbr is True:
            raise GuardrailError(
                "--generate-parts requires texture=false and pbr=false. Remove --texture/--pbr or pass --no-texture --no-pbr."
            )
        if delight is True:
            raise GuardrailError("--delight cannot be combined with --generate-parts (textures are disabled).")
        payload["generate_parts"] = True
        payload["texture"] = False
        payload["pbr"] = False
        notices.append("generate_parts=True forced texture=False and pbr=False.")
    else:
        if texture is not None:
            payload["texture"] = bool(texture)
        if pbr is not None:
            payload["pbr"] = bool(pbr)

    # Texture quality, version & delight
    tex_q = getattr(args, "texture_quality", None)
    tex_v = getattr(args, "texture_version", None)
    if delight is not None:
        if payload.get("texture") is False:
            raise GuardrailError("--delight requires texturing to be enabled (texture != false).")
        payload["delight"] = bool(delight)
        payload["texture_version"] = tex_v or DEFAULT_TEXTURE_VERSION
    elif tex_v is not None:
        payload["texture_version"] = tex_v

    if tex_q is not None:
        payload["texture_quality"] = tex_q

    # Image / multiview optional fields
    for key in (
        "enable_image_autofix",
        "texture_alignment",
        "orientation",
        "style",
        "auto_size",
        "model_seed",
        "texture_seed",
        "image_seed",
        "export_orientation",
    ):
        val = getattr(args, key, None)
        if val is not None:
            payload[key] = val

    return endpoint, payload, notices


def _stable_param_signature(endpoint: str, payload: Dict[str, Any], ref_hashes: Dict[str, Any]) -> Dict[str, Any]:
    sig_payload = {
        k: v
        for k, v in payload.items()
        if k not in ("input", "inputs")
    }
    return {
        "endpoint": endpoint,
        "parameters": sig_payload,
        "references": ref_hashes,
    }


def _load_task_json(path: Path) -> Optional[Dict[str, Any]]:
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _save_task_json(path: Path, data: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _pick_primary_model_url(output: Dict[str, Any]) -> Tuple[Optional[str], str]:
    for key in ("pbr_model", "model", "model_url", "base_model"):
        val = output.get(key)
        if isinstance(val, str) and val.startswith(("http://", "https://")):
            return val, key
    return None, ""


def _ext_from_url(url: str, default_ext: str = ".glb") -> str:
    clean = url.split("?")[0]
    ext = Path(clean).suffix
    return ext if ext else default_ext


def download_task_outputs(
    client: TripoV3Client,
    task_resp: Dict[str, Any],
    out_file: Optional[Path],
    out_dir: Optional[Path],
    download_all: bool = False,
) -> Dict[str, Any]:
    data = task_resp.get("data", {})
    task_id = str(data.get("task_id", ""))
    output = data.get("output") or {}
    if not isinstance(output, dict) or not output:
        raise TripoCliError(
            f"Task {task_id} has no downloadable output (files_expired={data.get('files_expired')})."
        )

    primary_url, primary_key = _pick_primary_model_url(output)
    downloaded: Dict[str, Any] = {}

    if primary_url:
        if out_file is not None:
            dest = out_file
        elif out_dir is not None:
            dest = out_dir / f"{task_id}_{primary_key}{_ext_from_url(primary_url)}"
        else:
            dest = Path.cwd() / f"{task_id}_{primary_key}{_ext_from_url(primary_url)}"
        nbytes, digest = client.download_signed_url(primary_url, dest)
        downloaded["primary_key"] = primary_key
        downloaded["glb_path"] = str(dest.resolve())
        downloaded["glb_bytes"] = nbytes
        downloaded["glb_sha256"] = digest

    if download_all:
        base_dir = out_dir if out_dir is not None else (out_file.parent if out_file is not None else Path.cwd())
        extra: Dict[str, Any] = {}
        for k in ("model", "pbr_model", "base_model", "rendered_image"):
            u = output.get(k)
            if not isinstance(u, str) or not u.startswith(("http://", "https://")):
                continue
            if k == primary_key and out_file is not None:
                continue
            default_ext = ".jpg" if k == "rendered_image" else ".glb"
            dpath = base_dir / f"{task_id}_{k}{_ext_from_url(u, default_ext)}"
            nb, dg = client.download_signed_url(u, dpath)
            extra[k] = {"path": str(dpath.resolve()), "bytes": nb, "sha256": dg}
        downloaded["extras"] = extra

    return downloaded


def _cmd_balance(args: argparse.Namespace) -> int:
    api_key, source = load_tripo_api_key()
    client = TripoV3Client(api_key)
    resp = client.get_balance()
    out = {
        "code": 0,
        "credential_source": source,
        "credential_stored": False,
        "balance": resp.get("data", resp),
    }
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 0


def _execute_generation_task(
    mode: str,
    args: argparse.Namespace,
    ref_infos: Any,
    ref_hashes: Dict[str, Any],
) -> int:
    api_key, cred_source = load_tripo_api_key()
    dry_run = bool(getattr(args, "dry_run", False))
    client = None if dry_run else TripoV3Client(api_key)

    # First run guardrails with placeholder or inspected tokens before uploading!
    placeholder = (
        None
        if mode == "text"
        else ("<placeholder>" if mode == "image" else [{"front": "<placeholder>"}])
    )
    endpoint, base_payload, notices = validate_and_build_generation_payload(mode, args, placeholder)
    for n in notices:
        print(f"[tripo_v35] NOTICE: {n}", file=sys.stderr)

    signature = _stable_param_signature(endpoint, base_payload, ref_hashes)
    task_json_path = Path(args.task_json).resolve() if getattr(args, "task_json", None) else None

    existing_task_id: Optional[str] = None
    existing_record: Optional[Dict[str, Any]] = None
    if task_json_path and not getattr(args, "force_new", False):
        existing_record = _load_task_json(task_json_path)
        if existing_record and existing_record.get("task_id"):
            old_status = str(existing_record.get("status", "")).lower()
            if old_status not in RETRY_SAFE_FAILED_STATUSES:
                old_sig = existing_record.get("input_signature")
                if old_sig != signature:
                    raise GuardrailError(
                        f"Task ledger {task_json_path} already holds active/completed task {existing_record['task_id']} "
                        "with different parameters/inputs. Pass a new --task-json path or --force-new to submit a new task."
                    )
                existing_task_id = str(existing_record["task_id"])
                print(
                    f"[tripo_v35] Idempotent resume: reusing task_id={existing_task_id} from {task_json_path}",
                    file=sys.stderr,
                )

    if dry_run:
        if mode == "image":
            dry_inputs = materialize_input_ref(ref_infos, None, dry_run=True)
        elif mode == "multiview":
            dry_inputs = [{k: materialize_input_ref(info, None, dry_run=True)} for k, info in ref_infos]
        else:
            dry_inputs = None
        endpoint, dry_payload, _ = validate_and_build_generation_payload(mode, args, dry_inputs)
        out = {
            "code": 0,
            "dry_run": True,
            "credential_source": cred_source,
            "credential_stored": False,
            "url": f"{DEFAULT_API_BASE}{endpoint}",
            "payload": dry_payload,
            "input_signature": signature,
            "reused_task_id": existing_task_id,
        }
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return 0

    assert client is not None
    task_id = existing_task_id
    submitted_payload = base_payload
    if task_id is None:
        if mode == "image":
            real_inputs = materialize_input_ref(ref_infos, client, dry_run=False)
        elif mode == "multiview":
            real_inputs = [{k: materialize_input_ref(info, client, dry_run=False)} for k, info in ref_infos]
        else:
            real_inputs = None
        endpoint, submitted_payload, _ = validate_and_build_generation_payload(mode, args, real_inputs)
        create_resp = client.create_generation(endpoint, submitted_payload)
        task_id = str(create_resp["data"]["task_id"])

    ledger: Dict[str, Any] = {
        "stage": "submitted",
        "updated_unix": time.time(),
        "credential_source": cred_source,
        "credential_stored": False,
        "endpoint": endpoint,
        "parameters": signature["parameters"],
        "references": ref_hashes,
        "input_signature": signature,
        "task_id": task_id,
        "status": existing_record.get("status", "queued") if existing_record else "queued",
        "files_expire_warning": "Tripo v3 retains generated URLs for 7 days; keep local downloads.",
    }
    if task_json_path:
        _save_task_json(task_json_path, ledger)

    out_file = Path(args.out) if getattr(args, "out", None) else None
    out_dir = Path(args.out_dir) if getattr(args, "out_dir", None) else None
    should_wait = bool(getattr(args, "wait", False) or out_file is not None or out_dir is not None)

    if not should_wait:
        print(json.dumps({"code": 0, "task_id": task_id, "status": ledger["status"], "credential_stored": False}, indent=2))
        return 0

    # Fast-path: if task-json already recorded a completed task with verified local file, return directly
    if existing_task_id and existing_record and str(existing_record.get("status", "")).lower() == "success":
        existing_glb = existing_record.get("glb_path")
        existing_sha = existing_record.get("glb_sha256")
        if (
            existing_glb
            and existing_sha
            and Path(existing_glb).is_file()
            and sha256_file(Path(existing_glb)) == existing_sha
            and not getattr(args, "download_all", False)
            and (out_file is None or Path(existing_glb).resolve() == out_file.resolve())
        ):
            print(
                json.dumps(
                    {
                        "code": 0,
                        "task_id": existing_task_id,
                        "status": "success",
                        "credential_stored": False,
                        "glb_path": existing_glb,
                        "glb_bytes": existing_record.get("glb_bytes"),
                        "glb_sha256": existing_sha,
                        "reused_local_file": True,
                    },
                    ensure_ascii=False,
                    indent=2,
                )
            )
            return 0

    task_resp = client.wait_for_task(task_id, timeout_sec=float(getattr(args, "timeout", 900.0)), quiet=bool(args.quiet))
    tdata = task_resp.get("data", {})
    final_status = str(tdata.get("status", "")).lower()
    ledger["status"] = final_status
    ledger["progress"] = tdata.get("progress")
    ledger["files_expired"] = tdata.get("files_expired")
    ledger["files_expire_at"] = tdata.get("files_expire_at")
    ledger["updated_unix"] = time.time()

    if final_status != "success":
        ledger["stage"] = "failed"
        ledger["error"] = tdata.get("error_msg") or tdata.get("message") or final_status
        if task_json_path:
            _save_task_json(task_json_path, ledger)
        raise TripoCliError(f"Task {task_id} ended with status={final_status}: {ledger['error']}")

    dl_info: Dict[str, Any] = {}
    if out_file is not None or out_dir is not None or getattr(args, "download_all", False):
        # Skip re-download if existing record already has verified local file
        existing_glb = existing_record.get("glb_path") if existing_record else None
        existing_sha = existing_record.get("glb_sha256") if existing_record else None
        if (
            existing_glb
            and existing_sha
            and Path(existing_glb).is_file()
            and sha256_file(Path(existing_glb)) == existing_sha
            and not getattr(args, "download_all", False)
            and (out_file is None or Path(existing_glb).resolve() == out_file.resolve())
        ):
            dl_info = {
                "glb_path": existing_glb,
                "glb_bytes": existing_record.get("glb_bytes"),
                "glb_sha256": existing_sha,
                "reused_local_file": True,
            }
        else:
            dl_info = download_task_outputs(
                client,
                task_resp,
                out_file=out_file,
                out_dir=out_dir,
                download_all=bool(getattr(args, "download_all", False)),
            )
        ledger.update(dl_info)

    ledger["stage"] = "complete"
    ledger["updated_unix"] = time.time()
    if task_json_path:
        _save_task_json(task_json_path, ledger)

    print(
        json.dumps(
            {
                "code": 0,
                "task_id": task_id,
                "status": final_status,
                "credential_stored": False,
                **dl_info,
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


def _cmd_text(args: argparse.Namespace) -> int:
    return _execute_generation_task("text", args, None, {})


def _cmd_image(args: argparse.Namespace) -> int:
    info = inspect_input_ref(args.image)
    return _execute_generation_task("image", args, info, {"front_or_single": info})


def _cmd_multiview(args: argparse.Namespace) -> int:
    views: List[Tuple[str, Dict[str, Any]]] = []
    ref_hashes: Dict[str, Any] = {}
    for key in ("front", "left", "back", "right"):
        val = getattr(args, key, None)
        if val:
            info = inspect_input_ref(val)
            views.append((key, info))
            ref_hashes[key] = info
    if len(views) < 2:
        raise GuardrailError("multiview requires --front plus at least one of --left / --back / --right (2 to 4 views).")
    return _execute_generation_task("multiview", args, views, ref_hashes)


def _cmd_status(args: argparse.Namespace) -> int:
    api_key, _ = load_tripo_api_key()
    client = TripoV3Client(api_key)
    resp = client.get_task(args.task_id)
    print(json.dumps(resp, ensure_ascii=False, indent=2))
    return 0


def _cmd_wait(args: argparse.Namespace) -> int:
    api_key, _ = load_tripo_api_key()
    client = TripoV3Client(api_key)
    resp = client.wait_for_task(args.task_id, timeout_sec=float(args.timeout), quiet=bool(args.quiet))
    print(json.dumps(resp, ensure_ascii=False, indent=2))
    return 0 if str(resp.get("data", {}).get("status", "")).lower() == "success" else 1


def _cmd_download(args: argparse.Namespace) -> int:
    api_key, _ = load_tripo_api_key()
    client = TripoV3Client(api_key)
    resp = client.get_task(args.task_id)
    status = str(resp.get("data", {}).get("status", "")).lower()
    if status != "success":
        raise TripoCliError(f"Task {args.task_id} status is '{status}', cannot download.")
    dl = download_task_outputs(
        client,
        resp,
        out_file=Path(args.out) if args.out else None,
        out_dir=Path(args.out_dir) if args.out_dir else None,
        download_all=bool(args.download_all),
    )
    print(json.dumps({"code": 0, "task_id": args.task_id, **dl}, ensure_ascii=False, indent=2))
    return 0


def _cmd_post(args: argparse.Namespace) -> int:
    api_key, cred_source = load_tripo_api_key()
    dry_run = bool(args.dry_run)
    client = None if dry_run else TripoV3Client(api_key)
    op = args.post_op
    payload: Dict[str, Any] = {"original_model_task_id": args.task_id}

    if op == "segment":
        endpoint = "/mesh/segment"
    elif op == "complete":
        endpoint = "/mesh/complete"
        if args.part_names:
            payload["part_names"] = [p.strip() for p in args.part_names.split(",") if p.strip()]
    elif op == "decimate":
        endpoint = "/mesh/decimate"
        if args.face_limit is not None:
            payload["face_limit"] = int(args.face_limit)
        if args.quad:
            payload["quad"] = True
    elif op == "texture":
        endpoint = "/models/texture"
        if args.texture_quality:
            payload["texture_quality"] = args.texture_quality
        if args.texture_version:
            payload["texture_version"] = args.texture_version
        elif args.delight is not None:
            payload["texture_version"] = DEFAULT_TEXTURE_VERSION
        if args.delight is not None:
            payload["delight"] = bool(args.delight)
        if args.pbr is not None:
            payload["pbr"] = bool(args.pbr)
        if args.texture_alignment:
            payload["texture_alignment"] = args.texture_alignment
        if args.texture_seed is not None:
            payload["texture_seed"] = int(args.texture_seed)
        if args.prompt:
            payload["text_prompt"] = args.prompt
        if args.image:
            info = inspect_input_ref(args.image)
            payload["image_prompt"] = materialize_input_ref(info, client, dry_run=dry_run)
    elif op == "convert":
        endpoint = "/models/convert"
        payload["format"] = args.format
        if args.quad:
            payload["quad"] = True
        if args.force_symmetry:
            payload["force_symmetry"] = True
        if args.face_limit is not None:
            payload["face_limit"] = int(args.face_limit)
        if args.flatten_bottom:
            payload["flatten_bottom"] = True
        if args.pivot_to_center_bottom:
            payload["pivot_to_center_bottom"] = True
        if args.pack_uv:
            payload["pack_uv"] = True
        if args.export_vertex_colors:
            payload["export_vertex_colors"] = True
        if args.texture_size is not None:
            payload["texture_size"] = int(args.texture_size)
        if args.texture_format:
            payload["texture_format"] = args.texture_format
        if args.export_orientation:
            payload["export_orientation"] = args.export_orientation
    else:
        raise ValueError(f"Unknown post operation: {op}")

    if dry_run:
        print(
            json.dumps(
                {
                    "code": 0,
                    "dry_run": True,
                    "credential_source": cred_source,
                    "credential_stored": False,
                    "url": f"{DEFAULT_API_BASE}{endpoint}",
                    "payload": payload,
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 0

    assert client is not None
    create_resp = client.create_generation(endpoint, payload)
    new_task_id = str(create_resp["data"]["task_id"])
    out_file = Path(args.out) if args.out else None
    out_dir = Path(args.out_dir) if args.out_dir else None
    if not (args.wait or out_file or out_dir):
        print(json.dumps({"code": 0, "task_id": new_task_id, "credential_stored": False}, indent=2))
        return 0

    task_resp = client.wait_for_task(new_task_id, timeout_sec=float(args.timeout), quiet=bool(args.quiet))
    tdata = task_resp.get("data", {})
    if str(tdata.get("status", "")).lower() != "success":
        raise TripoCliError(f"Post task {new_task_id} failed: {tdata}")
    dl = download_task_outputs(client, task_resp, out_file=out_file, out_dir=out_dir, download_all=bool(args.download_all))
    print(json.dumps({"code": 0, "task_id": new_task_id, "status": "success", **dl}, ensure_ascii=False, indent=2))
    return 0


def _add_common_gen_args(p: argparse.ArgumentParser, is_text: bool = False) -> None:
    p.add_argument("--model", default=DEFAULT_MODEL, help=f"Tripo model ID (default: {DEFAULT_MODEL}; P2-20260801 for quad low-poly)")
    p.add_argument("--face-limit", type=int, default=None, help="Max triangle count (H3.5: up to 2M standard, 5M detailed)")
    p.add_argument("--geometry-quality", choices=["standard", "detailed"], default=None)
    p.add_argument("--texture", action=argparse.BooleanOptionalAction, default=None, help="Enable/disable texturing")
    p.add_argument("--pbr", action=argparse.BooleanOptionalAction, default=None, help="Enable/disable PBR maps")
    p.add_argument("--texture-quality", choices=["fast", "standard", "detailed", "extreme"], default=None)
    p.add_argument("--texture-version", default=None, help=f"Texture engine version (e.g. {DEFAULT_TEXTURE_VERSION})")
    p.add_argument("--delight", action=argparse.BooleanOptionalAction, default=None, help="Strip baked lighting/shadows (Texture v3.5+)")
    p.add_argument("--generate-parts", action="store_true", default=False, help="Generate segmented parts (requires no texture/pbr)")
    p.add_argument("--quad", action="store_true", default=False, help="Quad mesh (not supported on H3.5; use P2-20260801)")
    p.add_argument("--smart-low-poly", action="store_true", default=False, help="Smart low-poly (not supported on H3.5)")
    p.add_argument("--auto-size", action=argparse.BooleanOptionalAction, default=None)
    p.add_argument("--model-seed", type=int, default=None)
    p.add_argument("--texture-seed", type=int, default=None)
    p.add_argument("--export-orientation", default=None)
    if not is_text:
        p.add_argument("--upscale", action=argparse.BooleanOptionalAction, default=None, help="Upscale low-res inputs (H3.5 only)")
        p.add_argument("--enable-image-autofix", action=argparse.BooleanOptionalAction, default=None)
        p.add_argument("--texture-alignment", choices=["original_image", "geometry"], default=None)
        p.add_argument("--orientation", choices=["default", "align_image"], default=None)
    else:
        p.add_argument("--image-seed", type=int, default=None)
        p.add_argument("--negative-prompt", default=None)
    p.add_argument("--style", default=None)
    p.add_argument("--task-json", default=None, help="Idempotent task ledger JSON path")
    p.add_argument("--force-new", action="store_true", default=False, help="Ignore existing task-json and submit new task")
    p.add_argument("--wait", action="store_true", default=False, help="Poll until completion")
    p.add_argument("--out", default=None, help="Output file path (.glb); implies --wait")
    p.add_argument("--out-dir", default=None, help="Output directory; implies --wait")
    p.add_argument("--download-all", action="store_true", default=False, help="Download model, base_model, pbr_model, rendered_image")
    p.add_argument("--timeout", type=float, default=900.0)
    p.add_argument("--quiet", action="store_true", default=False)
    p.add_argument("--dry-run", action="store_true", default=False, help="Validate credentials, files, and guardrails without submitting")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="tripo_v35.py",
        description="Zero-dependency headless Tripo v3 / H3.5 (v3.5-20261108) CLI for all local AI agents",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_bal = sub.add_parser("balance", help="Check Tripo account balance (0 credits)")
    p_bal.set_defaults(func=_cmd_balance)

    p_txt = sub.add_parser("text", help="Text-to-3D via POST /v3/generation/text-to-model")
    p_txt.add_argument("--prompt", required=True)
    _add_common_gen_args(p_txt, is_text=True)
    p_txt.set_defaults(func=_cmd_text)

    p_img = sub.add_parser("image", help="Image-to-3D via POST /v3/generation/image-to-model")
    p_img.add_argument("--image", required=True, help="Local image path, HTTPS URL, file_token, or task_id")
    _add_common_gen_args(p_img, is_text=False)
    p_img.set_defaults(func=_cmd_image)

    p_mv = sub.add_parser("multiview", help="2-4 view Image-to-3D via POST /v3/generation/multiview-to-model")
    p_mv.add_argument("--front", required=True, help="Front view (required)")
    p_mv.add_argument("--left", default=None)
    p_mv.add_argument("--back", default=None)
    p_mv.add_argument("--right", default=None)
    _add_common_gen_args(p_mv, is_text=False)
    p_mv.set_defaults(func=_cmd_multiview)

    p_st = sub.add_parser("status", help="Query task status via GET /v3/tasks/{task_id}")
    p_st.add_argument("task_id")
    p_st.set_defaults(func=_cmd_status)

    p_wt = sub.add_parser("wait", help="Poll task until terminal state")
    p_wt.add_argument("task_id")
    p_wt.add_argument("--timeout", type=float, default=900.0)
    p_wt.add_argument("--quiet", action="store_true", default=False)
    p_wt.set_defaults(func=_cmd_wait)

    p_dl = sub.add_parser("download", help="Download outputs for a completed task_id (no Authorization on signed URL)")
    p_dl.add_argument("task_id")
    p_dl.add_argument("--out", default=None)
    p_dl.add_argument("--out-dir", default=None)
    p_dl.add_argument("--download-all", action="store_true", default=False)
    p_dl.set_defaults(func=_cmd_download)

    p_post = sub.add_parser("post", help="Cloud mesh/texture/convert post-processing via Tripo v3 API")
    post_sub = p_post.add_subparsers(dest="post_op", required=True)

    for op_name in ("segment", "complete", "decimate", "texture", "convert"):
        sp = post_sub.add_parser(op_name)
        sp.add_argument("--task-id", required=True, help="Original model task_id")
        if op_name == "complete":
            sp.add_argument("--part-names", default=None, help="Comma-separated part names to complete")
        if op_name in ("decimate", "convert"):
            sp.add_argument("--face-limit", type=int, default=None)
            sp.add_argument("--quad", action="store_true", default=False)
        if op_name == "texture":
            sp.add_argument("--texture-quality", choices=["fast", "standard", "detailed", "extreme"], default=None)
            sp.add_argument("--texture-version", default=None)
            sp.add_argument("--delight", action=argparse.BooleanOptionalAction, default=None)
            sp.add_argument("--pbr", action=argparse.BooleanOptionalAction, default=None)
            sp.add_argument("--texture-alignment", choices=["original_image", "geometry"], default=None)
            sp.add_argument("--texture-seed", type=int, default=None)
            sp.add_argument("--prompt", default=None)
            sp.add_argument("--image", default=None)
        if op_name == "convert":
            sp.add_argument("--format", required=True, choices=["GLTF", "USDZ", "FBX", "OBJ", "STL", "3MF"])
            sp.add_argument("--force-symmetry", action="store_true", default=False)
            sp.add_argument("--flatten-bottom", action="store_true", default=False)
            sp.add_argument("--pivot-to-center-bottom", action="store_true", default=False)
            sp.add_argument("--pack-uv", action="store_true", default=False)
            sp.add_argument("--export-vertex-colors", action="store_true", default=False)
            sp.add_argument("--texture-size", type=int, default=None)
            sp.add_argument("--texture-format", default=None)
            sp.add_argument("--export-orientation", default=None)
        sp.add_argument("--wait", action="store_true", default=False)
        sp.add_argument("--out", default=None)
        sp.add_argument("--out-dir", default=None)
        sp.add_argument("--download-all", action="store_true", default=False)
        sp.add_argument("--timeout", type=float, default=900.0)
        sp.add_argument("--quiet", action="store_true", default=False)
        sp.add_argument("--dry-run", action="store_true", default=False)
        sp.set_defaults(func=_cmd_post)

    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except (TripoCliError, FileNotFoundError, ValueError) as e:
        print(f"[tripo_v35] ERROR: {redact_secrets(str(e))}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
