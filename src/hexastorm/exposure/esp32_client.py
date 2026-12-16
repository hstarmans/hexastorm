import getpass
import http.cookiejar
import json
import logging
import os
import sys
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

from ..config import DEFAULT_LANE_CALIBRATION, PlatformConfig

logger = logging.getLogger(__name__)


def normalize_esp32_url(url: str) -> str:
    """Normalize a controller URL or host/IP string into an HTTP(S) base URL."""
    cleaned = str(url).strip().rstrip("/")
    if not cleaned:
        raise ValueError("ESP32 URL must not be empty")
    if not cleaned.startswith(("http://", "https://")):
        cleaned = f"http://{cleaned}"
    return cleaned


def extract_calibration_facets(data: Any) -> dict[str, dict[str, float]]:
    """Extract ``{facet_id: {"scan": float, "orth": float}}`` from supported JSON payloads.

    Accepts:
    - ESP32 ``/api/settings`` or ``config.json`` (``{"calibration": {"facets": ...}}``)
    - PC ``calibration_history.json`` list (``[..., {"facets": ...}]``)
    - Direct ``{"facets": ...}`` or ``{"0": {"scan": ..., "orth": ...}}`` dicts
    """
    payload = data
    if isinstance(payload, list):
        if not payload:
            raise ValueError("Calibration history list is empty")
        payload = payload[-1]

    if not isinstance(payload, dict):
        raise ValueError("Calibration data must be a JSON object or non-empty list")

    if isinstance(payload.get("calibration"), dict):
        payload = payload["calibration"]
    if isinstance(payload.get("facets"), dict):
        payload = payload["facets"]

    if not isinstance(payload, dict) or not payload:
        raise ValueError("No facet calibration entries found in payload")

    facets: dict[str, dict[str, float]] = {}
    for facet_key, entry in payload.items():
        if not isinstance(entry, dict) or "scan" not in entry or "orth" not in entry:
            raise ValueError(
                f"Calibration entry {facet_key!r} is missing 'scan' or 'orth'"
            )
        facets[str(facet_key)] = {
            "scan": float(entry["scan"]),
            "orth": float(entry["orth"]),
        }
    return facets


def extract_lane_calibration(data: Any) -> dict[str, float] | None:
    """Extract normalized lane calibration dict if present in a JSON payload."""
    payload = data
    if isinstance(payload, list):
        if not payload:
            return None
        payload = payload[-1]
    if not isinstance(payload, dict):
        return None

    if isinstance(payload.get("calibration"), dict):
        payload = payload["calibration"]
    if isinstance(payload.get("lanes"), dict):
        lane_src = payload["lanes"]
    elif any(k in payload for k in DEFAULT_LANE_CALIBRATION):
        lane_src = payload
    else:
        return None

    if not isinstance(lane_src, dict):
        return None
    found = {
        key: float(lane_src[key])
        for key in DEFAULT_LANE_CALIBRATION
        if key in lane_src
    }
    if not found:
        return None
    merged = dict(DEFAULT_LANE_CALIBRATION)
    merged.update(found)
    return merged


def load_calibration_file(path: str | Path) -> dict[str, dict[str, float]]:
    """Load and normalize facet calibration offsets from a local JSON file."""
    cal_path = Path(path)
    if not cal_path.is_file():
        raise FileNotFoundError(f"Calibration file not found: {cal_path}")
    raw = json.loads(cal_path.read_text(encoding="utf-8"))
    return extract_calibration_facets(raw)


class Esp32WebClient:
    """Minimal authenticated HTTP client for the ESP32-S3 Hexastorm webserver."""

    def __init__(
        self,
        base_url: str,
        password: str | None = None,
        timeout: float = 15.0,
    ) -> None:
        self.base_url = normalize_esp32_url(base_url)
        self._explicit_password = password is not None
        if password is not None:
            self.password = str(password)
        else:
            self.password = os.environ.get("HEXASTORM_PASSWORD", "hex")
        self.timeout = float(timeout)
        self._cookie_jar = http.cookiejar.CookieJar()
        self._opener = urllib.request.build_opener(
            urllib.request.HTTPCookieProcessor(self._cookie_jar)
        )
        self._authenticated = False
        self._cached_settings: dict[str, Any] | None = None

    def _post_login(self, password: str) -> None:
        form = urllib.parse.urlencode({"password": password}).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}/",
            data=form,
            method="POST",
            headers={"Content-Type": "application/x-www-form-urlencoded"},
        )
        with self._opener.open(req, timeout=self.timeout) as resp:
            resp.read()

    def _get_settings(self) -> dict[str, Any]:
        req = urllib.request.Request(f"{self.base_url}/api/settings", method="GET")
        with self._opener.open(req, timeout=self.timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def login(self, prompt_on_fail: bool = True) -> dict[str, Any]:
        """Authenticate session cookie against ``POST /`` and return ``/api/settings``."""
        self._post_login(self.password)
        try:
            settings = self._get_settings()
        except urllib.error.HTTPError as exc:
            if exc.code != 401:
                raise
            if (
                not self._explicit_password
                and prompt_on_fail
                and sys.stdin is not None
                and sys.stdin.isatty()
            ):
                entered = getpass.getpass(
                    f"ESP32 web password for {self.base_url}: "
                )
                self._post_login(entered)
                try:
                    settings = self._get_settings()
                except urllib.error.HTTPError as retry_exc:
                    if retry_exc.code == 401:
                        raise RuntimeError(
                            f"Authentication failed against {self.base_url} "
                            "(pass --password or set HEXASTORM_PASSWORD)"
                        ) from retry_exc
                    raise
                self.password = entered
            else:
                raise RuntimeError(
                    f"Authentication failed against {self.base_url} "
                    "(pass --password or set HEXASTORM_PASSWORD)"
                ) from exc

        self._authenticated = True
        self._cached_settings = settings
        return settings

    def fetch_calibration(self) -> dict[str, dict[str, float]]:
        """Fetch live ``calibration.facets`` offsets from the ESP32 controller."""
        settings = (
            self._cached_settings
            if self._authenticated and self._cached_settings is not None
            else self.login()
        )
        return extract_calibration_facets(settings)

    def fetch_lane_calibration(self) -> dict[str, float] | None:
        """Fetch live ``calibration.lanes`` offsets from the ESP32 controller if present."""
        settings = (
            self._cached_settings
            if self._authenticated and self._cached_settings is not None
            else self.login()
        )
        return extract_lane_calibration(settings)

    def save_lane_calibration(
        self, lanes: dict[str, float], zero_lanewidth_correction: bool = True
    ) -> dict[str, Any]:
        """Persist lane calibration under ``calibration.lanes`` on the ESP32 controller."""
        settings = self.login()
        cal = dict(settings.get("calibration") or {})
        cal["lanes"] = {
            key: float(lanes[key])
            for key in DEFAULT_LANE_CALIBRATION
            if key in lanes
        }
        payload: dict[str, Any] = {"calibration": cal}
        if zero_lanewidth_correction and isinstance(settings.get("defaultprint"), dict):
            dp = dict(settings["defaultprint"])
            dp["lanewidth_correction"] = 0.0
            payload["defaultprint"] = dp

        raw_body = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}/api/settings",
            data=raw_body,
            method="POST",
            headers={
                "Content-Type": "application/json",
                "Content-Length": str(len(raw_body)),
            },
        )
        try:
            with self._opener.open(req, timeout=self.timeout) as resp:
                raw = resp.read().decode("utf-8").strip()
                result = json.loads(raw) if raw else {"status": resp.status}
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace").strip()
            raise RuntimeError(
                f"Saving settings to {self.base_url}/api/settings failed "
                f"(HTTP {exc.code}): {detail}"
            ) from exc

        updated = dict(settings)
        updated.update(payload)
        self._cached_settings = updated
        return result

    def upload_file(
        self, file_path: str | Path, remote_name: str | None = None
    ) -> dict[str, Any]:
        """Upload a compiled ``.pat`` or G-code file to ``POST /upload``."""
        if not self._authenticated:
            self.login()

        src_path = Path(file_path)
        payload = src_path.read_bytes()
        name = Path(remote_name).name if remote_name else src_path.name
        safe_name = name.replace('"', "_")

        req = urllib.request.Request(
            f"{self.base_url}/upload",
            data=payload,
            method="POST",
            headers={
                "Content-Type": "application/octet-stream",
                "Content-Disposition": f'attachment; filename="{safe_name}"',
                "Content-Length": str(len(payload)),
            },
        )
        try:
            with self._opener.open(req, timeout=max(self.timeout, 60.0)) as resp:
                raw = resp.read().decode("utf-8").strip()
                return json.loads(raw) if raw else {"status": resp.status}
        except urllib.error.HTTPError as exc:
            detail = exc.read().decode("utf-8", errors="replace").strip()
            raise RuntimeError(
                f"Upload to {self.base_url}/upload failed (HTTP {exc.code}): {detail}"
            ) from exc


def format_calibration_summary(facets: dict[str, dict[str, float]]) -> str:
    """Format facet scan/orth offsets (in mm) as a concise 1-based micrometer summary."""
    def _sort_key(item: tuple[str, dict[str, float]]) -> tuple[int, int | str]:
        k = item[0]
        return (0, int(k)) if k.isdigit() else (1, k)

    parts = []
    for facet_key, entry in sorted(facets.items(), key=_sort_key):
        label = f"F{int(facet_key) + 1}" if facet_key.isdigit() else f"F{facet_key}"
        scan_um = entry["scan"] * 1000.0
        orth_um = entry["orth"] * 1000.0
        parts.append(f"{label}(S={scan_um:+.1f}um, O={orth_um:+.1f}um)")
    return ", ".join(parts)


def format_lane_calibration_summary(lanes: dict[str, float]) -> str:
    """Format lane/scale calibration parameters as a concise single-line summary."""
    return (
        f"scan_scale={lanes.get('scan_scale', 1.0):.4f}, "
        f"step_scale={lanes.get('step_scale', 1.0):.4f}, "
        f"seam={lanes.get('seam_offset_mm', 0.0) * 1000.0:+.1f}um, "
        f"bidir_v={lanes.get('bidir_v_offset_mm', 0.0) * 1000.0:+.1f}um, "
        f"tilt={lanes.get('tilt_deg', 90.0):.2f}deg"
    )


def resolve_cli_calibration(
    correction: bool | None = None,
    calibration: str | None = None,
    esp32: str | None = None,
    password: str | None = None,
    upload: bool = False,
    facet_correction: bool | None = None,
    lane_correction: bool | None = None,
) -> tuple[bool | dict[str, Any], Esp32WebClient | None]:
    """Validate CLI calibration/upload flags and fetch calibration offsets if needed."""
    if upload and not esp32:
        raise ValueError("--upload requires --esp32=<url>")
    if calibration is not None and correction is False:
        raise ValueError("Cannot combine --calibration with --correction=False")

    use_facets = facet_correction is not False and correction is not False
    use_lanes = lane_correction is not False and correction is not False
    client: Esp32WebClient | None = None
    effective_correction: bool | dict[str, Any]

    def _combine(
        facets: dict[str, dict[str, float]] | None, lanes: dict[str, float] | None
    ) -> bool | dict[str, Any]:
        f_out = facets if (use_facets and facets) else {}
        l_out = lanes if (use_lanes and lanes) else None
        if not use_facets and facets:
            logger.info("Facet correction disabled via --facet-correction=False")
        if not use_lanes and lanes is not None:
            logger.info("Lane correction disabled via --lane-correction=False")
        if l_out is not None:
            return {"facets": f_out, "lanes": l_out}
        if f_out:
            return f_out if use_lanes else {"facets": f_out}
        return False

    if not use_facets and not use_lanes:
        logger.info("Optical correction disabled")
        return False, None

    if calibration is not None:
        cal_path = Path(calibration)
        if not cal_path.is_file():
            raise FileNotFoundError(f"Calibration file not found: {cal_path}")
        raw = json.loads(cal_path.read_text(encoding="utf-8"))
        lanes = extract_lane_calibration(raw)
        if lanes is not None:
            try:
                facets = extract_calibration_facets(raw)
            except ValueError:
                facets = {}
            if facets and use_facets:
                logger.info(
                    "Loaded calibration from %s: %s",
                    calibration,
                    format_calibration_summary(facets),
                )
            if use_lanes:
                logger.info(
                    "Loaded lane calibration from %s: %s",
                    calibration,
                    format_lane_calibration_summary(lanes),
                )
            effective_correction = _combine(facets, lanes)
        else:
            facets = extract_calibration_facets(raw)
            if use_facets:
                logger.info(
                    "Loaded calibration from %s: %s",
                    calibration,
                    format_calibration_summary(facets),
                )
            effective_correction = _combine(facets, None)
    elif esp32 is not None and correction is not False:
        client = Esp32WebClient(
            str(esp32), password=None if password is None else str(password)
        )
        facets = client.fetch_calibration() if use_facets else {}
        if facets:
            logger.info(
                "Obtained live calibration from %s: %s",
                client.base_url,
                format_calibration_summary(facets),
            )
        lanes = client.fetch_lane_calibration()
        if lanes is not None and use_lanes:
            logger.info(
                "Obtained live lane calibration from %s: %s",
                client.base_url,
                format_lane_calibration_summary(lanes),
            )
        effective_correction = _combine(facets, lanes)
    elif correction or facet_correction is True or lane_correction is True:
        if use_facets and use_lanes:
            effective_correction = True
            logger.info("Using local default calibration")
        else:
            cfg = PlatformConfig(test=False)
            facets = cfg.load_latest_calibration() if use_facets else {}
            lanes = cfg.load_latest_lane_calibration() if use_lanes else {}
            effective_correction = _combine(facets, lanes or None)
    else:
        effective_correction = False
        logger.info("Optical correction disabled")

    return effective_correction, client
