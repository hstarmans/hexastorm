import http.server
import json
import math
import threading
import urllib.parse
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from PIL import Image, ImageDraw

from hexastorm.calibration.lane import analyze_lane_scan
from hexastorm.config import PlatformConfig, displacement_at_frac
from hexastorm.exposure.engine import ExposureEngine
from hexastorm.exposure.esp32_client import Esp32WebClient, resolve_cli_calibration
from hexastorm.exposure.patterns import machine


def _simulate_distorted_machine_scan(
    pat_path: Path,
    *,
    phys_scan_scale: float = 0.965,
    phys_step_scale: float = 1.012,
    phys_seam_err_mm: float = 0.060,
    phys_bidir_v_err_mm: float = 0.075,
    phys_tilt_deg: float = 90.40,
    scanner_rot_deg: float = 97.0,
    dpi: int = 2400,
    exposures: int = 1,
) -> Image.Image:
    """Render raw ``.pat`` events through a distorted physical machine & rotated flatbed scan."""
    cfg = PlatformConfig(test=False)
    phys_params = cfg.get_optical_params(
        correction={
            "lanes": {
                "scan_scale": phys_scan_scale,
                "step_scale": phys_step_scale,
                "tilt_deg": phys_tilt_deg,
            }
        },
        exposures=exposures,
    )
    engine = ExposureEngine(correction=False, exposures=exposures)
    ev_bundle = engine.readbin_events(pat_path)
    meta = ev_bundle["metadata"]
    lanes = int(meta["lanes"])
    facets_in_lane = int(meta["facetsinlane"])
    header_lanewidth = float(meta["lanewidth"])
    lines_events = ev_bundle["events"]

    # Physical optics curve (reflects true hardware prism + tilt, NOT slicer calibration)
    total_ticks = int(phys_params["scanline_ticks"])
    start_frac = float(phys_params["start_frac"])
    end_frac = float(phys_params["end_frac"])
    tilt_rad = math.radians(phys_tilt_deg)
    sin_t = math.sin(tilt_rad)
    cos_t = math.cos(tilt_rad)
    rot_freq = float(phys_params["rotationfrequency"])
    n_facets = int(phys_params["facets"])
    facet_period_s = 1.0 / (rot_freq * n_facets)
    stagespeed_phys = float(phys_params["stagespeed"])  # includes phys_step_scale
    y_shift_per_facet = stagespeed_phys * facet_period_s

    frac_lut = np.linspace(end_frac, start_frac, 1025, dtype=np.float64)
    disp_lut = displacement_at_frac(frac_lut, phys_params)
    tick_lut = np.linspace(0.0, float(total_ticks), 1025, dtype=np.float64)
    disp_last = float(disp_lut[0])

    def _tick_to_uv_local(tick: float, f_lane_idx: int, is_fwd: bool) -> tuple[float, float]:
        disp = float(np.interp(tick, tick_lut, disp_lut))
        frac = float(np.interp(tick, tick_lut, frac_lut))
        u_local = sin_t * (disp - disp_last)
        v_prism = -cos_t * disp
        dir_sign = 1.0 if is_fwd else -1.0
        v_stage = dir_sign * (frac * facet_period_s * stagespeed_phys)
        ystart = (
            f_lane_idx * y_shift_per_facet
            if is_fwd
            else (facets_in_lane - f_lane_idx) * y_shift_per_facet
        )
        bidir = 0.0 if is_fwd else phys_bidir_v_err_mm
        return u_local, v_prism + v_stage + ystart + bidir

    # Draw exposed segments onto an upright high-res blue-paper canvas, then rotate like a scanner
    mm_per_px = 25.4 / float(dpi)
    pad_mm = 3.0
    canvas_w_mm = lanes * (header_lanewidth + phys_seam_err_mm) + 2.0 * pad_mm
    canvas_h_mm = facets_in_lane * y_shift_per_facet + 2.0 * pad_mm
    cw = int(math.ceil(canvas_w_mm / mm_per_px))
    ch = int(math.ceil(canvas_h_mm / mm_per_px))

    # Blue photoresist background (similar to flatbed scan, R~150, G~180, B~205)
    paper = Image.new("RGB", (cw, ch), (150, 180, 205))
    draw = ImageDraw.Draw(paper)

    for lane_idx in range(lanes):
        u_lane_origin = lane_idx * (header_lanewidth + phys_seam_err_mm)
        for f_lane_idx in range(facets_in_lane):
            idx = lane_idx * facets_in_lane + f_lane_idx
            if idx >= len(lines_events):
                break
            _dir, evs = lines_events[idx]
            is_fwd = lane_idx % 2 == 0
            if not evs:
                continue

            # Decode on/off pairs
            active_start: int | None = None
            for tick, intensity in evs:
                if intensity > 0 and active_start is None:
                    active_start = tick
                elif intensity == 0 and active_start is not None:
                    u0, v0 = _tick_to_uv_local(active_start, f_lane_idx, is_fwd)
                    u1, v1 = _tick_to_uv_local(tick, f_lane_idx, is_fwd)
                    px0 = (pad_mm + u_lane_origin + u0) / mm_per_px
                    py0 = (canvas_h_mm - pad_mm - v0) / mm_per_px
                    px1 = (pad_mm + u_lane_origin + u1) / mm_per_px
                    py1 = (canvas_h_mm - pad_mm - v1) / mm_per_px
                    draw.line([(px0, py0), (px1, py1)], fill=(65, 95, 130), width=3)
                    active_start = None

    # Place paper onto a white flatbed scanner bed and rotate arbitrarily
    rotated = paper.rotate(
        scanner_rot_deg,
        resample=Image.Resampling.BILINEAR,
        expand=True,
        fillcolor=(248, 248, 248),
    )
    bed_pad = 120
    bed = Image.new(
        "RGB",
        (rotated.width + 2 * bed_pad, rotated.height + 2 * bed_pad),
        (248, 248, 248),
    )
    bed.paste(rotated, (bed_pad, bed_pad))
    bed.info["dpi"] = (dpi, dpi)
    return bed


def _start_mock_esp32_with_settings(password: str = "hex"):
    store = {
        "settings": {
            "calibration": {
                "facets": {
                    "0": {"scan": 0.005, "orth": -0.002},
                    "1": {"scan": -0.004, "orth": 0.003},
                    "2": {"scan": 0.001, "orth": 0.001},
                    "3": {"scan": -0.002, "orth": -0.002},
                }
            },
            "defaultprint": {
                "laserpower": 200,
                "lanewidth_correction": -0.18,
            },
        },
        "uploads": {},
    }

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            return

        def _is_authed(self) -> bool:
            return "session=valid_tok" in self.headers.get("Cookie", "")

        def _send_json(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self._send_json(200, {"page": "home" if self._is_authed() else "login"})
                return
            if not self._is_authed():
                self._send_json(401, {"error": "Unauthorized"})
                return
            if self.path == "/api/settings":
                self._send_json(200, store["settings"])
                return
            self._send_json(404, {"error": "Not found"})

        def do_POST(self):
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length)
            if self.path == "/":
                parsed = urllib.parse.parse_qs(body.decode("utf-8"))
                pw = parsed.get("password", [""])[0]
                self.send_response(302)
                if pw == password:
                    self.send_header("Set-Cookie", "session=valid_tok; Path=/")
                self.send_header("Location", "/")
                self.end_headers()
                return
            if not self._is_authed():
                self._send_json(401, {"error": "Unauthorized"})
                return
            if self.path == "/api/settings":
                data = json.loads(body.decode("utf-8"))
                for key in ("calibration", "defaultprint"):
                    if key in data:
                        store["settings"][key] = data[key]
                self._send_json(200, {"status": "success"})
                return
            if self.path == "/upload":
                fname = self.headers.get("Content-Disposition", "").split('filename="')[-1].rstrip('"')
                store["uploads"][fname] = body
                self._send_json(200, {"success": "upload succeeded", "file": fname})
                return
            self._send_json(404, {"error": "Not found"})

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, store


def test_generate_lane_calibration_pattern_and_cli(tmp_path, monkeypatch):
    """Verify lane calibration SVG, spec JSON, .pat generation, and pat_machine CLI."""
    out_dirs = {
        name: tmp_path / name
        for name in ("base", "calibration", "images", "patterns", "svgs", "debug")
    }
    for path in out_dirs.values():
        path.mkdir(parents=True, exist_ok=True)
    monkeypatch.setattr(PlatformConfig, "paths", property(lambda _self: out_dirs))

    server, store = _start_mock_esp32_with_settings(password="hex")
    url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        machine._cli(exposures=1, esp32=url, upload=True, plot=False, pattern="lanes")
        svg_path = out_dirs["svgs"] / "lane_calibration.svg"
        spec_path = out_dirs["svgs"] / "lane_calibration_spec.json"
        pat_path = out_dirs["patterns"] / "lane_calibration_e1_fcor.pat"
        assert svg_path.is_file()
        assert spec_path.is_file()
        assert pat_path.is_file()
        assert store["uploads"]["lane_calibration_e1_fcor.pat"] == pat_path.read_bytes()

        root = ET.fromstring(svg_path.read_text(encoding="utf-8"))
        circles = list(root)
        assert len(circles) == 40
        radii = [float(el.attrib["r"]) for el in circles]
        assert radii[0] > max(radii[1:])  # Origin fiducial at (col=0, row=0)
    finally:
        server.shutdown()
        server.server_close()

    # Non-orthogonal tilt_deg=90.67 must still generate 5 lanes (no empty 6th lane)
    pat_gen = machine.LaserCalibrationGen(
        correction={
            "facets": {},
            "lanes": {
                "scan_scale": 0.9782,
                "step_scale": 1.0054,
                "seam_offset_mm": -0.0123,
                "bidir_v_offset_mm": 0.0293,
                "tilt_deg": 90.6699,
            },
        },
        exposures=1,
    )
    pat_gen.generate_lane_calibration()
    assert pat_gen.engine.readbin_events()["metadata"]["lanes"] == 5


@pytest.mark.parametrize("scanner_rot_deg", [97.0, 185.0])
def test_closed_loop_lane_calibration_all_five_errors(
    tmp_path, monkeypatch, scanner_rot_deg
):
    """Closed-loop test: inject all 5 physical errors, calibrate from rotated scan, re-expose, verify PASS."""
    out_dirs = {
        name: tmp_path / name
        for name in ("base", "calibration", "images", "patterns", "svgs", "debug")
    }
    for path in out_dirs.values():
        path.mkdir(parents=True, exist_ok=True)
    monkeypatch.setattr(PlatformConfig, "paths", property(lambda _self: out_dirs))

    # Ground-truth physical machine errors
    phys_scan_scale = 0.965
    phys_step_scale = 1.012
    phys_seam_err_mm = 0.060
    phys_bidir_v_err_mm = 0.075
    phys_tilt_deg = 90.40

    # 1. Uncalibrated run
    gen_uncal = machine.LaserCalibrationGen(correction=False, exposures=1)
    pat_uncal = gen_uncal.generate_lane_calibration()
    spec = json.loads((out_dirs["svgs"] / "lane_calibration_spec.json").read_text())

    scan_uncal = _simulate_distorted_machine_scan(
        pat_uncal,
        phys_scan_scale=phys_scan_scale,
        phys_step_scale=phys_step_scale,
        phys_seam_err_mm=phys_seam_err_mm,
        phys_bidir_v_err_mm=phys_bidir_v_err_mm,
        phys_tilt_deg=phys_tilt_deg,
        scanner_rot_deg=scanner_rot_deg,
    )
    res_uncal = analyze_lane_scan(
        scan_uncal,
        dpi=2400,
        num_lanes=spec["num_lanes"],
        rows=spec["rows"],
        nominal_lanewidth_mm=spec["lanewidth_mm"],
        row_spacing_mm=spec["row_spacing_mm"],
        prior_lanes=spec["applied_lanes"],
    )

    assert res_uncal["passed"] is False
    assert res_uncal["matched_count"] == 40
    rec = res_uncal["recommended_lanes"]
    assert rec["scan_scale"] == pytest.approx(phys_scan_scale, abs=0.002)
    assert rec["step_scale"] == pytest.approx(phys_step_scale, abs=0.002)
    assert rec["seam_offset_mm"] == pytest.approx(-phys_seam_err_mm, abs=0.012)
    assert rec["bidir_v_offset_mm"] == pytest.approx(phys_bidir_v_err_mm, abs=0.012)
    assert rec["tilt_deg"] == pytest.approx(phys_tilt_deg, abs=0.05)

    # 2. Re-slice WITH recommended lane calibration and expose on the SAME distorted machine
    gen_cal = machine.LaserCalibrationGen(correction={"lanes": rec}, exposures=1)
    pat_cal = gen_cal.generate_lane_calibration()
    spec_cal = json.loads((out_dirs["svgs"] / "lane_calibration_spec.json").read_text())

    scan_cal = _simulate_distorted_machine_scan(
        pat_cal,
        phys_scan_scale=phys_scan_scale,
        phys_step_scale=phys_step_scale,
        phys_seam_err_mm=phys_seam_err_mm,
        phys_bidir_v_err_mm=phys_bidir_v_err_mm,
        phys_tilt_deg=phys_tilt_deg,
        scanner_rot_deg=scanner_rot_deg,
    )
    res_cal = analyze_lane_scan(
        scan_cal,
        dpi=2400,
        num_lanes=spec_cal["num_lanes"],
        rows=spec_cal["rows"],
        nominal_lanewidth_mm=spec_cal["lanewidth_mm"],
        row_spacing_mm=spec_cal["row_spacing_mm"],
        prior_lanes=spec_cal["applied_lanes"],
    )

    assert res_cal["matched_count"] == 40
    assert res_cal["passed"] is True
    assert res_cal["rms_error_um"] < 15.0
    m_cal = res_cal["measured_errors"]
    assert abs(m_cal["scan_scale_factor"] - 1.0) < 0.002
    assert abs(m_cal["step_scale_factor"] - 1.0) < 0.002
    assert abs(m_cal["seam_gap_mm"]) < 0.012
    assert abs(m_cal["bidir_v_err_mm"]) < 0.012
    assert abs(m_cal["delta_tilt_deg"]) < 0.05


def test_vector_c_and_python_lane_calibration_parity(tmp_path):
    """Verify C99 fast path and Python fallback produce identical .pat bytes with lane calibration."""
    svg_path = tmp_path / "parity.svg"
    svg_path.write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" width="12mm" height="6mm" viewBox="0 0 12 6">'
        '<circle cx="2.0" cy="3.0" r="0.6" fill="#000000" />'
        '<circle cx="8.0" cy="3.0" r="0.6" fill="#000000" />'
        "</svg>",
        encoding="utf-8",
    )
    cal = {
        "lanes": {
            "scan_scale": 0.967,
            "step_scale": 1.015,
            "seam_offset_mm": -0.045,
            "bidir_v_offset_mm": 0.032,
            "tilt_deg": 90.35,
        }
    }
    eng = ExposureEngine(correction=cal, exposures=1, mode="vector")
    out_c = tmp_path / "out_c.pat"
    out_py = tmp_path / "out_py.pat"
    from hexastorm.exposure.vector import parse_svg_polygons

    polys, w_mm, h_mm = parse_svg_polygons(svg_path)
    eng.vector.slice_polygons(polys, w_mm, h_mm, out_c, use_c=True)
    eng.vector.slice_polygons(polys, w_mm, h_mm, out_py, use_c=False)
    assert out_c.read_bytes() == out_py.read_bytes()


def test_esp32_client_save_and_fetch_lane_calibration():
    """Verify save_lane_calibration preserves facets, zeros lanewidth_correction, and resolves cleanly."""
    server, store = _start_mock_esp32_with_settings(password="hex")
    url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        client = Esp32WebClient(url, password="hex")
        new_lanes = {
            "scan_scale": 0.967,
            "step_scale": 1.002,
            "seam_offset_mm": -0.025,
            "bidir_v_offset_mm": 0.040,
            "tilt_deg": 90.25,
        }
        client.save_lane_calibration(new_lanes, zero_lanewidth_correction=True)
        assert store["settings"]["defaultprint"]["lanewidth_correction"] == 0.0
        assert "0" in store["settings"]["calibration"]["facets"]
        assert store["settings"]["calibration"]["lanes"] == pytest.approx(new_lanes)

        eff, _ = resolve_cli_calibration(esp32=url, password="hex")
        assert isinstance(eff, dict)
        assert "facets" in eff and "lanes" in eff
        assert eff["lanes"] == pytest.approx(new_lanes)
    finally:
        server.shutdown()
        server.server_close()
