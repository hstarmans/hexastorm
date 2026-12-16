import http.server
import json
import logging
import re
import threading
import urllib.parse
from pathlib import Path

import pytest

from hexastorm.config import PlatformConfig
from hexastorm.exposure.engine import ExposureEngine, _cli
from hexastorm.exposure.esp32_client import (
    Esp32WebClient,
    extract_calibration_facets,
    load_calibration_file,
    normalize_esp32_url,
    resolve_cli_calibration,
)
from hexastorm.exposure.patterns import machine

_SAMPLE_SVG = """<svg xmlns="http://www.w3.org/2000/svg" width="5mm" height="4mm" viewBox="0 0 5 4">
  <rect x="1.0" y="1.0" width="2.0" height="2.0" fill="#000000" />
</svg>
"""


def _start_mock_esp32(
    password: str = "testpw", facets: dict | None = None
) -> tuple[http.server.ThreadingHTTPServer, dict]:
    store = {
        "facets": facets
        or {
            "0": {"scan": 0.005, "orth": -0.002},
            "1": {"scan": -0.004, "orth": 0.003},
            "2": {"scan": 0.001, "orth": 0.001},
            "3": {"scan": -0.002, "orth": -0.002},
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
                self._send_json(200, {"calibration": {"facets": store["facets"]}})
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

            if self.path == "/upload":
                disp = self.headers.get("Content-Disposition", "")
                match = re.search(r'filename="?([^";]+)"?', disp)
                fname = Path(match.group(1)).name if match else "unnamed.pat"
                store["uploads"][fname] = body
                self._send_json(200, {"success": "upload succeeded", "file": fname})
                return

            self._send_json(404, {"error": "Not found"})

    server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, store


def test_extract_calibration_facets_formats_and_validation(tmp_path):
    """Verify calibration facet extraction from /api/settings, history list, and direct dict."""
    assert normalize_esp32_url("192.168.1.249/") == "http://192.168.1.249"
    assert normalize_esp32_url("https://hex.local/") == "https://hex.local"

    raw_facets = {
        "0": {"scan": 0.01, "orth": -0.02, "extra": 99},
        "1": {"scan": -0.01, "orth": 0.02},
    }
    expected = {
        "0": {"scan": 0.01, "orth": -0.02},
        "1": {"scan": -0.01, "orth": 0.02},
    }

    assert extract_calibration_facets({"calibration": {"facets": raw_facets}}) == expected
    assert extract_calibration_facets([{"facets": {}}, {"facets": raw_facets}]) == expected
    assert extract_calibration_facets(raw_facets) == expected

    cal_file = tmp_path / "esp_config.json"
    cal_file.write_text(json.dumps({"calibration": {"facets": raw_facets}}))
    assert load_calibration_file(cal_file) == expected

    with pytest.raises(ValueError, match="No facet calibration entries"):
        extract_calibration_facets({"calibration": {"facets": {}}})


def test_esp32_client_auth_env_and_upload(tmp_path, monkeypatch):
    """Verify Esp32WebClient session auth, HEXASTORM_PASSWORD env var, fetch, and upload."""
    server, store = _start_mock_esp32(password="4242")
    url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        # Wrong password raises explicit auth failure
        bad_client = Esp32WebClient(url, password="wrong")
        with pytest.raises(RuntimeError, match="Authentication failed"):
            bad_client.fetch_calibration()

        # Numeric password coerced to str (Fire CLI parses bare digits as int)
        good_client = Esp32WebClient(url, password=4242)  # type: ignore[arg-type]
        facets = good_client.fetch_calibration()
        assert facets["0"] == {"scan": 0.005, "orth": -0.002}

        pat_path = tmp_path / "demo_e1_cor.pat"
        pat_path.write_bytes(b"HEXASTORM_TEST_PAYLOAD")
        resp = good_client.upload_file(pat_path)
        assert resp["success"] == "upload succeeded"
        assert store["uploads"]["demo_e1_cor.pat"] == b"HEXASTORM_TEST_PAYLOAD"

        # HEXASTORM_PASSWORD env fallback works when password is omitted
        monkeypatch.setenv("HEXASTORM_PASSWORD", "4242")
        env_client = Esp32WebClient(url)
        assert env_client.fetch_calibration()["3"]["orth"] == -0.002
    finally:
        server.shutdown()
        server.server_close()


def test_exposure_engine_positiveresist_and_cli_esp32_workflow(tmp_path):
    """Verify positiveresist inversion plus CLI --calibration, --esp32, --upload, and PCB flags."""
    svg_path = tmp_path / "mini_pcb.svg"
    svg_path.write_text(_SAMPLE_SVG, encoding="utf-8")

    # positiveresist toggles interval polarity in ExposureEngine
    neg_out = tmp_path / "neg.pat"
    pos_out = tmp_path / "pos.pat"
    neg_engine = ExposureEngine(correction=False, exposures=1, positiveresist=False)
    neg_engine.generate(svg_path, output_path=neg_out)
    pos_engine = ExposureEngine(correction=False, exposures=1, positiveresist=True)
    pos_engine.generate(svg_path, output_path=pos_out)
    assert neg_engine.readbin()["data"].sum() < pos_engine.readbin()["data"].sum()

    # Local JSON --calibration with facets only produces *_fcor.pat
    cal_json = tmp_path / "cal.json"
    cal_json.write_text(
        json.dumps(
            {
                "calibration": {
                    "facets": {
                        "0": {"scan": 0.01, "orth": 0.0},
                        "1": {"scan": 0.0, "orth": 0.0},
                        "2": {"scan": 0.0, "orth": 0.0},
                        "3": {"scan": 0.0, "orth": 0.0},
                    }
                }
            }
        )
    )
    cor_target = tmp_path / "from_json.pat"
    _cli(
        input_file=str(svg_path),
        output_file=str(cor_target),
        calibration=str(cal_json),
        plot=False,
    )
    assert (tmp_path / "from_json_e1_fcor.pat").is_file()

    # --esp32 + --upload fetches facets from mock controller, slices *_fcor.pat, and uploads it
    server, store = _start_mock_esp32(password="hex")
    url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        esp_target = tmp_path / "pcb_job.pat"
        _cli(
            input_file=str(svg_path),
            output_file=str(esp_target),
            esp32=url,
            upload=True,
            positiveresist=True,
            mirror_x=True,
            rotation=90.0,
            plot=False,
        )
        local_cor = tmp_path / "pcb_job_e1_fcor.pat"
        assert local_cor.is_file()
        assert store["uploads"]["pcb_job_e1_fcor.pat"] == local_cor.read_bytes()

        # --esp32 + --correction=False + --upload produces *_nocor.pat without fetching facets
        nocor_target = tmp_path / "pcb_nocor.pat"
        _cli(
            input_file=str(svg_path),
            output_file=str(nocor_target),
            esp32=url,
            correction=False,
            upload=True,
            plot=False,
        )
        local_nocor = tmp_path / "pcb_nocor_e1_nocor.pat"
        assert local_nocor.is_file()
        assert store["uploads"]["pcb_nocor_e1_nocor.pat"] == local_nocor.read_bytes()
    finally:
        server.shutdown()
        server.server_close()

    with pytest.raises(ValueError, match="--upload requires --esp32"):
        _cli(input_file=str(svg_path), upload=True, plot=False)


def test_pat_machine_cli_esp32_upload(tmp_path, monkeypatch):
    """Verify pat_machine CLI supports --esp32, --correction, and --upload."""
    out_dirs = {
        name: tmp_path / name
        for name in ("base", "calibration", "images", "patterns", "svgs", "debug")
    }
    for path in out_dirs.values():
        path.mkdir(parents=True, exist_ok=True)
    monkeypatch.setattr(PlatformConfig, "paths", property(lambda _self: out_dirs))

    server, store = _start_mock_esp32(password="hex")
    url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        machine._cli(exposures=1, esp32=url, upload=True, plot=False)
        local_cor = out_dirs["patterns"] / "combined_grid_test_e1_fcor.pat"
        assert local_cor.is_file()
        assert store["uploads"]["combined_grid_test_e1_fcor.pat"] == local_cor.read_bytes()

        machine._cli(
            exposures=1, esp32=url, correction=False, upload=True, plot=False
        )
        local_nocor = out_dirs["patterns"] / "combined_grid_test_e1_nocor.pat"
        assert local_nocor.is_file()
        assert (
            store["uploads"]["combined_grid_test_e1_nocor.pat"]
            == local_nocor.read_bytes()
        )
    finally:
        server.shutdown()
        server.server_close()

    with pytest.raises(ValueError, match="--upload requires --esp32"):
        machine._cli(exposures=1, upload=True, plot=False)


def test_resolve_cli_calibration_logs_info(tmp_path, caplog):
    """Verify resolve_cli_calibration emits clear INFO logs for each calibration source."""
    server, _store = _start_mock_esp32(password="hex")
    url = f"http://127.0.0.1:{server.server_address[1]}"
    cal_file = tmp_path / "cal.json"
    cal_file.write_text(
        json.dumps(
            {
                "calibration": {
                    "facets": {
                        "0": {"scan": -0.04, "orth": -0.0255},
                        "1": {"scan": 0.012, "orth": 0.003},
                    }
                }
            }
        )
    )

    try:
        with caplog.at_level(logging.INFO, logger="hexastorm.exposure.esp32_client"):
            caplog.clear()
            resolve_cli_calibration(esp32=url)
            assert any(
                f"Obtained live calibration from {url}:" in msg
                and "F1(S=+5.0um, O=-2.0um)" in msg
                for msg in caplog.messages
            )

            caplog.clear()
            resolve_cli_calibration(calibration=str(cal_file))
            assert any(
                f"Loaded calibration from {cal_file}:" in msg
                and "F1(S=-40.0um, O=-25.5um), F2(S=+12.0um, O=+3.0um)" in msg
                for msg in caplog.messages
            )

            caplog.clear()
            resolve_cli_calibration(correction=False)
            assert "Optical correction disabled" in caplog.messages
    finally:
        server.shutdown()
        server.server_close()


def test_hxp2_envelope_and_separate_facet_lane_flags(tmp_path):
    """Verify HXP2 metadata + PNG thumbnail embedding and independent facet/lane CLI flags."""
    from hexastorm.exposure import io as exp_io

    cal_file = tmp_path / "full_cal.json"
    cal_file.write_text(
        json.dumps(
            {
                "calibration": {
                    "facets": {
                        "0": {"scan": 0.015, "orth": -0.010},
                        "1": {"scan": -0.005, "orth": 0.020},
                        "2": {"scan": 0.0, "orth": 0.0},
                        "3": {"scan": -0.010, "orth": -0.010},
                    },
                    "lanes": {
                        "scan_scale": 0.967,
                        "step_scale": 1.004,
                        "seam_offset_mm": -0.035,
                        "bidir_v_offset_mm": 0.025,
                        "tilt_deg": 90.2,
                    },
                }
            }
        ),
        encoding="utf-8",
    )

    # 1. Disable lane correction while keeping facet correction active -> *_fcor.pat
    eff, _ = resolve_cli_calibration(calibration=str(cal_file), lane_correction=False)
    assert isinstance(eff, dict)
    assert "lanes" not in eff
    assert eff["facets"]["0"]["scan"] == pytest.approx(0.015)

    svg_path = tmp_path / "demo_hxp2.svg"
    svg_path.write_text(_SAMPLE_SVG, encoding="utf-8")
    out_pat = tmp_path / "demo_out.pat"
    eng = ExposureEngine(correction=eff, exposures=2, mode="vector")
    eng.generate(svg_path, output_path=out_pat)

    tagged_pat = eng._last_output_path
    assert tagged_pat is not None and tagged_pat.is_file()
    assert tagged_pat.name == "demo_out_e2_fcor.pat"
    raw = tagged_pat.read_bytes()
    assert raw[:4] == b"HXP2"

    meta = exp_io.read_pat_metadata(tagged_pat)
    assert meta is not None
    assert meta["exposures"] == 2
    assert meta["facet_correction"] is True
    assert meta["lane_correction"] is False
    assert meta["facets"]["0"]["scan"] == pytest.approx(0.015)
    assert meta["lanes_cal"]["scan_scale"] == pytest.approx(1.0)

    png_bytes = exp_io.read_pat_preview(tagged_pat)
    assert png_bytes is not None
    assert png_bytes[:8] == b"\x89PNG\r\n\x1a\n"

    # Event reader still decodes SPI scanlines seamlessly
    decoded = eng.readbin(tagged_pat)
    assert decoded["metadata"]["lanes"] >= 1
    assert decoded["data"].size > 0

    # 2. Disable facet correction while keeping lane correction active -> *_lcor.pat
    eff_lanes, _ = resolve_cli_calibration(
        calibration=str(cal_file), facet_correction=False
    )
    assert isinstance(eff_lanes, dict)
    assert eff_lanes["facets"] == {}
    assert eff_lanes["lanes"]["scan_scale"] == pytest.approx(0.967)
    eng_lanes = ExposureEngine(correction=eff_lanes, exposures=2, mode="vector")
    eng_lanes.generate(svg_path, output_path=out_pat)
    assert eng_lanes._last_output_path is not None
    assert eng_lanes._last_output_path.name == "demo_out_e2_lcor.pat"

    # 3. Both facet and lane correction active -> *_cor.pat
    eff_both, _ = resolve_cli_calibration(calibration=str(cal_file))
    eng_both = ExposureEngine(correction=eff_both, exposures=4, mode="vector")
    eng_both.generate(svg_path, output_path=out_pat)
    assert eng_both._last_output_path is not None
    assert eng_both._last_output_path.name == "demo_out_e4_cor.pat"

    # 4. Neither active -> *_nocor.pat
    eng_none = ExposureEngine(correction=False, exposures=1, mode="vector")
    eng_none.generate(svg_path, output_path=out_pat)
    assert eng_none._last_output_path is not None
    assert eng_none._last_output_path.name == "demo_out_e1_nocor.pat"

