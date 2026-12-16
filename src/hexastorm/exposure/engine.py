import logging
import math
from datetime import UTC, datetime
from pathlib import Path

import fire
import numpy as np

from hexastorm.config import (
    DEFAULT_LANE_CALIBRATION,
    PlatformConfig,
    displacement_at_frac,
)

from . import io, plotter
from .coordinates import (
    CoordinateTransform,
    LaserheadMount,
    MachineFrame,
    SubstratePlacement,
)
from .esp32_client import Esp32WebClient, resolve_cli_calibration
from .raster import RasterExposure
from .vector import VectorExposure

logger = logging.getLogger(__name__)

VALID_MODES = ("auto", "vector", "raster")


class ExposureEngine:
    """Unified façade and dispatcher for converting patterns into FPGA exposure files.

    Routes vector designs (``.svg``) to :class:`VectorExposure`, true bitmaps
    (``.png``, ``.jpg``, etc.) to native-resolution scanline slicing via
    :meth:`RasterExposure.slice_bitmap`, and PostScript / explicitly rasterized vectors
    to the ``samplegridsize`` fallback in :class:`RasterExposure`.
    """

    def __init__(
        self,
        correction: bool | dict = False,
        exposures: int = 1,
        mode: str = "auto",
        mount: LaserheadMount | None = None,
        intensity: int = 255,
        placement: SubstratePlacement | None = None,
        machine: MachineFrame | None = None,
        grayscale: bool = False,
        gray_levels: int = 32,
        intensity_lut: np.ndarray | list[int] | None = None,
        positiveresist: bool = False,
    ):
        if mode not in VALID_MODES:
            raise ValueError(
                f"Unsupported exposure mode {mode!r}; choose from {VALID_MODES}"
            )

        self.cfg = PlatformConfig(test=False)
        self.mode = mode
        self.mount = mount
        self.placement = placement
        self.machine = (
            machine if machine is not None else MachineFrame.from_config(self.cfg)
        )
        self.default_intensity = max(1, min(255, int(intensity)))
        self.grayscale = bool(grayscale)
        self.gray_levels = int(gray_levels)
        self.intensity_lut = intensity_lut
        self.positiveresist = bool(positiveresist)
        self.bitorder = "big"
        self._vector: VectorExposure | None = None
        self._raster: RasterExposure | None = None
        self._last_output_path: Path | None = None
        self._last_mode: str | None = None
        self._last_coord: CoordinateTransform | None = None
        self.set_optical_params(correction=correction, exposures=exposures)

    @property
    def vector(self) -> VectorExposure:
        """Lazily instantiated vector exposure backend."""
        if self._vector is None:
            self._vector = VectorExposure(
                correction=self.correction,
                exposures=self.exposures,
                mount=self.mount,
                intensity=self.default_intensity,
                placement=self.placement,
                machine=self.machine,
            )
            self._vector.params["positiveresist"] = 1.0 if self.positiveresist else 0.0
        return self._vector

    @property
    def raster(self) -> RasterExposure:
        """Lazily instantiated raster reference backend."""
        if self._raster is None:
            self._raster = RasterExposure(
                correction=self.correction,
                exposures=self.exposures,
                mount=self.mount,
                placement=self.placement,
                machine=self.machine,
                grayscale=self.grayscale,
                gray_levels=self.gray_levels,
                intensity_lut=self.intensity_lut,
            )
            self._raster.params["positiveresist"] = 1.0 if self.positiveresist else 0.0
        return self._raster

    def set_optical_params(
        self, correction: bool | dict | None = None, exposures: int | None = None
    ) -> None:
        if correction is not None:
            self.correction = correction
        if exposures is not None:
            self.exposures = exposures
        self.params = self.cfg.get_optical_params(
            correction=self.correction, exposures=self.exposures
        )
        pos_val = 1.0 if self.positiveresist else 0.0
        self.params["positiveresist"] = pos_val
        if self._vector is not None:
            self._vector.set_optical_params(
                correction=self.correction, exposures=self.exposures
            )
            self._vector.params["positiveresist"] = pos_val
        if self._raster is not None:
            self._raster.set_optical_params(
                correction=self.correction, exposures=self.exposures
            )
            self._raster.params["positiveresist"] = pos_val

    def px_to_mm(self, px: int) -> float:
        """Map a software scanline pixel index to physical scan-axis distance in mm."""
        start_frac = float(self.params["start_frac"])
        end_frac = float(self.params["end_frac"])
        bits_len = int(self.params["bitsinscanline"])
        denom = max(1.0, float(bits_len - 1))
        frac = start_frac + ((px % bits_len) / denom) * (end_frac - start_frac)
        sin_tilt = math.sin(float(self.params["tiltangle"]))
        start_u = sin_tilt * displacement_at_frac(start_frac, self.params)
        return float(start_u - (sin_tilt * displacement_at_frac(frac, self.params)))

    def resolve_mode(self, input_path: str | Path, mode: str | None = None) -> str:
        """Determine which backend ('vector' or 'raster') should process *input_path*."""
        effective = self.mode if mode is None else mode
        if effective not in VALID_MODES:
            raise ValueError(
                f"Unsupported exposure mode {effective!r}; choose from {VALID_MODES}"
            )
        suffix = Path(input_path).suffix.lower()
        is_svg = suffix == ".svg"
        if effective == "auto":
            if self.grayscale:
                return "raster"
            return "vector" if is_svg else "raster"
        if effective == "vector" and not is_svg:
            raise ValueError(
                f"Vector exposure requires an .svg input, got {suffix or '<none>'}"
            )
        return effective

    def generate(
        self,
        input_path: str | Path,
        output_path: str | Path | None = None,
        camera: bool = False,
        mode: str | None = None,
        embed_preview: bool = True,
        **kwargs,
    ) -> float:
        """Compile *input_path* to an event-driven ``.pat``/``.bin`` file and return duration in minutes."""
        resolved = self.resolve_mode(input_path, mode=mode)
        self._last_mode = resolved
        backend = self.vector if resolved == "vector" else self.raster
        duration = backend.img_to_bin(
            input_path, bin_name=output_path, camera=camera, **kwargs
        )
        self._last_output_path = backend._last_output_path
        self._last_coord = getattr(backend, "_last_coord", None)
        for key in ("lanes", "facetsinlane", "samplexsize", "sampleysize"):
            if key in backend.params:
                self.params[key] = backend.params[key]

        if (
            embed_preview
            and not camera
            and self._last_output_path is not None
            and self._last_output_path.suffix.lower() == ".pat"
        ):
            n_facets = int(self.params["facets"])
            facets_dict = {
                str(i): {
                    "scan": float(self.params[f"f{i}_scan"]),
                    "orth": float(self.params[f"f{i}_orth"]),
                }
                for i in range(n_facets)
            }
            has_facet_cal = any(
                abs(v["scan"]) > 1e-9 or abs(v["orth"]) > 1e-9
                for v in facets_dict.values()
            )
            lanes_cal = {
                key: float(self.params[key]) for key in DEFAULT_LANE_CALIBRATION
            }
            has_lane_cal = any(
                abs(lanes_cal[k] - v) > 1e-9
                for k, v in DEFAULT_LANE_CALIBRATION.items()
            )
            metadata = {
                "version": 2,
                "source": Path(input_path).name,
                "created_at": datetime.now(UTC).isoformat(),
                "width_mm": round(float(self.params.get("samplexsize", 0.0)), 3),
                "height_mm": round(float(self.params.get("sampleysize", 0.0)), 3),
                "lanes": int(round(float(self.params.get("lanes", 0)))),
                "lanewidth_mm": round(float(self.params.get("lanewidth", 0.0)), 4),
                "exposures": int(self.exposures),
                "positiveresist": bool(self.positiveresist),
                "grayscale": bool(self.grayscale),
                "facet_correction": has_facet_cal,
                "lane_correction": has_lane_cal,
                "facets": facets_dict if has_facet_cal else {},
                "lanes_cal": lanes_cal,
            }
            preview_png = plotter.render_preview_png_bytes(
                self.readbin(),
                cfg=self.cfg,
                correction=self.correction,
                exposures=self.exposures,
                color_lanes=True,
                view="substrate",
                machine=self.machine,
                coord=self._last_coord,
            )
            io.embed_pat_envelope(self._last_output_path, metadata, preview_png)
        return duration

    def img_to_bin(
        self,
        img_name: str | Path,
        bin_name: str | Path | None = None,
        camera: bool = False,
        mode: str | None = None,
        **kwargs,
    ) -> float:
        """Alias for :meth:`generate`."""
        return self.generate(
            img_name, output_path=bin_name, camera=camera, mode=mode, **kwargs
        )

    def writebin(
        self, pixeldata: np.ndarray, filename: str | Path = "test.bin"
    ) -> Path:
        """Encode packed bitmap scanline data directly into an event-driven ``.bin``/``.pat`` file."""
        out_path = Path(filename)
        if not out_path.is_absolute():
            out_path = self.cfg.paths["patterns"] / out_path
        out_path = io.tagged_bin_path(out_path, self.params)
        self._last_output_path = out_path
        io.write_binary_file(pixeldata, self.params, out_path)
        return out_path

    def _resolve_bin_path(self, filename: str | Path | None = None) -> Path:
        if filename is None:
            if self._last_output_path is None:
                raise ValueError("No output path specified or recorded yet")
            filename = self._last_output_path
        in_path = Path(filename)
        if not in_path.is_absolute() and not in_path.exists():
            in_path = self.cfg.paths["patterns"] / in_path
        if not in_path.exists():
            tagged_path = io.tagged_bin_path(in_path, self.params)
            if tagged_path.exists():
                in_path = tagged_path
        return in_path

    def readbin_events(self, filename: str | Path | None = None) -> dict:
        """Read raw FPGA tick events from an event-driven ``.bin``/``.pat`` file."""
        in_path = self._resolve_bin_path(filename)
        facets, lanes, width, lines_events = io.read_binary_events(in_path)
        return {
            "events": lines_events,
            "metadata": {
                "lanes": lanes,
                "lanewidth": width,
                "facetsinlane": facets,
            },
        }

    def readbin(
        self, filename: str | Path | None = None, grayscale: bool | None = None
    ) -> dict:
        """Read back an event-driven ``.bin``/``.pat`` file into unpacked bits or 8-bit intensities."""
        in_path = self._resolve_bin_path(filename)
        use_gray = self.grayscale if grayscale is None else bool(grayscale)

        if use_gray:
            facets, lanes, width, data = io.read_grayscale_binary_file(
                in_path, self.cfg.laser_timing, int(self.params["bitsinscanline"])
            )
        else:
            facets, lanes, width, data_bytes = io.read_binary_file(
                in_path, self.cfg.laser_timing, int(self.params["bitsinscanline"])
            )
            data = np.unpackbits(data_bytes, bitorder=self.bitorder)
        return {
            "data": data,
            "metadata": {
                "lanes": lanes,
                "lanewidth": width,
                "facetsinlane": facets,
            },
        }

    def plot(
        self,
        ptrn_data: dict | None = None,
        filename: str = "plot",
        color_lanes: bool = True,
        view: str = "substrate",
    ) -> np.ndarray:
        """Render an event-driven pattern dictionary (or last written file) to a debug PNG."""
        if ptrn_data is None:
            ptrn_data = self.readbin()
        return plotter.plot_pattern(
            ptrn_data,
            cfg=self.cfg,
            correction=self.correction,
            exposures=self.exposures,
            filename=filename,
            color_lanes=color_lanes,
            view=view,
            machine=self.machine,
            coord=self._last_coord,
        )

    plotptrn = plot


def _cli(
    input_file: str = "combined_grid_test.svg",
    output_file: str | None = None,
    mode: str = "auto",
    correction: bool | None = None,
    facet_correction: bool | None = None,
    lane_correction: bool | None = None,
    calibration: str | None = None,
    esp32: str | None = None,
    password: str | None = None,
    upload: bool = False,
    exposures: int = 1,
    positiveresist: bool = False,
    mirror_x: bool = False,
    mirror_y: bool = False,
    rotation: float = 0.0,
    plot: bool = True,
    align: str = "laserhead",
):
    """CLI entry point to compile an SVG or raster image into an exposure file."""
    from ..log_setup import configure_logging

    configure_logging(logging.DEBUG)

    effective_correction, client = resolve_cli_calibration(
        correction=correction,
        calibration=calibration,
        esp32=esp32,
        password=password,
        upload=upload,
        facet_correction=facet_correction,
        lane_correction=lane_correction,
    )

    engine = ExposureEngine(
        correction=effective_correction,
        exposures=exposures,
        mode=mode,
        placement=SubstratePlacement(
            align=align,
            rotation_deg=float(rotation),
            mirror_x=bool(mirror_x),
            mirror_y=bool(mirror_y),
        ),
        positiveresist=bool(positiveresist),
    )
    duration = engine.generate(input_file, output_path=output_file)
    logger.info(
        f"Exposure complete (mode={engine._last_mode}, duration={duration:.2f} min): "
        f"{engine._last_output_path}"
    )
    if plot:
        pattern_data = engine.readbin()
        engine.plot(pattern_data)
    if upload:
        if engine._last_output_path is None:
            raise RuntimeError("No generated output file to upload")
        if client is None:
            client = Esp32WebClient(
                str(esp32), password=None if password is None else str(password)
            )
        resp = client.upload_file(engine._last_output_path)
        logger.info(f"Uploaded {engine._last_output_path.name} to ESP32: {resp}")


def main():
    fire.Fire(_cli)


if __name__ == "__main__":
    main()
