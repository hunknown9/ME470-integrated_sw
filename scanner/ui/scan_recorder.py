"""Saves one capture and the robot state at each view of a real-arm scan (Run scan).

Scan folder (robot <-> pipeline contract, ME470-point-cloud-processing docs/system_and_interface.md):

    <capture folder>/scan_YYYYmmdd_HHMMSS/
        job.json                     object size etc. (pipeline job config)
        view_000.ply / .npz / .json  plan view 1: point cloud (camera frame, metres), raw payload,
        view_002.ply / .npz / .json  metadata + robot state (scanner/arm/view_record.py)
        ...

File number = plan view number - 1 (view 3 of the Scan Path list -> view_002), so a file always
maps to the same waypoint. system.json (hand-eye, table plane) is not written here: it belongs to
the cell and comes from the pipeline side.

At each view: the runner holds the arm, the recorder waits the runner's capture_at_s ([scan]
capture_at_s, 6 s of a 7.5 s dwell: just before the next move), reads the measured joints,
asks the camera thread for the next frame with the robot state as extra JSON keys, and releases
the runner when the files are written (or after TIMEOUT_S / a failure, with a message: the scan
goes on).
"""

from __future__ import annotations

import json
import re
from datetime import datetime
from pathlib import Path

from PySide6 import QtCore

from ..arm.view_record import view_record

TIMEOUT_S = 15.0        # no frame saved by then: go on without it


def view_file(name: str) -> str:
    """'view 3' -> 'view_002'; other names unchanged but made file-safe."""
    m = re.fullmatch(r"view (\d+)", name)
    return f"view_{int(m.group(1)) - 1:03d}" if m else re.sub(r"\W+", "_", name)


class ScanRecorder(QtCore.QObject):
    message = QtCore.Signal(str)

    def __init__(self, acquisition, capture_dir: Path, scan_plan=None, parent=None):
        super().__init__(parent)
        self.acquisition = acquisition
        self.capture_dir = Path(capture_dir)
        self.scan_plan = scan_plan
        self.folder: Path | None = None
        self.saved: list[str] = []
        self._runner = None
        self._pending = None            # (tag, runner)
        self._timeout = QtCore.QTimer(self)
        self._timeout.setSingleShot(True)
        self._timeout.timeout.connect(self._on_timeout)
        acquisition.tagged_capture_saved.connect(self._on_saved)
        acquisition.tagged_capture_failed.connect(self._on_failed)

    def start(self, runner) -> None:
        """A scan starts: new scan folder, job.json, capture at every view of ``runner``."""
        self._runner = runner
        self.saved = []
        self.folder = self.capture_dir / f"scan_{datetime.now():%Y%m%d_%H%M%S}"
        self.folder.mkdir(parents=True, exist_ok=True)
        (self.folder / "job.json").write_text(json.dumps(self._job(runner.arm.model), indent=1))
        runner.arrived_at.connect(self._on_arrived)
        runner.finished.connect(self._on_finished)
        self.message.emit(f"scan folder {self.folder}")

    def _on_finished(self, done: bool) -> None:
        """The scan ended: say where its views are (input of the point-cloud pipeline)."""
        if self.folder is not None:
            n = len(self.saved)
            self.message.emit(f"{'scan done' if done else 'scan stopped'}: {n} view(s) saved in {self.folder}")

    def _job(self, scene) -> dict:
        """job.json; "object" {length, width, height} is always written (the pipeline needs it for
        the crop): from the Scan Path sizes, else the box of the model the arm checks against."""
        job = {"units": "mm", "name": self.folder.name, "footprint": "box",
               "placement_tolerance_mm": 10.0, "output_voxel_mm": 1.0,
               "_note": "written by the operator app; tolerance and voxel are the pipeline template defaults"}
        plan = self.scan_plan
        if plan is not None:
            length, width, height = plan.object_size_mm()
            job["object"] = {"length": round(length, 2), "width": round(width, 2), "height": round(height, 2)}
            if plan.range is not None:
                job["size_range_in"] = plan.range.size_in
            model = plan.base_model
            job["waypoint_set"] = model.waypoint_set
            job["object_centre_xy_mm"] = list(model.wp_object_xy)
        else:
            size = [round(float(v), 2) for v in scene.box_size]
            job["object"] = {"length": size[0], "width": size[1], "height": size[2]}
            centre = scene.box_min + scene.box_size / 2
            job["object_centre_xy_mm"] = [round(float(centre[0]), 2), round(float(centre[1]), 2)]
        return job

    def _on_arrived(self, index: int, name: str, q_from) -> None:
        runner = self.sender()
        if runner is not self._runner:
            return
        runner.hold()
        speed = getattr(runner.arm, "speed_factor", 1.0)
        QtCore.QTimer.singleShot(int(1000 * runner.capture_at_s / speed),
                                 lambda: self._capture(runner, name, q_from))

    def _capture(self, runner, name: str, q_from) -> None:
        if not runner.running:          # stopped while settling
            runner.release()
            return
        rec = view_record(runner.arm.model, runner.arm.joints(), q_from)
        rec["view"] = name
        if self.scan_plan is not None and self.scan_plan.range is not None:
            rec["size_in"] = self.scan_plan.range.size_in
        file = view_file(name)
        if file.startswith("view_") and file[5:].isdigit():
            rec["id"] = int(file[5:])       # the pipeline's view id = the file number
        tag = (id(runner), file)
        self._pending = (tag, runner)
        self._timeout.start(int(1000 * TIMEOUT_S))
        self.acquisition.request_capture(directory=self.folder, name=file, flat=True, extra=rec, tag=tag)

    def _done(self, text: str) -> None:
        _, runner = self._pending
        self._pending = None
        self._timeout.stop()
        self.message.emit(text)
        runner.release()

    def _on_saved(self, paths, tag) -> None:
        if self._pending is not None and tag == self._pending[0]:
            self.saved.append(tag[1])
            self._done(f"saved {tag[1]} ({paths.npz.parent.name})")

    def _on_failed(self, tag, why: str) -> None:
        if self._pending is not None and tag == self._pending[0]:
            self._done(f"NOT saved {tag[1]}: {why}; the scan goes on")

    def _on_timeout(self) -> None:
        if self._pending is not None:
            self._done(f"NOT saved {self._pending[0][1]}: no frame within {TIMEOUT_S:.0f} s; "
                       "the scan goes on")
