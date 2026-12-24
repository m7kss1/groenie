"""One owner for MuJoCo, EGL and the writer. Only finite trials go to disk."""

import json
import shutil
from datetime import UTC, datetime

import foxglove as fg

from .. import ROOT
from .policy import WEIGHTS, session
from .telemetry import Stream
from .trial import Trial

RUNS = ROOT / "build/lab/runs"
RECORD_BYTES = 1_000_000_000


class Lab:
    def __init__(self, directory=RUNS, networks=None):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.networks = networks if networks is not None else {k: session(k) for k in WEIGHTS}
        self.stream = Stream()
        self.writer = self.trial = self.view = None
        self.paused = False
        self.sequence = 0

    def begin(self, mode="observe", speed=0.1, delay=20, *, live=False, seed=None):
        if self.writer:
            raise RuntimeError("Wait for the current trial or stop it first")
        if not live and shutil.disk_usage(self.directory).free < RECORD_BYTES:
            raise RuntimeError("Recording requires 1 GB of free disk space")
        trial = Trial(mode, self.networks, speed=speed, delay=delay, live=live, seed=seed)
        if self.trial:
            self.trial.close()
        self.trial = trial
        self.sequence += 1
        self.paused = False
        self.stream.start()
        self.run_id = "live" if live else datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")
        if not live:
            self.partial = self.directory / (self.run_id + ".partial")
            self.writer = fg.open_mcap(self.partial, context=self.stream.context)
        self.view = self.stream.publish(trial, self.run_id)

    def advance(self):
        trial = self.trial
        if self.paused or trial.result:
            return
        trial.step(self.stream.policy)
        if trial.result:
            self.finish(trial.result)
        elif trial.tick % 2 == 0:
            view = self.stream.publish(trial, self.run_id)
            if view:
                self.view = view

    def finish(self, result):
        trial = self.trial
        self.paused = False
        trial.result = result
        self.view = self.stream.publish(trial, self.run_id)
        if self.writer:
            self.writer.close()
            self.writer = None
            self.partial.rename(self.partial.with_suffix(".mcap"))
            self.partial.with_suffix(".json").write_text(
                json.dumps({"id": self.run_id, **trial.state()}, indent=2) + "\n"
            )

    def history(self):
        return [
            json.loads(p.read_text())
            for p in sorted(self.directory.glob("*.json"), reverse=True)[:30]
            if p.with_suffix(".mcap").is_file()
        ]

    def close(self):
        if self.writer:
            self.finish("Stopped")
        if self.trial:
            self.trial.close()
