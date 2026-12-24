"""One owner for MuJoCo, EGL and the writer. Only finite trials go to disk."""

import json
import shutil
from datetime import UTC, datetime

import foxglove as fg
from mcap.writer import MCAP0_MAGIC

from .telemetry import Stream
from .trial import Trial

RECORD_BYTES = 1_000_000_000


class Lab:
    def __init__(self, directory):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.stream = Stream()
        self.writer = self.trial = self.view = None
        self.paused = False
        self.sequence = 0

    def begin(self, mode, *, delay=20, live=False, seed=None, sil=False):
        if self.writer:
            raise RuntimeError("Wait for the current trial or stop it first")
        if not live and shutil.disk_usage(self.directory).free < RECORD_BYTES:
            raise RuntimeError("Recording requires 1 GB of free disk space")
        trial = Trial(mode, delay=delay, live=live, seed=seed, sil=sil)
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
        trial.step()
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
            # The SDK may only log a disk error. A complete MCAP ends with a second magic.
            with self.partial.open("rb") as recording:
                size = recording.seek(0, 2)
                recording.seek(max(0, size - len(MCAP0_MAGIC)))
                if size <= len(MCAP0_MAGIC) or recording.read() != MCAP0_MAGIC:
                    raise RuntimeError("Incomplete MCAP recording. Check disk space and quota.")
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
