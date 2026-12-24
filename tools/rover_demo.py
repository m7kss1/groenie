"""Record a repeatable, real-time office experiment with two object presentations."""

import json
import time

from groenie.lab.experiments import Lab
from groenie.lab.studio import OUTPUT
from groenie.lab.vision import present


def main():
    lab = Lab(OUTPUT / "runs", networks={})
    try:
        lab.begin("rover", delay=20)
        print(lab.run_id, flush=True)
        start = time.monotonic()
        trial = lab.trial
        previous = None
        while lab.writer:
            if trial.tick in (1100, 2050, 3000, 3800):
                trial.presented = trial.tick in (1100, 3000)
                trial.sample_color = "0ed18a"
                present(trial.sim, trial.presented, trial.sample_color)
            lab.advance()
            if trial.tick % 20 == 0 or trial.result:
                status = trial.state()
                key = (status["phase"], status["object"], status["intent"], status["decisions"])
                if previous != key:
                    print(status["time_s"], *key, status["reason"], flush=True)
                    previous = key
            time.sleep(max(0, start + trial.tick / 100 - time.monotonic()))
        print(json.dumps(trial.state()))
        if trial.result != "Settled":
            raise SystemExit(1)
    finally:
        lab.close()


if __name__ == "__main__":
    main()
