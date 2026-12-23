"""End-to-end check using the actual head camera and both local model APIs."""

from groenie.lab.advisor import Snapshot, decide
from groenie.lab.trial import Trial


def main():
    trial = Trial("follow", {})
    try:
        # The target is already in frame. Change only the depth condition
        # to verify that the planner distinguishes the two available skills.
        jpeg = trial.eye.capture("head_camera", "JPEG")
        for near, expected in [(False, "approach"), (True, "watch")]:
            scene, skill = decide(Snapshot(0, True, near, 0, 0, jpeg))
            print(f"Camera: {scene}, near: {near}, action: {skill}")
            if (scene, skill) != ("ball", expected):
                raise SystemExit("Unexpected model output")
    finally:
        trial.close()


if __name__ == "__main__":
    main()
