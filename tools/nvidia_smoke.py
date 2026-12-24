"""End-to-end check using the actual head camera and both local model APIs."""

from groenie.lab.advisor import Sighting, Snapshot, caption, decide, discover
from groenie.lab.discovery import crop, regions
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

    trial = Trial("discover", {})
    try:
        # Exercise the actual image proposals and open captions. Only this test
        # knows the reference scene. No names or object positions reach Cosmos.
        for _ in range(75):
            trial.step(None)
        image = trial.eye.pixels("head_camera")
        patches = {
            k: crop(image, x, y, size)
            for k, (_, x, y, size, clipped) in enumerate(regions(image), 1)
            if not clipped
        }
        names = caption(patches)
        print("Camera labels", names)
        if len(set(names.values())) < 2:
            raise SystemExit("Expected two distinct descriptions")
        for studied in names:
            items = [Sighting(k, name, 0, 5 if k == studied else 0) for k, name in names.items()]
            goal = discover(items, 0.6, "none")
            print("Familiar", names[studied], "choice", goal)
            if goal.target not in names or goal.target == studied:
                raise SystemExit("Expected the unfamiliar target when only memory changes")
    finally:
        trial.close()


if __name__ == "__main__":
    main()
