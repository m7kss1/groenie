"""Exercise the actual Studio web bundle against an isolated loopback world."""

import asyncio
import os
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from urllib.request import urlopen


def serve_local(directory, port):
    from groenie.lab.experiments import Lab
    from groenie.lab.studio import serve

    lab = Lab(Path(directory), networks={})
    try:
        asyncio.run(
            serve(lab, SimpleNamespace(tailnet=False, port=port, scenario="office", delay=20))
        )
    finally:
        lab.close()


def check(url):
    from playwright.sync_api import expect, sync_playwright

    with sync_playwright() as pw:
        browser = pw.chromium.launch(args=["--enable-unsafe-swiftshader"])
        page = browser.new_page(viewport={"width": 1500, "height": 940})
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(url, wait_until="domcontentloaded")
        studio = page.frame_locator("iframe")
        expect(studio.get_by_text("Left foot (N)", exact=True).first).to_be_visible(timeout=30000)
        expect(studio.get_by_text("/groenie/eye", exact=True).first).to_be_visible()
        scenarios = [
            ("v02", "Stride", "Walk"),
            ("v03", "Balance", "Walk"),
            ("discover", "Discover", "Explore"),
            ("explore", "Explore", "Explore"),
            ("follow", "Approach", "Approach"),
        ]
        if all(Path(f"build/isaac/{name}.npz").is_file() for name in ("velocity", "avoid")):
            scenarios.append(("neural", "Autonomy", "Explore"))
            scenarios.append(("rover", "Rover", "Watch"))
        for mode, title, phase in scenarios:
            button = page.get_by_role("button", name=title, exact=True)
            button.click()
            expect(button).to_have_attribute("aria-pressed", "true")
            expect(page.locator("#phase")).to_contain_text(phase, timeout=12000)
            assert page.request.get(url + "state").json()["mode"] == mode
            if mode == "rover":
                page.locator("#map").click()
                expect(page.locator("#survey")).to_be_visible()
                assert page.request.get(url + "map").json()["free"]
                page.locator("#dismiss").click()
                page.locator("#home").click()
                expect(page.locator("#home")).to_have_text("Resume")
                page.locator("#home").click()
            if mode in ("discover", "neural", "rover"):
                page.locator("#swatch").fill("#e62481")
                page.get_by_role("button", name="Show object").click()
                expect(page.locator("#sample")).to_have_text("Hide object")
                state = page.request.get(url + "state").json()
                assert state["presented"] and state["sample_color"] == "e62481"
                page.locator("#sample").click()
                expect(page.locator("#sample")).to_have_text("Show object")
        for mode, title in [
            ("track", "Follow ball"),
            ("recover", "Occlusion"),
            ("select", "Pick blue"),
        ]:
            button = page.get_by_role("button", name=title, exact=True)
            button.click()
            expect(button).to_have_attribute("aria-pressed", "true")
            expect(page.locator("#phase")).to_contain_text("Tracking", timeout=12000)
            assert page.request.get(url + "state").json()["mode"] == mode
        page.locator("#record").click()
        expect(page.locator("#record")).to_contain_text("Stop")
        page.wait_for_function("document.querySelector('#phase').innerText.includes('1 lock')")
        page.locator("#record").click()
        expect(page.locator("#record")).to_contain_text("Record")
        page.locator("#review").click()
        with page.expect_popup() as popup:
            page.locator("#runs a").first.click()
        replay = popup.value
        expect(replay.get_by_text("/groenie/eye", exact=True).first).to_be_visible(timeout=30000)
        assert "remote-file" in replay.url
        assert not errors, errors
        browser.close()


def main():
    if len(sys.argv) == 3:
        serve_local(sys.argv[1], int(sys.argv[2]))
        return
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    url = f"http://127.0.0.1:{port}/"
    with tempfile.TemporaryDirectory() as directory:
        server = subprocess.Popen(
            [sys.executable, "-m", "tools.office_browser", directory, str(port)],
            env={**os.environ, "MUJOCO_GL": "egl"},
        )
        try:
            for _ in range(120):
                if server.poll() is not None:
                    raise RuntimeError("The test office exited during startup")
                try:
                    with urlopen(url + "state", timeout=2):
                        break
                except OSError:
                    time.sleep(0.25)
            else:
                raise TimeoutError("Office server did not start")
            check(url)
            print("Studio connected, switched targets, recorded and reopened MCAP.")
        finally:
            server.terminate()
            server.wait(timeout=15)


if __name__ == "__main__":
    main()
