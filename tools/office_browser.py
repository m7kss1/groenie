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
        config = page.request.get(url + "config").json()
        expect(page.locator("#loading")).to_be_hidden(timeout=30000)
        expect(page.locator("#connection")).to_have_text("Live")
        page.wait_for_function("document.querySelector('#eye').naturalWidth === 640")
        assert page.locator("#world").evaluate("(c) => c.width > 500 && !!c.getContext('webgl2')")
        page.locator("#pause").click()
        expect(page.locator("#connection")).to_have_text("Paused")
        paused = page.request.get(url + "state").json()["time_s"]
        page.wait_for_timeout(200)
        assert page.request.get(url + "state").json()["time_s"] == paused
        page.locator("#pause").click()
        expect(page.locator("#connection")).to_have_text("Live")
        page.locator("#room").click()
        expect(page.locator("#room")).to_have_attribute("aria-pressed", "true")
        page.locator("#follow").click()
        page.set_viewport_size({"width": 390, "height": 844})
        assert page.evaluate("document.documentElement.scrollWidth") == 390
        page.set_viewport_size({"width": 1500, "height": 940})
        for mode, spec in config["scenarios"].items():
            button = page.locator(f'[data-mode="{mode}"]')
            if spec["group"] != "Rover":
                page.locator("#more").click()
            if not spec["available"]:
                expect(button).to_be_disabled()
                if spec["group"] != "Rover":
                    page.keyboard.press("Escape")
                continue
            button.click()
            expect(button).to_have_attribute("aria-pressed", "true", timeout=10000)
            assert page.request.get(url + "state").json()["scenario"] == mode
            if mode == "rover":
                page.locator("#map").click()
                expect(page.locator("#survey")).to_be_visible()
                page.wait_for_function("document.querySelector('#floor').width > 320")
                assert page.request.get(url + "map").json()["free"]
                page.locator("#follow").click()
                page.locator("#home").click()
                expect(page.locator("#home")).to_have_text("Resume")
                page.locator("#home").click()
                expect(page.locator("#home")).to_have_text("Go home")
            if mode in ("discover", "neural", "rover"):
                page.locator("#swatch").fill("#e62481")
                page.locator("#sample").click()
                expect(page.locator("#sample")).to_have_text("Hide object")
                state = page.request.get(url + "state").json()
                assert state["presented"] and state["sample_color"] == "e62481"
                page.locator("#sample").click()
                expect(page.locator("#sample")).to_have_text("Show object")
            if mode == "rover":
                page.locator("#layout").select_option("11")
                expect(page.locator("#layout")).to_have_value("11")
                page.wait_for_function(
                    "() => fetch('/state').then(r=>r.json()).then(s=>s.floor_seed===11)"
                )
                expect(page.locator("#score")).to_contain_text("surveyed")
                for width in (320, 390, 768, 1024):
                    page.set_viewport_size({"width": width, "height": 850})
                    assert page.evaluate("document.documentElement.scrollWidth <= innerWidth"), (
                        width
                    )
                page.set_viewport_size({"width": 1500, "height": 940})
            if mode in ("memory", "return", "person"):
                expect(page.locator("#interact")).to_be_hidden()
                expect(page.locator("#score")).not_to_be_empty()
            if spec["group"] == "Vision":
                expect(page.locator("#phase")).to_have_text("Tracking", timeout=12000)
        page.locator("#record").click()
        expect(page.locator("#record")).to_have_text("Stop")
        expect(page.locator("#delay")).to_be_disabled()
        page.wait_for_timeout(450)
        page.locator("#record").click()
        expect(page.locator("#record")).to_have_text("Record")
        expect(page.locator("#phase")).to_have_text("Stopped")
        page.locator("#review").click()
        mcap = page.locator('#runs a[href$=".mcap"]').first
        response = page.request.get(url.rstrip("/") + mcap.get_attribute("href"))
        assert response.body().startswith(b"\x89MCAP")
        if config["studio"]:
            with page.expect_popup() as popup:
                page.locator("#runs a").first.click()
            replay = popup.value
            expect(replay.get_by_text("/groenie/eye", exact=True).first).to_be_visible(
                timeout=30000
            )
            assert "remote-file" in replay.url
            replay.close()
            page.locator("#results [data-close]").click()
            with page.expect_popup() as popup:
                page.locator("#studio").click()
            expect(popup.value.get_by_text("Left foot (N)", exact=True).first).to_be_visible(
                timeout=30000
            )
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
            env={
                **os.environ,
                "MUJOCO_GL": "egl",
                "GROENIE_NVIDIA": "0",
                "GROENIE_PEOPLE": "0",
                "OPENBLAS_NUM_THREADS": "1",
            },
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
            print("Verified the console, available scenarios and MCAP recording.")
        finally:
            server.terminate()
            server.wait(timeout=15)


if __name__ == "__main__":
    main()
