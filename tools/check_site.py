"""Exercise the actual Pages bundle under a project subpath with no studio."""

import csv
import os
import shutil
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from statistics import median
from zipfile import ZipFile

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]


def verify(base):
    with sync_playwright() as pw:
        browser = pw.chromium.launch(
            executable_path=os.environ.get("CHROME_PATH") or shutil.which("google-chrome"),
            args=["--enable-unsafe-swiftshader"],
        )
        page = browser.new_page(viewport={"width": 1366, "height": 910}, reduced_motion="reduce")
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on("response", lambda r: errors.append(r.url) if r.status >= 400 else None)
        # Keep CI deterministic if the campaign font host is unavailable.
        page.route("https://clickhouse.com/**", lambda route: route.abort())
        page.goto(base)
        page.wait_for_selector("#robot:visible", timeout=20000)
        assert page.locator("html").get_attribute("lang") == "en"
        assert not page.locator("audio,video,iframe,form,input:not([type=range])").count()
        page.get_by_role("button", name="Play motion").click()
        page.get_by_role("button", name="Pause motion").click()
        model = page.locator("#robot")
        page.wait_for_timeout(500)
        exterior = model.screenshot()
        page.get_by_role("button", name="Open covers").click()
        page.wait_for_timeout(500)
        assert model.screenshot() != exterior
        model.press("ArrowRight")
        page.wait_for_timeout(500)
        model.press("Home")
        page.get_by_role("button", name="Close covers").click()
        for link in page.locator('a[href^="#"]').all():
            assert page.locator(link.get_attribute("href")).count() == 1
        for width in (320, 390, 768, 1024, 1440):
            page.set_viewport_size({"width": width, "height": 850})
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth"), width
        assert page.request.get(base + "Groenie-v01.glb").body().startswith(b"glTF")
        page.locator("#time").press("Home")
        assert "0.00 m walked" in page.locator("#distance").inner_text()
        page.locator("#time").press("End")
        assert page.locator("#elapsed").inner_text() == "4:00"
        with page.expect_download() as trials:
            page.get_by_role("link", name="Trial data").click()
        with trials.value.path().open(newline="") as rows:
            data = list(csv.DictReader(rows))
        roam = [r for r in data if not r["home_at_s"]]
        assert [int(r["seed"]) for r in roam] == list(range(100))
        assert all(r["contact"] == r["fall"] == "False" for r in data)
        assert all(r["outcome"] == "Complete" and float(r["time_s"]) == 60 for r in roam)
        home = [r for r in data if r["home_at_s"]]
        assert [int(r["home_at_s"]) for r in home] == [28] * 6 + [60] * 6
        assert all(
            r["outcome"] == "Home"
            and float(r["outward_m"]) >= 0.40
            and float(r["home_error_m"]) <= 0.25
            for r in home
        )
        distance = median(float(r["path_m"]) for r in roam)
        assert f"{distance:.2f} m" in page.locator("#route").inner_text()
        with page.expect_download() as download:
            page.get_by_role("link", name="Download build kit").click()
        with ZipFile(download.value.path()) as kit:
            assert kit.testzip() is None
            assert {
                "STL/91_HornGauge.stl",
                "STL/01_Hood.stl",
                "Groenie-v01.glb",
                "hardware/axes.csv",
                "firmware/sensors/sensors.ino",
                "print-plan.csv",
                "walk/loads.csv",
                "Groenie-build.xlsx",
                "fasteners.csv",
                "loom.csv",
            } <= set(kit.namelist())
        with page.expect_download() as download:
            page.get_by_role("link", name="first print set").click()
        with ZipFile(download.value.path()) as kit:
            assert kit.testzip() is None
            assert {"01-Fit.3mf", "02-LeftLeg.3mf", "hardware/first-build.md"} <= set(
                kit.namelist()
            )
            assert kit.read("Left-leg.glb").startswith(b"glTF")
            assert "STL/01_Hood.stl" not in kit.namelist()
        assert not errors, errors
        browser.close()


if __name__ == "__main__":
    handler = partial(SimpleHTTPRequestHandler, directory=str(ROOT / "build"))
    with ThreadingHTTPServer(("127.0.0.1", 0), handler) as server:
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            verify(f"http://127.0.0.1:{server.server_port}/pages/")
        finally:
            server.shutdown()
    print("WebGL, five viewport sizes, navigation and downloads passed.")
