"""Optional UI check; requires an already-installed Playwright and Chromium.

python3 tests/browser_smoke.py [--screenshot /tmp/project3-viewer.png]
This is a developer check, not a runtime/build dependency.
"""
import argparse
import json
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]


def port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def main():
    from playwright.sync_api import sync_playwright
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--screenshot",default="/tmp/project3-viewer.png")
    args=parser.parse_args()
    runtime_port,http_port=port(),port()
    with tempfile.TemporaryDirectory() as directory:
        commands=[[sys.executable,"src/main.py","--demo","--port",str(runtime_port),"--fsm-dir",directory],
                  [sys.executable,"src/viewer.py","--port",str(http_port),"--runtime-port",str(runtime_port)]]
        processes=[subprocess.Popen(c,cwd=PROJECT,stdout=subprocess.PIPE,stderr=subprocess.PIPE) for c in commands]
        try:
            with sync_playwright() as playwright:
                browser=playwright.chromium.launch()
                page=browser.new_page(viewport={"width":1440,"height":960},accept_downloads=True)
                errors=[]
                page.on("pageerror",lambda e:errors.append(str(e)))
                base="http://127.0.0.1:"+str(http_port)
                for _ in range(60):
                    try:
                        page.goto(base,timeout=2000)
                        break
                    except Exception:
                        time.sleep(.05)
                page.locator("#robot-file").set_input_files(str(PROJECT/"examples/demo_arm.urdf"))
                page.wait_for_function("document.querySelector('#model-info').textContent.includes('7 links')")
                page.locator("#logic-file").set_input_files(str(PROJECT/"examples/wave.json"))
                page.wait_for_function("document.querySelector('#editor').value.includes('raised')")
                page.locator("#deploy").click()
                page.wait_for_function("document.querySelector('#state').textContent.includes('Running')")
                page.wait_for_function("document.querySelector('#state').textContent.includes('raised')",timeout=10000)
                page.screenshot(path=args.screenshot)
                page.locator("#pause").click()
                page.wait_for_function("document.querySelector('#state').textContent.includes('Paused')")
                page.locator("#pose-name").fill("my_pose")
                page.locator("#capture").click()
                page.wait_for_function("document.querySelector('#editor').value.includes('my_pose')")
                page.locator("#identifier").fill("browser_dance")
                page.locator("#save").click()
                page.wait_for_timeout(300)
                page.locator("#refresh").click()
                page.wait_for_function("document.querySelector('#saved').textContent.includes('browser_dance')")
                page.locator("#joints input[type=number]").first.fill("0.3")
                page.locator("#joints input[type=number]").first.press("Tab")
                page.locator("#gx").fill("0.2")
                page.locator("#world").click()
                page.locator("#present").click()
                page.wait_for_function("document.body.classList.contains('presentation')")
                page.keyboard.press("Escape")
                with page.expect_download() as download:
                    page.locator("#download").click()
                saved=download.value.path()
                assert json.loads(Path(saved).read_text())["states"][-1]["name"]=="my_pose"
                page.locator("#record").click()
                page.wait_for_timeout(350)
                with page.expect_download() as download:
                    page.locator("#record").click()
                assert Path(download.value.path()).stat().st_size>0
                assert not errors,errors
                browser.close()
                print("Browser checks passed. Screenshot:",args.screenshot)
        finally:
            for process in processes:
                process.terminate()
                _,stderr=process.communicate(timeout=5)
                if stderr:
                    raise RuntimeError(stderr.decode())


if __name__=="__main__":
    main()
