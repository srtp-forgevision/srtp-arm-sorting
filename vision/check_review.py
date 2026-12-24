"""End-to-end check of one operator review, including a stale image version."""

import base64
import json
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from gland_cell import Cell
from wrist_camera import camera_server


def main():
    cell = Cell(seed=17, limit=1, manual=True)
    try:
        with camera_server(cell, 0) as url:

            def get(path):
                with urlopen(url + path, timeout=5) as response:
                    return response.read()

            def post(code):
                req = Request(
                    url + "review/" + code, data=b"", headers={"Origin": url[:-1], "X-Review": "1"}
                )
                with urlopen(req, timeout=5) as response:
                    return response.status

            submitted = False
            for _ in cell.run():
                if cell.d.time > 60:
                    raise RuntimeError("Timed out waiting for manual review")
                if cell.slots and not submitted:
                    state = json.loads(get("review.json"))
                    decision = json.loads(get("decision.json"))
                    slot, serial, version, _ = state["jobs"][0]
                    assert decision["serial"] == serial and decision["version"] == version
                    assert decision["route"] == "review"
                    code = f"{slot}/{serial}/{version}"
                    assert get("photo/" + code) == base64.b64decode(decision["image"])
                    assert get("inspection.png") != get("photo/" + code)
                    try:
                        post(f"{slot}/{serial}/{version - 1}/pass")
                    except HTTPError as exc:
                        assert exc.code == 409
                    else:
                        raise RuntimeError("Stale review was accepted")
                    status = post(code + "/pass")
                    assert status == 204
                    submitted = True
            assert submitted and cell.history[0] == (1, "pass")
            print("PASS: wrist image, stale version rejection, manual pass and green bin")
    finally:
        cell.close()


if __name__ == "__main__":
    main()
