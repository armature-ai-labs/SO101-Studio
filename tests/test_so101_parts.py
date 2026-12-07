"""
Risk pinned: the 3D twin draws the model the FK computes. static/js/so101_parts.js copies each visual mesh's body and
placement from so101_new_calib.xml; a part left behind after a model update would float off its link.
Run: .venv/bin/python -m pytest tests/test_so101_parts.py
"""

import json
import os
import xml.etree.ElementTree as ET

STUDIO_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MJCF = os.path.join(STUDIO_DIR, "mujoco_env", "models", "so101", "so101_new_calib.xml")
PARTS_JS = os.path.join(STUDIO_DIR, "static", "js", "so101_parts.js")
MESH_DIR = os.path.join(STUDIO_DIR, "static", "assets", "meshes", "so101")


def model_parts():
    return [(body.get("name"), geom.get("mesh"), [float(v) for v in geom.get("pos").split()],
             [float(v) for v in geom.get("quat").split()])
            for body in ET.parse(MJCF).getroot().iter("body")
            for geom in body.findall("geom") if geom.get("class") == "visual"]


def browser_parts():
    source = open(PARTS_JS).read()
    table = source[source.index("["):source.rindex("]") + 1]
    return json.loads(table)


def test_browser_parts_match_the_model_and_have_meshes():
    parts = browser_parts()
    assert [(p["body"], p["mesh"], p["pos"], p["quat"]) for p in parts] == model_parts()
    for part in parts:
        assert os.path.exists(os.path.join(MESH_DIR, part["mesh"] + ".stl")), part["mesh"]
