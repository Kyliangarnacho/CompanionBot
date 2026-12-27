"""One optional layer on the canonical Nav2 configuration; no motion owner."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path


def social_parameters(parameters, mode, policy, qualification_file):
    if mode not in ("BASELINE", "SHADOW", "SOCIAL"):
        raise ValueError("social_mode must be BASELINE, SHADOW or SOCIAL")
    result = deepcopy(parameters)
    if mode == "BASELINE":
        return result
    if mode == "SOCIAL":
        path = Path(qualification_file)
        qualification = json.loads(path.read_text())
        if qualification.get("schema_version") != 1 or qualification.get("social_motion_qualified") is not True:
            raise ValueError("SOCIAL motion is unqualified: " + "; ".join(qualification.get("blockers", [])))
        # A qualification must bind both actual Gate 0 and perception evidence.
        for key in ("gate0", "perception"):
            evidence = qualification[key]
            source = Path(evidence["path"])
            record = json.loads(source.read_text())
            if hashlib.sha256(source.read_bytes()).hexdigest() != evidence["sha256"] or record.get("passed") is not True:
                raise ValueError("SOCIAL qualification evidence changed: " + key)
    for namespace in ("local_costmap", "global_costmap"):
        config = result[namespace][namespace]["ros__parameters"]
        if "social_layer" in config["plugins"] or "social_layer" in config:
            raise ValueError("social layer must have one canonical configuration")
        if config["plugins"][-1] != "inflation_layer":
            raise ValueError("review social composition when the frozen costmap order changes")
        config["plugins"].append("social_layer")
        config["social_layer"] = {**policy, "shadow": mode == "SHADOW"}
    return result
