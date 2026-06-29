"""Carregamento da configuração central versionada do robô."""

import json
from pathlib import Path


MODEL_PATH = Path(__file__).resolve().parents[2] / "robot_model.json"


def _load_model() -> dict:
    with MODEL_PATH.open("r", encoding="utf-8") as stream:
        model = json.load(stream)
    if model.get("schema_version") != 1 or len(model.get("joints", [])) != 6:
        raise ValueError(f"Modelo inválido: {MODEL_PATH}")
    return model


ROBOT_MODEL = _load_model()

# Adaptador para os consumidores atuais da IHM. d/a/alpha não são inventados:
# a FK usa diretamente os eixos físicos da pose home em robot_model.json.
ROBOT_CONFIG = {
    "name": ROBOT_MODEL["name"],
    "profile": ROBOT_MODEL["profile"],
    "num_joints": len(ROBOT_MODEL["joints"]),
    "kinematic_model": ROBOT_MODEL["kinematic_model"],
    "joints": ROBOT_MODEL["joints"],
    "tcp": ROBOT_MODEL["tcp"],
    "dh_params": [
        {
            "name": joint["name"],
            "d": 0.0,
            "a": 0.0,
            "alpha": 0.0,
            "home": joint["q_home"],
            "theta_offset": joint["theta_offset"],
            "joint_sign": joint["joint_sign"],
            "min": joint["min"],
            "max": joint["max"],
        }
        for joint in ROBOT_MODEL["joints"]
    ],
    "home_position": [joint["q_home"] for joint in ROBOT_MODEL["joints"]],
    "cartesian_limits": {
        "x": (-700, 700), "y": (-700, 700), "z": (0, 800),
        "pitch": (-180, 180), "roll": (-180, 180), "yaw": (-180, 180),
    },
    "ik_defaults": {"x": 0.0, "y": 100.0, "z": 632.0, "pitch": 0, "roll": 0, "yaw": 0},
    "default_baudrate": 115200,
    "invert_dir": [joint["invert_dir"] for joint in ROBOT_MODEL["joints"]],
}


if __name__ == "__main__":
    print(f"{ROBOT_CONFIG['name']} — {ROBOT_CONFIG['profile']}")
    for joint in ROBOT_MODEL["joints"]:
        print(joint["id"], joint["origin_home"], joint["axis_home"])
