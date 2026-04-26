"""robot_config.py — Configuração Central do Robô (VALORES PLACEHOLDER)
★ Alterar estes valores quando as dimensões reais forem definidas.
"""

ROBOT_CONFIG = {
    "name": "Braço 6DOF",
    "num_joints": 6,
    # Tabela DH: cada junta = {d, a, alpha, theta_home, min, max}
    # d e a em mm, alpha/theta_home/min/max em graus
    "dh_params": [
        {"name": "Base",       "d": 150.0, "a": 0.0,   "alpha": 90,  "home": 0.0,  "min": -180, "max": 180},
        {"name": "Ombro",      "d": 0.0,   "a": 300.0, "alpha": 0,   "home": 0.0,  "min": -90,  "max": 90},
        {"name": "Cotovelo",   "d": 0.0,   "a": 250.0, "alpha": -90, "home": 90.0, "min": -180, "max": 180},
        {"name": "Punho 1",    "d": 70.0,  "a": 0.0,   "alpha": 90,  "home": 0.0,  "min": -180, "max": 180},
        {"name": "Punho 2",    "d": 0.0,   "a": 0.0,   "alpha": -90, "home": 0.0,  "min": -180, "max": 180},
        {"name": "Garra Rot.", "d": 80.0,  "a": 0.0,   "alpha": 0,   "home": 0.0,  "min": -180, "max": 180},
    ],
    # Posição Home (graus) — derivada dos "home" acima
    "home_position": [0.0, 0.0, 90.0, 0.0, 0.0, 0.0],
    # Limites do espaço cartesiano para IK (mm/graus) — PLACEHOLDER
    "cartesian_limits": {
        "x": (-500, 800), "y": (-500, 500), "z": (0, 800),
        "pitch": (-180, 180), "roll": (-180, 180), "yaw": (-180, 180),
    },
    # Padrões IK
    "ik_defaults": {"x": 120.0, "y": 50.0, "z": 300.0, "pitch": 0, "roll": 0, "yaw": 0},
    # Serial
    "default_baudrate": 115200,
}

if __name__ == "__main__":
    print("Configuração do Robô:")
    for i, j in enumerate(ROBOT_CONFIG["dh_params"]):
        print(f"  Junta {i+1}: {j['name']} | d={j['d']} a={j['a']} alpha={j['alpha']}° | limites: {j['min']}° a {j['max']}°")
