# IHM - Braço Robótico 6DOF

Interface Homem-Máquina em Python + Flet para controle de braço robótico 6DOF via ESP32.

## Estrutura

| Arquivo | Responsabilidade |
|---------|-----------------|
| `main.py` | Entry point — configura tema e janela |
| `robot_config.py` | Parâmetros DH e limites (único arquivo que muda com dimensões reais) |
| `robo_ihm/ui.py` | Interface Flet — layout, componentes e callbacks |
| `robo_ihm/kinematics.py` | Cinemática direta (FK), inversa (IK), DH |
| `robo_ihm/serial_comm.py` | Comunicação serial thread-safe com ESP32 |

## Executar

```bash
python -m venv .venv
.venv\Scripts\Activate.ps1   # Windows
pip install -r requirements.txt
python main.py
```

Ou com o runner do Flet:
```bash
flet run main.py
```
