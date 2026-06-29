# IHM — Braço Robótico 6 DoF

Interface Homem-Máquina (IHM) para controle e monitoramento de um braço robótico antropomórfico de 6 graus de liberdade, com gêmeo digital 3D em tempo real.

![Python](https://img.shields.io/badge/Python-3.10+-blue)
![PyQt6](https://img.shields.io/badge/PyQt6-6.6+-green)
![PyVista](https://img.shields.io/badge/PyVista-0.43+-orange)

---

## Funcionalidades

- **Gêmeo Digital 3D** — Visualização interativa do braço robótico com PyVista/VTK
  - Rotação/zoom com mouse, vistas pré-definidas (ISO, Frente, Lado, Topo)
  - Trail do efetuador, labels nas juntas, envelope de workspace
  - Interpolação suave entre poses (opcional)
  - Fallback automático para visualização 2D se PyVista não estiver instalado
- **Cinemática Direta (FK)** — Calcula pose XYZ do efetuador a partir dos ângulos
- **Cinemática Inversa (IK)** — Solver numérico posicional com ajuste incremental
  X/Y/Z, marcador visual e sugestão segura para alvos fora do alcance
- **Controle por Juntas** — Envio direto de ângulos q1–q6 + garra
- **Sequenciamento** — Tabela de pontos com delay, execução automática, salvar/carregar JSON
- **Comunicação Serial** — Protocolo ASCII com ESP32 (ANG, MOV, HOME, GRP, POS, etc.)
- **Modo Teste** — Simulação completa sem hardware (POS simulados, ACKs automáticos)
- **Interface Dark** — Tema escuro profissional com PyQt6

---

## Estrutura do Projeto

```
ihm2/
├── main.py                  # Entrypoint
├── requirements.txt         # Dependências
├── robo_ihm/
│   ├── __init__.py
│   ├── robot_config.py      # Parâmetros DH, limites, home position
│   ├── kinematics.py        # FK, IK (Pieper), get_joint_positions
│   ├── serial_comm.py       # SerialManager (threads, simulação)
│   ├── serial_worker.py     # SerialWorker (QObject, sinais Qt)
│   ├── robot_3d_widget.py   # Gêmeo Digital 3D (PyVista/VTK)
│   └── ui.py                # Interface PyQt6 completa
├── sequencias/
│   ├── demo_pick_and_place.json
│   └── demo_wave.json
├── plano_implementacao.md   # Plano detalhado de desenvolvimento
├── progress_log.md          # Log de progresso por fase
└── especificacao_ihm_robo_6dof.md  # Especificação do sistema
```

---

## Instalação

### Pré-requisitos
- Python 3.10+
- Windows / Linux / macOS

### Setup

```bash
# Clonar / acessar o diretório
cd ihm2

# Criar ambiente virtual
python -m venv .venv

# Ativar (Windows)
.venv\Scripts\activate

# Ativar (Linux/macOS)
source .venv/bin/activate

# Instalar dependências
pip install -r requirements.txt
```

---

## Execução

```bash
python main.py
```

### Modo Teste (sem hardware)
1. Marque o checkbox **MODO TESTE** na barra superior
2. Clique em **Conectar**
3. O simulador gera posições (POS) automáticas e responde ACKs

### Com ESP32 Real
1. Desmarque MODO TESTE
2. Selecione a porta COM e baudrate (115200)
3. Clique em **Conectar**
4. Use START/STOP para controlar operação

---

## Abas da Interface

| Aba | Descrição |
|-----|-----------|
| **JUNTAS** | Controle direto dos 6 ângulos + garra |
| **DIRETA (FK)** | Calcula pose XYZ a partir dos ângulos |
| **INVERSA (IK)** | Calcula ângulos a partir de posição/orientação |
| **SEQUENCIAMENTO** | Tabela de pontos, execução sequencial, salvar/carregar JSON |

---

## Gêmeo Digital 3D

O painel esquerdo exibe o braço robótico em 3D interativo:

- **Mouse:** Girar (botão esquerdo), zoom (scroll), pan (botão do meio)
- **Botões de câmera:** ISO / FRENTE / LADO / TOPO
- **Checkboxes:**
  - **Animar** — Transição suave entre poses (mais pesado)
  - **Trail** — Rastro do efetuador
  - **Labels** — Nomes das juntas em 3D
  - **Envelope** — Esfera de alcance máximo

Se `pyvista` não estiver instalado, a interface usa automaticamente uma visualização 2D (PIL).

---

## Protocolo Serial (ESP32)

| Direção | Comando | Formato |
|---------|---------|---------|
| PC → ESP | Ângulos | `ANG,q1,q2,q3,q4,q5,q6,G` |
| PC → ESP | Coordenadas | `MOV,X,Y,Z,Yaw,Pitch,Roll` |
| PC → ESP | Garra | `GRP,Pos` |
| PC → ESP | Home | `HOME` |
| PC → ESP | E-Stop | `ESTOP` |
| ESP → PC | Posição | `POS,q1,q2,q3,q4,q5,q6,G,X,Y,Z` |
| ESP → PC | ACK | `OK_<ação>` |
| ESP → PC | Erro | `ERR_<código>` |

Baudrate: **115200** (8N1, ASCII, terminador `\n`)

---

## Hardware

- **Microcontrolador:** ESP32-WROOM-32D
- **Motores:** NEMA 17 com drivers A4988
- **Sensores:** AS5600 (I2C) via multiplexador TCA9548A
- **Garra:** Eletroímã / atuador linear

---

## Parâmetros DH (Denavit-Hartenberg)

| Junta | Nome | d (mm) | a (mm) | α (°) | Home (°) | Min (°) | Max (°) |
|-------|------|--------|--------|--------|----------|---------|---------|
| 1 | Base | 150 | 0 | 90 | 0 | -180 | 180 |
| 2 | Ombro | 0 | 300 | 0 | 0 | -90 | 90 |
| 3 | Cotovelo | 0 | 250 | -90 | 90 | -180 | 180 |
| 4 | Punho 1 | 70 | 0 | 90 | 0 | -180 | 180 |
| 5 | Punho 2 | 0 | 0 | -90 | 0 | -180 | 180 |
| 6 | Garra Rot. | 80 | 0 | 0 | 0 | -180 | 180 |

> **Nota:** Valores placeholder — ajustar quando dimensões reais forem definidas.

---

## Sequências de Demonstração

Duas sequências JSON incluídas em `sequencias/`:

- **demo_pick_and_place.json** — 10 pontos: Home → pegar → mover → soltar → retornar
- **demo_wave.json** — 7 pontos: robô acena com o punho

Para usar: Aba SEQUENCIAMENTO → **Carregar** → selecionar arquivo JSON.

---

## Dependências

| Pacote | Versão | Uso |
|--------|--------|-----|
| PyQt6 | ≥ 6.6 | Interface gráfica |
| pyserial | ≥ 3.5 | Comunicação serial |
| numpy | ≥ 1.24 | Cinemática (matrizes) |
| Pillow | ≥ 9.0 | Visualização 2D (fallback) |
| pyvista | ≥ 0.43 | Gêmeo Digital 3D |
| pyvistaqt | ≥ 0.11 | Integração PyVista + Qt |

---

## Licença

Projeto acadêmico — Faculdade de Robótica.
