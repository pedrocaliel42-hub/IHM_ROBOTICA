# Plano de Implementação - IHM Braço Robótico 6DOF (PyQt6)

> Plano dividido em **6 fases** sequenciais com sub-passos testáveis.  
> **Framework:** PyQt6 (substituiu Flet por instabilidade de API).

### ⚠️ Premissas Importantes
1. **Dimensões do robô** vêm de `robot_config.py`, nunca hardcoded.
2. **Visualização 2D (X-Z)** gerada com PIL. Quando 3D estiver disponível, substituir apenas o widget.
3. **Modular:** trocar dimensões = alterar só o dict de config.
4. **Threading obrigatório:** toda operação serial roda em `QThread` ou worker, NUNCA na main thread (causa travamento da UI).
5. **4 abas:** JUNTAS, DIRETA (FK), INVERSA (IK), **SEQUENCIAMENTO**.

---

## Fase 1 — Preparação do Ambiente e Estrutura do Projeto
> **Objetivo:** Ter a estrutura de pastas, dependências e entry point funcionando.

### Passo 1.1 — Criar estrutura de arquivos
Criar os arquivos vazios/mínimos:
```
robo_ihm/
├── main.py              # Entry point
├── ui.py                # Interface Flet
├── kinematics.py        # FK, IK, DH (parametrizável)
├── serial_comm.py       # Comunicação serial thread-safe
├── robot_config.py      # ★ NOVO: Dicionário central de configuração do robô
├── requirements.txt
└── README.md
```

### Passo 1.2 — requirements.txt
```
flet>=0.25.0
pyserial>=3.5
numpy>=1.24.0
pillow>=9.0
```

### Passo 1.3 — main.py (entry point mínimo)
- Configurar `Page`: título, tema dark industrial (`#1e1e1e`), dimensões 1280×800, mínimo 900×600.
- Chamar `build_ui(page)` (stub por enquanto).
- **Teste:** `flet run main.py` abre janela escura vazia.

---

## Fase 2 — Módulo de Cinemática (`kinematics.py`)
> **Objetivo:** Ter FK, IK e funções auxiliares funcionando independentemente da UI.

### Passo 2.0 — Criar `robot_config.py` (arquivo de configuração central) ★
Este arquivo concentra **todas as dimensões e parâmetros** que ainda serão definidos.
Quando as medidas reais do robô estiverem disponíveis, **só este arquivo muda**.

```python
# robot_config.py — Configuração do Robô (VALORES PLACEHOLDER)
# ★ Alterar estes valores quando as dimensões reais forem definidas.

ROBOT_CONFIG = {
    "name": "Braço 6DOF",
    "num_joints": 6,
    
    # Tabela DH: cada junta = {d, a, alpha, theta_home, min, max}
    # d e a em mm, alpha/theta/min/max em graus
    "dh_params": [
        {"name": "Base",      "d": 150.0, "a": 0.0,   "alpha": 90,  "home": 0.0,  "min": -180, "max": 180},
        {"name": "Ombro",     "d": 0.0,   "a": 300.0, "alpha": 0,   "home": 0.0,  "min": -90,  "max": 90},
        {"name": "Cotovelo",  "d": 0.0,   "a": 250.0, "alpha": -90, "home": 90.0, "min": -180, "max": 180},
        {"name": "Punho 1",   "d": 70.0,  "a": 0.0,   "alpha": 90,  "home": 0.0,  "min": -180, "max": 180},
        {"name": "Punho 2",   "d": 0.0,   "a": 0.0,   "alpha": -90, "home": 0.0,  "min": -180, "max": 180},
        {"name": "Garra Rot.","d": 80.0,  "a": 0.0,   "alpha": 0,   "home": 0.0,  "min": -180, "max": 180},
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
```
- **Teste:** Importar config, iterar juntas, imprimir nomes e limites.

### Passo 2.1 — Dataclass `DHParameters` e classe `RobotKinematics` parametrizável
- Criar `@dataclass DHParameters` com `theta, d, a, alpha`.
- `RobotKinematics.__init__(config)` recebe o dicionário `ROBOT_CONFIG`.
- A tabela DH é construída dinamicamente a partir de `config["dh_params"]`.
- Os limites são lidos de `config["dh_params"][i]["min/max"]`.
- **Nenhuma dimensão hardcoded dentro da classe.**

> **Valores atuais são PLACEHOLDER** (baseados na spec). Serão ajustados quando o robô real for medido.

  | Junta | d (mm) | a (mm) | alpha (°) | Limites (°)     | Status        |
  |-------|--------|--------|-----------|-----------------|---------------|
  | 1     | 150    | 0      | 90        | -180 a +180     | ⚠️ placeholder |
  | 2     | 0      | 300    | 0         | -90 a +90       | ⚠️ placeholder |
  | 3     | 0      | 250    | -90       | -180 a +180     | ⚠️ placeholder |
  | 4     | 70     | 0      | 90        | -180 a +180     | ⚠️ placeholder |
  | 5     | 0      | 0      | -90       | -180 a +180     | ⚠️ placeholder |
  | 6     | 80     | 0      | 0         | -180 a +180     | ⚠️ placeholder |

- **Teste:** Instanciar com config padrão, imprimir tabela.

### Passo 2.2 — Matriz de transformação DH
- Implementar `dh_matrix(theta, d, a, alpha) -> np.ndarray (4×4)`.
- **Teste:** Verificar com identidade quando todos os parâmetros são zero.

### Passo 2.3 — Cinemática Direta (FK)
- Implementar `forward_kinematics(joints: list[float]) -> (pos, rot, T)`.
- Entrada: N ângulos em graus (N = `config["num_joints"]`).
- Saída: posição XYZ (mm), matriz de rotação 3×3, T total 4×4.
- Usa a tabela DH carregada da config (não hardcoded).
- **Teste:** Home position da config → verificar se posição é coerente com dimensões.

### Passo 2.4 — Conversões Euler ZYX
- `rotation_to_euler_zyx(R) -> (yaw, pitch, roll)` em graus.
- `euler_zyx_to_rotation(yaw, pitch, roll) -> R 3×3`.
- Tratar gimbal lock.
- **Teste:** Roundtrip — gerar R, extrair Euler, reconstruir R, comparar.

### Passo 2.5 — Cinemática Inversa (IK)
- Implementar `inverse_kinematics(x, y, z, yaw, pitch, roll, wrist_config)`.
- Método analítico Pieper (pulso esférico):
  1. Centro do pulso: `p_wrist = p_target - d6 * R[:, 2]`
  2. q1 = atan2(py, px)
  3. q2, q3 via lei dos cossenos no plano 2D
  4. q4, q5, q6 via decomposição R_03^T × R_target
- **Usa d1, a2, a3, d4, d6 da config** (não hardcoded).
- Retorna `list[float]` (6 ângulos) ou `None` se inválido.
- Validação de limites usa `config["dh_params"][i]["min/max"]`.
- **Teste:** FK(home) → IK → resultado ≈ home.

> **Nota:** Quando as dimensões reais mudarem, a IK continua funcionando — basta atualizar `robot_config.py`.

### Passo 2.6 — `get_joint_positions()` e `check_joint_limits()`
- `get_joint_positions(joints) -> list[np.array]` — 7 pontos XYZ para visualização.
- `check_joint_limits(joints) -> list[bool]`.
- **Teste:** Valores dentro e fora dos limites.

---

## Fase 3 — Módulo Serial (`serial_comm.py`)
> **Objetivo:** Comunicação thread-safe com o ESP32 via USB.

### Passo 3.1 — Dataclass `RobotState`
```python
@dataclass
class RobotState:
    angles: list[float]       # q1..q6 graus
    gripper: float = 0.0      # 0-100
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    connected: bool = False
    emergency_stop: bool = False
```

### Passo 3.2 — `SerialManager` — estrutura base
- Atributos: `serial`, `port`, `baudrate`, `_thread`, `_send_thread`, `_running`, `_lock`, `_command_queue`, `state`.
- Callbacks: `on_state_update`, `on_log`, `on_error`.
- Implementar `list_ports()` usando `serial.tools.list_ports`.

### Passo 3.3 — `connect()` e `disconnect()`
- `connect(port, baud)`: abrir serial, aguardar 2s, iniciar threads de leitura e escrita.
- `disconnect()`: setar `_running=False`, join threads (2s timeout), fechar porta.
- **Teste:** Conectar a uma porta (ou testar com porta inexistente → tratar erro).

### Passo 3.4 — `_read_loop()` e `_process_line()`
- Thread de leitura: loop com `readline()`, decode UTF-8, 10ms sleep.
- Parse de mensagens:
  - `POS,q1,...,q6,G,X,Y,Z` → atualiza `state`, chama `on_state_update`.
  - `OK_*` → log de confirmação.
  - `ERR_*` → log de erro.
  - `ESTOP` → `state.emergency_stop = True`, log crítico.

### Passo 3.5 — `_send_loop()` e métodos de envio
- Thread de escrita: consome da `_command_queue` (timeout 100ms).
- Implementar todos os métodos:
  - `send_angles(angles, gripper)` → `"ANG,q1,...,q6,G\n"`
  - `send_direct_move(x,y,z,yaw,pitch,roll)` → `"MOV,...\n"`
  - `send_gripper(pos)` → `"GRP,pos\n"`
  - `send_home()` → `"HOME\n"`
  - `send_start()` / `send_stop()` → `"START\n"` / `"STOP\n"`
  - `send_estop()` → envio direto (sem fila, prioridade máxima).
  - `send_raw(cmd)` → string customizada.
- **Teste:** Imprimir comandos formatados sem hardware real.

---

## Fase 4 — Interface PyQt6 (`ui.py`) — Layout e Componentes
> **Objetivo:** Construir toda a UI visual com PyQt6. Classe `RobotIHMWindow(QMainWindow)`.
> **REGRA:** Toda operação serial/bloqueante via `QThread` ou `QTimer.singleShot()`.

### Passo 4.1 — Classe `RobotIHMWindow` e main.py ✅
- `QMainWindow` com stylesheet dark industrial.
- `QVBoxLayout`: top_bar + main_area + log_panel.
- `QStatusBar` para feedback rápido.
- **Teste:** `python main.py` abre janela escura vazia.

### Passo 4.2 — Barra Superior (`_build_top_bar`) ✅
- LED (`QLabel` circular 15×15, cor `#555555`).
- Texto status: `"Status: DESCONECTADO"`.
- `QComboBox` Porta (preenchido por `list_ports()`).
- `QComboBox` Baud (9600/19200/38400/57600/**115200**).
- `QPushButton` **Conectar** (azul `#007acc`).
- `QPushButton` **START/STOP/E-STOP**.
- **Teste:** Rodar app, ver barra com todos os elementos.

### Passo 4.3 — Painel Esquerdo (`_build_left_panel`)
- **Viz 2D:** `QLabel` com `QPixmap` gerada por PIL (400×250, vista lateral X-Z).
- **Pose Atual:** 6 labels (X, Y, Z, Pitch, Roll, Yaw) — cor `#4ec9b0`.
- **Ângulos Atuais:** N labels (q1..qN, dinâmicos da config).
- **Status Garra:** "FECHADA" / "ABERTA".
- **Teste:** Painel visível com valores zerados e viz 2D.

### Passo 4.4 — Geração de imagem 2D (`_generate_robot_image`)
- PIL: imagem 400×250, fundo `#1e1e1e`.
- `kinematics.get_joint_positions()` → projeção X-Z, escala automática.
- Desenhar: base, elos (linhas), juntas (círculos).
- Retorna `QPixmap` para o `QLabel`.
- **Teste:** Robô home com proporções corretas.

### Passo 4.5 — QTabWidget + Aba JUNTAS
- `QTabWidget` com 4 abas: JUNTAS, DIRETA, INVERSA, **SEQUENCIAMENTO**.
- **Aba JUNTAS:**
  - N campos `QLineEdit` (gerados da config) com label + range + unidade.
  - Controle da Garra: `QLineEdit(0-100)` + botões ABRIR/FECHAR.
  - Botões: **ENVIAR ÂNGULOS** + **POSIÇÃO HOME**.
- **Teste:** Aba renderiza com N campos.

### Passo 4.6 — Aba DIRETA (FK)
- 6 campos `QLineEdit` (mesmo layout da Aba 1).
- Botões: **CALCULAR POSE** + **ENVIAR PARA ROBÔ**.
- Container de resultado (`QGroupBox` com 6 labels X/Y/Z/Pitch/Roll/Yaw).
- **Teste:** Aba renderiza, resultado vazio.

### Passo 4.7 — Aba INVERSA (IK)
- 6 campos: X(mm), Y(mm), Z(mm), Pitch(°), Roll(°), Yaw(°).
- Padrão e limites de `config["ik_defaults"]` e `config["cartesian_limits"]`.
- Botões: **CALCULAR ÂNGULOS** + **ENVIAR PARA ROBÔ**.
- Container resultado (N labels q1..qN). Válido: `#e4e4e7`. Inválido: `#dc3545`.
- **Teste:** Aba renderiza, resultado vazio.

### Passo 4.8 — Aba SEQUENCIAMENTO (NOVO)
- **Objetivo:** Gravar e reproduzir sequências de poses (trajetórias).
- **Componentes:**
  - `QTableWidget` com colunas: `#`, q1, q2, q3, q4, q5, q6, Garra, Delay(ms).
  - Botões:
    - **ADICIONAR PONTO** (azul): captura ângulos atuais e adiciona linha.
    - **REMOVER PONTO** (vermelho): remove linha selecionada.
    - **MOVER CIMA / MOVER BAIXO** (cinza): reordena pontos.
    - **EXECUTAR SEQUÊNCIA** (verde): envia cada ponto ao ESP32 com delay.
    - **PARAR SEQUÊNCIA** (vermelho): interrompe execução.
    - **SALVAR** / **CARREGAR** (cinza): salva/carrega sequência em JSON.
    - **LIMPAR TUDO** (cinza): limpa tabela.
  - `QProgressBar` mostrando ponto atual durante execução.
  - Label "Passo N de M" durante execução.
- **Execução em QThread:** enviar pontos sequencialmente sem travar a UI.
- **Teste:** Adicionar 3 pontos, executar, ver progressão.

### Passo 4.9 — Painel de Log (`_build_log_panel`)
- `QTextEdit(readOnly)` com fundo `#000000`, fonte monospace, 180px.
- Cores: SYS=`#00ff00`, TX=`#00ffff`, RX=`#ffaa00`, ERR=`#ff4444`.
- Limite: 200 linhas (truncar para 150).
- Botão lixeira (limpar tudo).
- Header: "Terminal Serial / Logs".
- **Teste:** Adicionar logs manuais e verificar cores.

---

## Fase 5 — Integração: Callbacks e Lógica (com QThread)
> **Objetivo:** Conectar UI ↔ Serial ↔ Cinemática. **Sem travar a UI.**
> **REGRA CRÍTICA:** `serial_mgr.connect()`, `_send()` e `_read_loop()` rodam em `QThread` worker.
> Comunicação thread→UI via `pyqtSignal`.

### Passo 5.1 — SerialWorker (QThread)
- Criar classe `SerialWorker(QThread)` que encapsula:
  - `_read_loop()`: lê serial em loop, emite `data_received = pyqtSignal(str)`.
  - `_send_loop()`: consome fila, emite `log_signal = pyqtSignal(str, str)`.
- Sinais:
  - `state_updated(RobotState)` → atualiza painel esquerdo.
  - `log_message(str, str)` → adiciona ao log.
  - `error_occurred(str)` → mostra erro.
- **⚠️ Isso resolve o travamento!** Toda I/O serial fora da main thread.

### Passo 5.2 — Callback de Conexão/Desconexão
- Conectar: cria `SerialWorker`, inicia `QThread`.
- Desconectar: para worker, fecha serial.
- LED, status e botão atualizam via sinais.

### Passo 5.3 — Callbacks dos botões
- Todos os botões colocam comandos na fila do worker (não-bloqueante).
- **Aba JUNTAS:** ENVIAR ÂNGULOS, HOME, ABRIR/FECHAR GARRA.
- **Aba FK:** CALCULAR POSE (local, não bloqueia), ENVIAR PARA ROBÔ.
- **Aba IK:** CALCULAR ÂNGULOS (local), ENVIAR PARA ROBÔ.
- **Aba SEQUENCIAMENTO:** EXECUTAR (inicia `SequenceWorker(QThread)`).
- **Barra Superior:** START/STOP/E-STOP.

### Passo 5.4 — Callback `on_state_update` (tempo real)
- Worker emite `state_updated` → main thread atualiza:
  1. Labels de ângulos.
  2. Pose via FK.
  3. Labels de pose.
  4. Garra.
  5. Imagem 2D.

### Passo 5.5 — Callback de Log
- Worker emite `log_message(tipo, msg)` → main thread adiciona ao `QTextEdit`.
- Cor por tipo. Truncar > 200 linhas.

---

## Fase 6 — Testes, Ajustes e Polimento
> **Objetivo:** Garantir que tudo funciona integrado.

### Passo 6.1 — Testes de cinemática
- FK home → posição coerente.
- FK → IK → FK roundtrip.
- IK fora de alcance → `None`.
- Trocar `robot_config.py` → tudo continua.

### Passo 6.2 — Teste serial
- Sem hardware: log mostra `[SIMULADO] CMD`.
- Com hardware: conectar, HOME, verificar `OK_INIT_ROBOT`.
- POS streaming → painel atualiza em tempo real.
- **Verificar que UI NÃO trava** durante operações serial.

### Passo 6.3 — Teste de sequenciamento
- Adicionar 5 pontos, executar, parar no meio.
- Salvar sequência em JSON, carregar, executar novamente.
- Verificar progressbar e label "Passo N de M".

### Passo 6.4 — Polimento da UI
- Responsividade (900×600 mínimo).
- Validar inputs numéricos (`QDoubleValidator`).
- Exceções (porta ocupada, desconexão inesperada).
- Tooltips nos botões de segurança.

---

## Fase 7 — Gêmeo Digital 3D (PyVista/VTK)
> **Tecnologia escolhida:** PyVista + pyvistaqt (embed VTK no PyQt6).
> **Motivo:** Tudo em Python, API fácil, suporte nativo a STL/cilindros/esferas, integração PyQt6 nativa.
> **Dependências extras:** `pyvista`, `pyvistaqt` (~200MB pelo VTK).

### Passo 7.1 — Instalar dependências e criar `robot_3d_widget.py`
- `pip install pyvista pyvistaqt`
- Criar arquivo `robo_ihm/robot_3d_widget.py`
- Classe `Robot3DWidget(QtInteractor)` que herda do widget PyVista para PyQt6
- Configurar cena:
  - Fundo escuro (`#1e1e1e`) para combinar com tema da UI
  - Câmera perspectiva com ângulo isométrico inicial
  - Iluminação básica (2 luzes: frontal + lateral)
  - Grid de chão semitransparente (plano X-Y) como referência
- **Teste:** Instanciar widget isolado, mostrar cena vazia com grid.

### Passo 7.2 — Geometria do Robô (elos + juntas)
- **Base:** Cilindro achatado (raio ~60mm, altura ~30mm) no chão, cor cinza `#555555`.
- **Elos (links):** Cilindros entre cada par de juntas.
  - Cores alternadas: azul `#007acc` / verde `#28a745` para distinguir.
  - Raio proporcional (ex: 15mm para elos principais, 10mm para punho).
  - Comprimentos calculados das distâncias DH (a, d).
- **Juntas:** Esferas nos pontos de articulação.
  - Raio ~12mm, cor laranja `#ffaa00`.
  - Junta fora do limite → cor vermelha `#dc3545`.
- **Efetuador (end-effector):** Cone ou marcador vermelho `#dc3545`.
- **Garra:** Indicador visual simples (2 linhas ou pequeno atuador).
- Método `build_robot_actors()` → cria todos os actors VTK na cena.
- **Teste:** Renderizar robô em posição home estático.

### Passo 7.3 — Atualização de pose em tempo real
- Método `update_pose(joints_deg: list[float], gripper: float)`:
  1. Chamar `kinematics.get_joint_positions(joints_deg)` → 7 pontos XYZ.
  2. Para cada elo: recalcular posição/orientação do cilindro entre ponto[i] e ponto[i+1].
  3. Para cada junta: mover esfera para ponto[i].
  4. Atualizar efetuador na posição final.
  5. Chamar `self.render()` para atualizar a cena.
- **Performance:** Não recriar actors a cada frame — apenas mover/rotacionar (`SetPosition`, `SetOrientation`).
- Meta: ≥30 FPS para atualização fluida.
- **Teste:** Animar robô movendo q1 de 0° a 90° e verificar fluidez.

### Passo 7.4 — Funcionalidades extras da cena
- **Eixos de referência:** Setas XYZ coloridas (R=X, G=Y, B=Z) no canto.
- **Trail (rastro):** Linha pontilhada mostrando caminho do efetuador (últimos N pontos).
- **Labels 3D:** Texto flutuante "q1", "q2", ... próximo a cada junta (opcional, toggle).
- **Workspace envelope:** Esfera semitransparente mostrando alcance máximo (~630mm).
- **Reset câmera:** Botão para voltar à vista isométrica padrão.
- **Toggle vista:** Botões ou atalhos para vistas predefinidas (frente, lado, topo).
- **Teste:** Ativar/desativar cada feature visualmente.

### Passo 7.5 — Integração no `ui.py`
- **Substituir** `QLabel(QPixmap)` do painel esquerdo por `Robot3DWidget`.
  - Manter 2D como fallback caso VTK não esteja instalado (`try: import pyvista`).
  - Se VTK disponível: widget 3D. Senão: imagem PIL 2D (atual).
- **Conectar** ao `_on_state_update`:
  - Ao receber `RobotState` do ESP32/simulação → chamar `widget_3d.update_pose(angles, gripper)`.
- **Conectar** aos callbacks de FK/IK/JUNTAS:
  - Quando usuário altera ângulos → preview 3D em tempo real.
- **Redimensionar:** Widget 3D ocupa o espaço do painel esquerdo (~380×400px mínimo).
- **Teste:** Rodar app, conectar MODO TESTE, verificar robô 3D animando com POS simulado.

### Passo 7.6 — Modelos STL (opcional/futuro)
- Se disponíveis modelos CAD de cada link (STL/OBJ):
  - Carregar via `pyvista.read("link1.stl")`.
  - Posicionar cada mesh no referencial correto usando transformações DH.
  - Substituir cilindros por meshes reais.
- **Estrutura esperada:**
  ```
  robo_ihm/models/
  ├── base.stl
  ├── link1.stl
  ├── link2.stl
  ├── link3.stl
  ├── link4.stl
  ├── link5.stl
  └── gripper.stl
  ```
- **Teste:** Carregar pelo menos 1 STL e verificar posicionamento.

---

## Resumo de Dependências

```
Fase 1 (1.1→1.2→1.3)  ✅
         ↓
Fase 2 (cinemática)  ✅       Fase 3 (serial + simulação)  ✅
         ↓                              ↓
         └──────────┬───────────────────┘
                    ↓
         Fase 4 (UI PyQt6)  ✅
           4.1→4.2→4.3→4.4→4.5→4.6→4.7→4.8→4.9  ✅
                    ↓
         Fase 5 (Integração + QThread)  ✅
           5.1→5.2→5.3→5.4→5.5  ✅
                    ↓
         Fase 6 (Testes + Polimento)  ✅
           6a (validadores+tooltips) ✅ → 6b→6c→6d
                    ↓
         Fase 7 (Gêmeo Digital 3D — PyVista/VTK)  ✅ (7.1–7.5)
           7.1✅→7.2✅→7.3✅→7.4✅→7.5✅→7.6(opcional)
```

---

## Checklist Rápido

- [x] Fase 1: Ambiente + estrutura + main.py
- [x] Fase 2: kinematics.py completo
- [x] Fase 3: serial_comm.py (threads + modo simulação + modo teste)
- [x] Fase 4.1: QMainWindow + stylesheet dark
- [x] Fase 4.2: Top bar (LED, status, dropdowns, botões, MODO TESTE)
- [x] Fase 4.3: Painel esquerdo (viz 2D + pose + ângulos + garra)
- [x] Fase 4.4: Geração imagem 2D (PIL)
- [x] Fase 4.5: QTabWidget + Aba JUNTAS
- [x] Fase 4.6: Aba DIRETA (FK)
- [x] Fase 4.7: Aba INVERSA (IK)
- [x] Fase 4.8: Aba SEQUENCIAMENTO (QThread + progress)
- [x] Fase 4.9: Painel de Log (QTextEdit colorido)
- [x] Fase 5.1: SerialWorker (QObject + sinais Qt)
- [x] Fase 5.2–5.5: Callbacks integrados
- [x] Fase 6a: Validadores + tooltips
- [ ] Fase 6b: Testes de cinemática
- [ ] Fase 6c: Testes serial
- [ ] Fase 6d: Testes sequenciamento
- [x] Fase 7.1: Dependências + Robot3DWidget
- [x] Fase 7.2: Geometria do robô (elos + juntas + visual antropomórfico)
- [x] Fase 7.3: Atualização pose em tempo real (interpolação + throttle + merge)
- [x] Fase 7.4: Features extras (eixos, trail, labels, envelope, câmera presets)
- [x] Fase 7.5: Integração no ui.py (fallback 2D, todos callbacks, sequências JSON)
- [ ] Fase 7.6: Modelos STL (opcional)

---

*Versão 4.0 — PyQt6 + PyVista/VTK — Gêmeo Digital 3D implementado.*
*Atualizado: Fases 7.1–7.5 concluídas. Pendente: 6b-6d (testes), 7.6 (STL opcional).*
