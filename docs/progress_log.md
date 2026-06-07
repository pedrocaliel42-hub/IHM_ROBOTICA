# Progress Log — IHM Braço Robótico 6DOF (PyQt6)

> Última atualização: 2026-04-26

---

## Fase 1 — Estrutura Inicial ✅

**Arquivos criados:**
- `main.py` — entrypoint PyQt6 (`QApplication`, `RobotIHMWindow`)
- `robot_config.py` — `ROBOT_CONFIG` dict com DH params, home, limites, num_joints
- `kinematics.py` — estrutura vazia (preparado)
- `.gitignore` — Python/Qt artifacts

---

## Fase 2 — Cinemática (`kinematics.py`) ✅

**Implementado:**
- `RobotKinematics.__init__()` — carrega config DH
- `forward_kinematics(joints_deg) → (pos, rot, T)` — matrizes DH padrão, acumula T
- `inverse_kinematics(x, y, z, yaw, pitch, roll) → list[float]|None` — método analítico Pieper (pulso esférico)
- `rotation_to_euler_zyx(R) → (yaw, pitch, roll)` — extrai Euler ZYX
- `euler_zyx_to_rotation(y, p, r) → R 3×3` — converte para matriz
- `get_joint_positions(joints_deg) → list[np.array]` — 7 pontos XYZ para visualização
- `check_joint_limits(joints) → list[bool]` — valida limites da config

**Teste:** `kinematics_test.py` — FK(home) → IK → compara com home (≈ OK)

---

## Fase 3 — Serial (`serial_comm.py`) ✅

**Implementado:**
- `RobotState` dataclass — angles[6], gripper, x, y, z, connected, emergency_stop
- `SerialManager` — thread-safe com `_read_loop` + `_send_loop`
- **Modo simulação explícito** (`simulation_mode=True`)
  - Gera POS periódicos a cada 500ms
  - Responde ACKs para todos os comandos (ANG, MOV, HOME, GRP, START, STOP, ESTOP)
  - Prefixo `[TESTE]` nos logs
- **Modo real** — abre porta pyserial, threads daemon, fila de comandos
- Callbacks: `on_state_update`, `on_log`, `on_error`

**Bugfix:** PING bloqueante removido — `connect()` abre porta imediatamente, sem `readline()` na main thread.

---

## Fase 4 — Interface PyQt6 (`ui.py`)

### 4a — Top Bar ✅
- LED circular (`QLabel` 15×15) — verde ligado / cinza desligado
- Status label dinâmico
- `QComboBox` Porta (via `list_ports()`) + Baud (115200 default)
- Botões: **Conectar** (azul) / **START** (verde) / **STOP** (amarelo) / **E-STOP** (vermelho)
- **Checkbox MODO TESTE** (amarelo) — simulação explícita, não engana usuário

### 4b — Painel Esquerdo ✅
- **Viz 2D** — `QLabel` com `QPixmap` gerado por PIL (380×230, vista X-Z)
- **Pose Atual** — X, Y, Z, Pitch, Roll, Yaw (labels dinâmicos)
- **Ângulos Atuais** — q1..q6 dinâmicos da config
- **Status Garra** — ABERTA (verde) / FECHADA (cinza)

### 4c — Geração Imagem 2D (`_generate_robot_image`) ✅
- PIL: fundo escuro, projeção X-Z com escala automática
- Desenha base (retângulo), elos (linhas azul/verde), juntas (círculos), efetuador (vermelho)
- Converte PNG em memória → `QPixmap.loadFromData()`

### 4d — Aba JUNTAS ✅
- Campos `QLineEdit` dinâmicos q1..q6 (nome, home, min/max da config)
- Controle da Garra: input 0-100% + botões ABRIR / FECHAR
- Botões: ENVIAR ÂNGULOS + POSIÇÃO HOME

### 4e — Aba DIRETA (FK) ✅
- 6 inputs de ângulo
- **CALCULAR POSE** → chama `forward_kinematics()` → mostra X/Y/Z/Pitch/Roll/Yaw
- **ENVIAR PARA ROBÔ** → envia ângulos via serial

### 4f — Aba INVERSA (IK) ✅
- 6 inputs: X, Y, Z, Pitch, Roll, Yaw (defaults/limits da config)
- **CALCULAR ÂNGULOS** → `inverse_kinematics()`
  - Válido: mostra q1..q6 em cor normal
  - Inválido (fora de alcance): mostra `---` em vermelho
- **ENVIAR PARA ROBÔ** — recalcula e envia

### 4g — Aba SEQUENCIAMENTO ✅
- `QTableWidget` 9 colunas: #, q1..q6, Garra, Delay(ms)
- Botões: ADICIONAR PONTO (captura aba JUNTAS), REMOVER, ↑↓ MOVER, EXECUTAR, PARAR, SALVAR/LOAD JSON, LIMPAR
- `QProgressBar` + status label
- `SequenceWorker` (`QThread`) — executa passo a passo com delays, não bloqueia UI

### 4h — Painel de Log ✅
- `QTextEdit` read-only, fundo preto, fonte Consolas
- Cores: SYS (verde), TX (ciano), RX (laranja), ERR (vermelho)
- Botão limpar (🗑)
- Limite 200 blocos (auto-truncamento)
- **Bugfix:** `setMaximumBlockCount` é método do `QTextDocument`, não do `QTextEdit`

---

## Fase 5 — Integração + SerialWorker ✅

**Arquivo:** `serial_worker.py`
- `SerialWorker(QObject)` — wrapper que delega ao `SerialManager`
- Converte callbacks Python (`on_log`, `on_state_update`, `on_error`) → sinais Qt (`pyqtSignal`)
- Sinais: `state_updated(RobotState)`, `log_message(str,str)`, `error_occurred(str)`
- UI conecta sinais em `__init__` — thread-safe sem `QTimer.singleShot`

---

## Bugfixes & Decisões Importantes

| Problema | Solução |
|---|---|
| UI congela ao conectar | `connect()` não faz `readline()` bloqueante na main thread |
| `setMaximumBlockCount` AttributeError | Usar `QTextEdit.document().setMaximumBlockCount()` |
| Falsa conexão em porta COM vazia (Windows) | Timeout de 2s após conexão: envia PING, espera RX/OK/ERR. Se nada → desconecta e avisa |
| Modo teste oculto enganava usuário | Checkbox **MODO TESTE** explícito. Logs prefixados `[TESTE]` |
| Serial envio bloqueava UI | Threads separadas `_send_loop` + `_read_loop` com `queue.Queue` |

---

## Protocolo Serial — Especificação do ESP32

> Fonte: `especificacao_ihm_robo_6dof.md` — Seções 7 e 10

### Parâmetros de Comunicação
- **Baudrate:** 115200 (8N1)
- **Encoding:** ASCII, terminador `\n`
- **Timeout:** 1 segundo
- **Streaming:** ESP32 deve enviar POS periodicamente (10-20Hz recomendado)

### Comandos (PC → ESP32)

| Comando | Formato | Exemplo | Descrição |
|---------|---------|---------|-----------|
| Angles | `ANG,q1,q2,q3,q4,q5,q6,G` | `ANG,45.0,-15.3,90.0,0.0,30.5,10.0,0.0` | 6 ângulos + garra |
| Coordenadas | `MOV,X,Y,Z,Yaw,Pitch,Roll` | `MOV,120.0,50.0,300.0,0.0,10.0,0.0` | Movimento por XYZ (ESP32 calcula IK) |
| Garra | `GRP,Pos` | `GRP,100.0` | Posição garra 0-100% |
| Home | `HOME` | `HOME` | Posição inicial |
| Start | `START` | `START` | Inicia operação |
| Stop | `STOP` | `STOP` | Para operação |
| E-Stop | `ESTOP` | `ESTOP` | Parada emergência (prioridade máxima) |
| PING | `PING` | `PING` | Handshake — ESP32 deve responder qualquer OK_* ou POS |

### Respostas (ESP32 → PC)

| Tipo | Formato | Exemplo | Descrição |
|------|---------|---------|-----------|
| Posição | `POS,q1,q2,q3,q4,q5,q6,G,X,Y,Z` | `POS,45.0,-15.3,90.0,0.0,30.5,10.0,0.0,120.0,50.0,300.0` | Estado atual em tempo real |
| ACK | `OK_<ação>` | `OK_INIT_ROBOT` | Comando recebido e executado |
| ACK mov | `OK_MOVE_DONE` | `OK_MOVE_DONE` | Movimento concluído |
| Erro | `ERR_<código>` | `ERR_MOV_FAILED` | Erro na execução |
| E-Stop | `ESTOP` | `ESTOP` | Botão emergência acionado no hardware |

### Requisitos do Firmware ESP32-WROOM-32D

**1. Inicialização:**
- Configurar serial na baudrate da IHM
- Inicializar drivers A4988 (pinos STEP/DIR)
- Inicializar multiplexador TCA9548A (I2C)
- Inicializar sensores AS5600 (um por canal do MUX)
- Enviar `OK_INIT_ROBOT` ao conectar

**2. Loop Principal:**
- Ler sensores AS5600 via TCA9548A
- Enviar `POS` a cada 50-100ms (10-20Hz)
- Verificar fila serial para comandos recebidos
- Parsear e executar comandos
- Responder com `OK_*` ou `ERR_*`

**3. Comando ANG:**
- Receber 6 ângulos + posição garra
- Converter ângulos para passos dos motores
- Acionar motores via A4988 (com perfil de aceleração)
- Enviar `OK_MOVE_DONE` ao completar

**4. Segurança:**
- Timeout de comunicação (watchdog)
- Limites físicos das juntas
- Acionar `ESTOP` se botão de emergência for pressionado
- Parar todos os motores imediatamente no E-STOP

**5. Hardware do Braço:**
- Drivers: A4988 (STEP/DIR)
- Motores: NEMA 17
- Sensores: AS5600 (I2C) via TCA9548A (MUX I2C 8 canais)
- Eletroímã/Atuador da garra

---

## Fase 6a — Polimento: Validadores + Tooltips ✅

**Implementado:**
- `QDoubleValidator` em todos os campos numéricos:
  - Aba JUNTAS: q1..q6 (range -9999 a 9999, 2 decimais)
  - Aba JUNTAS: Garra 0-100% (1 decimal)
  - Aba FK: q1..q6 (2 decimais)
  - Aba IK: X, Y, Z, Pitch, Roll, Yaw (2 decimais)
- **Tooltips** nos botões de segurança:
  - CONECTAR: "Conectar/desconectar porta serial"
  - START: "Inicia operação do robô"
  - STOP: "Para operação com segurança"
  - E-STOP: "PARADA DE EMERGÊNCIA — para tudo imediatamente"

**Bugfix:** Variável `i` → `row` em `_on_seq_add` (crash ao adicionar ponto)

---

## Fase 7 — Gêmeo Digital 3D (PyVista/VTK) ✅

### 7.1 — Dependências + Robot3DWidget ✅
- Instalado `pyvista` e `pyvistaqt` no `.venv`
- Criado `robot_3d_widget.py` com `Robot3DWidget(QtInteractor)`
- Cena 3D: fundo escuro, grid de chão wireframe, setas XYZ (R/G/B), câmera isométrica

### 7.2 — Geometria do Robô ✅
- **Base:** Cilindro estático (70mm raio, 35mm altura) — nunca recriada
- **Elos:** Cilindros com raios decrescentes (18mm→06mm) — look antropomórfico
- **Juntas:** Esferas com raios decrescentes (20mm→08mm) — proporcionais
- **Efetuador:** Cone vermelho na ponta
- **Cores gradiente:** 6 tons de azul (escuro→claro) para os elos, laranja para juntas
- Junta fora dos limites → cor vermelha

### 7.3 — Atualização de Pose em Tempo Real ✅
- **Método `update_pose(joints_deg, gripper)`** atualiza meshes por nome (PyVista substitui automaticamente)
- **Interpolação suave (smoothstep)** via QTimer — toggleável via checkbox "Animar"
  - Desligado (padrão): atualização direta, máxima performance
  - Ligado: transição suave com ease-in-out entre poses
- **Otimização de performance:**
  - Meshes combinadas via `.merge()` — 4 `add_mesh` em vez de 14+
  - Cores pré-computadas no `__init__` (sem `_hex()` a cada frame)
  - Resolução reduzida: 10 faces/cilindro, 8 faces/esfera
  - Throttle no streaming: 3D atualiza no máximo a cada 200ms (5 FPS)
  - Labels/pose de texto continuam real-time (leves)

### 7.4 — Features Extras da Cena ✅
- **Eixos XYZ:** Setas RGB no canto (R=X, G=Y, B=Z)
- **Trail (rastro):** Linha do efetuador (últimos 200 pontos), toggle via checkbox
- **Labels 3D:** Nomes das juntas flutuando em 3D, toggle via checkbox
- **Workspace envelope:** Esfera semitransparente do alcance máximo, toggle via checkbox
- **Botões de câmera:** ISO / FRENTE / LADO / TOPO
- **Botão "Limpar Trail"** para resetar o rastro

### 7.5 — Integração no `ui.py` ✅
- **Fallback automático:** `try: import Robot3DWidget` — se falhar, usa PIL 2D
- Widget 3D substitui `QLabel(QPixmap)` no painel esquerdo
- **Todos os callbacks atualizam o 3D:**
  - HOME, FK CALCULAR, FK ENVIAR, IK CALCULAR, IK ENVIAR, JUNTAS ENVIAR
  - Streaming POS do ESP32/simulação
- **Carregamento de sequências JSON:** suporta 2 formatos (flat e estruturado)
- Sequências demo criadas: `sequencias/demo_pick_and_place.json`, `sequencias/demo_wave.json`

### 7.6 — Modelos STL (pendente/opcional)
- Estrutura preparada para `robo_ihm/models/*.stl`
- A implementar quando modelos CAD estiverem disponíveis

---

## Estado Atual

- **Todas as fases 1–7.5 implementadas e funcionando**
- **Testável sem hardware** — marcar MODO TESTE
- **Testável com ESP32 real** — desmarcar MODO TESTE, conectar na porta correta
- **Visualização 3D interativa** com PyVista/VTK (fallback 2D automático)
- Protocolo serial documentado e implementado nos dois lados
- Sequências de demonstração incluídas
- Próximo passo: testes com hardware real, modelos STL (7.6), testes unitários (6b-6d)
