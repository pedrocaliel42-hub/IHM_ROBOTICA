# Especificacao Tecnica - IHM BraCo Robotico 6DOF

## 1. Visao Geral do Projeto

### 1.1 Objetivo
Desenvolver uma Interface Homem-Maquina (IHM) em Python para controle e monitoramento de um braco robotico de 6 graus de liberdade (6DOF) com alcance total de 80 cm, comandado por um ESP32-WROOM-32D via comunicacao serial USB.

### 1.2 Framework
**Flet** - Framework Python moderno para interfaces nativas, baseado no Flutter (Microsoft). Escolhido por:
- Suporte nativo a tema Dark
- Nao bloqueia a thread principal (async nativo)
- Widgets ricos: abas, tabelas, canvas, dropdowns
- Threading integrado para comunicacao serial
- Empacotamento facil para Windows/Linux/Mac

### 1.3 Referencia Visual
A interface segue o layout do HTML fornecido, adaptado para Flet:
- Tema escuro industrial (#1e1e1e base)
- Barra superior com status e controles de seguranca
- Painel esquerdo: visualizacao + dados de monitoramento
- Painel direito: sistema de abas
- Rodape: terminal serial de logs

---

## 2. Arquitetura do Sistema

```
+-------------------+        USB/Serial        +------------------+
|      PC (IHM)     |  <------------------->  | ESP32-WROOM-32D  |
|  (Python + Flet)  |     115200 baud          |                  |
|                   |     Comandos ASCII       |  - Drivers A4988 |
|  - kinematics.py  |     Posicoes angulares   |  - Motores NEMA  |
|  - serial_comm.py |                          |  - Sensores      |
|  - ui.py          |                          |    AS5600 (I2C)  |
|  - main.py        |                          |  - TCA9548A      |
+-------------------+                          |  - Eletroima     |
       ^                                       +------------------+
       |
   Usuario
```

### 2.1 Fluxo de Dados

**Caminho de Ida (PC -> ESP32):**
1. Usuario insere valores na IHM (angulos ou coordenadas XYZ)
2. Cinematica (se necessario) calcula os 6 angulos das juntas
3. SerialManager formata e envia comando ASCII via USB
4. ESP32 recebe, parseia e aciona motores via drivers A4988

**Caminho de Volta (ESP32 -> PC):**
1. ESP32 le sensores AS5600 via multiplexador TCA9548A (I2C)
2. Formata mensagem com posicoes angulares e estado
3. Envia via serial em loop (streaming)
4. IHM recebe, atualiza painel de monitoramento e visualizacao

---

## 3. Estrutura de Arquivos

```
robo_ihm/
|
|-- main.py              # Entry point. Configura tema, janela e chama build_ui()
|-- ui.py                # Classe principal RobotIHM. Contem todo layout e callbacks
|-- kinematics.py        # Classe RobotKinematics. DH, FK, IK e utilitarios
|-- serial_comm.py       # Classe SerialManager. Thread-safe, leitura/escrita serial
|-- requirements.txt     # flet>=0.25.0, pyserial>=3.5, numpy>=1.24.0, pillow>=9.0
|-- README.md            # Documentacao para o usuario final
```

### 3.1 Regras de Organizacao
- Cada arquivo tem responsabilidade unica
- Nenhum arquivo deve importar `flet` exceto `ui.py` e `main.py`
- `kinematics.py` e `serial_comm.py` sao puros Python (sem dependencia de UI)
- Instancia unica compartilhada de cada classe (padrao singleton manual)

---

## 4. Especificacao do Modulo kinematics.py

### 4.1 Classe: DHParameters (dataclass)
```
Atributos:
  theta: float   # angulo da junta (radianos) - VARIAVEL
  d: float       # distancia ao longo de Z (mm)
  a: float       # comprimento do elo (mm)
  alpha: float   # torcao do elo (radianos)
```

### 4.2 Classe: RobotKinematics

#### Parametros DH do Robo (valores padrao do projeto, 80cm alcance)

| Junta | Denominacao | d (mm) | a (mm) | alpha (graus) | Limites (graus) |
|-------|-------------|--------|--------|---------------|-----------------|
| 1     | Base        | 150.0  | 0.0    | 90            | -180 a +180     |
| 2     | Ombro       | 0.0    | 300.0  | 0             | -90 a +90       |
| 3     | Cotovelo    | 0.0    | 250.0  | -90           | -180 a +180     |
| 4     | Punho 1     | 70.0   | 0.0    | 90            | -180 a +180     |
| 5     | Punho 2     | 0.0    | 0.0    | -90           | -180 a +180     |
| 6     | Garra Rot.  | 80.0   | 0.0    | 0             | -180 a +180     |

**Nota:** A soma a2 + a3 + d6 = 300 + 250 + 80 = 630mm. Com d1 = 150mm, alcance maximo aproximado ~80cm.

#### Metodos da Classe

**Matriz de Transformacao DH**
```
dh_matrix(theta, d, a, alpha) -> numpy.ndarray 4x4

Retorna a matriz de transformacao homogenea A_i para uma junta:
    [cos(th)  -sin(th)*cos(al)   sin(th)*sin(al)   a*cos(th)]
    [sin(th)   cos(th)*cos(al)  -cos(th)*sin(al)   a*sin(th)]
    [0         sin(al)            cos(al)            d       ]
    [0         0                  0                  1       ]
```

**Cinematica Direta (Forward Kinematics)**
```
forward_kinematics(joints: list[float]) -> tuple[posicao, rotacao, T_total]

Entrada: 6 angulos em GRAUS [q1, q2, q3, q4, q5, q6]
Saida:
  - posicao: numpy array [x, y, z] em mm
  - rotacao: matriz 3x3 de rotacao
  - T_total: matriz 4x4 de transformacao completa

Processo: Multiplica A1 * A2 * A3 * A4 * A5 * A6 sequencialmente
```

**Conversao Rotacao -> Euler ZYX**
```
rotation_to_euler_zyx(R: ndarray 3x3) -> tuple[yaw, pitch, roll] em GRAUS

Extrai angulos de Euler na convencao Z-Y-X (Yaw-Pitch-Roll).
Trata caso de gimbal lock quando R[2,0] ~= +/-1.
```

**Conversao Euler ZYX -> Rotacao**
```
euler_zyx_to_rotation(yaw, pitch, roll) -> ndarray 3x3

Entrada em GRAUS. Converte para radianos internamente.
Retorna R = Rz(yaw) * Ry(pitch) * Rx(roll)
```

**Cinematica Inversa (Inverse Kinematics)**
```
inverse_kinematics(x, y, z, yaw=0, pitch=0, roll=0, wrist_config='up') -> list[float] ou None

Entrada:
  - x, y, z: posicao desejada do efetuador (mm)
  - yaw, pitch, roll: orientacao desejada (graus, convencao ZYX)
  - wrist_config: 'up' ou 'down' (configuracao do cotovelo)

Saida: lista com 6 angulos em GRAUS [q1, q6] ou None se invalido

Metodo: Solucao analitica para pulso esferico (Pieper)
  1. Calcula posicao do centro do pulso: p_wrist = p_target - d6 * n
     (n = terceira coluna da matriz de rotacao desejada)
  2. q1 = atan2(py, px)
  3. Resolve q2 e q3 no plano 2D usando lei dos cossenos
     (r = sqrt(px^2 + py^2) - a1, s = pz - d1)
     D = (r^2 + s^2 - a2^2 - (a3^2 + d4^2)) / (2*a2)
     Verifica se D^2 <= (a3^2 + d4^2) (alcancabilidade)
     q3 = atan2(+-sqrt(discriminante), D) - atan2(d4, a3)
     q2 = atan2(s, r) - atan2(k2, k1)
  4. Resolve q4, q5, q6 do pulso esferico via R_03^T * R_target = R_36
     Extrai ZYZ equivalente de R_36

Validacao: Normaliza angulos para [-180, 180] e verifica limites das juntas.
```

**Posicoes das Juntas para Visualizacao**
```
get_joint_positions(joints: list[float]) -> list[ndarray]

Retorna lista com 7 vetores de posicao [x, y, z]:
  [pos_base, pos_q1, pos_q2, pos_q3, pos_q4, pos_q5, pos_efetuador]

Usado para desenhar o braco no canvas 2D da aba esquerda.
Calcula multiplicando parcialmente as matrizes DH: T_01, T_02, ... T_06
```

**Verificacao de Limites**
```
check_joint_limits(joints: list[float]) -> list[bool]

Retorna lista de booleanos indicando se cada angulo esta dentro dos limites.
```

---

## 5. Especificacao do Modulo serial_comm.py

### 5.1 Classe: RobotState (dataclass)
```
Atributos:
  angles: list[float]    # q1..q6 em graus (recebidos do ESP32)
  gripper: float         # 0-100 (0 = fechada, 100 = aberta)
  x: float = 0.0         # posicao X do efetuador (mm)
  y: float = 0.0         # posicao Y do efetuador (mm)
  z: float = 0.0         # posicao Z do efetuador (mm)
  connected: bool = False
  emergency_stop: bool = False
```

### 5.2 Classe: SerialManager

#### Atributos Internos
```
serial: serial.Serial ou None
port: str
baudrate: int = 115200
timeout: float = 1.0
_thread: threading.Thread (leitura)
_send_thread: threading.Thread (escrita)
_running: bool (flag de controle)
_lock: threading.Lock (acesso exclusivo a porta serial)
_command_queue: queue.Queue (fila de comandos para envio)
state: RobotState (estado atual do robo)

# Callbacks (funcoes injetadas pela UI):
on_state_update: callable(RobotState) -> None
on_log: callable(tipo: str, mensagem: str) -> None
on_error: callable(erro: str) -> None
```

#### Metodos

**list_ports() -> list[str]**
- Lista portas seriais disponiveis no sistema
- Usa `serial.tools.list_ports.comports()`
- Fallback padrao: ['/dev/ttyUSB0', '/dev/ttyACM0', 'COM1']

**connect(port, baudrate=115200) -> bool**
1. Fecha conexao existente se houver
2. Abre `serial.Serial(port, baudrate, timeout=1.0)`
3. Aguarda 2 segundos para ESP32 inicializar
4. Seta `_running = True`
5. Inicia thread `_read_loop()` para leitura continua
6. Inicia thread `_send_loop()` para envio assincrono
7. Retorna True/False conforme sucesso

**disconnect()**
- Seta `_running = False`
- Aguarda threads terminarem (timeout 2s)
- Fecha porta serial

**_read_loop()** (executa em thread separada)
- Loop while `_running`:
  - Verifica `serial.in_waiting`
  - Le linha com `readline()`, decode UTF-8
  - Chama `_process_line()`
  - Sleep de 10ms (frequencia ~100Hz)

**_send_loop()** (executa em thread separada)
- Loop while `_running`:
  - Tenta pegar comando da `_command_queue` (timeout 100ms)
  - Envia via serial com lock
  - Chama callback de log

**_process_line(line: str)**
```
Parse das mensagens recebidas:

POS,q1,q2,q3,q4,q5,q6,G,X,Y,Z
  -> Atualiza state.angles, state.gripper, state.x/y/z
  -> Chama on_state_update(state)

OK_* (ex: OK_MOVE_DONE)
  -> Log de confirmacao

ERR_* (ex: ERR_MOV_FAILED)
  -> Log de erro

ESTOP
  -> state.emergency_stop = True
  -> Log critico
```

**Comandos de Envio (todos colocam na fila):**
```
send_angles(angles: list[float], gripper: float = 0.0)
  Formato: "ANG,q1,q2,q3,q4,q5,q6,G"

send_direct_move(x, y, z, yaw=0, pitch=0, roll=0)
  Formato: "MOV,X,Y,Z,Yaw,Pitch,Roll"

send_gripper(position: float)
  Formato: "GRP,Pos" (0 a 100)

send_home()
  Formato: "HOME"

send_start() / send_stop()
  Formatos: "START" / "STOP"

send_estop()
  Envia "ESTOP" diretamente (sem fila, com prioridade maxima)

send_raw(cmd: str)
  Envia string customizada
```

---

## 6. Especificacao do Modulo ui.py

### 6.1 Classe: RobotIHM

A classe encapsula toda a interface. O metodo `build()` constroi a UI completa.

### 6.2 Tema Visual

```
CORES:
  Fundo principal:      #1e1e1e
  Painel lateral:       #2d2d30
  Bordas:              #3f3f46
  Texto principal:     #e4e4e7
  Azul destaque:       #007acc
  Verde (START/Abrir): #28a745
  Amarelo (STOP):      #ffc107
  Vermelho (E-STOP):   #dc3545
  LED conectado:       #00ff00
  LED desconectado:    #555555
  Titulos secoes:      #9cdcfe
  Labels dados:        #4ec9b0
  Log SYS:             #00ff00
  Log TX:              #00ffff
  Log RX:              #ffaa00
  Log ERR:             #ff4444

FONTES:
  UI geral:    Segoe UI / Roboto
  Terminal:    Consolas / monospace

DIMENSOES:
  Janela: 1280 x 800 (minimo 900 x 600)
```

### 6.3 Layout Completo (arvore de componentes)

```
Page (coluna, expand=True)
|
|-- Barra Superior (Container, altura fixa)
|   |-- Row (SPACE_BETWEEN)
|       |-- Row [LED + Texto Status]
|       |-- Row [Dropdown Porta + Dropdown Baud + Botao Conectar
|                  + START + STOP + E-STOP]
|
|-- Area Principal (Row, expand=True)
|   |
|   |-- Painel Esquerdo (Container, width=380)
|   |   |-- Column (scroll=auto)
|   |       |-- Titulo "1. Visualizacao 3D"
|   |       |-- Container [Image (base64, 400x250)]
|   |       |-- Titulo "2. Pose Atual (XYZ + RPY)"
|   |       |-- Column com 6 Rows de dados
|   |       |-- Titulo "3. Angulos Atuais (Juntas)"
|   |       |-- Column com 6 Rows de dados
|   |       |-- Row ["Garra:" + Status]
|   |
|   |-- Painel Direito (Container, expand=True)
|       |-- Tabs (3 abas)
|           |-- ABA 1: "JUNTAS"
|           |   |-- Titulo "Controle Individual das Juntas"
|           |   |-- 6 Containers com Row [Label + Range + TextField + "°"]
|           |   |-- Divider
|           |   |-- Titulo "Controle da Garra"
|           |   |-- Row ["Posicao:" + TextField + "%"]
|           |   |-- Row ["ABRIR GARRA" + "FECHAR GARRA"]
|           |   |-- Divider
|           |   |-- Row ["ENVIAR ANGULOS" + "POSICAO HOME"]
|           |
|           |-- ABA 2: "DIRETA (FK)"
|           |   |-- Titulo "Cinematica Direta"
|           |   |-- Subtitulo instrucao
|           |   |-- 6 Containers com Row [Label + Range + TextField + "°"]
|           |   |-- Row ["CALCULAR POSE" + "ENVIAR PARA ROBO"]
|           |   |-- Divider
|           |   |-- Container [resultado: 6 linhas X/Y/Z/Pitch/Roll/Yaw]
|           |
|           |-- ABA 3: "INVERSA (IK)"
|               |-- Titulo "Cinematica Inversa"
|               |-- Subtitulo instrucao
|               |-- 6 Containers com Row [Label + Range + TextField + unidade]
|               |   (X/mm, Y/mm, Z/mm, Pitch/°, Roll/°, Yaw/°)
|               |-- Row ["CALCULAR ANGULOS" + "ENVIAR PARA ROBO"]
|               |-- Divider
|               |-- Container [resultado: 6 linhas q1..q6]
|
|-- Painel de Log (Container, height=180)
    |-- Column
        |-- Row ["Terminal Serial / Logs" + Botao Limpar]
        |-- Container [ListView com logs coloridos, fundo #000000]
```

### 6.4 Especificacao dos Componentes

#### Barra Superior
| Componente | Tipo | Cor | Comportamento |
|------------|------|-----|---------------|
| LED | Container circular 15x15 | #555555 (off) / #00ff00 (on) | Muda com estado da conexao |
| Status | Text | #e4e4e7 | "Status: DESCONECTADO" ou "Status: CONECTADO - COM3" |
| Porta | Dropdown 150px | #2d2d30 | Lista portas disponiveis |
| Baud | Dropdown 120px | #2d2d30 | 9600/19200/38400/57600/115200 |
| Conectar | ElevatedButton | #007acc | Toggle conectar/desconectar |
| START | ElevatedButton | #28a745 | Chama serial_mgr.send_start() |
| STOP | ElevatedButton | #ffc107 (texto preto) | Chama serial_mgr.send_stop() |
| E-STOP | ElevatedButton | #dc3545 | Chama serial_mgr.send_estop() |

#### Painel Esquerdo - Visualizacao 3D
- Componente: `ft.Image` com src_base64
- Dimensao: 400 x 250 pixels
- Atualizacao: toda vez que chega POS do ESP32 ou usuario altera valores
- Geracao: funcao `_generate_robot_image()` usando PIL
  - Cria imagem #1e1e1e
  - Calcula posicoes das juntas via `robot.get_joint_positions()`
  - Projeta vista lateral (X-Z) com escala 0.25 mm/px
  - Desenha base (retangulo cinza), elos (linhas azul/verde), juntas (circulos)
  - Converte para base64 PNG
- Label: "Vista Lateral (X-Z)" no canto superior esquerdo

#### Painel Esquerdo - Dados de Monitoramento
**Pose Atual (6 linhas):**
- X, Y, Z em mm (formato: "123.4 mm")
- Pitch, Roll, Yaw em graus (formato: "12.3 deg")
- Cor do label: #4ec9b0

**Angulos Atuais (6 linhas):**
- q1 a q6 em graus (formato: "45.0 deg")
- Cor do label: #4ec9b0
- Atualizados pelo callback `on_state_update`

**Status Garra:**
- "FECHADA" (cor #555555) quando gripper <= 50
- "ABERTA" (cor #00ff00) quando gripper > 50

#### ABA 1 - JUNTAS
**6 Campos de Angulo:**
```
Layout por campo:
  Row (
    Text("Eixo N - Nome", width=140, bold, #e4e4e7),
    Text("[min a max]", size=11, #888888, width=90),
    TextField(width=90, align=right, value=padrao),
    Text("deg", #e4e4e7)
  )

Valores padrao: [0.0, 0.0, 90.0, 0.0, 0.0, 0.0]
Limites:       [(-180,180), (-90,90), (-180,180), (-180,180), (-180,180), (-180,180)]
```

**Controle da Garra:**
- TextField para posicao (0-100)
- Botao ABRIR (verde, envia 100)
- Botao FECHAR (cinza, envia 0)

**Botoes de Acao:**
- ENVIAR ANGULOS (azul): le os 6 TextFields, converte para float, chama `serial_mgr.send_angles()`
- POSICAO HOME (cinza): seta [0, 0, 90, 0, 0, 0] nos campos e envia HOME

#### ABA 2 - DIRETA (FK)
**6 Campos de Entrada (mesmo layout da Aba 1):**
- Labels: "q1 - Base" ate "q6 - Garra Rot."
- Mesmos limites e valores padrao

**Botoes:**
- CALCULAR POSE (azul):
  1. Le 6 TextFields
  2. Chama `robot.forward_kinematics()`
  3. Chama `robot.rotation_to_euler_zyx()`
  4. Atualiza container de resultado com X/Y/Z/Pitch/Roll/Yaw
  5. Log: "FK: X=... Y=... Z=..."

- ENVIAR PARA ROBO (verde):
  1. Le 6 TextFields
  2. Chama `serial_mgr.send_angles()`
  3. Log: "FK -> Enviado: [...]"

**Container de Resultado:**
- 6 linhas formatadas com labels e valores calculados
- Container com padding, cor de fundo #2d2d30, borda #3f3f46

#### ABA 3 - INVERSA (IK)
**6 Campos de Entrada:**
```
Campo   | Label   | Unidade | Padrao | Limites
--------|---------|---------|--------|----------
1       | X       | mm      | 120.0  | -500, 800
2       | Y       | mm      | 50.0   | -500, 500
3       | Z       | mm      | 300.0  | 0, 800
4       | Pitch   | deg     | 0.0    | -180, 180
5       | Roll    | deg     | 0.0    | -180, 180
6       | Yaw     | deg     | 0.0    | -180, 180
```

**Botoes:**
- CALCULAR ANGULOS (azul):
  1. Le 6 TextFields (X, Y, Z, Pitch, Roll, Yaw)
  2. Chama `robot.inverse_kinematics()`
  3. Se sucesso: atualiza container com q1..q6
  4. Se falha: mostra "---" em vermelho, log de erro

- ENVIAR PARA ROBO (verde):
  1. Recalcula IK
  2. Se sucesso: chama `serial_mgr.send_angles()`
  3. Se falha: log de erro

**Container de Resultado:**
- 6 linhas com q1..q6 e valores calculados
- Valido: texto #e4e4e7
- Invalido: texto #dc3545

#### Painel de Log
- ListView com auto_scroll=True
- Cada entrada: `ft.Text("[TIPO] mensagem", color=cor, size=11, font=monospace)`
- Cores por tipo: SYS=#0f0, TX=#0ff, RX=#fa0, ERR=#f44
- Limite de 200 linhas (trunca para 150 quando excede)
- Botao de lixeira limpa todas as entradas

### 6.5 Callbacks e Eventos

**Atualizacao de Estado (on_state_update):**
```
Quando chega mensagem POS do ESP32:
1. Atualiza os 6 labels de angulo na aba esquerda
2. Calcula pose via FK (se ESP32 nao enviar X/Y/Z)
3. Atualiza 6 labels de pose (X, Y, Z, Pitch, Roll, Yaw)
4. Atualiza status da garra
5. Regenera imagem de visualizacao
6. Atualiza Image component
```

**Atualizacao de Log (on_log):**
```
Adiciona texto colorido ao ListView
Tipos aceitos: "SYS", "TX", "RX", "ERR"
```

**Conectar/Desconectar:**
```
Se desconectado:
  - Pega valor do Dropdown de porta e baudrate
  - Chama serial_mgr.connect(porta, baud)
  - Se sucesso: LED verde, status "CONECTADO", botao vira DESCONECTAR
Se conectado:
  - Chama serial_mgr.disconnect()
  - LED cinza, status "DESCONECTADO", botao vira CONECTAR
```

---

## 7. Protocolo Serial Completo

### 7.1 Formato Geral
- Baudrate: 115200 (padrao)
- Dados: 8 bits, sem paridade, 1 stop bit (8N1)
- Encoding: ASCII, terminador de linha: `\n`
- Timeout: 1 segundo

### 7.2 Comandos (PC -> ESP32)

| Comando | Formato | Exemplo | Descricao |
|---------|---------|---------|-----------|
| Angulos | `ANG,q1,q2,q3,q4,q5,q6,G` | `ANG,45.0,-15.3,90.0,0.0,30.5,10.0,0.0` | Envia 6 angulos + garra |
| Coordenadas | `MOV,X,Y,Z,Yaw,Pitch,Roll` | `MOV,120.0,50.0,300.0,0.0,10.0,0.0` | Movimento por XYZ (ESP32 calcula IK) |
| Garra | `GRP,Pos` | `GRP,100.0` | Posicao da garra 0-100% |
| Home | `HOME` | `HOME` | Posicao inicial |
| Start | `START` | `START` | Inicia operacao |
| Stop | `STOP` | `STOP` | Para operacao |
| E-Stop | `ESTOP` | `ESTOP` | Parada de emergencia (prioridade max) |

### 7.3 Respostas (ESP32 -> PC)

| Tipo | Formato | Exemplo | Descricao |
|------|---------|---------|-----------|
| Posicao | `POS,q1,q2,q3,q4,q5,q6,G,X,Y,Z` | `POS,45.0,-15.3,90.0,0.0,30.5,10.0,0.0,120.0,50.0,300.0` | Estado atual em tempo real |
| ACK | `OK_<acao>` | `OK_INIT_ROBOT` | Comando recebido e executado |
| ACK mov | `OK_MOVE_DONE` | `OK_MOVE_DONE` | Movimento concluido |
| Erro | `ERR_<codigo>` | `ERR_MOV_FAILED` | Erro na execucao |
| E-Stop | `ESTOP` | `ESTOP` | Botao de emergencia acionado |

**Nota:** O ESP32 deve enviar POS periodicamente (recomendado: 10-20Hz) para manter a IHM sincronizada.

---

## 8. Especificacao do Modulo main.py

```python
import flet as ft
from ui import build_ui

def main(page: ft.Page):
    # Configuracoes da pagina
    page.title = "IHM - BraCo Robotico 6 DoF"
    page.theme_mode = ft.ThemeMode.DARK
    page.padding = 0
    page.spacing = 0
    
    # Tema customizado dark industrial
    page.theme = ft.Theme(
        color_scheme=ft.ColorScheme(
            primary=ft.colors.BLUE_400,
            surface="#252526",
            surface_variant="#2d2d30",
            background="#1e1e1e",
            on_surface="#e4e4e7",
        )
    )
    page.bgcolor = "#1e1e1e"
    
    # Dimensao inicial
    page.window_width = 1280
    page.window_height = 800
    page.window_min_width = 900
    page.window_min_height = 600
    
    # Constroi UI
    build_ui(page)

if __name__ == "__main__":
    ft.app(target=main)
```

---

## 9. Plano de Implementacao

### Fase 1: Preparacao do Ambiente
1. Instalar Python 3.10+
2. Criar virtual environment
3. Instalar dependencias: `pip install flet pyserial numpy pillow`
4. Criar estrutura de pastas do projeto

### Fase 2: Cinematica (kinematics.py)
1. Implementar dataclass DHParameters
2. Implementar matriz de transformacao homogenea DH
3. Implementar cinematica direta (multiplicacao sequencial de matrizes)
4. Implementar conversao rotacao -> euler ZYX
5. Implementar conversao euler ZYX -> rotacao
6. Implementar cinematica inversa (solucao analitica Pieper)
7. Implementar get_joint_positions para visualizacao
8. Testar com valores conhecidos

### Fase 3: Comunicacao Serial (serial_comm.py)
1. Implementar dataclass RobotState
2. Implementar SerialManager com porta, baud, timeout
3. Implementar listagem de portas seriais
4. Implementar connect() com inicializacao de threads
5. Implementar _read_loop() para recepcao continua
6. Implementar _send_loop() com fila de comandos
7. Implementar _process_line() para parse das mensagens
8. Implementar todos os metodos de envio (ANG, MOV, GRP, etc.)
9. Implementar callbacks (on_state_update, on_log, on_error)

### Fase 4: Interface (ui.py)
1. Criar classe RobotIHM com todas as referencias ft.Ref
2. Implementar _build_top_bar() (LED, status, dropdowns, botoes)
3. Implementar _build_left_panel() (viz, pose, angulos, garra)
4. Implementar _generate_robot_image() com PIL
5. Implementar ABA 1: JUNTAS (6 inputs + garra + botoes enviar/home)
6. Implementar ABA 2: DIRETA (6 inputs + calcular FK + resultado)
7. Implementar ABA 3: INVERSA (6 inputs XYZRPY + calcular IK + resultado)
8. Implementar _build_log_panel() com ListView colorido
9. Conectar todos os callbacks
10. Implementar atualizacoes em tempo real (on_state_update)

### Fase 5: Integracao (main.py)
1. Criar entry point com configuracao de tema
2. Chamar build_ui() da classe RobotIHM
3. Testar execucao

### Fase 6: Testes e Ajustes
1. Testar cinematica com valores manuais
2. Testar comunicacao serial com loopback ou ESP32
3. Ajustar limites das juntas conforme o robo real
4. Ajustar parametros DH conforme medicoes reais
5. Testar todos os botoes e abas
6. Validar protocolo de comunicacao

---

## 10. Requisitos do Firmware ESP32

Para que a IHM funcione corretamente, o firmware do ESP32-WROOM-32D deve:

1. **Inicializacao:**
   - Configurar serial na mesma baudrate da IHM
   - Inicializar drivers A4988 (pinos STEP/DIR)
   - Inicializar multiplexador TCA9548A (I2C)
   - Inicializar sensores AS5600 (um por canal do MUX)
   - Enviar `OK_INIT_ROBOT` ao conectar

2. **Loop Principal:**
   - Ler sensores AS5600 via TCA9548A
   - Enviar `POS` a cada 50-100ms (10-20Hz)
   - Verificar `_command_queue` serial para comandos recebidos
   - Parsear e executar comandos
   - Responder com `OK_*` ou `ERR_*`

3. **Comando ANG:**
   - Receber 6 angulos + posicao garra
   - Converter angulos para passos dos motores
   - Acionar motores via A4988 (com perfil de aceleracao)
   - Enviar `OK_MOVE_DONE` ao completar

4. **Seguranca:**
   - Implementar timeout de comunicacao (watchdog)
   - Implementar limites fisicos das juntas
   - Acionar `ESTOP` se botao de emergencia for pressionado
   - Parar todos os motores imediatamente no E-STOP

---

## 11. Possiveis Melhorias Futuras

| Melhoria | Descricao |
|----------|-----------|
| Visualizacao 3D real | Substituir PIL por Three.js via Flet WebView |
| Sliders + Inputs | Adicionar slider sincronizado com cada TextField |
| Gravacao de trajetorias | Salvar e reproduzir sequencias de movimentos |
| Plot em tempo real | Graficos de posicao/velocidade com matplotlib |
| Configuracao DH via UI | Tela para ajustar parametros sem editar codigo |
| Tema claro | Alternancia entre tema dark e light |
| Multi-idioma | Suporte a PT-BR, EN, ES |

---

*Documento de especificacao tecnica para IHM de Braco Robotico 6DOF.*
*Versao 1.0 - Baseado no projeto academico com ESP32-WROOM-32D.*
