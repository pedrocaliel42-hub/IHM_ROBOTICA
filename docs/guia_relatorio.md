# Guia para Relatório — IHM Braço Robótico 6 DoF

> Use este documento como roteiro para tirar prints e descrever cada parte da IHM no relatório.

---

## 1. Visão Geral da Interface

**Print:** Janela completa aberta (sem conexão).

**Descrever:**
- Layout em 3 regiões: barra superior, painel esquerdo (3D + informações), painel direito (abas de controle + log)
- Tema dark profissional
- Resolução mínima: 900×600, padrão: 1280×800

---

## 2. Barra Superior (Top Bar)

**Print:** Barra superior em destaque (conectado e desconectado).

**Elementos:**
- **LED de status** — verde (conectado) / cinza (desconectado)
- **Label de status** — texto dinâmico ("Conectado em COM3", "Desconectado", etc.)
- **Seletor de porta** — dropdown com portas COM disponíveis
- **Seletor de baudrate** — 115200 padrão
- **Botão CONECTAR** (azul) — abre/fecha conexão serial
- **Botão START** (verde) — inicia operação do robô
- **Botão STOP** (amarelo) — para operação com segurança
- **Botão E-STOP** (vermelho) — parada de emergência imediata
- **Checkbox MODO TESTE** — ativa simulação sem hardware

**Print extra:** Com MODO TESTE marcado e conectado (mostrando LED verde + status "[TESTE]").

---

## 3. Painel Esquerdo — Gêmeo Digital 3D

**Print:** Painel esquerdo com robô em posição home.

**Descrever:**
- Renderização 3D interativa do braço robótico (PyVista/VTK)
- Base cinza, elos com gradiente de cores (azul escuro → claro), juntas laranja
- Efetuador (cone vermelho) na ponta
- Grid de chão e eixos de referência XYZ (R/G/B)

### 3.1 Controles da Câmera

**Print:** Botões ISO / FRENTE / LADO / TOPO.

- **ISO** — vista isométrica (padrão)
- **FRENTE** — vista frontal (plano X-Z)
- **LADO** — vista lateral (plano Y-Z)
- **TOPO** — vista superior (plano X-Y)
- **Mouse** — girar (botão esquerdo), zoom (scroll), pan (botão do meio)

### 3.2 Checkboxes de Features

**Print:** Checkboxes Animar / Trail / Labels / Envelope + botão Limpar Trail.

- **Animar** — transição suave entre poses (smoothstep). Desligado = mais rápido
- **Trail** — rastro do efetuador (linha laranja, últimos 200 pontos)
- **Labels** — nomes das juntas flutuando em 3D (Base, Ombro, Cotovelo, etc.)
- **Envelope** — esfera semitransparente mostrando alcance máximo do braço

**Prints sugeridos:**
1. Trail ativado com vários movimentos feitos
2. Labels ativado mostrando nomes
3. Envelope ativado mostrando esfera de alcance

### 3.3 Informações em Tempo Real

**Print:** Seção "Pose Atual" e "Ângulos Atuais" com valores.

- **Pose Atual** — X, Y, Z (mm), Pitch, Roll, Yaw (°) do efetuador
- **Ângulos Atuais** — q1 a q6 (°) recebidos do robô/simulação
- **Status da Garra** — ABERTA (verde) / FECHADA (cinza)

---

## 4. Aba JUNTAS

**Print:** Aba JUNTAS com campos preenchidos.

**Elementos:**
- 6 campos de entrada: q1 (Base) a q6 (Garra Rot.)
  - Cada campo mostra nome, range permitido (ex: [-180° a 180°]) e valor home
  - Validação numérica automática (QDoubleValidator)
- **Controle da Garra** — slider 0–100% + botões ABRIR / FECHAR
- **Botão ENVIAR ÂNGULOS** (azul) — envia comando ANG ao robô
- **Botão POSIÇÃO HOME** — reseta todos os campos para posição home

**Print extra:** Após clicar ENVIAR, 3D atualizado com nova pose.

---

## 5. Aba DIRETA (FK — Cinemática Direta)

**Print:** Aba FK com ângulos preenchidos e resultado calculado.

**Elementos:**
- 6 campos de entrada de ângulos (q1–q6)
- **Botão CALCULAR POSE** — executa cinemática direta
- **Resultado:** X, Y, Z (mm) e Pitch, Roll, Yaw (°) do efetuador
- **Botão ENVIAR PARA ROBÔ** — envia os ângulos via serial
- Ao calcular, o 3D atualiza automaticamente com a pose calculada

**Prints sugeridos:**
1. Antes de calcular (campos com valores, resultado "---")
2. Após calcular (resultado preenchido, 3D mostrando a pose)

---

## 6. Aba INVERSA (IK — Cinemática Inversa)

**Print:** Aba IK com coordenadas preenchidas e resultado calculado.

**Elementos:**
- 6 campos: X, Y, Z (mm), Pitch, Roll, Yaw (°)
  - Ranges e defaults configuráveis
- **Botão CALCULAR ÂNGULOS** — executa cinemática inversa (método Pieper)
- **Resultado:** q1–q6 calculados
- **Botão ENVIAR PARA ROBÔ** — envia ângulos calculados
- Se posição fora de alcance → mostra "---" em vermelho

**Prints sugeridos:**
1. IK com resultado válido (ângulos calculados, 3D mostrando pose)
2. IK com posição impossível (resultado "---" em vermelho)

---

## 7. Aba SEQUENCIAMENTO

**Print:** Tabela de sequenciamento com pontos carregados.

**Elementos:**
- **Tabela** — colunas: #, q1–q6, Garra (%), Delay (ms)
- **Botões de edição:**
  - ADICIONAR PONTO — captura ângulos atuais da aba JUNTAS
  - REMOVER — remove ponto selecionado
  - ↑ / ↓ — reordena pontos
  - LIMPAR — remove todos
- **Botões de execução:**
  - EXECUTAR — roda sequência ponto a ponto com delays
  - PARAR — interrompe execução
- **Botões de arquivo:**
  - SALVAR — exporta tabela como JSON
  - CARREGAR — importa JSON (suporta 2 formatos)
- **Barra de progresso** — mostra ponto atual / total
- **Label de status** — "Executando ponto 3/10", "Concluído", etc.

**Prints sugeridos:**
1. Tabela com sequência carregada (demo_pick_and_place.json)
2. Durante execução (barra de progresso parcial)
3. Após conclusão

---

## 8. Painel de Log

**Print:** Log com mensagens coloridas.

**Elementos:**
- Área de texto read-only, fundo preto, fonte monospace
- **Cores por tipo:**
  - Verde (SYS) — mensagens do sistema
  - Ciano (TX) — comandos enviados ao robô
  - Laranja (RX) — respostas recebidas do robô
  - Vermelho (ERR) — erros
- Botão limpar (🗑)
- Limite automático de 200 linhas

**Print extra:** Log durante uma operação completa (conectar → enviar → receber POS).

---

## 9. Comunicação Serial

**Para o relatório, descrever:**
- Protocolo ASCII sobre USB-Serial (115200 baud, 8N1)
- Comandos PC → ESP32: `ANG`, `MOV`, `HOME`, `GRP`, `START`, `STOP`, `ESTOP`
- Respostas ESP32 → PC: `POS`, `OK_*`, `ERR_*`
- Streaming de posição (POS a cada 50–100ms)
- Modo simulação para desenvolvimento sem hardware

**Print:** Log mostrando troca de mensagens TX/RX.

---

## 10. Modo Teste (Simulação)

**Print:** Interface em MODO TESTE conectado, com POS sendo recebidos.

**Descrever:**
- Checkbox ativa simulação completa sem ESP32
- Gera posições POS automáticas (q1 oscila ±15°)
- Responde ACK para todos os comandos
- Prefixo [TESTE] no status e logs
- Permite testar toda a interface offline

---

## 11. Cinemática — Parâmetros DH

**Para o relatório, incluir tabela:**

| Junta | Nome | d (mm) | a (mm) | α (°) | Home (°) | Min (°) | Max (°) |
|-------|------|--------|--------|--------|----------|---------|---------|
| 1 | Base | 150 | 0 | 90 | 0 | -180 | 180 |
| 2 | Ombro | 0 | 300 | 0 | 0 | -90 | 90 |
| 3 | Cotovelo | 0 | 250 | -90 | 90 | -180 | 180 |
| 4 | Punho 1 | 70 | 0 | 90 | 0 | -180 | 180 |
| 5 | Punho 2 | 0 | 0 | -90 | 0 | -180 | 180 |
| 6 | Garra Rot. | 80 | 0 | 0 | 0 | -180 | 180 |

**Descrever:**
- Convenção DH padrão (Denavit-Hartenberg)
- FK: multiplicação de matrizes de transformação homogênea 4×4
- IK: método analítico de Pieper (pulso esférico)

---

## 12. Arquitetura de Software

**Diagrama sugerido para o relatório:**

```
main.py
  └── RobotIHMWindow (ui.py)
        ├── Top Bar (conexão, segurança)
        ├── Painel Esquerdo
        │     ├── Robot3DWidget (robot_3d_widget.py) ← PyVista/VTK
        │     ├── Pose Atual (FK em tempo real)
        │     └── Ângulos Atuais
        ├── Abas de Controle
        │     ├── JUNTAS → SerialWorker.send_angles()
        │     ├── FK → RobotKinematics.forward_kinematics()
        │     ├── IK → RobotKinematics.inverse_kinematics()
        │     └── SEQUENCIAMENTO → SequenceWorker (QThread)
        ├── Painel de Log
        └── SerialWorker (serial_worker.py) ← QObject + sinais Qt
              └── SerialManager (serial_comm.py) ← threads + pyserial
```

**Tecnologias:**
- Python 3.10+
- PyQt6 (interface gráfica)
- PyVista / VTK (gêmeo digital 3D)
- NumPy (cinemática)
- PySerial (comunicação)
- Pillow (fallback 2D)

---

## Checklist de Prints para o Relatório

- [ ] Interface completa (visão geral)
- [ ] Barra superior — desconectado
- [ ] Barra superior — conectado (modo teste)
- [ ] Gêmeo Digital 3D — posição home
- [ ] Gêmeo Digital 3D — pose diferente (movimentado)
- [ ] Gêmeo Digital 3D — vista frontal
- [ ] Gêmeo Digital 3D — trail ativado
- [ ] Gêmeo Digital 3D — labels ativado
- [ ] Gêmeo Digital 3D — envelope ativado
- [ ] Pose Atual + Ângulos Atuais com valores
- [ ] Aba JUNTAS — campos preenchidos
- [ ] Aba FK — resultado calculado
- [ ] Aba IK — resultado válido
- [ ] Aba IK — posição fora de alcance (erro)
- [ ] Aba SEQUENCIAMENTO — tabela com pontos
- [ ] Aba SEQUENCIAMENTO — durante execução
- [ ] Painel de Log — mensagens coloridas
- [ ] Log — troca TX/RX durante operação
- [ ] Modo Teste — conectado e recebendo POS
