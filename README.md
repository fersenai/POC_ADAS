# Projeto AEB — Frenagem Automática de Emergência com ESP32 + CAN (TWAI)

Sistema **ADAS de Frenagem Automática de Emergência (AEB)** distribuído em três
nós **ESP32** comunicando-se por barramento **CAN**, utilizando o periférico
**TWAI** nativo do ESP32 e transceivers **SN65HVD230**.

- **Framework:** ESP-IDF v5.3.1 (target `esp32`)
- **Barramento:** CAN 2.0B (IDs de 11 bits), 500 kbit/s (provisório)

> **Status:**
> - **ECU 1** — implementada com hardware real: sensor VL53L0X (I2C) + estimativa
>   de velocidade relativa + transmissão CAN da distância/velocidade/validade.
> - **ECU 2** — implementada: máquina de estados (INACTIVE/MONITORING/WARNING/
>   BRAKING/FAULT), cálculo de TTC, detecção de risco, comando de frenagem,
>   validação de dados e tratamento de falhas (timeouts/alive).
> - **ECU 3** — implementada: controle de dois motores DC via L293D (PWM LEDC),
>   máquina de estados (IDLE/ACCELERATING/RUNNING/BRAKING/STOPPED/RELEASE/FAULT),
>   modelo de velocidade (malha aberta), desaceleração progressiva e tratamento
>   de falhas com parada segura.

---

## Arquitetura

Três ECUs são **pares** no barramento (todas em `TWAI_MODE_NORMAL`). O conceito
de *master/slave* do exemplo da Espressif foi abandonado: aqui cada nó publica e
assina mensagens conforme sua função.

```
                 Barramento CAN (TWAI, 500 kbit/s)
        ┌──────────────┬─────────────────┬──────────────┐
   ┌────▼─────┐   ┌────▼─────┐      ┌─────▼─────┐
   │  ECU 1   │   │  ECU 2   │      │   ECU 3   │
   │ Vehicle/ │──▶│   AEB    │─────▶│   Brake   │
   │ Sensor   │   │Controller│      │Controller │
   └──────────┘   └──────────┘      └───────────┘
    publica         decide (TTC)      executa e
    speed/dist      comando freio     publica status
```

### Fluxo funcional

1. **ECU 1** publica velocidade e distância do veículo.
2. **ECU 2** recebe esses sinais, calcula a decisão (futuro) e publica o
   comando de freio.
3. **ECU 3** recebe o comando, aciona o atuador (futuro) e publica o status.

| ECU | Diretório | Papel |
|---|---|---|
| 1 | `ecu1_sensor/` | Vehicle/Sensor — publica velocidade e distância |
| 2 | `ecu2_aeb/` | AEB Controller — decide e comanda a frenagem |
| 3 | `ecu3_brake/` | Brake Controller — executa o freio e reporta status |

---

## Estrutura do projeto

```
novo/
├── twai_network_master/          # exemplo original Espressif (referência, intocado)
├── common/                       # componente compartilhado por todas as ECUs
│   ├── CMakeLists.txt
│   ├── include/aeb_types.h           # enums de estado (puro)
│   ├── include/aeb_messages.h        # mensagens/IDs/escalas (puro)
│   ├── include/aeb_can_interface.h   # interface CAN centralizada (bus + prioridades)
│   ├── include/twai_bus.h            # wrapper fino sobre o driver TWAI nativo
│   └── twai_bus.c
├── ecu1_sensor/
│   ├── CMakeLists.txt
│   ├── main/
│   │   ├── CMakeLists.txt
│   │   ├── Kconfig.projbuild
│   │   ├── main.c                 # orquestração (tasks + logs)
│   │   ├── vl53l0x_driver.c/.h    # aquisição (I2C + VL53L0X)
│   │   ├── vehicle_sensor.c/.h    # processamento (filtro + velocidade)
│   │   └── can_driver.c/.h        # comunicação (TX CAN)
│   └── test/test_vehicle_sensor.c # testes unitários (host)
├── ecu2_aeb/
│   ├── CMakeLists.txt
│   ├── main/
│   │   ├── CMakeLists.txt
│   │   ├── Kconfig.projbuild
│   │   ├── main.c                 # orquestração (tasks + logs)
│   │   ├── aeb_logic.c/.h         # máquina de estados + TTC + risco (puro)
│   │   ├── aeb_controller.c/.h    # validação + timeouts + ponte CAN (puro)
│   │   └── can_driver.c/.h        # comunicação (TX/RX CAN)
│   └── test/test_aeb.c            # testes unitários (host)
└── ecu3_brake/
    ├── CMakeLists.txt
    ├── main/
    │   ├── CMakeLists.txt
    │   ├── Kconfig.projbuild
    │   ├── main.c                 # orquestração (tasks + botões + logs)
    │   ├── l293d_driver.c/.h      # ponte H (GPIO + LEDC)
    │   ├── motor_driver.c/.h      # velocidade/rampa/sincronização
    │   ├── brake_model.c/.h       # modelo de velocidade (puro)
    │   ├── brake_controller.c/.h  # máquina de estados + orquestração
    │   └── can_driver.c/.h        # comunicação (TX/RX CAN)
    └── test/
        ├── test_brake_model.c       # testes unitários (host)
        ├── test_brake_controller.c  # testes unitários (host, com stubs)
        └── stubs/                   # stubs de esp_log/esp_err p/ host
```

O componente `common/` é compartilhado via `EXTRA_COMPONENT_DIRS` (definido no
`CMakeLists.txt` de cada ECU). Assim a interface CAN fica **centralizada** em um
único arquivo, sem duplicação entre os firmwares.

---

## Interface CAN (`common/include/aeb_can_interface.h`)

> **Todos os valores abaixo são PROVISÓRIOS** e devem ser validados. Regra do
> projeto: **não espalhar números mágicos** pelos firmwares — qualquer parâmetro
> de barramento deve ser definido neste arquivo.

### Mensagens

| Mensagem | ID (hex) | Direção | DLC | Período (ms) |
|---|---|---|---|---|
| Vehicle Speed | `0x100` | ECU1 → ECU2 | 8 | 20 |
| Distance | `0x101` | ECU1 → ECU2 | 8 | 20 |
| AEB Status | `0x200` | ECU2 → ECU1 | 8 | 50 |
| Brake Command | `0x300` | ECU2 → ECU3 | 8 | 20 |
| Brake Status | `0x301` | ECU3 → ECU2 | 8 | 20 |
| Brake Diagnostic | `0x302` | ECU3 → ECU2 | 8 | 50 |

### Payloads (little-endian)

Cada payload reserva um **alive counter** (nibble alto do byte `alive`) para
detecção de perda de comunicação.

| Mensagem | Campo | Tipo | Escala/Nota |
|---|---|---|---|
| Vehicle Speed | `speed_kph_raw` | `uint16` | LSB = 0,1 km/h |
| Distance | `distance_m_raw` | `uint16` | LSB = 0,01 m |
| Distance | `rel_vel_raw` | `int16` | LSB = 0,01 m/s (com sinal) |
| Distance | `validity` | `uint8` | flags `AEB_VALIDITY_*` (out of range/invalid/sensor error) |
| AEB Status | `state` | `uint8` | `aeb_state_t` |
| Brake Command | `aeb_state` | `uint8` | `aeb_state_t` |
| Brake Command | `flags` | `uint8` | `AEB_BRAKE_FLAG_REQUEST` (solicitação de frenagem) |
| Brake Command | `req_decel_raw` | `int16` | LSB = 0,01 m/s² (desaceleração solicitada) |
| Brake Command | `validity` | `uint8` | `AEB_CMD_VALIDITY_OK` / `_FAULT` |
| Brake Status | `brake_state` | `uint8` | `brake_state_t` |
| Brake Status | `eff_decel_raw` | `int16` | LSB = 0,01 m/s² (desaceleração efetiva) |
| Brake Status | `speed_raw` | `int16` | LSB = 0,1 km/h (velocidade do modelo) |
| Brake Status | `validity` | `uint8` | `AEB_CMD_VALIDITY_OK` / `_FAULT` |
| Brake Diag | `pwm_left` / `pwm_right` | `uint8` | PWM 0–100 % (valor absoluto) |
| Brake Diag | `motor_state_left/right` | `uint8` | `motor_state_t` |
| Brake Diag | `validity` | `uint8` | `AEB_CMD_VALIDITY_OK` / `_FAULT` |

### Recuperação de bus-off (`common/twai_bus.c`)

Em bus-off, o wrapper **desinstala e reinstala** o driver TWAI e volta a
transmitir sozinho (em ~10 ms), registrando no log os contadores de erro.
Não usa `twai_initiate_recovery()`: no ESP32, com um frame pendente no buffer
de TX, ela dispara o assert `tx_msg_count >= 0` do driver e reinicia o chip.
As chamadas ao driver são serializadas por um mutex; a recepção espera em
fatias de 10 ms. Falhas de transmissão são logadas de forma limitada
(primeira, mudança de erro e a cada 100).

### Alive counter

```c
aeb_alive_set(&msg.alive, counter);   // grava o contador (nibble alto)
aeb_alive_get(msg.alive);             // lê o contador
aeb_alive_next(counter);              // incrementa (0..15, wrap)
```

---

## Lógica AEB (ECU 2)

Máquina de estados implementada em `ecu2_aeb/main/aeb_logic.c`:

```
 INACTIVE ──(dados válidos)──▶ MONITORING ◀──(risco removido)──┐
     ▲                            │  │                          │
     │                 (TTC < warn)│  └──(TTC < brake)──▶ WARNING/BRAKING
     │                            ▼                            │
     └────────────── FAULT ◀──(dados inválidos/timeout)────────┘
```

- **TTC** (`v_rel > AEB_MIN_REL_VEL_TTC_MPS` e aproximação): `ttc = dist / v_rel`.
  Só é calculado em aproximação; afastamento ⇒ sem risco.
- **Risco** usa TTC **e** distância (não apenas distância).
- **Histerese** evita oscilação entre estados.
- **BRAKING é mantido** enquanto o obstáculo estiver na zona de frenagem
  (`dist <= AEB_DIST_BRAKING_M * AEB_HYSTERESIS_FACTOR`), mesmo com o veículo
  parado (v_rel ≈ 0). O freio só é liberado quando a distância sai dessa zona
  e não há aproximação com TTC curto.
- **FAULT**: ausência de dados NÃO é tratada como "sem risco" (safe state).
  Recuperação exige N amostras válidas consecutivas.

### Parâmetros (PROVISÓRIOS — em `aeb_logic.h` / `aeb_controller.h`)

| Parâmetro | Valor | Descrição |
|---|---|---|
| `AEB_TTC_WARNING_S` | 2,0 s | TTC abaixo ⇒ WARNING |
| `AEB_TTC_BRAKING_S` | 1,0 s | TTC abaixo ⇒ BRAKING |
| `AEB_DIST_WARNING_M` | 5,0 m | distância abaixo ⇒ WARNING |
| `AEB_DIST_BRAKING_M` | 2,0 m | distância abaixo ⇒ BRAKING |
| `AEB_MIN_REL_VEL_TTC_MPS` | 0,5 m/s | mínimo para considerar aproximação |
| `AEB_REQ_DECEL_MPS2` | 6,0 m/s² | desaceleração solicitada (~0,6 g) |
| `AEB_ECU1_TIMEOUT_US` | 200 ms | sem dados úteis da ECU1 ⇒ FAULT |
| `AEB_ECU3_TIMEOUT_US` | 200 ms | sem status do freio durante BRAKING ⇒ FAULT |

### Política de falha

- **Timeout ECU1** ⇒ FAULT (não interpreta ausência como ausência de risco).
- **Timeout ECU3 durante BRAKING** ⇒ FAULT (não é possível confirmar frenagem);
  o "latch" só é limpo quando a ECU3 volta a responder.
- **Alive counter travado** (`AEB_ALIVE_STUCK_LIMIT` msgs) ⇒ dados obsoletos.
- **Validade `INVALID`/`SENSOR_ERROR` ou valores saturados** ⇒ amostra ignorada
  (o timeout subsequente leva a FAULT).
- **Validade `OUT_OF_RANGE`** ⇒ "sem obstáculo" (seguro): distância = far,
  velocidade relativa = 0.

---

## Hardware

### ECU 1 — Vehicle/Sensor (ESP32 DevKit V1)

| ESP32 | SN65HVD230 (CAN) |
|---|---|
| GPIO5 (TWAI TX) | D (TXD) |
| GPIO4 (TWAI RX) | R (RXD) |
| 3V3 / GND | VCC / GND |
| GND | Rs (modo alta velocidade) |

| ESP32 | VL53L0X |
|---|---|
| GPIO21 (SDA) | SDA |
| GPIO22 (SCL) | SCL |
| 3V3 / GND | VIN / GND |

Barramento CAN: `CANH ↔ CANH` e `CANL ↔ CANL` entre as placas, com **terminação
de 120 Ω nas duas extremidades** do barramento (não em todas as placas).

Os GPIOs são configuráveis via `idf.py menuconfig`:
`AEB_CAN_TX_GPIO`, `AEB_CAN_RX_GPIO`, `AEB_I2C_SDA_GPIO`, `AEB_I2C_SCL_GPIO`.

### ECU 2

Usa SN65HVD230 (TWAI TX/RX no `Kconfig.projbuild`). Sem sensores.

### ECU 3 — Brake Controller (ESP32 + L293D + 2 motores DC)

Ligações GPIO ↔ L293D (configuráveis via `menuconfig`):

| ESP32 | L293D | Função |
|---|---|---|
| GPIO21 / 22 | — | TWAI TX / RX |
| GPIO25 | IN1 | direção motor esquerdo |
| GPIO26 | IN2 | direção motor esquerdo |
| GPIO27 | EN1,2 | PWM motor esquerdo (LEDC CH0) |
| GPIO32 | IN3 | direção motor direito |
| GPIO33 | IN4 | direção motor direito |
| GPIO14 | EN3,4 | PWM motor direito (LEDC CH1) |
| GPIO18 | — | botão START (opcional, ativo-baixo) |
| GPIO19 | — | botão E-STOP (opcional, ativo-baixo) |

Alimentação (IMPORTANTE):

- **VCC1 (lógica do L293D):** 5 V (níveis lógicos compatíveis com 3,3 V do ESP32).
- **VCC2 (motores):** fonte externa separada, na tensão dos motores (3–6 V
  típico). **NÃO** alimentar os motores pelo 5 V/3V3 do ESP32.
- **GND comum** entre ESP32, L293D e fonte dos motores.
- L293D ≈ 600 mA contínuos/canal (1,2 A pico); verifique a corrente dos motores
  e use dissipador + capacitores de desacoplamento (100 nF junto à alimentação).

Estratégia de controle dos motores:

- **Malha aberta** (sem encoders): PWM igual para os dois motores. Motores DC
  "idênticos" não têm a mesma velocidade exata para o mesmo PWM — limitação
  documentada; interfaces para encoders podem ser adicionadas depois.
- **Rampa progressiva**: `motor_driver` limita a variação de PWM por tick,
  aplicada de forma sincronizada aos dois motores.
- **Modelo de velocidade** (`brake_model`): `v(t+dt) = v(t) + (v_alvo−v(t))·min(1,dt/tau)`,
  com `v_alvo = pwm_pct · pwm_to_speed_k` (configurável). Desaceleração efetiva
  estimada por `a = (v_prev−v)/dt`.
- **Parada**: redução progressiva do PWM até 0 (coast). PWM zero **não** é
  frenagem ativa; a frenagem dinâmica do L293D (IN1=IN2=1) deve ser validada
  antes de uso.

Máquina de estados:

```
IDLE ──(START)──▶ ACCELERATING ──(cruzeiro)──▶ RUNNING ──(freio)──▶ BRAKING
 ▲                                                  │                │
 └────────── RELEASE ◀──(freio liberado)── STOPPED ◀─────────────────┘

 qualquer estado ──(timeout/alive/E-STOP/comando inválido)──▶ FAULT
```

- Acionamento só é permitido com a **ECU2 presente** (comando CAN válido).
- **START** liga/desliga; **E-STOP** desabilita os motores imediatamente.
- **Recuperação de FAULT** exige ECU2 presente, **E-STOP solto** e START.
  Enquanto o E-STOP estiver pressionado a ECU3 permanece em FAULT.
- **Perda de comunicação não é solicitação de frenagem**: em timeout a ECU3
  desabilita os motores de forma controlada (FAULT).

---

## Compilando e gravando

Cada ECU é um projeto ESP-IDF independente.

```bash
# 1. Ativar o ambiente (uma vez por terminal)
source ~/esp/v5.3.1/esp-idf/export.sh

# 2. Configurar (opcional, para alterar GPIOs etc.)
idf.py menuconfig

# 3. Compilar
cd ecu1_sensor && idf.py build

# 4. Gravar (ajuste a porta serial)
idf.py -p /dev/ttyUSB0 flash monitor
```

Repita para `ecu2_aeb/` e `ecu3_brake/`.

---

## Testes

### Unitários (host) — processamento da ECU 1

A camada `vehicle_sensor.c` é pura (sem hardware) e tem testes de unidade:

```bash
cd ecu1_sensor/test
gcc -std=c99 -Wall -I../main test_vehicle_sensor.c ../main/vehicle_sensor.c -o test_vs
./test_vs
```

Cobre: aproximação (v_rel > 0), afastamento (v_rel < 0), distância constante
(v_rel ≈ 0), medição inválida, fora de alcance, erro de sensor/I2C e
decodificação do registrador de status do VL53L0X.

### Unitários (host) — decisão da ECU 2

A lógica (`aeb_logic.c`) e o controlador (`aeb_controller.c`) são puros e têm
testes de unidade:

```bash
cd ecu2_aeb/test
gcc -std=c99 -Wall -I../main -I../../common/include \
    test_aeb.c ../main/aeb_logic.c ../main/aeb_controller.c -o test_aeb
./test_aeb
```

Cobre: cálculo do TTC, detecção de risco, entrada em WARNING e BRAKING,
afastamento, perda de comunicação (timeout), dados inválidos, recuperação de
FAULT, "out of range", timeout da ECU 3 durante BRAKING, BRAKING mantido
perto do obstáculo e alive counter travado sem estouro.

### Unitários (host) — modelo da ECU 3

O modelo de velocidade (`brake_model.c`) é puro e tem testes de unidade:

```bash
cd ecu3_brake/test
gcc -std=c99 -Wall -I../main test_brake_model.c ../main/brake_model.c -o test_bm
./test_bm
```

Cobre: aceleração (convergência para a velocidade-alvo), desaceleração
progressiva e não-negatividade da velocidade estimada.

O controlador (`brake_controller.c`) é testado com stubs do `motor_driver` e
do ESP-IDF:

```bash
cd ecu3_brake/test
gcc -std=c99 -Wall -Istubs -I../main -I../../common/include \
    test_brake_controller.c ../main/brake_controller.c ../main/brake_model.c \
    -o test_bc
./test_bc
```

Cobre: E-STOP mantido bloqueia a recuperação de FAULT e alive counter travado
não é destravado por estouro do contador.

### Em hardware (alvo)

1. **Sensor inicializado:** ao gravar, o log deve mostrar
   `VL53L0X OK (SDA=21 SCL=22)` e `VL53L0X inicializado (timing budget ...)`.
2. **Leitura de distância:** log periódico `dist=... m | v_rel=... m/s | valid=0x00`.
3. **Aproximação/afastamento:** aproxime/afaste um objeto do sensor e observe o
   sinal de `v_rel` (positivo ao aproximar, negativo ao afastar).
4. **Medição inválida/fora de alcance:** sem objeto à frente, o status passa a
   `out_of_range` e o byte `validity` reflete `AEB_VALIDITY_OUT_OF_RANGE`.
5. **Transmissão CAN:** na ECU 2, o log deve mostrar `dist=...` recebido
   (ID `0x101`), confirmando a comunicação.

## Próximos passos

1. Validar os parâmetros provisórios (IDs, bitrate, escalas, períodos, TTC,
   distâncias, desaceleração, timeouts, PWM/cruzeiro, relação PWM↔velocidade).
2. Calibrar experimentalmente a relação PWM↔velocidade (`pwm_to_speed_k`) e os
   slew rates de aceleração/desaceleração.
3. Integrar a velocidade do veículo (odometria/GPS) na ECU 1.
4. Adicionar encoders nos motores para fechar a malha de velocidade (correção
   individual esquerda/direita).
5. Substituir `ACCEPT_ALL` por acceptance filters por ECU para reduzir carga de ISR.

## Teste de integração (três ECUs)

1. Grave os três firmwares e ligue o barramento CAN (terminação de 120 Ω).
2. Na ECU 3, pressione **START** (o carrinho acelera até o cruzeiro).
3. Aproxime um obstáculo do VL53L0X (ECU 1): a ECU 2 deve transitar
   `MONITORING → WARNING → BRAKING` e enviar `Brake Command` (flag request).
4. A ECU 3 deve transitar `RUNNING → BRAKING → STOPPED`, reduzindo o PWM
   progressivamente e reportando `Brake Status`/`Brake Diagnostic`.
5. Afaste o obstáculo: a ECU 2 libera o freio e a ECU 3 retoma (`RELEASE →
   ACCELERATING → RUNNING`).
6. **Falha**: desligue a ECU 1 (ou a ECU 2) e observe a ECU 3 entrar em `FAULT`
   e desabilitar os motores.
