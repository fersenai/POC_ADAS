# Guia de testes físicos AEB — ECU1 + ECU2

## Objetivo e pré-requisitos

O teste de bancada valida a cadeia sensor → CAN → decisão do AEB usando só a ECU1 (sensor) e a ECU2 (controlador AEB). A ECU3 (freio) fica de fora. Por isso, toda frenagem termina em FAULT, e isso é esperado.

- Duas placas ESP32 gravadas com o firmware atual, com a recuperação automática de bus-off
- Dois transceptores CAN SN65HVD230 (o CI marcado como "VP230")
- O sensor VL53L0X ligado à ECU1
- ESP-IDF v5.3.1 instalado em `~/esp/v5.3.1/esp-idf`
- Dois cabos USB, ou um cabo USB e um carregador para a placa que não for monitorada

## Ligações

Os pinos vêm do `sdkconfig` de cada ECU. Os pinos de CAN são diferentes nas duas placas.

| De | Para | Observação |
| --- | --- | --- |
| ECU1 GPIO21 | VL53L0X SDA | I2C |
| ECU1 GPIO22 | VL53L0X SCL | I2C |
| ECU1 3V3 / GND | VL53L0X VIN / GND | |
| ECU1 GPIO5 | SN65HVD230 (ECU1) TX / D | GPIO5 é pino de strapping |
| ECU1 GPIO4 | SN65HVD230 (ECU1) RX / R | |
| ECU1 3V3 / GND | SN65HVD230 (ECU1) 3V3 / GND | o transceptor é de 3,3 V |
| ECU2 GPIO21 | SN65HVD230 (ECU2) TX / D | |
| ECU2 GPIO22 | SN65HVD230 (ECU2) RX / R | |
| ECU2 3V3 / GND | SN65HVD230 (ECU2) 3V3 / GND | |
| CANH (ECU1) | CANH (ECU2) | barramento |
| CANL (ECU1) | CANL (ECU2) | barramento |
| GND (ECU1) | GND (ECU2) | referência comum, obrigatória |

O barramento precisa de 120 Ω em cada ponta. Muitos módulos SN65HVD230 já trazem esse resistor na placa. A comunicação CAN só funciona com a GPIO **TX da ESP32 ligada ao pino TX/D do transceptor** e a **RX ligada ao RX/R**, sem cruzar.

## Monitores seriais

Abra um terminal para cada placa. Ligadas as duas, normalmente a ECU1 fica em `/dev/ttyUSB0` e a ECU2 em `/dev/ttyUSB1`.

Use sempre o ambiente v5.3.1. O `IDF_PATH` padrão da máquina aponta para a v4.4.5 e quebra o build.

ECU1:

```bash
unset IDF_PATH; . ~/esp/v5.3.1/esp-idf/export.sh
cd ~/"Área de Trabalho/novo/ecu1_sensor"
idf.py -p /dev/ttyUSB0 monitor
```

ECU2:

```bash
unset IDF_PATH; . ~/esp/v5.3.1/esp-idf/export.sh
cd ~/"Área de Trabalho/novo/ecu2_aeb"
idf.py -p /dev/ttyUSB1 monitor
```

Para ver só as linhas relevantes, filtre a saída:

```bash
idf.py -p /dev/ttyUSB0 monitor --print-filter "ecu1_sensor twai_bus"
idf.py -p /dev/ttyUSB1 monitor --print-filter "ecu2_aeb twai_bus"
```

| Atalho | Ação |
| --- | --- |
| Ctrl+] | sai do monitor |
| Ctrl+T, depois Ctrl+R | reinicia a placa |

- Abrir o monitor reinicia a placa. A outra placa se recupera sozinha do bus-off em cerca de 10 ms.
- Os números das portas podem trocar quando um cabo é reconectado. A linha `Project name:` do boot diz qual placa é qual.
- Cada porta só pode ser aberta por um programa de cada vez. Feche o monitor antes de gravar ou de ler a porta por outra ferramenta.

## Monitor da ECU1 (sensor)

A ECU1 imprime a medição do sensor e o status que recebe da ECU2 pelo CAN.

```
I (5251) ecu1_sensor: dist=0.230 m | v_rel=+0.00 m/s | valid=0x00
I (5260) ecu1_sensor: AEB status: state=1 alive=7
```

| Campo | Significado |
| --- | --- |
| `dist` | distância filtrada até o obstáculo (m) |
| `v_rel` | velocidade relativa (m/s): positiva = aproximando, negativa = afastando |
| `valid` | `0x00` válida · `0x01` fora de alcance (nada na frente ou mais de 2 m) · `0x02` medição inválida · `0x04` erro do sensor |
| `AEB status: state` | estado informado pela ECU2: 0 INACTIVE · 1 MONITORING · 2 WARNING · 3 BRAKING · 4 FAULT |
| `alive` | contador de 0 a 15 que muda a cada mensagem. Se estiver mudando, a ECU2 está viva. |

A linha `AEB status` aparece cerca de 20 vezes por segundo. Para esconder essas linhas e manter os avisos, use `--print-filter "ecu1_sensor:W twai_bus"`.

## Monitor da ECU2 (decisão do AEB)

A ECU2 imprime o estado do AEB a cada cerca de 1 s e registra cada mudança de estado na hora em que ela acontece.

```
I (3322) ecu2_aeb: state=MONITORING ttc=n/a brake=0 req_decel=0.00 m/s2
I (4102) ecu2_aeb: estado: MONITORING -> BRAKING
W (4122) ecu2_aeb: falhas detectadas: 0x0004
```

| Campo | Significado |
| --- | --- |
| `state` | estado atual do AEB |
| `ttc` | tempo até a colisão (s). `n/a` = não está se aproximando |
| `brake` | 1 = está pedindo frenagem |
| `req_decel` | desaceleração pedida à ECU3 (m/s²) |
| `estado: X -> Y` | mudança de estado |
| `falhas detectadas` | `0x0001` ECU1 sem dados · `0x0002` alive da ECU1 travado · `0x0004` ECU3 não respondeu durante a frenagem |

## Barramento CAN e recuperação de bus-off

As duas placas se recuperam sozinhas de bus-off. Em cerca de 10 ms, o driver TWAI é desinstalado, reinstalado e volta a transmitir, sem reiniciar o chip. As linhas abaixo saem com a tag `twai_bus` nas duas ECUs.

| Linha | Significado |
| --- | --- |
| `twai_transmit falhou: ESP_ERR_TIMEOUT` | nenhuma placa confirmou o frame: a outra ECU está desligada, reiniciando ou desconectada |
| `twai_transmit falhou: ESP_ERR_INVALID_STATE` | o controlador está em bus-off, e a recuperação está em andamento |
| `bus-off (tec=... rec=... erros_bus=...)` | o barramento acumulou erros demais. O driver está sendo reiniciado |
| `recuperado do bus-off: driver TWAI reinstalado` | a recuperação terminou |
| `transmissão normalizada após N falhas` | os frames voltaram a ser confirmados |

As falhas de transmissão aparecem no log só na primeira vez, quando o tipo de erro muda e a cada 100 falhas. Um bus-off isolado no boot ou quando a outra placa reinicia é normal. Bus-off repetido com a outra placa ligada indica problema de fiação, de terminador ou de transceptor.

## Roteiro de testes

Faça os testes nesta ordem, com os dois monitores abertos. Sem a ECU3, o único FAULT esperado é o que vem depois do BRAKING.

| # | Teste | ECU1 deve mostrar | ECU2 deve mostrar |
| --- | --- | --- | --- |
| 1 | Nada na frente do sensor | `valid=0x01`, `state=1` | `MONITORING` |
| 2 | Mão parada a 20 cm | `dist≈0.20`, `valid=0x00`, `v_rel≈0` | `MONITORING` |
| 3 | Mão se aproximando devagar | `v_rel` positiva, abaixo de 0,5 | continua em `MONITORING` |
| 4 | Mão se aproximando rápido (mais de 0,5 m/s, de 50 cm até perto do sensor) | `v_rel` acima de +0,5 | `MONITORING -> BRAKING`, logo em seguida `-> FAULT` com `falhas 0x0004` |
| 5 | Resetar a ECU2 depois do FAULT | `state=0` e depois `1` | volta para `MONITORING` |
| 6 | Desligar a ECU1 | — | `-> FAULT` com `falhas 0x0001` |
| 7 | Religar a ECU1 | `state=4` e depois `1` | volta sozinha para `MONITORING` em cerca de 100 ms |

O teste 6 vale para qualquer interrupção da ECU1 de mais de 200 ms, inclusive o reset causado pela abertura do monitor dela. No teste de 30 s, com reset de cada placa no meio, não houve nenhum panic. A ECU1 recebeu 479 mensagens de status, e as duas placas se recuperaram de 2 bus-offs cada.

## Limitações e solução de problemas

- **FAULT travado sem a ECU3.** Depois de uma frenagem, a ECU2 só sai do FAULT com um reset (Ctrl+T, Ctrl+R no monitor dela).
- **WARNING quase nunca aparece.** O sensor mede no máximo 2 m, que também é o limiar de frenagem. Por isso, uma aproximação vai direto para BRAKING. Os limiares ainda estão em aberto.
- **Bus-off no boot.** A TX de CAN da ECU1 está na GPIO5, um pino de strapping que pode oscilar no boot. A recuperação resolve sozinha. Mover a TX para a GPIO25 ou GPIO26 elimina a causa.

| Sintoma | Causa provável | O que fazer |
| --- | --- | --- |
| `model id inesperado: 0x00` na ECU1 | sensor sem resposta no I2C | conferir SDA na GPIO21, SCL na GPIO22, 3V3 e GND do VL53L0X |
| `ESP_ERR_TIMEOUT` contínuo nas duas placas | nenhuma placa confirma os frames | conferir TX/RX até o transceptor, CANH com CANH, CANL com CANL e o GND comum |
| Bus-off repetido com as duas placas ligadas | erro físico no barramento | conferir os terminadores de 120 Ω e trocar o transceptor suspeito |
| Porta USB some ou a placa reinicia sozinha | placa ESP32 ou cabo com defeito | trocar o cabo e depois a placa. Uma ESP32 defeituosa já causou esse sintoma neste projeto |
| `idf.py` não consegue abrir a porta | outro monitor está com a porta aberta | fechar o monitor (Ctrl+]) |
| `export.sh` falha com `pkg_resources` | `IDF_PATH` apontando para a v4.4.5 | rodar `unset IDF_PATH` antes do `export.sh` da v5.3.1 |
