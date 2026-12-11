# Caderno de Bordo — PT18796 (Navegação Autônoma e Execução de Missões)

## Entrega 1 — Enlace MAVLink Robusto (11/12/2026)

- **Objetivo:** Separar a comunicação MAVLink em 3 threads (`Link-Heartbeat` a 1 Hz, `Link-Leitor` como única leitora de `recv_match()` com timestamp e `idade(tipo)`, e `MainThread` da missão) garantindo proteção de envio via `threading.Lock` (`_lock`).
- **Arquivos criados:**
  - `navegacao/enlace/link.py`
  - `navegacao/testes/teste_entrega1_heartbeat.py`
  - `navegacao/testes/test_link_unitario.py` (3/3 testes unitários OK)

### Configuração do SITL para a prova
- **Firmware:** ArduCopter V4.3.8 (SITL)
- **Parâmetros obrigatórios:** `FS_GCS_ENABLE = 1` (failsafe de GCS -> RTL), `FS_GCS_TIMEOUT = 5.0 s`, `SIM_SPEEDUP = 1`, `SYSID_MYGCS = 255`.
- **Isolamento de fonte de heartbeat:** executada em instância dedicada do SITL (`tcp:127.0.0.1:5770`, sem MAVProxy) para garantir que nenhuma outra GCS mascarasse a ausência de heartbeat do script Python e que o relógio rodasse em tempo real (`RTF = 1.0x`).
- **Estado inicial em ambos os testes:** aeronave armada em `GUIDED` a ~2,7 m de altitude, com 5 s de aquecimento (5 heartbeats a 1 Hz) antes do bloqueio artificial de 10,0 s do laço principal (simulando carga de firmware na IMX500).

### Resultados das execuções (11/12/2026)

| Caso | Comando | Failsafe disparou? | Modo antes → depois | Heartbeats durante bloqueio (10 s) | Log salvo |
| --- | --- | --- | --- | --- | --- |
| **Teste A — Controle negativo (falha esperada)** | `python3 navegacao/testes/teste_entrega1_heartbeat.py --modo bloqueante --bloqueio 10 --endpoint tcp:127.0.0.1:5770` | **SIM** (`GCS Failsafe` após ~5,18 s do último HB) | `GUIDED` → `RTL` | **0** (total 8: 5 antes + 3 depois) | `navegacao/logs/entrega1_falha_bloqueante.log` |
| **Teste B — Enlace robusto (passa esperada)** | `python3 navegacao/testes/teste_entrega1_heartbeat.py --modo thread --bloqueio 10 --endpoint tcp:127.0.0.1:5770` | **NÃO** | `GUIDED` → `GUIDED` | **10** enviados por `Link-Heartbeat` a 1 Hz (total 18) | `navegacao/logs/entrega1_passa_thread.log` |

### Trechos-chave dos logs

**Caso que falha (`entrega1_falha_bloqueante.log`):**
```text
2026-12-11 12:26:19.726 [DEBUG] [MainThread] HEARTBEAT #5 enviado (sysid=255).
2026-12-11 12:26:20.728 [WARNING] [MainThread] [FASE 2] BLOQUEANDO o laço principal por 10.0 s (simulando carga IMX500)...
2026-12-11 12:26:24.904 [INFO] [Link-Leitor] Mudança de modo da aeronave: GUIDED -> RTL
2026-12-11 12:26:24.905 [WARNING] [Link-Leitor] [STATUSTEXT sev=4] GCS Failsafe
2026-12-11 12:26:30.744 [INFO] [MainThread] [FASE 2] Laço principal DESBLOQUEADO.
2026-12-11 12:26:30.746 [DEBUG] [MainThread] HEARTBEAT #6 enviado (sysid=255).
2026-12-11 12:26:30.895 [WARNING] [Link-Leitor] [STATUSTEXT sev=4] GCS Failsafe Cleared
```

**Caso que passa (`entrega1_passa_thread.log`):**
```text
2026-12-11 12:27:04.853 [WARNING] [MainThread] [FASE 2] BLOQUEANDO o laço principal por 10.0 s (simulando carga IMX500)...
2026-12-11 12:27:04.870 [DEBUG] [Link-Heartbeat] HEARTBEAT #6 enviado (sysid=255).
... (10 heartbeats consecutivos a ~1,00 Hz durante o bloqueio) ...
2026-12-11 12:27:13.913 [DEBUG] [Link-Heartbeat] HEARTBEAT #15 enviado (sysid=255).
2026-12-11 12:27:14.882 [INFO] [MainThread] [FASE 2] Laço principal DESBLOQUEADO.
2026-12-11 12:27:17.891 [INFO] [MainThread] Modo antes : GUIDED -> Modo depois : GUIDED | Failsafe: NÃO
```

### Lições técnicas registradas nos ensaios preliminares (Gazebo + MAVProxy)
1. **Mascaramento de heartbeat pelo MAVProxy:** enquanto o MAVProxy permanece com `heartbeat` ativo (`type=6`, `sysid=255`), ele continua mantendo o temporizador de GCS vivo na controladora, mascarando falhas do script Python. É obrigatório desativá-lo (`set heartbeat 0`) ou testar sem MAVProxy.
2. **Real-Time Factor (RTF) do Gazebo no WSL2:** nos ensaios acoplados ao Gazebo, o intervalo real entre heartbeats de 1 Hz da controladora foi de ~2,1–2,3 s (`RTF ≈ 0,44×`). Como `FS_GCS_TIMEOUT = 5,0 s` opera no relógio simulado, um bloqueio de 10 s reais equivale a ~4,4 s simulados; no Gazebo foi necessário `--bloqueio 15` (onde `GCS Failsafe` e `GUIDED -> RTL` também foram confirmados às 12:14:59).
3. **Pré-armamento / EKF:** tentar armar antes de `EKF3 IMU0 is using GPS` gera `Arm: Need Position Estimate`; isso reforça a necessidade da Entrega 2 (`preflight.py`).
