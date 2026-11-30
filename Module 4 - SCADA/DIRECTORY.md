# SGTB Module 4: Directory
T. Bassett | 2026-11-30

Lists all package files and test cases, with short descriptions.

## Folders

| Folder | Content |
| --- | --- |
| `regmap/` | Register map source |
| `tools/` | Register generator and bench tools |
| `generated/` | Generator output |
| `firmware/lib/` | Portable firmware libraries |
| `firmware/board/nucleo_g474re/` | NUCLEO-G474RE node firmware and stand-in load control unit |
| `sim/` | Simulator |
| `host/` | Host service |
| `tests/` | Test suites |

## Files

### Root

| File | Content |
| --- | --- |
| `README.md` | Summary, layout, and commands |
| `DIRECTORY.md` | This document |
| `Makefile` | Build and test targets |
| `requirements.txt` | Python packages |
| `.gitignore` | Git ignore list |

### regmap/ and tools/

| File | Content |
| --- | --- |
| `regmap/regmap.yaml` | Master register map source (CST-M4-14) |
| `tools/gen_regmap.py` | Register generator and validator |
| `tools/icd3_client.py` | Scripted ICD-3 client |
| `tools/conformance.py` | Register map conformance harnesses (CAP-M4-35) |
| `tools/calibrate.py` | Two-point channel calibration (CAP-M4-26) |
| `tools/store_export.py` | Historian store export (CAP-M4-58) |

### generated/

| File | Content |
| --- | --- |
| `regmap_node.h` | C header, node |
| `regmap_lcu.h` | C header, load control unit |
| `tags.json` | Tag table and polling plan |
| `register_map.md` | Register tables, tag list, and bus budget for ICD-2 and ICD-6 |

### firmware/lib/

| File | Content |
| --- | --- |
| `modbus_rtu/modbus_slave.*` | Frame-level Modbus RTU slave |
| `regs/node_regs.*` | Node register bank |
| `regs/lcu_regs.h` | Load control unit register bank, header-only (passes to M3) |
| `meter/meter.*` | Measurement math per point |
| `node/node_app.*` | Node application |
| `capture/capture.*` | Node fault record (CAP-M4-10) |
| `icd4/icd4.*` | Switchyard controller - node link protocol (ICD-4) |

### firmware/board/nucleo_g474re/

| File | Content |
| --- | --- |
| `README.md` | Board firmware state and build |
| `DESIGN.md` | Board firmware design and bring-up sequence |
| `board.h` | Board constants and module interfaces |
| `board_lock.h` | Register lock |
| `main.c` | Start-up, main loop, console report, and fault handler |
| `lcu_main.c` | Stand-in load control unit (ICD-6) |
| `link.c` | TRIP input (PB4) and controller link receiver (USART1; ICD-4) |
| `clock.c` | System clock |
| `sampling.c` | Sampling engine (TIM6, ADC1 and ADC2 in dual mode, DMA) |
| `rs485.c` | RS-485 driver (USART3) |
| `nv.c` | Flash store |
| `dbg.c` | Console (LPUART1) |
| `stubs.c` | C library system call stubs |
| `stm32g474re.ld` | Linker script |
| `Makefile` | Build and programming |
| `vendor/` | ST and Arm headers, system file, and start-up file |
| `prebuilt/` | Five node images, stand-in image, and `SHA256SUMS` |

### sim/

| File | Content |
| --- | --- |
| `simnode.c` | Simulated NODE-SRC, NODE-SY1, and LCU on two virtual serial ports |

### host/

| File | Content |
| --- | --- |
| `config.yaml` | Host configuration |
| `config_demo2.yaml` | Demo 2 bench host configuration |
| `sgtb_modbus.py` | Modbus RTU master and tag decoder |
| `poller.py` | Host poller: nodes, timestamps, live tier, alarms, and load commands |
| `events.py` | Event reader: trip events and fault records of nodes |
| `demand.py` | Demand and shedding controller |
| `api.py` | Supervisory API (ICD-3) |
| `historian.py` | SQLite historian |
| `run_host.py` | Runs the poller, historian, and API server |
| `poll_demo.py` | Live 10 Hz node tag table |

### tests/

| File | Content |
| --- | --- |
| `test_modbus.c` | Slave and register bank unit tests |
| `test_meter.c` | Measurement math unit tests |
| `test_capture.c` | Fault record unit tests |
| `test_icd4.c` | ICD-4 frames and link supervision unit tests |
| `mbsim.c` | Frame-level simulated node and LCU |
| `crosscheck.py` | Validates generated tags |
| `test_simnode.py` | End-to-end test through the virtual ports |
| `test_host.py` | Host poller and historian in the simulator |
| `test_api.py` | API and demand controller in the simulator |
| `test_tools.py` | Bench tools in the simulator |
| `test_events.py` | Trip event and fault record, from node to event API |
| `emu_nucleo.py` | Node images on a Cortex-M4 emulator (`make emu`) |
| `emu_lcu.py` | Demo 2 Module 3 stand-in controller image on the emulator (`make emu`) |

## Test cases

Demo 2: Proof of Concept Test Cases

| Case | Subject | Files |
| --- | --- | --- |
| 1 | Inspection and power-up | `node/node_app.*`; board `main.c` |
| 2 | Load command and acknowledgment | `host/api.py`, `host/demand.py`, `host/poller.py`, `regs/lcu_regs.h`, `modbus_rtu/modbus_slave.*`; board `lcu_main.c`; `tools/icd3_client.py` |
| 3 | Metering accuracy | `meter/meter.*`, `regs/node_regs.*`; board `sampling.c`, `nv.c`; `tools/calibrate.py` |
| 4 | Frequency and source alerts | `meter/meter.*`, `host/poller.py`; `tools/icd3_client.py` |
| 5 | Line drop and loss | `host/poller.py`, `host/config_demo2.yaml` |
| 6 | Live data and generation versus consumption | `host/api.py`, `host/poller.py`; `tools/icd3_client.py` |
| 7 | Automatic load shedding | `host/demand.py`, `host/api.py`; board `lcu_main.c`; `tools/icd3_client.py`, `tools/store_export.py` |
| 8 | Fault record and historian | `capture/capture.*`, `icd4/icd4.*`, `node/node_app.*`, `regs/node_regs.*`, `host/events.py`, `host/api.py`, `host/historian.py`; board `link.c`; `tools/icd3_client.py` |
| 9 | Fail-safe operation | `host/poller.py`, `host/events.py`, `meter/meter.*`, `capture/capture.*`; board `nv.c`; `tools/icd3_client.py` |
| 10 | Authorized access | `host/api.py`, `host/historian.py`; `tools/icd3_client.py`, `tools/store_export.py` |
| 11 | Third-party access and handover | `tools/conformance.py`, `tools/store_export.py`, `tests/crosscheck.py`, `host/historian.py`, `host/config.yaml` |
