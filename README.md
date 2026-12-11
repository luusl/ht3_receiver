# ht3_receiver – passive Junkers/Bosch HT3 receiver for ESPHome

C++ port of the *pure raw-data* decoding path of
[norberts1/hometop_HT3](https://github.com/norberts1/hometop_HT3) (GPL-3.0, © Norbert S.) for the
receive-only **HT3_Mini_Adapter**. The ESP replaces the Raspberry Pi and publishes the decoded values
as ESPHome entities. No TX is used.

## Use it straight from GitHub (no local copy)
```yaml
external_components:
  - source: https://github.com/luusl/ht3_receiver
    components: [ht3_receiver]

uart:
  id: ht3_uart
  rx_pin: GPIO16
  baud_rate: 9600
  rx_buffer_size: 1024

ht3_receiver:
  uart_id: ht3_uart

packages:
  remote_package:
    url: https://github.com/luusl/ht3_receiver
    files:
      - path: packages/ht3_heater.yaml
      - path: packages/ht3_dhw.yaml
      - path: packages/ht3_hk_fxyz.yaml
        vars: {hk: "1", msgid: "367"}
```

## Wiring
Adapter data output -> ESP32 RX pin (e.g. GPIO16), GND -> GND, supply as the adapter requires (3.3 V logic).
UART is fixed to 9600 8N1 (validated at compile time).

## What was ported (from `lib/ht_discode.py`, `lib/ht_utils.py`)
| Python | C++ (`ht3_parser.h`) |
|---|---|
| `crc_testen` (table, feedback 0x19) | `ht3::crc_ok` |
| `GetMessageID` (EMS2: `0x100 + b4*256 + b5`, ...) | `ht3::message_id` |
| `_ValidSourceTargetBytes`, address whitelist | `ht3::valid_source_target` |
| `_remove_black_sequences` (bus polls) | `StreamParser::remove_black_sequences_` |
| CRC search + break-byte check in `discoder()` | `StreamParser::process` |
| `_IsValidMessageID` / blacklist | `ht3::message_plausible` |
| `msgID_xx` decoders | YAML packages (`packages/`), same payload offsets |

`offset` in the YAML is the payload position = `raw_index - first_payload_index` of the Python code
(header = 4 bytes, or 6 for EMS2 `0xFF` messages). `message_id` is the hometop_HT3 id (24, 25, 52, 367, 677, ...).

## Usage
1. Copy `components/` and `packages/` next to your YAML (see `ht3-receiver.yaml`).
2. Include the packages that match your system. Several circuits: repeat with different `vars`.
3. Set `log_telegrams: true` once to see `id=<msgid>_<offset> ... | hex` for everything on your bus;
   add entities for ids that are not covered via the `sensor` / `binary_sensor` / `text_sensor` platforms.

Sensor options: `message_id`, `offset`, `size` (1-4), `signed`, `divisor`, `mask`, `skip_invalid`
(NaN for 0xFF/0xFFFF/0x8000/32000, default on for 2-byte values), `max_raw`, optional `source`/`target`.
Binary sensor: `offset` + `bit` or `mask`.
Text sensor: raw hex of a message id, or with `offset` + `map` a label lookup
(`map: {1: "nofrost", 2: "eco", 3: "heat"}`; quote `"off"`/`"on"`, YAML turns them into booleans).

## Diagnostics (60 s log line, DEBUG)
`messages=N | dropped: X bytes (no-header=A, unparsed-heads=B, overflow=C) | no-break=D | implausible=E`
* **no-header**: bytes skipped because no valid `src dest` header was there: bus polls and other traffic. Harmless, and
  normally the bulk of the "dropped" count (roughly 5-10 % of the line rate on a quiet system).
* **unparsed-heads**: a valid-looking header without a CRC-valid telegram behind it. Includes poll+telegram overlaps;
  a high, growing number together with missing telegrams points to a hardware/wiring/timing problem.
* **implausible**: CRC-valid telegrams rejected by the plausibility lists of hometop_HT3 (they belong to devices
  or ids the original ignores). The last one is printed (`src=.. id=..`).
* `log_raw: true` prints every received byte as hex (`RAW ...`). Use it only to capture a trace (~30-60 s).

## Verification done
* CRC and message-id compared with the original Python on 403 cases (3 reference telegrams + random): 0 mismatches.
* Whole component compiled natively with ESPHome 2026.9.1 (host platform) and run against a pty with a
  synthetic bus stream (polls, reference telegrams, ID 24/25/52/677): all values decoded as expected.

## Known differences / limits
* Not every `msgID_*` decoder is ported: heater (24, 25), DHW (52, 27, 467), heating circuits (367-370 Junkers,
  677-680 RC300, mixer 727-730, Junkers IPM 268) and the main solar messages (866, 868, 874, 910).
  Error/display codes, date/time, hybrid, other solar ids and the "set parameter" features are not.
  Use `log_telegrams` + the Python decoder as reference.
* Outdoor/collector negative values use a signed 16 bit read; the Python formula is off by 0.1 K for negative values.
* Solar 4-byte values are read as a real 32 bit big-endian number (Python multiplies the top byte by 1048576).
* The original ignores msg 52 from the boiler when payload byte 8 is 0 (boiler without DHW); not replicated.
* The `Check4MaxValue`/range limits of the XML config are not applied; use ESPHome filters if needed.
* The main loop runs in high-frequency mode (bus idle detection).

## Licence and credits
GPL-3.0-or-later (see `LICENSE`). The decoding logic is a C++ port of
[hometop_HT3](https://github.com/norberts1/hometop_HT3) (Copyright (c) 2013 Norbert S., GPL-3.0-or-later).
Field layouts were cross-checked with [EMS-ESP32](https://github.com/emsesp/EMS-ESP32) (GPL-3.0). Not affiliated
with either project, Junkers or Bosch.
