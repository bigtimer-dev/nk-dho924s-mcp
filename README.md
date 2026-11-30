# nk-dho924s-mcp

MCP server that lets an AI assistant (Claude Code, Claude Desktop, any MCP client) drive an oscilloscope running the
**NK TECHNOLOGIES DHO924S** firmware, a modded scope app (0.5.2, reports `NK TECHNOLOGIES,DHO924S,…,00.05.02`) for
Rigol DHO800/900-series scopes, over LAN SCPI (TCP port 5555).

It works around this firmware's SCPI quirks so the scope does not keep dropping the connection, and pulls native
**12-bit `WORD`** waveforms (both on-screen `NORM` and full-rate deep-memory `RAW`) for accurate local analysis.

## Tools

| Tool | What it does |
|---|---|
| `status` | Identity, acquisition, timebase, trigger, display, and per-channel settings |
| `screenshot` | Screen capture as a PNG image (1024x600, ~0.3 s); optionally also saves PNG to `save_path` |
| `fit_channel` | Surgically auto-ranges ONE channel's V/div and offset to fill ~5.5 of 8 divisions without touching timebase, trigger, or other channels |
| `set_channel` | Display, V/div, offset, coupling, probe ratio, invert, unit, label, deskew (`TCAL`), vernier |
| `set_timebase` | s/div, horizontal offset, mode (`MAIN`/`XY`/`ROLL`), and delayed zoom window |
| `set_acquisition` | Acquisition mode (`NORM`/`PEAK`/`AVER`/`HRES`), average count, memory depth, antialias |
| `set_trigger` | Edge, Pulse, Slope, Runt, and Timeout triggers; holdoff, coupling, noise reject, sweep (preserves current mode unless `mode` is given) |
| `set_display` | Persistence/grading time, vectors/dots, waveform & grid brightness, grid style, color grading |
| `acquire` | `run` / `stop` / `single` (with optional `wait_timeout_s`) / `force` / `autoscale` / `clear` |
| `measure` | 12-bit `WORD` measurements (NORM or deep-memory RAW) from one frozen acquisition: Vpp, robust Vpp, min/max/mean, RMS, symmetric crest factor, frequency, fundamental amplitude/phase, THD+N, digital/pulse metrics (top/base, overshoot/undershoot, duty cycle, +/- pulse width, period, 10–90% rise/fall time), clipping, and shared-frequency cross-channel phase/gain(dB)/time-delay |
| `spectrum` | Calibrated Hann-windowed FFT spectrum: top spectral peaks (Hz, Vrms, Vpp, dBV, dBc), harmonics H1..H10, pure THD (%), noise floor (dBV), SFDR (dB) |
| `get_waveform` | Downloads 12-bit `WORD` waveform(s) (`NORM` or full-rate deep-memory `RAW`) for one or more channels into a time-aligned CSV (path returned) plus optional inline points |
| `decode_serial` | Local software protocol decoder for **UART** (with auto-baud), **I2C** (START/ReSTART/addr/R-W/ACK-NACK/data/STOP), and **SPI** (modes 0–3, MOSI/MISO/CS) on 12-bit `RAW` or `NORM` waveforms |
| `find_events` | Hunts deep-memory waveforms for voltage threshold crossings, narrow glitches/runts, or MAD-sigma rail spikes/dropouts with timestamps and durations |
| `dvm_counter` | Reads the hardware DVM (`ACRM`/`DC`/`DCRM`) or hardware frequency counter (`FREQ`/`PER`/`TOT`), temporarily enabling and restoring if it was off |
| `cursors` | Reads or sets on-screen manual X/Y cursors and computes deltas (`dx`, `1/|dx|`, `dy`) locally |
| `setup_snapshot` | Atomically saves or restores the full binary oscilloscope setup (`:SYST:SET?` / `:SYST:SET`) |
| `awg` | Reads or controls the built-in DHO924S AWG (`:SOUR:*`) |
| `scpi` | Raw SCPI command or query (handles queries with arguments after `?`; known crashing queries blocked) |

## Firmware quirks (00.05.02)

- **`:MEAS:ITEM? …`, `:MEAS:STAT:ITEM? …`, and `:CURS:MAN:YDEL?` crash the SCPI server**: the scope app restarts and
  port 5555 refuses connections while recovering. All of these are blocked; `measure`, `spectrum`, and `cursors`
  compute measurements and deltas locally instead.
- **Native 12-bit `WORD` vs `BYTE`**: `:WAV:FORM BYTE` truncates samples (`raw >> 8`) and integer-truncates `yorigin`,
  adding ~34 mV/div DC offset bias and 256× coarser quantization. This server uses native little-endian `WORD` (`<u2`).
- **Disabled channel `:WAV:SOUR`**: selecting a channel whose display is OFF queues `-232,"Format err"` and silently
  returns the previous channel's buffer. `waveform()` checks `:CHANx:DISP?` first and refuses disabled channels.
- **Many quick connections upset the server**: the client keeps **one persistent socket**, paces commands, and
  transparently reconnects once on idle-socket drops.
- **Channel V/div**: only changes while the channel is displayed (`set_channel` handles this).
- **Unsupported queries** (e.g. `:CHAN1:BWL?`, `:ACQ:BITS?`, `:SYST:OPT:LIST?`, `:DVM:CURR?` while DVM is off) never
  answer. After a timeout the client closes and reconnects so replies stay in sync.

## Install

```sh
uv tool install git+https://github.com/bigtimer-dev/nk-dho924s-mcp
claude mcp add --scope user nk-dho924s -e DHO_HOST=192.168.1.100 -- nk-dho924s-mcp
```

Environment: `DHO_HOST` (default 192.168.1.100), `DHO_PORT` (default 5555).

Claude Desktop / other clients: run `nk-dho924s-mcp` as a stdio server with the same environment variables.

## Develop

```sh
uv venv && uv pip install -e .
.venv/bin/python -m unittest discover -s tests
```

## Safety

Changing scope settings changes the user's bench. The server's instructions ask the assistant to report what it
changes and to snapshot/restore settings it changes temporarily (`setup_snapshot`). Nothing in this server writes to
the scope's internal storage or firmware.

## License

MIT
