# tcswd

Flash and debug an STM32U5 over SWD with a Tag-Connect TC2030 FT232H
"Chip-in-Connector" cable (the 3.3 V "Hika", USB `0403:6014`). It works
on boards that have the standard ARM SWD pinout on their TC2030 footprint.

The cable puts the FT232H JTAG signals on the TC2030, but the board side
is SWD:

| TC2030 | Board  | FT232H        |
|--------|--------|---------------|
| 1      | VCC    | 3.3 V output  |
| 2      | SWDIO  | ADBUS3 (TMS)  |
| 3      | nRESET | ADBUS1 (TDI)  |
| 4      | SWCLK  | ADBUS0 (TCK)  |
| 5      | GND    | GND           |
| 6      | SWO    | ADBUS2 (TDO)  |

With no TDI, JTAG can only read the IDCODE. OpenOCD's `ftdi` driver only
does SWD with SWDIO on TDI/TDO, so it cannot be used either. `tcswd` runs
SWD on ADBUS3 itself (see [How it works](#how-it-works)) and drives nRESET
from ADBUS1.

Pin 1 of the cable is a 3.3 V output, so it can power the board. Do not
power the board from its own USB at the same time.

## Build

Needs libftdi1 (`brew install libftdi` on macOS, `libftdi1-dev` on
Debian and Ubuntu).

    make

On Linux, give your user access to the FT232H with a udev rule, or run
`tcswd` as root.

## Flashing

    ./tcswd info                     # IDs, flash size, option bytes
    ./tcswd flash app.hex            # reset-halt, erase, program, verify, reset
    ./tcswd verify app.hex           # compare a file with the flash
    ./tcswd read 0x08000000 0x200000 backup.bin
    ./tcswd reset                    # pulse nRESET and let it run
    ./tcswd halt                     # reset and halt
    ./tcswd rd 0xE0044000            # read a word
    ./tcswd wr 0x20000000 0x1234     # write a word

Files are Intel HEX, or raw binary at an address given after the file name
(default `0x08000000`). Convert an ELF with
`arm-none-eabi-objcopy -O ihex app.elf app.hex`, or load it from GDB.

Only the pages the image touches are erased. Bytes outside the image in a
partly covered page are read first and written back.

A 608 KB image takes about 4 s to erase and program, and 2.4 s to
verify.

## Debugging with GDB

    ./tcswd gdb                      # serves GDB on localhost:3333

then, in another terminal:

    arm-none-eabi-gdb app.elf
    (gdb) target remote :3333
    (gdb) load                       # flash the ELF (optional)
    (gdb) monitor reset halt
    (gdb) maintenance flush register-cache
    (gdb) break main
    (gdb) continue

The core halts when GDB connects. Supported:

- core registers, MSP/PSP, PRIMASK/BASEPRI/FAULTMASK/CONTROL, and the
  FPU registers when there is an FPU
- memory reads and writes; unmapped addresses give GDB's "Cannot access
  memory"
- breakpoints in the FPB (8 on the Cortex-M33), used for both `break` and
  `hbreak`
- `watch`, `rwatch` and `awatch` in the DWT (4 on the Cortex-M33), on
  aligned 1, 2 or 4 byte objects
- `step`, `next`, `stepi` (interrupts are masked while stepping),
  `continue` and Ctrl-C
- `load` (about 150 KB/s), through a memory map with the flash, and
  `compare-sections`
- a HardFault halts the core and shows as SIGSEGV
- `monitor help`, `monitor reset [halt]`, `monitor info` and
  `monitor delay [QW [BURST]]`

GDB does not know about a reset done with `monitor reset`, so run
`maintenance flush register-cache` (or `flushregs`) after it.

`load` resets and halts the core first, then erases and programs the pages
the ELF touches. GDB then sets the PC to the entry point.

`detach`, `quit` or a dropped connection removes the breakpoints and
watchpoints and lets the core run. `kill` leaves it halted.

While GDB is connected the watchdogs are frozen when the core halts, and
the debug connection is kept in Stop and Standby modes.

A data watchpoint on a Cortex-M fires after the access, and GDB then steps
one more instruction, so it reports the stop one instruction later. A
watchpoint hit in an interrupt handler can show up in the code that was
interrupted.

The server listens on the loopback interface only. Use `-p PORT` to change
the port. `-vv` logs the GDB packets.

## Options

- `-s SERIAL` picks the cable (default: the first one whose USB
  manufacturer is Tag-Connect)
- `-p PORT` sets the GDB server port (default 3333)
- `-f KHZ` sets the SWCLK frequency (default 10000, up to 30000; above
  10 MHz gains only about 5%)
- `-n` skips the reset after flashing
- `-V` skips the verify after flashing
- `-d QW[,BURST]` sets the time allowed to program a quad-word and a
  burst of 8 quad-words, in us (default 150,480)
- `-v` shows retries; `-vv` also shows the GDB packets

## How it works

Bits to the target are shifted out on SWDIO with the MPSSE "clock data to
TMS" command, 7 bits per command, with SWCLK on TCK. The MPSSE can only
clock data in on TDO, which is SWO here, so bits from the target are read
one at a time with GPIO reads between single clocks. A word write takes
about 7 us and a word read about 15 us.

Transfers are queued and sent in large USB batches with overrun detection
on, so a WAIT or FAULT anywhere in a batch is caught at the end of it.
The AP runs on the target clock and needs about 16 us per access at the
4 MHz reset clock, so the idle time after each AP access adapts when a
WAIT is seen.

Flashing starts with a reset and halt. The target is then switched from
MSIS at 4 MHz to MSIS at 24 MHz with one flash wait state (allowed in the
reset voltage range), which makes the AP fast enough to feed the flash
with no idle, and put back afterwards. 128-byte blocks with no blank
quad-word are written in burst mode (48 us per quad-word instead of 118
us). Blank quad-words are not written, so they stay erased.

There is no way to wait for the flash inside a queued batch, so a fixed
time is allowed after each quad-word or burst (`-d`). If a page fails,
the target is reset, and the page is erased and programmed again with
twice the time.

## Limits

- STM32U5 only (DEV_ID 0x482 or 0x481), dual-bank layout.
- Flashing needs RDP level 0 with TrustZone off.
- If a flash stops part way, the core is left halted: run `./tcswd reset`
  or flash again.
- If the firmware turns off the SWD pins or sleeps without debug enabled,
  `tcswd` connects again at start while holding nRESET.

## License

GPLv3 or later; see [LICENSE](LICENSE).
