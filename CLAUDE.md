<!-- Auto-synced from AGENTS.md via `mucore.py sync-agents`. Edit AGENTS.md instead. -->

# AGENTS.md — thiemar/globalnav

`thiemar/globalnav` is the DroneCAN GNSS receiver firmware for the Thiemar GPS001 rev 1
(`com.thiemar.globalnav-v1`, STM32F302K8 + u-blox NEO-7N), built on
[µcore](third_party/mucore/README.md).

## Shared Platform Rules & Skills

Shared firmware invariants, bring-up procedures, and skills are mirrored from
`third_party/mucore/agents/` into `.agents/` and `.claude/`. After bumping
`third_party/mucore`, re-sync with:

```bash
python3 third_party/mucore/tools/mucore.py sync-agents --target .
```

## Build & Verify Commands

```bash
# Host unit & virtual-bus tests (ASan + UBSan)
cmake --preset host && cmake --build --preset host && ctest --preset host

# Production STM32F302K8 firmware + µBL bootloader + DroneCAN & combined images
cmake --preset gps001-rev1 && cmake --build --preset gps001-rev1

# Standalone SWD build (no bootloader)
cmake --preset gps001-rev1-swd && cmake --build --preset gps001-rev1-swd

# Formatting and static analysis (clang-format 18 + clang-tidy 18)
git ls-files 'src/*.h' 'src/*.hpp' 'src/*.c' 'src/*.cpp' 'boards/*.h' 'boards/*.hpp' 'boards/*.c' 'boards/*.cpp' 'tests/*.h' 'tests/*.hpp' 'tests/*.c' 'tests/*.cpp' \
  | grep -v '^src/dronecan/dronecan\.[ch]$' | xargs clang-format-18 --dry-run -Werror
cmake --preset host -B build-tidy -DCMAKE_C_COMPILER=clang-18 -DCMAKE_CXX_COMPILER=clang++-18 -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
run-clang-tidy-18 -p build-tidy -quiet "$PWD/(src/(core|drivers)|tests)/"
```

## Board-Specific Notes

- **1PPS capture**: `PA5` (`TIM2_CH1`) captures the NEO-7N `TIMEPULSE` rising edge in hardware;
  keep `TIM2` at priority 1 (`app::prio_pps`).
- **GlobalTimeSync**: `bxCAN` hardware TX completion timestamps (`track_ts = true`) feed
  `GnssNode::on_timesync_tx_complete()` for sub-microsecond master timing accuracy.
- **Hardware CAN filters**: `can_task.cpp` installs targeted `CanFilter` banks for service
  requests to `node_id` (FIFO 1) plus `RTCMStream` and `GlobalTimeSync` (FIFO 0), keeping RX
  ISR load bounded on busy flight-controller buses.
