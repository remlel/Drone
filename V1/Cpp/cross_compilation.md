# Cross-compilation for the STM32F405 – Notions

Theory of the step "cross-compile `Core/` for the flight controller": the target hardware, the path from source code to the board, the toolchain, CMake, and the memory of the microcontroller. Results of the measurement: [probe/README.md](probe/README.md).

## 1. The target hardware

```
SpeedyBee F405 V4 (flight controller board)
└── STM32F405 (chip, made by ST Microelectronics)
    ├── Cortex-M4 core (designed by ARM, licensed to ST), 168 MHz
    │   ├── integer unit: r0..r12, sp, lr, pc
    │   └── FPU, single precision (FPv4-SP): s0..s31          → "M4F"
    ├── Flash 1 MB          code + constants (kept without power)
    ├── SRAM 128 KB         variables + stack
    ├── CCM RAM 64 KB       extra RAM, CPU only (no DMA)
    └── peripherals         GPIO, timers, SPI, I2C, UART, DMA, USB...
```

**Memory map:** everything (memories and peripherals) is reached through addresses.

| Zone | Start address | Size |
|---|---|---|
| Flash | `0x0800 0000` | 1 MB |
| SRAM | `0x2000 0000` | 128 KB |
| CCM RAM | `0x1000 0000` | 64 KB |
| Peripheral registers | `0x4000 0000` → | (writing there drives the hardware) |

> **Two kinds of "registers".** CPU registers (`r0`, `s15`) are storage cells inside the core, managed by the compiler. Peripheral registers are memory addresses (e.g. "GPIO A output") that the firmware drivers read and write.

## 2. From source code to the board

```
 .cpp + .hpp
     │  ① COMPILE   one .cpp at a time (+ its #include), nothing else
     ▼
   .o  object file: machine code with "holes" (U symbols), no final address yet
     │  (optional) ARCHIVE  ar: a bag of .o, no linking   → .a (static library)
     ▼
     │  ② LINK      all .o + libraries (libc, libm): fills the holes,
     │              places every section at a real address (linker script)
     ▼
  .elf  executable
     │  ③ FLASH     copy into the flash of the chip (USB DFU, or SWD probe)
     ▼
 power on → ④ STARTUP code → main() → 200 Hz loop
```

- **Compile:** translates C++ to machine code. The compiler only sees the current file: a call to `cosf` becomes "call ???" plus a note (*relocation*) "fill with the address of `cosf`".
- **Archive:** `libdrone_core.a` is not linked. CMake says "Linking CXX static library", but it runs `ar`, not the linker.
- **Link:** the only step that knows the whole program and the memory map. Needs a **linker script** (`.ld`) giving the memory zones and where each section goes.
- **Startup code:** runs before `main`. The CPU reads at a fixed address the initial stack pointer and the first instruction (the *vector table*), then the startup code:
  1. copies `.data` initial values from flash to RAM,
  2. zeroes `.bss`,
  3. runs the constructors of global objects (`__libc_init_array`),
  4. calls `main()`.

> Linker script and startup code are provided by ST (STM32CubeF4 package: `STM32F405RGTx_FLASH.ld`, `startup_stm32f405xx.s`), in C / assembly. That is why C shows up in an embedded C++ project.

## 3. Inside an object file

**Sections:**

| Section | Content | Lives in |
|---|---|---|
| `.text` | machine code | flash |
| `.rodata` | constants, tables | flash |
| `.data` | globals with a non-zero initial value | RAM, initial values stored in flash |
| `.bss` | globals initialized to zero | RAM (zeroed at startup) |
| stack | local variables, return addresses | RAM, not in any section (run time only) |

- Flash used = `text` + `data`. RAM used = `data` + `bss` + stack.

**Symbols (`nm`):** uppercase = visible to other files, lowercase = local to the file (`static`).

| Letter | Meaning |
|---|---|
| `T` / `t` | code (`.text`) |
| `U` | undefined: used here, defined elsewhere (a hole for the linker) |
| `W` | weak: inline / template code, one copy per `.o`, the linker keeps one |
| `D` / `d` | `.data` |
| `B` / `b` | `.bss` |
| `R` / `r` | read-only data (`.rodata`) |

- A constructor appears twice (`C1` / `C2` in the raw names): complete-object and base-object versions, identical without virtual inheritance, same address.

## 4. Floats: hardware vs software

- **FPU** = a circuit of the core dedicated to 32-bit floats: `+ − × ÷ √` in one instruction (`vadd.f32`, `vmul.f32`: 1 cycle; `vdiv.f32`, `vsqrt.f32`: 14 cycles).
- **Software** = no dedicated circuit: a library function (`__aeabi_fmul`, `__aeabi_dmul`...) does the operation with integer instructions (split sign / exponent / mantissa, multiply, round, rebuild). Same CPU, tens of instructions instead of one.

| | `float` | `double` |
|---|---|---|
| `-mfloat-abi=hard` (our case) | FPU | **software** (the M4 FPU is 32-bit only) |
| `-mfloat-abi=soft` | software | software |

- `__aeabi_*` = standard ARM helper routines shipped with the compiler. `f2d` / `d2f` = float ↔ double conversions.
- **A `double` does not crash and gives correct results: it only makes the code silently slower.** Safeguards:
  1. `f` suffix on every literal (`4.0f`), `std::sin` (picks `sinf` for a float) instead of C's `sin()` (double);
  2. `-Wdouble-promotion`: compiler warning in the terminal at compile time;
  3. after linking: no `__aeabi_d*` symbol in the `.elf`.
- `sinf`, `cosf`, `atan2f` are never hardware instructions: they come from `libm` (polynomial approximations computed with the FPU).

## 5. The toolchain and its options

**`arm-none-eabi-g++`** = target ARM, **no** operating system, **E**mbedded **ABI** (calling convention). Installed from Arm (GNU Toolchain), with its own `ld`, `ar`, `size`, `nm`, `objdump` and `newlib` (embedded C library).

| Question | Option | Answer |
|---|---|---|
| Which CPU? | `-mcpu=cortex-m4 -mthumb` | Cortex-M4, Thumb-2 instruction set (the only one of Cortex-M) |
| Which FPU? | `-mfpu=fpv4-sp-d16` | v4, single precision |
| Use it? | `-mfloat-abi=hard` | yes, floats passed in FPU registers |
| Which C++ features? | `-fno-exceptions -fno-rtti` | no exceptions (extra code, tables, unpredictable timing), no run-time type info |
| Must math functions set `errno`? | `-fno-math-errno` | no → `sqrtf` becomes the instruction `vsqrt.f32` |
| Drop unused code? | `-ffunction-sections -fdata-sections` + `-Wl,--gc-sections` | one section per function, the linker removes the unreferenced ones |
| Which C library? | `--specs=nano.specs --specs=nosys.specs` | newlib-nano (small), empty system calls (no OS) |
| Optimization? | `-O2` / `-O3` (`Release`) | inlining, reordering, constant folding. `-O0` keeps everything (bigger, slower) |

> **All files of a program must share the target options** (`-mcpu`, `-mfpu`, `-mfloat-abi`): the linker refuses to mix hard and soft float objects. Hence a single place for them: the toolchain file.

- `-Wl,<option>` passes `<option>` to the linker (e.g. `-Wl,-Map=x.map`).

## 6. CMake

**CMake does not compile: it generates a build plan.**

```
CMakeLists.txt  "what to build"  ─┐
toolchain file  "for which machine" ─┴─► cmake (configure) ─► Makefiles + CMakeCache.txt ─► make ─► g++ / ar / ld
```

| Phase | Command | Does |
|---|---|---|
| Configure (once per build folder) | `cmake -S . -B <folder> [-D...]` | reads the toolchain file, detects the compiler, runs `CMakeLists.txt` as a script, writes the plan |
| Build (each time) | `cmake --build <folder>` | runs the plan: recompiles only what changed; reconfigures alone if `CMakeLists.txt` changed |

- **Language:** `command(arguments)`. `set(NAME value)` assigns a variable, `${NAME}` reads it. Variables `CMAKE_*` are settings read by CMake itself.
- **Targets:** the command name gives the product. `add_library(x STATIC ...)` → `.a`; `add_executable(x ...)` → executable (compile + link); `target_link_libraries(exe PRIVATE lib)` → dependency.
- **`CMakeLists.txt`** = what (sources, targets, project options like warnings). **Toolchain file** = for which machine (compiler, target options). Given once at configure time: `-DCMAKE_TOOLCHAIN_FILE=...`.
- **`CMAKE_CROSSCOMPILING`** is set by CMake itself: true when the toolchain file declares another system (`CMAKE_SYSTEM_NAME Generic`). The `if()` are evaluated at configure time, once per folder.

**One `CMakeLists.txt`, two build folders:**

| Folder | Configured with | `CMAKE_CROSSCOMPILING` | Builds |
|---|---|---|---|
| `build/` | nothing (MSYS2 `g++`) | false | `drone_core` (PC) + `replay.exe` |
| `build-arm/` | `cmake/arm-none-eabi.cmake` | true | `drone_core` (ARM) + `size_probe.elf` |

- **Makefiles:** generated rules "to make X from Y, run command Z, only if Y is newer than X". Never edited by hand.
- **PowerShell trap:** an argument starting with `-` and containing a `.` is split at the dot. Quote it: `"-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake"`.

## 7. Linking without the real linker script (size probe)

- Without `-T file.ld`, `ld` uses its **built-in generic script** (an imaginary ARM, addresses from `0x8000`), and `g++` adds by itself the generic startup (`_start`), `libc` and `libm`.
- Enough to fill every hole and get **real sizes**, but **fake addresses**: the `.elf` cannot run on the board.
- In the firmware: add ST's linker script (`-T`), ST's startup file as a source, and `-nostartfiles`.
- **`.map` file** (`-Wl,-Map=...`): a report written by the linker, read by nobody but you. What was taken from which `.o` / library, at which address, with which size.

## 8. Memory and the compiler

| Allocation | Where | When | In the firmware |
|---|---|---|---|
| Static | `.data` / `.bss` (globals, `static` locals) | reserved by the linker | **yes**: the linker checks that everything fits |
| Stack | RAM, top of memory | each function call | yes, keep it small (no big local arrays) |
| Dynamic (heap) | `new` / `malloc` | at run time | **no**: may fail or fragment in flight |

- **Global objects are built before `main`**: placed in `.bss`, then filled by their constructor, called by the startup code (`__libc_init_array`). A startup code that skips it leaves the objects at zero.
- **The optimizer** may change anything that is not observable: it precomputes constant inputs and removes results nobody reads.
- **`volatile`** = "this variable can change or be read outside what you see: really do every read and write". Needed in the firmware for:
  1. peripheral registers (the hardware writes them; ST headers already declare them `volatile`);
  2. variables shared between an interrupt and the main loop (your responsibility).

## 9. The many meanings of `static`

| Context | Meaning |
|---|---|
| Method (`static AttitudeState accelAngles(...)`) | belongs to the class: no `this`, no member access |
| Class attribute | one variable shared by all objects |
| Free function / global variable (`static float nextFloat(...)`) | visible only in its `.cpp` (lowercase in `nm`) |
| Local variable | created once, keeps its value between calls (lives in `.data` / `.bss`) |
| CMake `add_library(... STATIC ...)` | `.a`, copied into the executable at link time (vs `SHARED`: `.dll` / `.so` loaded by an OS) |
| "Static allocation" | memory reserved by the linker (vs stack and heap) |

## 10. Inspection tools

| Tool | Shows | Typical use |
|---|---|---|
| `arm-none-eabi-size x.elf` | `text` / `data` / `bss` | flash and RAM budget |
| `arm-none-eabi-nm -C -S --size-sort x.elf` | symbols with type and size | who weighs what; forbidden symbols (`__aeabi_d`, `malloc`, `_Znw`, `__cxa_throw`) |
| `arm-none-eabi-objdump -d -C x.o` | disassembly (address, encoding, instruction, operands) | check FPU use (`v*.f32`), inlining |
| `x.map` | linker report | where each piece comes from and where it goes |
