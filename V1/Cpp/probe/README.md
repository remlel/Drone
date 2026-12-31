# Size probe: footprint of Core/ on the STM32F405

Links the whole embedded chain of `Core/` into an ARM executable, to measure its real flash / RAM footprint (math library included) and to check that nothing forbidden is linked (double, heap, exceptions).

Theory behind this step (toolchain, CMake, linking, memory): see [../cross_compilation.md](../cross_compilation.md).

## Principle

`main.cpp` is shaped like the future firmware: the chain objects are globals, and an endless loop runs the same chain, in the same order, as `bench/replay_main.cpp`. Sensors and motors are replaced by `volatile` variables, so the optimizer can neither precompute nor drop the computation.

It is **not** a firmware: it is linked with the generic linker script and startup code of the toolchain (fake addresses, starting at `0x8000`). It cannot run on the board, but its sizes are real.

## Usage

From `V1/Cpp`, once :

```powershell
cmake -S . -B build-arm -G "MinGW Makefiles" "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake" -DCMAKE_BUILD_TYPE=Release
```

Then, after each change:

```powershell
cmake --build build-arm
arm-none-eabi-size build-arm/size_probe.elf                                            # total footprint
arm-none-eabi-nm -C -S --size-sort build-arm/size_probe.elf                            # every symbol with its size
arm-none-eabi-nm build-arm/size_probe.elf | Select-String "__aeabi_d|malloc|_Znw|__cxa_throw"   # must print nothing
```

The linker report is written to `build-arm/size_probe.map`.

The warnings `_read / _write / _close / _lseek is not implemented` are expected: they come from `exit()` in the generic startup code, and these functions are removed by the linker garbage collection (they are not in the final `.elf`).

## Results

Arm GNU Toolchain 16.2.rel1, `-O3` (Release), 2026-12-31.

```
   text    data     bss     dec     hex filename
   9420      16     280    9716    25f4 build-arm/size_probe.elf
```

| Memory | Used | Available | Share |
|---|---|---|---|
| Flash (`text` + `data`) | 9.4 KB | 1024 KB | 0.9 % |
| RAM (`data` + `bss`, stack excluded) | 296 B | 128 KB (+ 64 KB CCM) | 0.2 % |

**Flash, by origin:**

| Origin | Size | Main symbols |
|---|---|---|
| `Core/` + `main` | ~3.3 KB | `CompFilterAttitude::update`, `Mixer::saturation`, `main`, global constructors |
| Math library (`libm`) | ~5.7 KB | `__kernel_rem_pio2f`, `two_over_pi`, `atanf`, `__kernel_tanf`, `sinf`, `cosf` |
| Generic startup + libc | ~0.4 KB | `_start`, `exit`, `__libc_init_array`, `memset` |

**RAM, by object:** `g_att_ctrl` 84 B, `g_alt_ctrl` 44 B, `g_alt_filter` 36 B, `g_imu_raw` 24 B, `g_att_filter` 20 B, `g_mixer` 16 B, `g_thrust` 16 B, `g_ramp` 8 B, libc internals ~50 B.

**Forbidden symbols:** none (`__aeabi_d*`, `malloc`, `operator new`, `__cxa_throw`).

## Analysis

- **Memory is not an issue.** The whole chain takes under 1 % of the flash and 0.2 % of the RAM.
- **The math library weighs twice the code.** Before computing `sinf(x)`, it reduces `x` to [-π/4, π/4] exactly for any `x`, even 10⁶ rad, which needs a long table of 2/π. Our angles never exceed a few radians: useless here, but harmless with 1 MB of flash.
- **No `sqrtf` call**: thanks to `-fno-math-errno`, the square root is the FPU instruction `vsqrt.f32`.
- **Objects with a constructor go to `.bss`**, even with non-zero defaults (`alpha = 0.98`): zeroed at startup, then filled by their constructor before `main` (`_GLOBAL__sub_I_main`). A plain constant (`g_pressure`) goes to `.data`. `const` or never-modified objects (`g_config`, `g_calib`) are folded into the code and disappear.
- **Not measured here:** the stack (only exists at run time, to be measured with `-fstack-usage`) and the **execution time**. A step must fit in 5 ms at 200 Hz (840 000 cycles at 168 MHz): this can only be measured on the board, with the cycle counter.

## Conclusion

`Core/` is embeddable as is: float only, no heap, no exceptions, under 1 % of the memory. The remaining open question is the execution time, measured during the firmware stage.
