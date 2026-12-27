# Contributing to HexaGrav

Thank you for contributing to **HexaGrav**. HexaGrav is designed as dependable, hardware-agnostic robotics infrastructure for microcontroller platforms (Arduino Mega 2560, ESP32-S, RP2040, STM32), ROS/CMake projects, and Python analytical simulations.

## Architectural Principles (Non-Negotiable for Core `src/`)

1. **Zero Heap Allocation**: No `malloc`, `calloc`, `realloc`, `new`, `delete`, `std::string`, Arduino `String`, or STL containers inside `src/`. All buffers and states are caller-owned fixed-size structs.
2. **Numerical Determinism**: Every `acos`, `asin`, `sqrt`, and denominator must be guarded against out-of-range domains and non-finite inputs (`NaN` / `Inf`).
3. **100% Hardware-Agnostic Core**: Never embed microcontroller pin numbers, SPI/I2C register maps, chassis dimensions, CAD meshes, or board-specific SDK calls into `src/`. Put hardware bindings in `docs/ADAPTER_GUIDE.md` or user sketches via `IServoAdapter` / `ServoDriverCallback`.
4. **Strict Warning Cleanliness**: All C++ code must compile without warnings under `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow` for both C++11 and C++17.
5. **SPDX License Header**: Begin every `.h`, `.hpp`, `.cpp`, and `.py` file with `SPDX-License-Identifier: MIT`.

## Local Build & Verification Workflow

### C++ Build, Strict Tests & Benchmark

```bash
cmake -B build -DHEXAGRAV_STRICT_WARNINGS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/bench_mcu_footprint
```

Also verify C++11 compatibility:

```bash
cmake -B build_cxx11 -DHEXAGRAV_USE_CPP11=ON -DHEXAGRAV_STRICT_WARNINGS=ON
cmake --build build_cxx11 -j
ctest --test-dir build_cxx11 --output-on-failure
```

### Python Companion Package Tests

```bash
pip install -e "./python[dev]"
pytest ./python
hexagrav-sim compare-planets --csv /tmp/planets.csv --svg /tmp/planets.svg
```

### Formatting

Run `clang-format` using `.clang-format` before submitting C++ changes.

## Commit & Pull Request Conventions

- Follow [Conventional Commits](https://www.conventionalcommits.org/): e.g. `feat(kinematics): ...`, `fix(safety): ...`, `docs(adapters): ...`, `test(gait): ...`.
- Maintain SHA-256 verification when referencing external GitHub Actions upon workflow edits (see `SECURITY.md`).
- Keep PRs tightly scoped and include unit tests proving numerical invariants for every bug fix or feature.
