# hexagrav-sim

Pure-Python analytical verification and planetary-gravity companion package for the **HexaGrav** C++ library.

`hexagrav-sim` requires **zero external runtime dependencies** (standard library only) and mirrors the exact mathematical equations, joint conventions, and default generic reference configuration of `HexaGrav`.

## Installation

```bash
pip install -e ./python
```

## Quick CLI Usage

Compare static femur/knee torque and electrical power budget across Ceres, Europa, Moon, Mars, and Earth, exporting both CSV data and a vector SVG chart:

```bash
hexagrav-sim compare-planets --csv planetary_metrics.csv --svg planetary_torque_comparison.svg
```

Sweep 3-DOF leg workspace reachability and manipulability boundaries:

```bash
hexagrav-sim sweep-workspace --csv workspace_sweep.csv
```
