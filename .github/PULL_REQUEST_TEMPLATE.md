## Summary

Describe the change, mathematical rationale, or hardware adapter documentation added.

## Related Issue

Closes #(issue)

## Verification Checklist

- [ ] No dynamic heap allocation added inside `src/` (`malloc`, `calloc`, `realloc`, `new`, `delete`, `String`, `std::string`)
- [ ] All inputs checked for finiteness (`NaN` / `Inf` guarded cleanly)
- [ ] Built and passed with `ctest` (`-DHEXAGRAV_STRICT_WARNINGS=ON`) under both C++11 and C++17
- [ ] Ran `pytest ./python` and verified CLI outputs match C++ equations
- [ ] No proprietary CAD, PCB, or hardware-specific pin mappings added to core modules
- [ ] New files include `SPDX-License-Identifier: MIT` headers
