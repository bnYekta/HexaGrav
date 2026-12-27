# Security Policy

## Scope

Although HexaGrav runs primarily offline in embedded control loops and robotics simulations, numerical faults (`NaN` propagation), integer/floating-point overflows, out-of-bounds joint commands, and unvalidated external servo outputs pose direct physical hardware safety and brownout hazards.

## Supported Versions

| Version | Supported |
| --- | --- |
| `1.0.x` | Yes |

## Coordinated Vulnerability Disclosure

If you discover a numerical safety bypass, buffer/index issue, CI workflow privilege issue, or supply-chain vulnerability:

1. **Do not open a public GitHub issue** with exploit details.
2. Use GitHub's **Private Vulnerability Reporting** ("Security -> Advisories -> Report a vulnerability") directly at [https://github.com/bnYekta/HexaGrav/security/advisories/new](https://github.com/bnYekta/HexaGrav/security/advisories/new).
3. Include reproduction inputs (target geometry, joint angles, compiler flags, or workflow details).
4. Maintainers aim to acknowledge reports within **72 hours** and issue a patched release + changelog advisory once verified.

## Supply-Chain & OpenSSF Hygiene Practices

- **Least-Privilege CI**: Every workflow under `.github/workflows/` declares explicit top-level `permissions: contents: read`, elevating permissions (`security-events: write`) only inside isolated CodeQL / Scorecard analysis jobs.
- **Automated Static Analysis**: Both C++ and Python paths are scanned continuously by GitHub CodeQL (`.github/workflows/codeql.yml`) and OpenSSF Scorecard (`.github/workflows/scorecard.yml`).
- **Action Pinning Practice**: Maintainers verify full 40-character Git commit SHAs via `gh api` / git tag dereferencing before cutting releases or modifying `.github/workflows/*.yml`, keeping Dependabot enabled (`.github/dependabot.yml`) for timely dependency and action security updates.
- **Zero-Heap Safety Guard**: `src/` prohibits dynamic allocation; inputs undergo finiteness checking (`std::isfinite`) prior to kinematics/gait propagation.
