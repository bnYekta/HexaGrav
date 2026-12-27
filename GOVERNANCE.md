# Project Governance

## Overview

**HexaGrav** is an open-source robotics control library governed with transparency, technical rigor, and community accessibility in mind.

## Roles

- **Users & Adopters**: Anyone integrating HexaGrav into microcontroller builds, simulation frameworks, or academic research.
- **Contributors**: Community members submitting bug reports, documentation improvements, adapter guides, tests, or pull requests.
- **Maintainers**: Stewards listed in `.github/CODEOWNERS` responsible for code review, numerical invariants, CI/OpenSSF security health, and releases.

## Decision-Making & RFC Process

- **Bug Fixes & Small Improvements**: Discussed directly in pull requests; require passing CI (C++11/C++17, ASan/UBSan, Python tests, Arduino examples) and one maintainer approval.
- **API Changes, New Core Modules & Breaking Releases**: Proposed via a GitHub Issue labeled `enhancement` / RFC before implementation so downstream microcontroller and ROS/simulation integrators can review memory footprint and header stability impact.

## Path to Maintainership

Consistent, high-quality contributions across kinematics, embedded safety, adapters, or verification tooling naturally earn triage and maintainer permissions by consensus of active maintainers.
