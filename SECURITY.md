<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->

# Security, Integrity & Copyright Enforcement Policy

**Copyright (c) 2026 Naman Harshwal (ETHICAL ROBOTICS). All Rights Reserved.**

## Reporting Security Vulnerabilities or Unauthorized Copies
Please report security issues, leaked credentials, integrity mismatches, or unauthorized
redistribution privately via:
- **Owner:** Naman Harshwal (`@namanharshwal`)
- **Email:** `namanharshwal@users.noreply.github.com`
- **GitHub Private Vulnerability Reporting:** Repository → **Security** → **Report a vulnerability**

Do **not** open public GitHub issues for sensitive security vulnerabilities.

## Supported Versions
| Branch / Version | Security & Integrity Support |
| :--- | :--- |
| `main` (`v1.0.x`) | Active |
| Older commits | Unsupported |

## File Integrity Verification (`CHECKSUMS.sha256`)
This repository includes a cryptographic SHA-256 manifest ([`CHECKSUMS.sha256`](CHECKSUMS.sha256))
covering tracked source code, URDF/meshes, maps, trained RL weights, docs, and media so you can
detect tampering or accidental modification:

```bash
sha256sum -c CHECKSUMS.sha256 --quiet
```

## Secret Hygiene & Safety Controls
- Automated secret-pattern checks run in [`tests/test_repo_integrity.py`](tests/test_repo_integrity.py).
- `.gitignore` blocks `.env`, `*.pem`, `*.key`, `*token*`, `*secret*`, build outputs, and logs.
- No physical robot serial drivers, private tokens, or credentials belong in this repository.

## Recommended GitHub Repository Security Settings (Manual UI Checklist)
Because GitHub UI security controls cannot be enabled via a standard git push alone, confirm these
toggles under **Settings** on GitHub:
1. **General → Change visibility → Private** (if you want to restrict public viewing/cloning — copyright alone does not technically block downloads on a public repo).
2. **Rules / Branches → Protect `main`:** Require pull requests, block force pushes, block deletions, and require signed commits.
3. **Code security and analysis:** Enable **Secret scanning**, **Push protection**, and **Dependabot alerts**.
4. **Collaborators and teams:** Restrict write access strictly to `@namanharshwal` (enforced with [`.github/CODEOWNERS`](.github/CODEOWNERS)).
5. **Commit signing:** Sign local commits with SSH or GPG (`git config commit.gpgsign true`).

## Simulation-Only Safety Disclaimer
All controllers and policies in this repository are designed strictly for virtual simulation.
Do not execute simulation trajectories on physical actuators without independent hardware safety
validation, torque limits, and emergency-stop hardware.
