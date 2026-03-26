# Security Policy

This repository does not ship credentials, license files, or environment
secrets. If you use optional solver support, you must provide your own Gurobi
license locally.

## Reporting

- Do not include secrets, license files, or private logs in a public issue.
- If you discover that a credential has been committed, revoke it first, then
  open a redacted issue describing the exposure.

## Local secret handling

- Keep `gurobi.lic` out of version control.
- Prefer `GRB_LICENSE_FILE` or a local untracked `gurobi.lic`.
- Keep `.env` files, tokens, and machine-specific config untracked.

See [docs/SECURITY.md](docs/SECURITY.md) for project-specific guidance.
