# Contributing to `urdf-xray`

Thank you for contributing to `urdf-xray`! We build lightweight, mathematically rigorous, zero-ROS2 robotics tooling that runs identically across Linux, macOS, Windows, and CI containers.

## Development Setup

```bash
git clone https://github.com/chuanfeng-he/urdf-xray.git
cd urdf-xray
python -m pip install -e ".[dev]"
```

## Quality Gates

Every pull request must pass all quality gates cleanly before merge:

```bash
# 1. Lint & import formatting
ruff check src tests

# 2. Strict static typing targeting Python 3.10+
mypy --strict --python-version 3.10 -p urdf_xray

# 3. Full cross-platform unit & integration test suite
pytest -v
```

## Engineering Guidelines

1. **Zero External Runtime Dependencies**: Core features in `src/urdf_xray/` must use only the Python `>=3.10` standard library (`tomli` is permitted exclusively for Python `<3.11` via environment marker).
2. **Deterministic Resource Cleanup**: Any test opening HTTP servers, sockets, or temporary files must close them inside `try ... finally` blocks so Windows CI never encounters file-lock or socket teardown errors.
3. **Mathematical Rigor**: Kinematic transformations (`SE(3)`, Rodrigues' formula, RPY conversions) and symmetric $3 \times 3$ inertia eigenvalue checks must include analytical unit tests.
4. **Privacy Hygiene**: Never commit local workstation paths, usernames, internal hostnames, or personal email addresses in fixtures, comments, or SVG exports.
