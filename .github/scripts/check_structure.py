#!/usr/bin/env python3
"""Dogistics repository structure check (CI job: structure).

Checks the agreed repository layout and the Docker Compose design rules,
then prints the list of buildable services as JSON so CI can build a matrix
from it.

Run from the repository root:
    python .github/scripts/check_structure.py

Requires: Python 3.10+ (stdlib only), Docker Compose v2 on PATH.
Exit code 0 = all checks passed, 1 = at least one check failed.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path.cwd()

REQUIRED_FILES = [
    "README.md",
    "compose.yaml",
    ".env.example",
    ".gitignore",
    "contracts/README.md",
    "blueprints/README.md",
    "blueprints/current/architecture.md",
    "blueprints/current/interfaces.md",
    "blueprints/current/milestones.md",
    "blueprints/current/initial-validation-plan.md",
    "blueprints/current/ci-cd-architecture.md",
    "docs/guides/docker.md",
    "docs/guides/ci-cd.md",
    "infra/mqtt/mosquitto.conf",
]

REQUIRED_DIRS = [
    "services",
    "contracts/schemas",
    "contracts/examples",
    "blueprints/daily",
    "blueprints/decisions",
    "docs/meetings",
    "docs/reports",
    "docs/benchmarks",
    "firmware/mechdog",
    "tests/contract",
    "tests/integration",
]

# Files every service directory must contain.
SERVICE_FILES = ["Dockerfile", "README.md"]
SERVICE_DIRS = ["src"]

# Non-application services defined in compose (no Dockerfile under services/).
INFRA_SERVICES = {"mqtt"}

# Networks that may carry the anonymous MQTT broker (must be internal).
BROKER_SERVICE = "mqtt"

errors: list[str] = []


def fail(msg: str) -> None:
    errors.append(msg)
    print(f"::error::{msg}")


def ok(msg: str) -> None:
    print(f"  ok  {msg}")


def compose_config() -> dict:
    cmd = ["docker", "compose", "--env-file", ".env.example", "config", "--format", "json"]
    try:
        out = subprocess.run(cmd, cwd=ROOT, check=True, capture_output=True, text=True)
    except FileNotFoundError:
        fail("docker CLI not found; cannot inspect compose.yaml")
        return {}
    except subprocess.CalledProcessError as exc:
        fail(f"docker compose config failed:\n{exc.stderr.strip()}")
        return {}
    return json.loads(out.stdout)


def main() -> int:
    print("== Required files / directories")
    for f in REQUIRED_FILES:
        if (ROOT / f).is_file():
            ok(f)
        else:
            fail(f"missing required file: {f}")
    for d in REQUIRED_DIRS:
        if (ROOT / d).is_dir():
            ok(d + "/")
        else:
            fail(f"missing required directory: {d}/")

    print("== Service directories")
    service_dirs = sorted(p.name for p in (ROOT / "services").iterdir() if p.is_dir()) if (ROOT / "services").is_dir() else []
    for svc in service_dirs:
        for f in SERVICE_FILES:
            if not (ROOT / "services" / svc / f).is_file():
                fail(f"services/{svc}/{f} is missing")
        for d in SERVICE_DIRS:
            if not (ROOT / "services" / svc / d).is_dir():
                fail(f"services/{svc}/{d}/ is missing")
        ok(f"services/{svc}")

    print("== compose.yaml <-> services/ consistency")
    cfg = compose_config()
    compose_services: dict = cfg.get("services", {})
    networks: dict = cfg.get("networks", {})

    built = {}
    for name, svc in compose_services.items():
        build = svc.get("build")
        if build is None:
            if name not in INFRA_SERVICES:
                fail(f"compose service '{name}' has no build section and is not a known infra service")
            continue
        context = Path(build["context"]).resolve()
        dockerfile = build.get("dockerfile", "Dockerfile")
        expected = (ROOT / "services" / name).resolve()
        if context != expected:
            fail(f"compose service '{name}' build context is {context}, expected services/{name}")
        if dockerfile != "Dockerfile":
            fail(f"compose service '{name}' uses dockerfile '{dockerfile}', expected 'Dockerfile'")
        built[name] = svc

    for svc in service_dirs:
        if svc not in built:
            fail(f"services/{svc}/ exists but is not a compose service with build context services/{svc}")
    for name in built:
        if name not in service_dirs:
            fail(f"compose service '{name}' has no services/{name}/ directory")
    if service_dirs and set(service_dirs) == set(built):
        ok(f"compose build services match services/: {', '.join(sorted(built))}")

    print("== Compose design rules")
    for name, svc in compose_services.items():
        if svc.get("ports"):
            fail(f"compose service '{name}' publishes host ports; default compose.yaml must not expose ports "
                 "(use a local compose.override.yaml, see docs/guides/docker.md)")
    if BROKER_SERVICE in compose_services:
        for net in compose_services[BROKER_SERVICE].get("networks", {}) or {}:
            if not networks.get(net, {}).get("internal", False):
                fail(f"'{BROKER_SERVICE}' (anonymous broker) is attached to non-internal network '{net}'")
        ok(f"'{BROKER_SERVICE}' only on internal networks, no host ports")
    else:
        fail(f"compose service '{BROKER_SERVICE}' is missing")

    services_json = json.dumps(sorted(built))
    print(f"== Buildable services: {services_json}")
    gh_out = os.environ.get("GITHUB_OUTPUT")
    if gh_out:
        with open(gh_out, "a", encoding="utf-8") as fh:
            fh.write(f"services={services_json}\n")

    if errors:
        print(f"\nFAILED: {len(errors)} structure error(s)")
        return 1
    print("\nPASSED: repository structure matches the agreed layout")
    return 0


if __name__ == "__main__":
    sys.exit(main())
