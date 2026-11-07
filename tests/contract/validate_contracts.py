#!/usr/bin/env python3
"""Dogistics data contract validation (CI job: contracts).

For every JSON Schema under contracts/schemas/ (recursively):
  1. the file is valid JSON and declares JSON Schema Draft 2020-12,
  2. the schema itself is valid against the Draft 2020-12 meta-schema,
  3. `schema_version` is a const equal to the file name stem
     (robot-pose.v1.schema.json -> "robot-pose.v1"),
  4. if the matching example exists under contracts/examples/ (same relative
     path, `.example.json`), the example validates against the schema,
     including `format` checks (date-time).

Schemas without an example are reported as "schema-only" (not validated
against data). Examples without a schema are errors.

Run from the repository root:
    pip install -r tests/contract/requirements.txt
    python tests/contract/validate_contracts.py
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

from jsonschema import Draft202012Validator, FormatChecker
from jsonschema.exceptions import SchemaError

DRAFT = "https://json-schema.org/draft/2020-12/schema"
ROOT = Path.cwd()
SCHEMAS = ROOT / "contracts" / "schemas"
EXAMPLES = ROOT / "contracts" / "examples"
SCHEMA_SUFFIX = ".schema.json"
EXAMPLE_SUFFIX = ".example.json"


def load(path: Path):
    with path.open(encoding="utf-8") as fh:
        return json.load(fh)


def main() -> int:
    if not SCHEMAS.is_dir():
        print(f"::error::{SCHEMAS.relative_to(ROOT)} does not exist")
        return 1

    format_checker = FormatChecker()
    if "date-time" not in format_checker.checkers:
        print("::error::date-time format checker unavailable (install rfc3339-validator)")
        return 1

    rows: list[tuple[str, str, str]] = []  # (contract, status, detail)
    errors = 0
    schema_files = sorted(SCHEMAS.rglob(f"*{SCHEMA_SUFFIX}"))
    seen_examples: set[Path] = set()

    for schema_path in schema_files:
        rel = schema_path.relative_to(SCHEMAS).as_posix()
        name = rel[: -len(SCHEMA_SUFFIX)]
        example_path = EXAMPLES / (name + EXAMPLE_SUFFIX)
        seen_examples.add(example_path.resolve())
        try:
            schema = load(schema_path)
        except json.JSONDecodeError as exc:
            rows.append((name, "FAIL", f"invalid JSON: {exc}"))
            errors += 1
            continue

        problems: list[str] = []
        if schema.get("$schema") != DRAFT:
            problems.append(f"$schema must be {DRAFT}")
        try:
            Draft202012Validator.check_schema(schema)
        except SchemaError as exc:
            problems.append(f"invalid schema: {exc.message}")

        expected_version = Path(name).name
        sv = schema.get("properties", {}).get("schema_version", {})
        if sv.get("const") != expected_version:
            problems.append(f"properties.schema_version.const must be '{expected_version}'")
        if "schema_version" not in schema.get("required", []):
            problems.append("schema_version must be required")

        if problems:
            rows.append((name, "FAIL", "; ".join(problems)))
            errors += 1
            continue

        if not example_path.is_file():
            rows.append((name, "SCHEMA-ONLY", "no example; schema checked, data not validated"))
            continue

        try:
            example = load(example_path)
        except json.JSONDecodeError as exc:
            rows.append((name, "FAIL", f"example invalid JSON: {exc}"))
            errors += 1
            continue

        validator = Draft202012Validator(schema, format_checker=format_checker)
        ex_errors = sorted(validator.iter_errors(example), key=lambda e: list(e.path))
        if ex_errors:
            detail = "; ".join(f"{'/'.join(map(str, e.path)) or '<root>'}: {e.message}" for e in ex_errors)
            rows.append((name, "FAIL", f"example: {detail}"))
            errors += 1
        else:
            rows.append((name, "PASS", "schema valid, example valid"))

    if EXAMPLES.is_dir():
        for example_path in sorted(EXAMPLES.rglob(f"*{EXAMPLE_SUFFIX}")):
            if example_path.resolve() not in seen_examples:
                rel = example_path.relative_to(ROOT).as_posix()
                rows.append((rel, "FAIL", "example has no matching schema"))
                errors += 1

    if not schema_files:
        rows.append(("contracts/schemas", "FAIL", "no *.schema.json files found"))
        errors += 1

    width = max(len(r[0]) for r in rows)
    for contract, status, detail in rows:
        print(f"{status:<11} {contract:<{width}}  {detail}")
        if status == "FAIL":
            print(f"::error::contract {contract}: {detail}")

    counts = {s: sum(1 for r in rows if r[1] == s) for s in ("PASS", "SCHEMA-ONLY", "FAIL")}
    summary = (
        f"Draft 2020-12 | schemas: {len(schema_files)} | "
        f"pass: {counts['PASS']} | schema-only (no example): {counts['SCHEMA-ONLY']} | fail: {counts['FAIL']}"
    )
    print("\n" + summary)

    step_summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if step_summary:
        with open(step_summary, "a", encoding="utf-8") as fh:
            fh.write("### Contract validation (JSON Schema Draft 2020-12)\n\n")
            fh.write("| Contract | Result | Detail |\n|---|---|---|\n")
            for contract, status, detail in rows:
                fh.write(f"| `{contract}` | {status} | {detail} |\n")
            fh.write(f"\n{summary}\n")

    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
