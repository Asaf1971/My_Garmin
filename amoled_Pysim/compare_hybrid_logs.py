"""Compare desktop hybrid TX JSONL with the AMOLED SD RX/execution JSONL."""

import argparse
import json
from pathlib import Path
import sys


def records(path: Path):
    with path.open(encoding="utf-8") as file:
        for line_number, line in enumerate(file, 1):
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{line_number}: invalid JSON: {exc}") from exc
            if not isinstance(record, dict):
                raise ValueError(f"{path}:{line_number}: expected object")
            yield record


def compare(tx_path: Path, rx_path: Path) -> dict:
    sent = {}
    duplicate_tx = []
    for record in records(tx_path):
        key = (record["boot_id"], record["seq"])
        if key in sent:
            duplicate_tx.append(key)
        sent[key] = record["payload"]
    received = set()
    duplicates = []
    unexpected = []
    invalid = []
    not_applied = []
    mismatches = []
    for index, record in enumerate(records(rx_path), 1):
        if not record.get("parse_ok"):
            invalid.append({"record": index, "error": record.get("error", "")})
            continue
        key = (record["boot_id"], record["seq"])
        if key in received:
            duplicates.append(key)
        received.add(key)
        if key not in sent:
            unexpected.append(key)
            continue
        if not record.get("applied"):
            not_applied.append(key)
            continue
        payload = sent[key]
        fields = ("zoom", "heading_deg", "map_orientation", "pan_active",
                  "pan_offset_px", "active_tiles")
        differences = [name for name in fields if record.get(name) != payload.get(name)]
        if differences:
            mismatches.append({"boot_id": key[0], "seq": key[1], "fields": differences})
    return {
        "tx_packets": len(sent), "rx_unique": len(received),
        "missing": sorted(sent.keys() - received),
        "duplicate_tx": duplicate_tx, "duplicate_rx": duplicates,
        "unexpected": unexpected, "invalid": invalid,
        "not_applied": not_applied, "mismatches": mismatches,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tx", type=Path)
    parser.add_argument("rx", type=Path)
    args = parser.parse_args()
    try:
        result = compare(args.tx, args.rx)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2))
    failures = ("missing", "duplicate_tx", "duplicate_rx", "unexpected",
                "invalid", "not_applied", "mismatches")
    passed = result["tx_packets"] > 0 and not any(result[field] for field in failures)
    print("PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
