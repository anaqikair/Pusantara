#!/usr/bin/env python3
"""Safely install the general cultural heritage records into a ROS 2 workspace."""
import json
import shutil
import sys
from datetime import datetime
from pathlib import Path

PACK_DIR = Path(__file__).resolve().parent
SOURCE_RECORDS = PACK_DIR / "data" / "general_cultural_heritage.json"
SOURCE_ADDITIONS = PACK_DIR / "data" / "sources_additions.json"

def load(path):
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)

def main():
    workspace = Path(sys.argv[1]).expanduser().resolve() if len(sys.argv) > 1 else Path.cwd().resolve()
    data_dir = workspace / "src" / "pusantara_knowledge" / "data"
    sources_path = data_dir / "sources.json"
    target_records = data_dir / "general_cultural_heritage.json"

    if not sources_path.is_file():
        raise SystemExit(f"Cannot find {sources_path}. Pass your workspace path as an argument.")

    records = load(SOURCE_RECORDS)
    additions = load(SOURCE_ADDITIONS)
    current_sources = load(sources_path)

    if not all(isinstance(x, list) for x in (records, additions, current_sources)):
        raise SystemExit("Expected JSON arrays in the records and sources files.")

    required = {"id", "domain", "title", "summary", "facts", "review_status"}
    seen_record_ids = set()
    source_ids = {s["id"] for s in current_sources}
    addition_ids = {s["id"] for s in additions}

    if len(addition_ids) != len(additions):
        raise SystemExit("Duplicate source IDs inside sources_additions.json.")

    for item in records:
        missing = required - set(item)
        if missing:
            raise SystemExit(f"{item.get('id', '<unknown>')} is missing fields: {sorted(missing)}")
        if item["id"] in seen_record_ids:
            raise SystemExit(f"Duplicate record ID in pack: {item['id']}")
        seen_record_ids.add(item["id"])
        unknown = set(item.get("source_ids", [])) - (source_ids | addition_ids)
        if unknown:
            raise SystemExit(f"{item['id']} references unknown sources: {sorted(unknown)}")

    conflicts = addition_ids & source_ids
    if conflicts:
        raise SystemExit("These source IDs already exist; inspect sources.json: " + ", ".join(sorted(conflicts)))

    if target_records.exists():
        old_records = load(target_records)
        overlap = {item["id"] for item in old_records} & seen_record_ids
        if overlap:
            raise SystemExit("Target file already contains pack IDs: " + ", ".join(sorted(overlap)))

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = data_dir / f"sources.json.backup_{stamp}"
    shutil.copy2(sources_path, backup)

    temp_sources = data_dir / "sources.json.tmp"
    temp_sources.write_text(json.dumps(current_sources + additions, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    load(temp_sources)
    temp_sources.replace(sources_path)
    shutil.copy2(SOURCE_RECORDS, target_records)

    print("Installation successful.")
    print(f"Added {len(records)} general cultural heritage records and {len(additions)} source references.")
    print(f"Backup: {backup}")
    print("core_knowledge.json was not modified. SQLite database was not rebuilt.")

if __name__ == "__main__":
    main()
