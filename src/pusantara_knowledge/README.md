# Pusantara Knowledge Base v0.1.0

A lightweight, ROS-independent Malaysian knowledge store for Pusantara.
This first version uses JSON source records and a local SQLite FTS5 index.
It does not modify or start any existing robot nodes.

## Included starter knowledge

The initial dataset contains a small, source-linked set of records about:
- Malaysia's legal definition of cultural heritage (National Heritage Act 2005)
- Tangible and intangible cultural heritage
- Independence of the Federation of Malaya (31 August 1957)
- Formation of Malaysia (16 September 1963)
- Malaysia's six UNESCO World Heritage properties
- UNESCO's description of Melaka and George Town

These are starter records, not the complete twelve-domain knowledge base.
Expand the dataset only with source-linked, reviewed records.

## Install in the ROS 2 workspace

Copy/extract this package into `~/vectra_ws/src/pusantara_knowledge`, then:

```bash
cd ~/vectra_ws
colcon build --packages-select pusantara_knowledge
source install/setup.bash
```

## Build the local database

```bash
ros2 run pusantara_knowledge pusantara-knowledge build
```

The default database is stored at:

`~/.local/share/pusantara_knowledge/malaysia_knowledge.db`

## Search

```bash
ros2 run pusantara_knowledge pusantara-knowledge search "What is cultural heritage?"
ros2 run pusantara_knowledge pusantara-knowledge search "When was Malaysia formed?"
ros2 run pusantara_knowledge pusantara-knowledge search "UNESCO sites in Malaysia"
```

Show database counts:

```bash
ros2 run pusantara_knowledge pusantara-knowledge stats
```

## Python use

```python
from pusantara_knowledge import KnowledgeManager

knowledge = KnowledgeManager()
results = knowledge.search("What is intangible cultural heritage?", limit=3)

for result in results:
    print(result["title"])
    print(result["summary"])
    print(result["facts"])
    print(result["sources"])
```

## Record format

Each record has:
- `id`: stable unique identifier
- `domain`: one of the planned knowledge domains
- `title`, `summary`, `facts`
- `aliases`, `keywords`
- `source_ids`: references in `data/sources.json`
- `review_status`: `verified`, `draft`, or `needs_review`
- `last_reviewed`

Only `verified` records are returned by default. Use
`include_unverified=True` during content review, not for tourist answers.

## Important design rules

1. Do not add a factual record without at least one source.
2. Keep source URLs and publisher details in `data/sources.json`.
3. Use `needs_review` until a human has checked the record.
4. Distinguish cultural heritage from natural heritage.
5. Do not generalize the customs of one community to all Malaysians.
6. Rebuild the SQLite index after editing JSON files.
7. The database is generated output; JSON files are the editable source of truth.

## Troubleshooting

If the build reports that SQLite FTS5 is unavailable, check:

```bash
python3 -c "import sqlite3; print(sqlite3.sqlite_version); print(sqlite3.connect(':memory:').execute('pragma compile_options').fetchall())"
```

Do not change Ollama, Qwen, Piper, Whisper, Nav2, SLAM or motor-control settings
as part of this package installation.
