# PUSANTARA general cultural heritage knowledge pack

Contains 18 general cultural heritage records and three source references:
- UNESCO 2003 Convention for the Safeguarding of the Intangible Cultural Heritage
- UNESCO 1972 World Heritage Convention
- ICOM-CC 2008 conservation terminology

## Install

Extract this pack, then run:

```bash
python3 /path/to/general_cultural_heritage_pack/install_general_heritage.py ~/vectra_ws
```

The installer adds `general_cultural_heritage.json`, merges the three source references into `sources.json`, and creates a timestamped backup of `sources.json`. It does not modify `core_knowledge.json` or rebuild SQLite.

## Rebuild and verify

```bash
cd ~/vectra_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 - <<'PY'
from pusantara_knowledge.knowledge_manager import KnowledgeManager
kb = KnowledgeManager()
print(kb.build())
print(kb.stats())
PY
```

Then test:

```bash
python3 - <<'PY'
from pusantara_knowledge.knowledge_manager import KnowledgeManager
kb = KnowledgeManager()
for q in [
    "What is intangible cultural heritage?",
    "Why should we preserve cultural heritage?",
    "How can communities safeguard living traditions?",
    "What is preventive conservation?",
    "What is the difference between restoration and conservation?",
    "What are the five domains of intangible cultural heritage?"
]:
    print("\nQUESTION:", q)
    for item in kb.search(q, limit=5):
        print(" ", item["id"], "|", item["title"])
PY
```

Do not change Qwen retrieval or prompt code until this database rebuild and test succeeds.
