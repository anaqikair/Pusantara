import argparse
import json

from .knowledge_manager import KnowledgeManager
from .paths import default_data_dir, default_db_path


def main():
    parser = argparse.ArgumentParser(
        description="Build and search Pusantara's offline Malaysian knowledge base."
    )
    parser.add_argument(
        "--db", default=str(default_db_path()),
        help="SQLite database path."
    )
    sub = parser.add_subparsers(dest="command", required=True)

    build = sub.add_parser("build", help="Build/rebuild the SQLite database.")
    build.add_argument("--data-dir", default=str(default_data_dir()))

    search = sub.add_parser("search", help="Search verified knowledge.")
    search.add_argument("query")
    search.add_argument("--limit", type=int, default=5)
    search.add_argument("--include-unverified", action="store_true")

    sub.add_parser("stats", help="Show database statistics.")

    args = parser.parse_args()
    manager = KnowledgeManager(args.db)

    if args.command == "build":
        result = manager.build(args.data_dir)
        print(json.dumps(result, indent=2))
    elif args.command == "search":
        result = manager.search(
            args.query, args.limit, args.include_unverified
        )
        print(json.dumps(result, indent=2, ensure_ascii=False))
    elif args.command == "stats":
        print(json.dumps(manager.stats(), indent=2))


if __name__ == "__main__":
    main()
