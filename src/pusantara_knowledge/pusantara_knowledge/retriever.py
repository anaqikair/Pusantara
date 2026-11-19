
import json
import re
import sqlite3
from pathlib import Path


SCHEMA = """
CREATE TABLE IF NOT EXISTS knowledge_items (
    id TEXT PRIMARY KEY,
    domain TEXT NOT NULL,
    title TEXT NOT NULL,
    summary TEXT NOT NULL,
    content TEXT NOT NULL,
    aliases TEXT NOT NULL,
    keywords TEXT NOT NULL,
    source_ids TEXT NOT NULL,
    review_status TEXT NOT NULL,
    last_reviewed TEXT
);

CREATE TABLE IF NOT EXISTS knowledge_sources (
    id TEXT PRIMARY KEY,
    title TEXT NOT NULL,
    publisher TEXT NOT NULL,
    url TEXT NOT NULL,
    source_type TEXT NOT NULL,
    accessed_on TEXT
);
"""

STOP_WORDS = {
    "a", "an", "the", "is", "are", "was", "were",
    "what", "when", "where", "who", "why", "how",
    "do", "does", "did", "can", "could", "would",
    "should", "tell", "me", "about", "of", "in",
    "on", "to", "for", "and", "or", "with", "it",
    "its", "this", "that", "from", "which", "please",
    "explain", "describe", "give", "show",
    "between", "difference", "different", "compare",
    "comparison", "versus", "vs", "distinguish"
}


def tokenize(text):
    return re.findall(r"[\w'-]+", str(text).casefold(), flags=re.UNICODE)


def meaningful_terms(text):
    return [
        term for term in tokenize(text)
        if len(term) > 1 and term not in STOP_WORDS
    ]


def decode_list(value):
    if not value:
        return []

    try:
        result = json.loads(value)
        if isinstance(result, list):
            return result
    except (json.JSONDecodeError, TypeError):
        pass

    # Compatibility with the previous database format.
    return str(value).split()


def decode_facts(value):
    if not value:
        return []

    try:
        result = json.loads(value)
        if isinstance(result, list):
            return result
    except (json.JSONDecodeError, TypeError):
        pass

    return [part.strip() for part in str(value).split(". ") if part.strip()]


class KnowledgeRetriever:

    def __init__(self, db_path):
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._initialize()

    def connect(self):
        conn = sqlite3.connect(str(self.db_path))
        conn.row_factory = sqlite3.Row
        return conn

    def _initialize(self):
        with self.connect() as conn:
            conn.executescript(SCHEMA)

            try:
                conn.execute("""
                    CREATE VIRTUAL TABLE IF NOT EXISTS knowledge_fts
                    USING fts5(
                        id UNINDEXED,
                        title,
                        summary,
                        content,
                        aliases,
                        keywords,
                        tokenize='unicode61'
                    )
                """)
            except sqlite3.OperationalError as exc:
                raise RuntimeError(
                    "SQLite FTS5 is unavailable. Check SQLite support."
                ) from exc

    @staticmethod
    def _load_json(path):
        with path.open("r", encoding="utf-8") as handle:
            return json.load(handle)

    def rebuild(self, data_dir):
        data_dir = Path(data_dir)

        source_file = data_dir / "sources.json"
        if not source_file.exists():
            raise FileNotFoundError(source_file)

        sources = self._load_json(source_file)
        records = []

        for path in sorted(data_dir.glob("*.json")):
            if path.name == "sources.json":
                continue

            payload = self._load_json(path)

            if isinstance(payload, list):
                records.extend(payload)
            else:
                records.extend(payload.get("records", []))

        source_ids = {s["id"] for s in sources}
        record_ids = set()

        for item in records:
            required = (
                "id", "domain", "title", "summary",
                "facts", "review_status"
            )

            absent = [key for key in required if key not in item]
            if absent:
                raise ValueError(
                    f"{item.get('id', '<unknown>')} missing {absent}"
                )

            if item["id"] in record_ids:
                raise ValueError(f"Duplicate knowledge ID: {item['id']}")

            record_ids.add(item["id"])

            missing = set(item.get("source_ids", [])) - source_ids

            if missing:
                raise ValueError(
                    f"{item['id']} references unknown sources: "
                    f"{sorted(missing)}"
                )

        with self.connect() as conn:
            conn.execute("DELETE FROM knowledge_items")
            conn.execute("DELETE FROM knowledge_sources")
            conn.execute("DELETE FROM knowledge_fts")

            for source in sources:
                conn.execute("""
                    INSERT INTO knowledge_sources
                    (id, title, publisher, url, source_type, accessed_on)
                    VALUES (?, ?, ?, ?, ?, ?)
                """, (
                    source["id"],
                    source["title"],
                    source["publisher"],
                    source["url"],
                    source.get("source_type", "web"),
                    source.get("accessed_on")
                ))

            for item in records:
                facts = item.get("facts", [])
                aliases = item.get("aliases", [])
                keywords = item.get("keywords", [])

                content_json = json.dumps(
                    facts, ensure_ascii=False
                )
                aliases_json = json.dumps(
                    aliases, ensure_ascii=False
                )
                keywords_json = json.dumps(
                    keywords, ensure_ascii=False
                )

                conn.execute("""
                    INSERT INTO knowledge_items
                    (id, domain, title, summary, content, aliases,
                     keywords, source_ids, review_status, last_reviewed)
                    VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """, (
                    item["id"],
                    item["domain"],
                    item["title"],
                    item["summary"],
                    content_json,
                    aliases_json,
                    keywords_json,
                    json.dumps(item.get("source_ids", [])),
                    item["review_status"],
                    item.get("last_reviewed")
                ))

                conn.execute("""
                    INSERT INTO knowledge_fts
                    (id, title, summary, content, aliases, keywords)
                    VALUES (?, ?, ?, ?, ?, ?)
                """, (
                    item["id"],
                    item["title"],
                    item["summary"],
                    content_json,
                    aliases_json,
                    keywords_json
                ))

        return {
            "records": len(records),
            "sources": len(sources)
        }

    @staticmethod
    def _fts_query(query):
        terms = list(dict.fromkeys(meaningful_terms(query)))

        if not terms:
            return ""

        return " OR ".join(
            '"' + term.replace('"', '""') + '"'
            for term in terms
        )

    @staticmethod
    def _field_tokens(value):
        return set(tokenize(value))

    def _relevance_score(self, query, item, bm25_rank):
        query_terms = set(meaningful_terms(query))

        if not query_terms:
            return 0.0

        title = item["title"]
        summary = item["summary"]
        facts = item["facts"]
        aliases = item["aliases"]
        keywords = item["keywords"]

        fields = [
            (title, 8.0),
            (" ".join(aliases), 7.0),
            (" ".join(keywords), 5.0),
            (summary, 4.0),
            (" ".join(facts), 2.0),
        ]

        score = 0.0

        for term in query_terms:
            best_weight = 0.0

            for value, weight in fields:
                if term in self._field_tokens(value):
                    best_weight = max(best_weight, weight)

            score += best_weight

        normalized_query = " ".join(tokenize(query))
        normalized_title = " ".join(tokenize(title))
        normalized_summary = " ".join(tokenize(summary))
        normalized_aliases = " ".join(
            " ".join(tokenize(alias)) for alias in aliases
        )

        if normalized_query and normalized_query in normalized_title:
            score += 5.0
        elif normalized_query and normalized_query in normalized_summary:
            score += 2.5

        if normalized_query and normalized_query in normalized_aliases:
            score += 4.0

        # Exact concept matching.
        # A record whose title contains the complete requested concept
        # should rank above a broad parent record mentioning it only in facts.
        normalized_terms = " ".join(meaningful_terms(query))
        title_terms = " ".join(tokenize(title))
        alias_terms = [
            " ".join(tokenize(alias))
            for alias in aliases
        ]

        if normalized_terms and normalized_terms in title_terms:
            score += 15.0

        elif normalized_terms and any(
            normalized_terms in alias
            for alias in alias_terms
        ):
            score += 10.0

        # Intent-aware ranking.
        query_words = tokenize(query)
        title_words = set(tokenize(title))
        summary_words = set(tokenize(summary))
        alias_words = set(tokenize(" ".join(aliases)))
        keyword_words = set(tokenize(" ".join(keywords)))
        all_record_words = (
            title_words | summary_words | alias_words | keyword_words
        )

        # Definition questions should prioritize actual definition records.
        is_definition_question = (
            len(query_words) >= 2
            and query_words[0] == "what"
            and query_words[1] in {"is", "are"}
        )

        if is_definition_question:
            definition_terms = {
                "meaning", "definition", "defines", "defined"
            }

            if title_words & definition_terms:
                score += 10.0

            if alias_words & definition_terms:
                score += 6.0

            if "definition" in normalized_title or "meaning" in normalized_title:
                score += 5.0

        # Preservation questions should prioritize cultural value and continuity.
        preservation_terms = {
            "preserve", "preservation", "protect",
            "safeguard", "safeguarding"
        }

        asks_why = "why" in query_words

        if asks_why and query_terms & preservation_terms:
            value_terms = {
                "identity", "continuity", "belonging",
                "diversity", "creativity", "community"
            }

            score += 3.0 * len(all_record_words & value_terms)

            if "identity" in title_words or "continuity" in title_words:
                score += 8.0

        # Prefer better FTS5 matches when lexical scores are similar.
        score += 1.0 / (
            1.0 + abs(float(bm25_rank)) * 1000000.0
        )

        return score

    def search(self, query, limit=5, include_unverified=False):
        match_query = self._fts_query(query)

        if not match_query:
            return []

        limit = max(1, min(int(limit), 50))

        status_clause = (
            "" if include_unverified
            else "AND k.review_status = 'verified'"
        )

        candidate_limit = min(max(limit * 10, 50), 200)

        sql = f"""
            SELECT
                k.*,
                bm25(
                    knowledge_fts,
                    0.0, 12.0, 7.0, 2.0, 8.0, 4.0
                ) AS rank
            FROM knowledge_fts
            JOIN knowledge_items k
                ON k.id = knowledge_fts.id
            WHERE knowledge_fts MATCH ?
                {status_clause}
            ORDER BY rank
            LIMIT ?
        """

        with self.connect() as conn:
            rows = conn.execute(
                sql, (match_query, candidate_limit)
            ).fetchall()

            results = []

            for row in rows:
                item = dict(row)
                rank = item.pop("rank")

                source_ids = json.loads(item.pop("source_ids"))

                item["aliases"] = decode_list(item["aliases"])
                item["keywords"] = decode_list(item["keywords"])
                item["facts"] = decode_facts(item.pop("content"))

                item["sources"] = []

                for source_id in source_ids:
                    source = conn.execute(
                        "SELECT * FROM knowledge_sources WHERE id = ?",
                        (source_id,)
                    ).fetchone()

                    if source:
                        item["sources"].append(dict(source))

                item["_score"] = self._relevance_score(
                    query, item, rank
                )

                results.append(item)

            results.sort(
                key=lambda item: item["_score"],
                reverse=True
            )

            for item in results:
                item.pop("_score", None)

            return results[:limit]

    def stats(self):
        with self.connect() as conn:
            records = conn.execute(
                "SELECT COUNT(*) FROM knowledge_items"
            ).fetchone()[0]

            verified = conn.execute(
                "SELECT COUNT(*) FROM knowledge_items "
                "WHERE review_status='verified'"
            ).fetchone()[0]

            sources = conn.execute(
                "SELECT COUNT(*) FROM knowledge_sources"
            ).fetchone()[0]

        return {
            "records": records,
            "verified_records": verified,
            "sources": sources
        }
