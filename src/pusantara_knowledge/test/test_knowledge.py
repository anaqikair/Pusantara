import tempfile
import unittest
from pathlib import Path

from pusantara_knowledge.retriever import KnowledgeRetriever


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
DATA_DIR = PACKAGE_ROOT / "data"


class KnowledgeRetrieverTest(unittest.TestCase):
    def test_seed_database_and_search(self):
        with tempfile.TemporaryDirectory() as temp:
            store = KnowledgeRetriever(Path(temp) / "test.db")
            result = store.rebuild(DATA_DIR)
            self.assertGreaterEqual(result["records"], 5)

            heritage = store.search("What is intangible cultural heritage?")
            self.assertTrue(heritage)
            self.assertTrue(any("Intangible" in row["title"] for row in heritage))

            history = store.search("When was Malaysia formed?")
            self.assertTrue(history)
            self.assertTrue(any("Formation of Malaysia" == row["title"] for row in history))

    def test_only_verified_by_default(self):
        with tempfile.TemporaryDirectory() as temp:
            store = KnowledgeRetriever(Path(temp) / "test.db")
            store.rebuild(DATA_DIR)
            results = store.search("Malaysia cultural heritage")
            self.assertTrue(all(row["review_status"] == "verified" for row in results))


if __name__ == "__main__":
    unittest.main()
