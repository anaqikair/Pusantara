from .paths import default_data_dir, default_db_path
from .retriever import KnowledgeRetriever


class KnowledgeManager:
    """Small public interface for building and searching Pusantara knowledge."""

    def __init__(self, db_path=None):
        self.retriever = KnowledgeRetriever(db_path or default_db_path())

    def build(self, data_dir=None):
        return self.retriever.rebuild(data_dir or default_data_dir())

    def search(self, question, limit=5, include_unverified=False):
        return self.retriever.search(
            question, limit=limit, include_unverified=include_unverified
        )

    def stats(self):
        return self.retriever.stats()
