
"""Lightweight multi-domain routing for Malaysian knowledge questions."""

import re


DOMAIN_TERMS = {
    "malaysia_fundamentals": [
        "malaysia", "malaysian", "country", "states",
        "capital", "geography", "population", "borders",
        "peninsular malaysia", "east malaysia"
    ],

    "cultural_heritage": [
        "culture", "cultural heritage", "heritage",
        "tangible heritage", "intangible heritage",
        "preservation", "traditional culture"
    ],

    "people_and_communities": [
        "people", "community", "communities",
        "ethnic groups", "indigenous", "orang asli",
        "orang ulu", "bumiputera", "multicultural",
        "languages", "religion"
    ],

    "history": [
        "history", "historical", "independence",
        "merdeka", "sultanate", "colonial",
        "formation of malaysia", "1957", "1963",
        "malacca sultanate"
    ],

    "traditions_and_customs": [
        "tradition", "traditional", "custom",
        "customs", "etiquette", "ceremony",
        "wedding", "greetings", "social practices"
    ],

    "arts_and_craftsmanship": [
        "batik", "songket", "silat", "craft",
        "handicraft", "dance", "music", "theatre",
        "wayang kulit", "traditional instruments"
    ],

    "food_and_cuisine": [
        "food", "cuisine", "dish", "dishes",
        "nasi lemak", "rendang", "satay",
        "roti canai", "laksa", "ingredients",
        "street food", "malaysian food"
    ],

    "festivals": [
        "festival", "celebration", "hari raya",
        "deepavali", "diwali", "gawai", "kaamatan",
        "chinese new year", "wesak", "thaipusam",
        "christmas"
    ],

    "places_and_tourism": [
        "visit", "tourist", "tourism", "attraction",
        "travel", "destination", "melaka",
        "george town", "penang", "kuala lumpur",
        "sabah", "sarawak", "unesco"
    ],

    "national_identity": [
        "flag", "jalur gemilang", "rukun negara",
        "national anthem", "negara ku",
        "national identity", "national symbols",
        "national unity"
    ],

    "nature_and_environment": [
        "rainforest", "wildlife", "mountain",
        "national park", "biodiversity",
        "orangutan", "tiger", "coral reef",
        "environment", "conservation", "island"
    ],

    "modern_malaysia": [
        "technology", "robotics", "innovation",
        "education", "economy", "industry",
        "development", "modern malaysia",
        "infrastructure", "transport"
    ],

    "international_relations": [
        "international", "asean", "diplomacy",
        "foreign relations", "international relations",
        "global", "trade relations"
    ],

    "daily_life": [
        "daily life", "lifestyle", "living",
        "everyday life", "social life",
        "school life", "work culture"
    ],

    "achievements": [
        "achievement", "achievements",
        "inventor", "invention", "innovation",
        "notable people", "famous malaysians",
        "records", "accomplishments"
    ],
}


def normalize(text):
    return re.sub(
        r"\s+", " ", str(text).casefold()
    ).strip()


def suggest_domains(question, limit=None):
    """
    Return matching domains ordered by relevance.

    Multiple domains can be returned because one question
    may involve several connected aspects of Malaysia.
    """

    text = normalize(question)
    matches = []

    for domain, terms in DOMAIN_TERMS.items():
        score = 0

        for term in terms:
            term = normalize(term)

            if not term:
                continue

            pattern = r"(?<!\w)" + re.escape(term) + r"(?!\w)"

            if re.search(pattern, text):
                # Longer phrases carry more information.
                score += len(term.split()) * 2

        if score > 0:
            matches.append((domain, score))

    matches.sort(
        key=lambda result: result[1],
        reverse=True
    )

    domains = [domain for domain, score in matches]

    if limit is not None:
        domains = domains[:max(0, int(limit))]

    return domains
