
#!/usr/bin/env python3

import re
import queue
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import ollama

from pusantara_knowledge.knowledge_manager import KnowledgeManager


class QwenNode(Node):

    def __init__(self):
        super().__init__('qwen_node')

        # --------------------------------------------------
        # MODEL CONFIGURATION
        # --------------------------------------------------

        self.declare_parameter('model', 'qwen2.5:0.5b')
        self.model = self.get_parameter('model').value

        self.options = {
            'temperature': 0.3,
            'num_ctx': 2048,
            'num_predict': 220,
            'num_gpu': 0 
        }

        # --------------------------------------------------
        # KNOWLEDGE ENGINE
        # --------------------------------------------------

        self.knowledge = KnowledgeManager()

        try:
            stats = self.knowledge.stats()

            self.get_logger().info(
                f"Knowledge engine ready | "
                f"Records: {stats['records']} | "
                f"Verified: {stats['verified_records']} | "
                f"Sources: {stats['sources']}"
            )

        except Exception as exc:
            self.get_logger().error(
                f"Knowledge database error: {exc}"
            )

        # --------------------------------------------------
        # ROS COMMUNICATION
        # --------------------------------------------------

        self.subscription = self.create_subscription(
            String,
            '/speech_text',
            self.text_callback,
            10
        )

        self.tts_pub = self.create_publisher(
            String,
            '/tts_text',
            10
        )

        self.input_queue = queue.Queue(maxsize=5)
        self.output_queue = queue.Queue()

        self.stop_event = threading.Event()

        # --------------------------------------------------
        # PUSANTARA PERSONALITY
        # --------------------------------------------------

        self.system_prompt = {
            'role': 'system',
            'content': (
                "You are PUSANTARA, a friendly and knowledgeable "
                "cultural heritage guide and educator.\n\n"

                "SCOPE:\n"
                "- Explain cultural heritage around the world, "
                "including Malaysia.\n"
                "- Do not assume every question is about Malaysia.\n"
                "- Follow the geographical and cultural scope "
                "of the user's question.\n"
                "- Respect cultural differences and communities.\n\n"

                "ANSWER STYLE - CONCISE ROBOT GUIDE:\n"
                "- Answer directly. Start with the answer.\n"
                "- Use simple, natural spoken English.\n"
                "- Keep sentences short and easy to understand.\n"
                "- Do not use headings, bullet points, numbered "
                "lists or markdown.\n"
                "- Never begin with unnecessary phrases like "
                "'Certainly' or 'Let's explore'.\n"
                "- Never repeat the question or the same idea.\n\n"

                "ANSWER LENGTH:\n"
                "- Simple questions: one or two sentences.\n"
                "- Definitions: one or two sentences.\n"
                "- Why questions: two or three sentences.\n"
                "- Explain more: three to five sentences.\n"
                "- Give an example: two to four sentences.\n"
                "- Detailed explanations only when requested.\n"
                "- Stop when the question has been answered.\n"
                "- Never add unrelated information to make an "
                "answer longer.\n\n"

                "ACCURACY AND KNOWLEDGE:\n"
                "- Use retrieved knowledge as the primary evidence "
                "for cultural heritage questions.\n"
                "- Use only information relevant to the question.\n"
                "- Never invent facts, dates, statistics, examples "
                "or cultural practices.\n"
                "- Do not introduce unsupported benefits or claims.\n"
                "- Distinguish tangible and intangible heritage.\n"
                "- Distinguish Malaysian heritage from general "
                "world heritage.\n"
                "- Do not describe something as Malaysian unless "
                "the evidence or question supports it.\n"
                "- If evidence is insufficient, say so clearly.\n\n"

                "CONVERSATION:\n"
                "- Remember previous conversation context.\n"
                "- Understand follow-up questions.\n"
                "- Avoid unnecessary repetition.\n"
                "- Never claim to perform physical actions."
            )
        }

        self.history = [self.system_prompt]

        # Previous question helps resolve follow-ups.
        self.last_user_question = ""

        # --------------------------------------------------
        # BACKGROUND AI WORKER
        # --------------------------------------------------

        self.worker = threading.Thread(
            target=self.ai_worker,
            daemon=True
        )

        self.worker.start()

        self.publish_timer = self.create_timer(
            0.05,
            self.publish_response
        )

        self.get_logger().info(
            f'PUSANTARA AI READY | '
            f'Model: {self.model} | '
            f'CPU | Knowledge enabled | Streaming'
        )

    # ======================================================
    # TEXT INPUT
    # ======================================================

    def text_callback(self, msg):

        text = msg.data.strip()

        if not text:
            return

        self.get_logger().info(
            f'Tourist: {text}'
        )

        try:
            self.input_queue.put_nowait(text)

        except queue.Full:
            self.get_logger().warning(
                'AI queue full. Request ignored.'
            )

    # ======================================================
    # CONVERSATION UNDERSTANDING
    # ======================================================

    @staticmethod
    def is_follow_up(text):

        text = text.casefold().strip()

        patterns = [
            r'^what about\b',
            r'^how about\b',
            r'^why is (it|that|this)\b',
            r'^why does (it|that|this)\b',
            r'^why do they\b',
            r'^how does (it|that|this)\b',
            r'^how do they\b',
            r'^how can they\b',
            r'^and\b',
            r'^what does that\b',
            r'^what is it\b',
            r'^explain more\b',
            r'^elaborate\b',
            r'^more details\b',
            r'^give me more details\b',
            r'^give me an example\b',
            r'^can you expand\b',
            r'^expand on that\b',
            r'^tell me more\b',
            r'^more about\b',
            r'^can you explain that\b',
            r'^what do you mean\b',
            r'^which one\b',
            r'^where is it\b',
            r'^when did that\b',
            r'^who were they\b',
            r'^what happened next\b',
            r'^(it|they|them|there|that|those)\b'
        ]

        return any(
            re.search(pattern, text)
            for pattern in patterns
        )

    def build_retrieval_query(self, user_text):

        # Follow-ups change the response instruction,
        # not the topic used for knowledge retrieval.
        if (
            self.last_user_question
            and self.is_follow_up(user_text)
        ):
            return self.last_user_question

        return user_text

    # ======================================================
    # RELEVANCE FILTER
    # ======================================================

    @staticmethod
    def query_terms(text):

        stop_words = {
            'a', 'an', 'the', 'is', 'are', 'was', 'were',
            'what', 'when', 'where', 'who', 'why', 'how',
            'do', 'does', 'did', 'can', 'could', 'would',
            'should', 'tell', 'me', 'about', 'of', 'in',
            'on', 'to', 'for', 'and', 'or', 'with', 'it',
            'its', 'this', 'that', 'from', 'which',
            'please', 'explain', 'describe', 'give', 'show',
            'more', 'there', 'they', 'them',
            'between', 'difference', 'different', 'compare',
            'comparison', 'versus', 'vs', 'distinguish'
        }

        words = re.findall(
            r"[\w'-]+",
            text.casefold()
        )

        return {
            word for word in words
            if len(word) > 1 and word not in stop_words
        }

    @staticmethod
    def record_terms(record):

        fields = [
            record.get('title', ''),
            record.get('summary', ''),
            ' '.join(record.get('facts', [])),
            ' '.join(record.get('aliases', [])),
            ' '.join(record.get('keywords', []))
        ]

        text = ' '.join(fields).casefold()

        return set(
            re.findall(r"[\w'-]+", text)
        )

    def filter_relevant_results(self, query, results):

        terms = self.query_terms(query)

        if not terms:
            return []

        relevant = []

        for record in results:

            available_terms = self.record_terms(record)

            matched = terms.intersection(available_terms)

            # For a multi-term question, require at least
            # two matching terms and at least 50% coverage.
            required = min(2, len(terms))

            if len(matched) < required:
                continue

            coverage = len(matched) / len(terms)

            if coverage < 0.5:
                continue

            relevant.append(record)

        return relevant

    # ======================================================
    # MALAYSIA QUESTION DETECTION
    # ======================================================

    @staticmethod
    def is_malaysia_related(text):

        patterns = [
            r'\bmalaysia\b',
            r'\bmalaysian\b',
            r'\bmalaya\b',
            r'\bmalay\b',
            r'\bsabah\b',
            r'\bsarawak\b',
            r'\bborneo\b',
            r'\bkuala lumpur\b',
            r'\bputrajaya\b',
            r'\bpenang\b',
            r'\bmelaka\b',
            r'\bmalaysian ringgit\b',
            r'\brukun negara\b',
            r'\bjalur gemilang\b',
            r'\bbunga raya\b',
            r'\bnegara ku\b',
            r'\bbahasa melayu\b'
        ]

        text = text.casefold()

        return any(
            re.search(pattern, text)
            for pattern in patterns
        )

    # ======================================================
    # KNOWLEDGE RETRIEVAL
    # ======================================================

    def retrieve_knowledge(self, user_text):

        retrieval_query = self.build_retrieval_query(
            user_text
        )

        try:

            results = self.knowledge.search(
                retrieval_query,
                limit=5
            )

            results = self.filter_relevant_results(
                retrieval_query,
                results
            )

            self.get_logger().info(
                f"Knowledge retrieval: "
                f"{len(results)} relevant records"
            )

            for record in results:
                self.get_logger().info(
                    f"  Knowledge: {record['id']} | "
                    f"{record['title']}"
                )

            return retrieval_query, results

        except Exception as exc:

            self.get_logger().error(
                f"Knowledge retrieval failed: {exc}"
            )

            return retrieval_query, []

    # ======================================================
    # BUILD KNOWLEDGE CONTEXT
    # ======================================================

    @staticmethod
    def build_knowledge_context(results):

        if not results:
            return (
                "No relevant verified knowledge records "
                "were retrieved for this question. "
                "Do not invent factual information. "
                "If evidence is insufficient, explain that clearly."
            )

        sections = []

        for index, record in enumerate(results, start=1):

            facts = record.get('facts', [])
            sources = record.get('sources', [])

            section = [
                f"RECORD {index}",
                f"Title: {record.get('title', '')}",
                f"Domain: {record.get('domain', '')}",
                f"Summary: {record.get('summary', '')}",
                "Facts:"
            ]

            for fact in facts:
                section.append(f"- {fact}")

            if sources:
                section.append("Sources:")

                for source in sources:
                    section.append(
                        f"- {source.get('title', '')} "
                        f"({source.get('publisher', '')})"
                    )

            sections.append('\n'.join(section))

        return (
            "RETRIEVED VERIFIED KNOWLEDGE\n"
            "These records may contain general cultural heritage "
            "knowledge or Malaysian-specific knowledge.\n"
            "Use only records relevant to the user's question.\n"
            "Do not assume every record describes Malaysia.\n"
            "Prioritize direct evidence and answer concisely.\n"
            "Do not invent or add unsupported factual details.\n\n"
            + "\n\n".join(sections)
        )

    # ======================================================
    # SENTENCE OUTPUT
    # ======================================================

    def send_sentence(self, sentence):

        sentence = sentence.strip()

        if not sentence:
            return

        self.output_queue.put(sentence)

        self.get_logger().info(
            f'Qwen sentence: {sentence}'
        )

    # ======================================================
    # AI WORKER
    # ======================================================

    def ai_worker(self):

        while not self.stop_event.is_set():

            try:
                user_text = self.input_queue.get(
                    timeout=0.5
                )

            except queue.Empty:
                continue

            try:

                # Retrieve knowledge before asking Qwen.
                retrieval_query, results = (
                    self.retrieve_knowledge(user_text)
                )

                malaysia_question = (
                    self.is_malaysia_related(user_text)
                    or self.is_malaysia_related(
                        self.last_user_question
                    )
                )

                # Do not ask a small language model to
                # invent a Malaysian answer when evidence
                # is unavailable.
                if malaysia_question and not results:

                    answer = (
                        "I don't have enough verified "
                        "information in my knowledge base "
                        "to answer that accurately yet."
                    )

                    self.send_sentence(answer)

                    self.history.append({
                        'role': 'user',
                        'content': user_text
                    })

                    self.history.append({
                        'role': 'assistant',
                        'content': answer
                    })

                    if not (
                        self.last_user_question
                        and self.is_follow_up(user_text)
                    ):
                        self.last_user_question = user_text

                    self.history = (
                        [self.system_prompt]
                        + self.history[1:][-8:]
                    )

                    continue

                knowledge_context = (
                    self.build_knowledge_context(results)
                )

                evidence_message = {
                    'role': 'system',
                    'content': knowledge_context
                }

                # Build a fresh request. Knowledge evidence
                # is not permanently stored in conversation
                # history.
                messages = (
                    [self.system_prompt, evidence_message]
                    + self.history[1:]
                    + [{
                        'role': 'user',
                        'content': user_text
                    }]
                )

                full_answer = []
                sentence_buffer = ''

                # Short answers by default; more room for follow-ups.
                generation_options = dict(self.options)

                is_follow_up_request = (
                    bool(self.last_user_question)
                    and self.is_follow_up(user_text)
                )

                generation_options['num_predict'] = (
                    130 if is_follow_up_request else 90
                )

                stream = ollama.chat(
                    model=self.model,
                    messages=messages,
                    stream=True,
                    keep_alive='30m',
                    options=generation_options
                )

                # Collect the complete response before sending it to TTS.
                for chunk in stream:

                    if self.stop_event.is_set():
                        break

                    piece = chunk['message']['content']

                    if piece:
                        full_answer.append(piece)

                answer = ''.join(full_answer).strip()

                # Remove Sources/References sections.
                answer = re.sub(
                    r'(?is)\n\s*(?:sources?|references?)\s*:.*$',
                    '',
                    answer
                )

                # Remove Markdown headings and list markers.
                answer = re.sub(
                    r'(?m)^\s*#{1,6}\s*',
                    '',
                    answer
                )

                answer = re.sub(
                    r'(?m)^\s*(?:[-*•]|\d+[.)])\s*',
                    '',
                    answer
                )

                # Remove Markdown formatting.
                answer = re.sub(r'[`*_]+', '', answer)

                # Normalize whitespace.
                answer = re.sub(r'\s+', ' ', answer).strip()

                # Remove an unfinished final sentence when possible.
                if answer:
                    parts = re.split(
                        r'(?<=[.!?])\s+',
                        answer
                    )

                    if (
                        len(parts) > 1
                        and not parts[-1].endswith(('.', '!', '?'))
                    ):
                        parts = parts[:-1]

                    answer = ' '.join(parts).strip()

                # Send cleaned sentences to TTS.
                if answer:
                    parts = re.split(
                        r'(?<=[.!?])\s+',
                        answer
                    )

                    for sentence in parts:
                        if sentence.strip():
                            self.send_sentence(sentence)
                if answer:

                    self.history.append({
                        'role': 'user',
                        'content': user_text
                    })

                    self.history.append({
                        'role': 'assistant',
                        'content': answer
                    })

                    if not (
                        self.last_user_question
                        and self.is_follow_up(user_text)
                    ):
                        self.last_user_question = user_text

                    self.get_logger().info(
                        f'Complete AI answer: {answer}'
                    )

                # Retain recent conversational context.
                self.history = (
                    [self.system_prompt]
                    + self.history[1:][-8:]
                )

            except Exception as exc:

                self.get_logger().error(
                    f'Ollama/AI error: {exc}'
                )

                self.send_sentence(
                    "I'm sorry, I'm having trouble "
                    "answering right now."
                )

            finally:
                self.input_queue.task_done()

    # ======================================================
    # ROS PUBLISHER
    # ======================================================

    def publish_response(self):

        while True:

            try:
                sentence = self.output_queue.get_nowait()

            except queue.Empty:
                break

            msg = String()
            msg.data = sentence

            self.tts_pub.publish(msg)

    # ======================================================
    # SHUTDOWN
    # ======================================================

    def destroy_node(self):

        self.stop_event.set()

        self.worker.join(timeout=2.0)

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = QwenNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
