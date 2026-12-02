"""Language selection and the demo's fixed announcements."""

import re
import unicodedata


MESSAGES = {
    "ja": {
        "greeting": "こんにちは、Go2です。ご案内できるのは、{names}です。どこへ行きましょうか？",
        "list": "{names}へご案内できます。どこへ行きましょうか？",
        "confirm": "{name}へご案内してもよろしいですか？",
        "retry": "うまくお返事できませんでした。もう一度お話しいただけますか？",
        "unheard": "聞き取れませんでした。もう一度お話しください。",
        "canceled": "行き先の確認を取り消しました。",
        "confirm_failed": "行き先を確認できませんでした。どこへ行きたいか、教えてください。",
        "accepted": "{name}への案内を依頼しました。",
        "rejected": "行き先を送れませんでした。もう一度、行きたい場所を教えてください。",
        "unknown": "送信結果を確認できませんでした。その場でお待ちください。",
    },
    "zh": {
        "greeting": "你好，我是Go2。我可以带你去{names}。你想去哪里？",
        "list": "我可以带你去{names}。你想去哪里？",
        "confirm": "请确认，要我带你去{name}吗？",
        "retry": "刚才没能回答你的问题。可以再说一遍吗？",
        "unheard": "我没有听清，请再说一遍。",
        "canceled": "已经取消本次目的地确认。",
        "confirm_failed": "我没有确认到目的地。请告诉我你想去哪儿。",
        "accepted": "已提交去{name}的引导请求。",
        "rejected": "目的地提交失败。请再告诉我你想去哪里。",
        "unknown": "暂时无法确认提交结果，请原地等候。",
    },
    "en": {
        "greeting": "Hello, I’m Go2. I can guide you to {names}. Where would you like to go?",
        "list": "I can guide you to {names}. Where would you like to go?",
        "confirm": "May I guide you to {name}?",
        "retry": "I couldn't answer that. Could you say it again?",
        "unheard": "I didn't catch that. Please say it again.",
        "canceled": "I've canceled the destination confirmation.",
        "confirm_failed": "I couldn't confirm the destination. Where would you like to go?",
        "accepted": "I've submitted the guidance request for {name}.",
        "rejected": "I couldn't submit the destination. Where would you like to go?",
        "unknown": "I couldn't check whether the request went through. Please wait here.",
    },
}


def reply_language(text: str, previous: str = "ja") -> str:
    # A destination label or a single letter carries no language preference.
    text = re.sub(
        r"(?:地点|地點)\s*[a-z0-9]+|\bgo2\b", "", unicodedata.normalize("NFKC", text), flags=re.IGNORECASE,
    )
    if re.search(r"[\u3041-\u30fa]", text) or text.strip(" 。,.!?！？") in {"了解", "確認", "案内"}:
        return "ja"
    if re.search(r"[\u3400-\u9fff]", text):
        return "zh"
    if re.search(r"[a-z]{2,}", text, flags=re.IGNORECASE):
        return "en"
    return previous


def destination_name(language: str, name: str, destination_id: str) -> str:
    if language == "en" and name == f"地点{destination_id}":
        return f"Location {destination_id}"
    return name
