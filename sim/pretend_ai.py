"""
What an AI could answer, written by hand. There is no AI here yet: it only shows how the commands combine.
The real one will get the sentence and Actions.state(), and answer with a list like these.
"""
REPLIES = {
    "I'm tired of studying": [
        ["light", {"brightness": 0.3, "warmth": 1}], ["look", {"at": "me"}], ["gesture", {"name": "nod"}]],
    "What's going on outside?": [
        ["light", {"brightness": 0.15}], ["look", {"at": "window"}]],
    "Should I text him back?": [
        ["look", {"at": "me"}], ["gesture", {"name": "shake"}]],
    "Mum, is dinner ready?": [
        ["do_nothing", {}]],
    "Okay, back to work": [
        ["gesture", {"name": "nod"}], ["light", {"brightness": 0.9, "warmth": 0.2}], ["look", {"at": "desk"}]],
    "Good night": [
        ["light", {"brightness": 0.2, "warmth": 1}], ["look", {"at": "me"}], ["gesture", {"name": "nod"}], ["sleep", {}]],
}


def answer(text: str) -> list | None:
    key = text.lower().strip(" .!?")
    return {k.lower().strip(" .!?"): v for k, v in REPLIES.items()}.get(key)
