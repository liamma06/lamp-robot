"""
Simple words -> commands, right away and without the AI. understand() returns None if it doesn't know.
New gestures and new things to look at work by name, without adding them here.
"""
import re

from poses import GESTURES

STEP = 0.2  # how much "brighter" or "warmer" changes


def light(name, change):
    """a change from what it is now"""
    return lambda state: ["light", {name: round(min(1, max(0, state[name] + change)), 2)}]


PHRASES = {
    "brighter": light("brightness", STEP),
    "dimmer": light("brightness", -STEP),
    "warmer": light("warmth", STEP),
    "cooler": light("warmth", -STEP),
    "warm light": ["light", {"warmth": 1}],
    "cool light": ["light", {"warmth": 0}],
    "look left": ["look", {"left": 40}],
    "look right": ["look", {"left": -40}],
    "look up": ["look", {"up": 25}],
    "look down": ["look", {"up": -40}],
    "wake up": ["wake", {}],
    "go to sleep": ["sleep", {}],
    "sleep": ["sleep", {}],
}


def understand(text: str, state: dict) -> list | None:
    """"look left and nod" -> two commands. state = Actions.state()"""
    commands = []
    for part in re.split(r",|\band\b|\bthen\b", text.lower()):
        part = part.strip(" .!?")
        if not part:
            continue
        look = re.fullmatch(r"(?:look at|light) (?:the |my )?(.+)", part)
        if part in PHRASES:
            command = PHRASES[part]
            if callable(command):
                command = command(state)
                state = {**state, **command[1]}  # so "brighter and brighter" adds up
        elif part in GESTURES:
            command = ["gesture", {"name": part}]
        elif look and look[1] in state["targets"]:
            command = ["look", {"at": look[1]}]
        else:
            return None
        commands.append(command)
    return commands or None
