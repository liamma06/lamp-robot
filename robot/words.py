"""Simple words -> commands, right away and without the AI. understand() returns None if it doesn't know."""
import re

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
    "look at me": ["look", {"at": "me"}],
    "look at the desk": ["look", {"at": "desk"}],
    "light my desk": ["look", {"at": "desk"}],
    "look at the window": ["look", {"at": "window"}],
    "look left": ["look", {"left": 40}],
    "look right": ["look", {"left": -40}],
    "look up": ["look", {"up": 25}],
    "look down": ["look", {"up": -40}],
    "nod": ["gesture", {"name": "nod"}],
    "shake": ["gesture", {"name": "shake"}],
    "wake up": ["look", {"at": "desk"}],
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
        if part not in PHRASES:
            return None
        command = PHRASES[part]
        if callable(command):
            command = command(state)
            state = {**state, **command[1]}  # so "brighter and brighter" adds up
        commands.append(command)
    return commands or None
