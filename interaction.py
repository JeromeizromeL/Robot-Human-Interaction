"""Offline simulator for a robot answering questions in a library lobby."""

import argparse
import sys
from pathlib import Path


OPENING = "May I help you find your way around the library?"
MENU = "Would you like the opening hours or directions to the reading room?"

# Each event yields the next state and the reply to display.
EXITS = {
    "stop": ("stopped", "Stopping now."),
    "no": ("declined", "No problem. I'll end our conversation."),
    "staff": ("handoff", "Please ask a librarian at the front desk."),
    "timeout": ("expired", "I'll end this session now."),
}
CONSENT = {"yes": ("request", MENU)}
REQUESTS = {
    "hours": ("answered", "The library is open daily from 9 am to 5 pm."),
    "directions": ("answered", "The reading room is to the left of the front desk."),
}
ACTIVE = {
    "consent": CONSENT,
    "retry_consent": CONSENT,
    "request": REQUESTS,
    "retry_request": REQUESTS,
}
UNCLEAR = {
    "consent": ("retry_consent", "I didn't catch that. " + OPENING),
    "request": ("retry_request", "I didn't catch that. " + MENU),
    "retry_consent": EXITS["staff"],
    "retry_request": EXITS["staff"],
}


def transition(state: str, event: str) -> tuple[str, str]:
    """Apply one simulated event. An invalid event never advances the session."""
    if state not in ACTIVE:
        raise ValueError("Session is closed. Start a new session to continue.")
    if event in EXITS:
        return EXITS[event]
    if event == "unclear":
        return UNCLEAR[state]
    if event not in ACTIVE[state]:
        raise ValueError(f"Choose one of {choices(state)}.")
    return ACTIVE[state][event]


def choices(state: str) -> str:
    return ", ".join([*ACTIVE[state], "unclear", *EXITS])


def replay(lines) -> str:
    """Play one scenario, checking optional expected states as it runs."""
    state = "consent"
    print(f"[{state}] {OPENING}")
    for number, line in enumerate(lines, 1):
        fields = line.partition("#")[0].lower().split()
        if not fields:
            continue
        if len(fields) > 2:
            raise ValueError(f"Line {number} needs an event and optional expected state.")
        event = fields[0]
        try:
            state, message = transition(state, event)
        except ValueError as exc:
            raise ValueError(f"Line {number} in {state}. {exc}") from exc
        print(f"{event} -> [{state}] {message}")
        if len(fields) == 2 and fields[1] != state:
            raise ValueError(f"Line {number} expected {fields[1]}, got {state}.")
    if state in ACTIVE:
        raise ValueError(f"Scenario ended early in {state}. Expected {choices(state)}.")
    return state


def interactive() -> None:
    state = "consent"
    print(f"[{state}] {OPENING}")
    while state in ACTIVE:
        try:
            event = input(f"({choices(state)}) > ").strip().lower()
        except EOFError:
            event = "timeout"
        except KeyboardInterrupt:
            event = "stop"
        try:
            state, message = transition(state, event)
        except ValueError as exc:
            print(exc)
            continue
        print(f"[{state}] {message}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", nargs="?", type=Path, help="UTF-8 event file")
    args = parser.parse_args()
    if args.scenario is None:
        interactive()
        return 0
    try:
        with args.scenario.open(encoding="utf-8") as lines:
            replay(lines)
    except (OSError, ValueError) as exc:
        print(f"Replay failed. {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
