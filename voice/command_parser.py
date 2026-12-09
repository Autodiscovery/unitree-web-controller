"""
Deterministic voice command parser for Unitree humanoids (G1, H2, H2-X, R1).

Covers all 13 required commands + safety confirmation + natural aliases +
spoken numbers + common ASR homophones:
  1. stop
  2. move forward x steps
  3. turn right [x degrees]
  4. turn left [x degrees]
  5. move back [x steps]
  6. start mission [name/id]
  7. pause mission
  8. continue mission
  9. place waypoint [name]
 10. go to waypoint x
 11. say hello (wave)
 12. get up
 13. lie down
"""

import re
import time
from dataclasses import dataclass, field
from typing import Dict, Optional


NUMBER_WORDS: Dict[str, int] = {
    "zero": 0,
    "one": 1,
    "won": 1,
    "a": 1,
    "an": 1,
    "two": 2,
    "to": 2,
    "too": 2,
    "three": 3,
    "tree": 3,
    "four": 4,
    "for": 4,
    "five": 5,
    "six": 6,
    "seven": 7,
    "eight": 8,
    "ate": 8,
    "nine": 9,
    "ten": 10,
    "eleven": 11,
    "twelve": 12,
    "thirteen": 13,
    "fourteen": 14,
    "fifteen": 15,
    "sixteen": 16,
    "seventeen": 17,
    "eighteen": 18,
    "nineteen": 19,
    "twenty": 20,
    "thirty": 30,
    "forty": 40,
    "forty five": 45,
    "sixty": 60,
    "ninety": 90,
    "one eighty": 180,
}

# Hotwords boosted during sherpa-onnx modified_beam_search decoding
VOICE_HOTWORDS = [
    "stop :3.5",
    "emergency stop :3.0",
    "robot :3.0",
    "move forward :2.5",
    "walk forward :2.0",
    "move back :2.5",
    "move backward :2.5",
    "turn right :2.5",
    "turn left :2.5",
    "steps :2.5",
    "step :2.0",
    "start mission :2.8",
    "pause mission :2.8",
    "continue mission :2.8",
    "resume mission :2.5",
    "place waypoint :2.8",
    "drop waypoint :2.5",
    "go to waypoint :2.8",
    "waypoint :2.8",
    "say hello :2.5",
    "wave :2.0",
    "get up :2.5",
    "stand up :2.5",
    "lie down :2.5",
    "confirm lie down :2.5",
    "follow me :3.0",
    "start following :2.6",
    "come with me :2.5",
    "stop following :2.8",
    "one :1.5",
    "two :1.5",
    "three :1.5",
    "four :1.5",
    "five :1.5",
    "six :1.5",
    "seven :1.5",
    "eight :1.5",
    "nine :1.5",
    "ten :1.5",
]


@dataclass
class VoiceIntent:
    action: str
    params: Dict = field(default_factory=dict)
    raw_text: str = ""
    normalized_text: str = ""
    confidence: float = 1.0
    priority: int = 1  # 0 = emergency stop
    timestamp: float = field(default_factory=time.time)

    def to_dict(self) -> Dict:
        return {
            "action": self.action,
            "params": self.params,
            "raw_text": self.raw_text,
            "normalized_text": self.normalized_text,
            "confidence": self.confidence,
            "priority": self.priority,
            "timestamp": self.timestamp,
        }


def normalize_transcript(text: str) -> str:
    """Clean ASR output and repair common robotics homophones."""
    s = (text or "").lower().strip()
    s = re.sub(r"[^a-z0-9\s\-]", " ", s)
    s = s.replace("-", " ")
    s = re.sub(r"\s+", " ", s).strip()

    # Common ASR confusions for waypoint / mission / directions
    replacements = [
        (r"\bway\s+points?\b", "waypoint"),
        (r"\bwait\s+points?\b", "waypoint"),
        (r"\bpay\s*points?\b", "waypoint"),
        (r"\bweight\s+points?\b", "waypoint"),
        (r"\bplay\s+point\b", "waypoint"),
        (r"\bwaypoints\b", "waypoint"),
        (r"\bforwards\b", "forward"),
        (r"\bbackwards\b", "backward"),
        (r"\blay\s+down\b", "lie down"),
        (r"\blight\s+down\b", "lie down"),
        (r"\bhigh\s+unitree\b", "hey unitree"),
        (r"\bhey\s+unit\s+tree\b", "hey unitree"),
        (r"\bunit\s+tree\b", "unitree"),
    ]
    for pat, repl in replacements:
        s = re.sub(pat, repl, s)
    return s.strip()


def parse_number_token(token: Optional[str]) -> Optional[int]:
    if not token:
        return None
    t = token.strip().lower()
    if t.isdigit():
        return int(t)
    if t in NUMBER_WORDS:
        return NUMBER_WORDS[t]
    # Handle compound e.g. "forty five"
    parts = t.split()
    if len(parts) == 2 and parts[0] in NUMBER_WORDS and parts[1] in NUMBER_WORDS:
        return NUMBER_WORDS[parts[0]] + NUMBER_WORDS[parts[1]]
    return None


def strip_wake_prefix(text: str, wake_words=("robot", "hey robot", "hey unitree", "unitree")) -> str:
    s = text.strip()
    for ww in sorted(wake_words, key=len, reverse=True):
        ww_clean = ww.strip().lower()
        if not ww_clean:
            continue
        if s == ww_clean:
            return ""
        if s.startswith(ww_clean + " "):
            return s[len(ww_clean):].strip()
    return s


def contains_stop_keyword(text: str) -> bool:
    """Ultra-fast check for partial ASR tokens during streaming."""
    s = normalize_transcript(text)
    if not s:
        return False
    return bool(re.search(r"\b(stop|halt|freeze)\b", s))


def parse_voice_command(raw_text: str, extra_wake_words=()) -> Optional[VoiceIntent]:
    """
    Parse a spoken English utterance into a structured VoiceIntent, or None
    if the utterance does not match any supported command.
    """
    norm = normalize_transcript(raw_text)
    if not norm:
        return None

    # Strip optional wake word prefix if spoken in one breath (e.g. "robot turn left")
    all_wakes = tuple(["robot", "hey robot", "hey unitree", "unitree"] + list(extra_wake_words or []))
    cmd = strip_wake_prefix(norm, wake_words=all_wakes)
    if not cmd:
        return None

    # --- 14b. STOP FOLLOWING (specific stop before generic stop) ---
    if re.search(r"\b(stop\s+follow(?:ing)?|unfollow|stay\s+here)\b", cmd):
        return VoiceIntent(
            action="stop_follow",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
            priority=0,
        )

    # --- 1. STOP (highest priority, always matched first) ---
    if re.search(r"\b(emergency\s+stop|stop|halt|freeze)\b", cmd):
        return VoiceIntent(
            action="stop",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
            priority=0,
        )

    # --- 14a. FOLLOW ME ---
    if re.search(r"\b(follow\s+me|start\s+following|come\s+with\s+me|follow\s+behind\s+me)\b", cmd):
        return VoiceIntent(
            action="follow_me",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- Confirmation for safety-gated commands (e.g. "confirm lie down") ---
    if re.match(r"^(confirm|yes)(\s+lie\s+down)?$", cmd):
        return VoiceIntent(
            action="confirm",
            params={"target": "lie_down" if "lie down" in cmd else "any"},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 2. MOVE FORWARD X STEPS ---
    m = re.search(
        r"\b(?:move|walk|go|step)\s+forward(?:\s+([a-z0-9]+))?(?:\s+steps?)?\b",
        cmd,
    )
    if not m:
        m = re.search(r"\bforward\s+([a-z0-9]+)\s+steps?\b", cmd)
    if m:
        num = parse_number_token(m.group(1)) if m.lastindex else None
        steps = max(1, min(10, num if num is not None else 1))
        return VoiceIntent(
            action="move_forward",
            params={"steps": steps},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 5. MOVE BACK [X STEPS] ---
    m = re.search(
        r"\b(?:move|walk|go|step)\s+(?:back|backward)(?:\s+([a-z0-9]+))?(?:\s+steps?)?\b",
        cmd,
    )
    if not m:
        m = re.search(r"\b(?:back|backward)\s+([a-z0-9]+)\s+steps?\b", cmd)
    if m:
        num = parse_number_token(m.group(1)) if m.lastindex else None
        steps = max(1, min(5, num if num is not None else 1))
        return VoiceIntent(
            action="move_back",
            params={"steps": steps},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 3. TURN RIGHT ---
    m = re.search(
        r"\b(?:turn|rotate)\s+right(?:\s+(?:by\s+)?([a-z0-9]+(?:\s+(?!degrees?\b)[a-z0-9]+)?))?(?:\s+degrees?)?\b",
        cmd,
    )
    if m:
        ang = parse_number_token(m.group(1)) if m.group(1) else None
        angle_deg = float(max(15, min(180, ang))) if ang is not None and ang >= 10 else 90.0
        return VoiceIntent(
            action="turn_right",
            params={"angle_deg": angle_deg},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 4. TURN LEFT ---
    m = re.search(
        r"\b(?:turn|rotate)\s+left(?:\s+(?:by\s+)?([a-z0-9]+(?:\s+(?!degrees?\b)[a-z0-9]+)?))?(?:\s+degrees?)?\b",
        cmd,
    )
    if m:
        ang = parse_number_token(m.group(1)) if m.group(1) else None
        angle_deg = float(max(15, min(180, ang))) if ang is not None and ang >= 10 else 90.0
        return VoiceIntent(
            action="turn_left",
            params={"angle_deg": angle_deg},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 6. START MISSION ---
    m = re.search(r"\b(?:start|run|begin)\s+(?:the\s+)?mission(?:\s+(.+))?$", cmd)
    if m:
        ref = (m.group(1) or "").strip() or None
        if ref:
            num = parse_number_token(ref)
            if num is not None:
                ref = str(num)
        return VoiceIntent(
            action="start_mission",
            params={"mission_ref": ref},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 7. PAUSE MISSION ---
    if re.search(r"\b(?:pause|hold)\s+(?:the\s+)?mission\b", cmd) or cmd == "pause":
        return VoiceIntent(
            action="pause_mission",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 8. CONTINUE MISSION ---
    if re.search(r"\b(?:continue|resume)\s+(?:the\s+)?mission\b", cmd) or cmd in ("continue", "resume"):
        return VoiceIntent(
            action="continue_mission",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 9. PLACE WAYPOINT ---
    m = re.search(r"\b(?:place|drop|save|add|mark|set)\s+(?:a\s+)?waypoint(?:\s+(.+))?$", cmd)
    if m:
        wp_name = (m.group(1) or "").strip() or None
        return VoiceIntent(
            action="place_waypoint",
            params={"name": wp_name},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 10. GO TO WAYPOINT X ---
    m = re.search(r"\b(?:go\s+to|navigate\s+to|move\s+to|visit)\s+(?:waypoint|point)\s+(.+)$", cmd)
    if m:
        ref_raw = m.group(1).strip()
        num = parse_number_token(ref_raw)
        wp_ref = str(num) if num is not None else ref_raw
        return VoiceIntent(
            action="goto_waypoint",
            params={"wp_ref": wp_ref},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 11. SAY HELLO (WAVE) ---
    if re.search(r"\b(say\s+hello|say\s+hi|wave\s+hello|wave\s+hand|wave|greet)\b", cmd) or cmd == "hello":
        return VoiceIntent(
            action="say_hello",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 12. GET UP ---
    if re.search(r"\b(get\s+up|stand\s+up|rise\s+up)\b", cmd):
        return VoiceIntent(
            action="get_up",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    # --- 13. LIE DOWN ---
    if re.search(r"\b(lie\s+down|sit\s+down)\b", cmd):
        return VoiceIntent(
            action="lie_down",
            params={},
            raw_text=raw_text,
            normalized_text=cmd,
        )

    return None
