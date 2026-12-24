"""Python results for tests/ui.rs. Run from anywhere: python gen_mission_traces.py"""
import json, random, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from mfs_pilot.ui import mission

rnd = random.Random(3)
words = ["Press", "[Enter]", "to", "welcome", "passengers", "announce", "takeoff", "via", "radio", "intercom", "Hold",
         "ALT+N", "skip", "Climb", "and", "maintain", "8,000", "ft", "Reach", "8000ft", "descend", "3.500", "feet",
         "acknowledge", "hand-off", "contact", "12000", "Pressure", "|",
         "Reach12000ft", "Climbto8,0o0ft", "Steigen", "Sie", "auf", "9000", "Fuß"]
texts = [" ".join(rnd.choice(words) for _ in range(rnd.randint(1, 12))) for _ in range(400)]
trace = []
log: list = []
now = [0.0]
feed = [None]
w = mission.MissionWatcher(read=lambda: feed[0], enter=lambda: log.append("enter"), other=lambda: log.append("other"),
                           fallback=lambda: log.append("fallback"), alarm=lambda t: log.append("alarm on" if t else "alarm off"))
prompt = "Press Enter to announce takeoff via radio"
for _ in range(300):
    now[0] += rnd.choice([1, 3, 9, 31])
    feed[0] = rnd.choice([prompt] * 8 + ["Press Enter to welcome passengers", "Climb and maintain 5000 ft", None,
                                          "Reach8000ft Climb and maintain 9000 ft", "Reach8000ft",
                                          prompt + " Press to informpassengers via intercom",
                                          "Press to informpassengers via intercom", prompt + " | YOU Denver Center"])
    log.clear()
    w.check(now[0])
    trace.append({"now": now[0], "text": feed[0], "calls": list(log), "pending": w.pending, "tries": w.tries,
                  "alt": w.altitude_ft})
Path(__file__).with_name("mission_traces.json").write_text(json.dumps(
    {"texts": [[t, mission.wants_enter(t), mission.assigned_altitude(t)] for t in texts], "watch": trace},
    separators=(",", ":")), encoding="utf-8")
