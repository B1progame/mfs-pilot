"""Python results for tests/career.rs. Run from anywhere: python gen_career_traces.py"""
import json, random, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from mfs_pilot.career import ui
from mfs_pilot.ui.ocr import OcrItem

rnd = random.Random(11)
parts = ["45.230 cr", "1,234,000 credits", "$ 5,000", "\u20ac12.50", "1.234,56 EUR", "cr. 900", "12,5 cr", "3 500 Kredits",
         "1h 30", "2 std", "45 min", "1:25", "90 Minuten", "120 nm", "12,5 NM", "200 km", "35 mi", "0 nm",
         "Total", "Reward", "Gesamt", "Rating", "Grade: B", "Note A", "Score 95", "S", "C", "Bewertung", "rank S+",
         "Cargo", "EDDF", "Accept", "Cr", "h", "12", "1.234.567", ".", "Sort by", "Filter"]
parts += [a for v in ui.SCREEN_ANCHORS.values() for a in v]
texts = parts + [" ".join(rnd.choice(parts) for _ in range(rnd.randint(2, 5))) for _ in range(400)]
texts += ["\n".join(rnd.choice(parts) + " " + rnd.choice(parts) for _ in range(3)) for _ in range(60)]
text_results = [{"t": t, "money": ui.parse_money(t), "all": ui.parse_all_money(t), "min": ui.parse_minutes(t),
                 "nm": ui.parse_distance_nm(t), "num": ui.parse_number(t), "dec": ui.parse_number(t, "decimal"),
                 "reward": ui.parse_reward(t), "grade": ui.parse_grade(t)} for t in texts]

screens = []
for k in range(160):
    pool = ui.SCREEN_ANCHORS[rnd.choice(list(ui.SCREEN_ANCHORS))] if k % 2 else parts
    items = [(rnd.choice(pool) if rnd.random() < 0.6 else rnd.choice(parts),
              (x := rnd.randint(0, 1500), y := rnd.randint(0, 900), x + rnd.randint(20, 200), y + rnd.randint(14, 30)), 0.9)
             for _ in range(rnd.randint(1, 9))]
    it = [OcrItem(*i) for i in items]
    screens.append({"items": items, "screen": ui.recognise_items(it).value, "hint": ui.recognise_items(it, True).value,
                    "reward": ui.parse_reward(it), "grade": ui.parse_grade(it),
                    "cards": [[c.text, c.pay, c.minutes, c.distance_nm, list(c.center), c.pay_per_hour, c.estimated_time]
                              for c in ui.rank_contracts(it)]})
now = [0.0]
dog = ui.Watchdog(timeout=10, max_escapes=3, clock=lambda: now[0])
watch = []
for _ in range(300):
    now[0] += rnd.choice([1, 4, 11])
    s = ui.ScreenId.LOADING if rnd.random() < 0.95 else ui.ScreenId.RESULTS
    watch.append([s.value, now[0], dog.update(s)])
Path(__file__).with_name("career_traces.json").write_text(
    json.dumps({"texts": text_results, "screens": screens, "watch": watch}, separators=(",", ":")), encoding="utf-8")
