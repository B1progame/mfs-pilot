"""Python results for tests/atc.rs. Run from anywhere: python gen_atc_traces.py"""
import dataclasses, json, random, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from mfs_pilot.atc import commbus, menu, policy
from mfs_pilot.ui import ocr

rnd = random.Random(7)
phrases = [p for g in policy.AtcGoal for p in policy.KEYWORDS[g][0] + policy.KEYWORDS[g][1]]

def noisy(s):
    c = list(s)
    for _ in range(rnd.randint(0, 3)):
        i = rnd.randrange(len(c))
        c[i:i + 1] = rnd.choice([[], ["l"], ["1"], [c[i], c[i]], ["rn"], [" "]])
    return "".join(c)

texts = ["Request Taxi", "Rollfreigabe anfordern!", "Zur\u00fcckschieben", "Stra\u00dfe 5\u20ac", "ATIS best\u00e4tigen",
         "Request taxi to parking", "Cancel IFR clearance", "Say again", "Contact Tower on 118.7",
         "Request touch and go", "Request full stop landing", "", "  ", "1234", "Roger, wilco"]
texts += [noisy(p) for p in phrases]
texts += [rnd.choice(["", "Cessna 172, ", "bitte "]) + noisy(rnd.choice(phrases)) + rnd.choice(["", " runway 26L", " (IFR)"])
          for _ in range(200)]
long = " ".join(rnd.choice(phrases) for _ in range(20))
scores = [{"text": t, "scores": [policy.score_option(t, g) for g in policy.AtcGoal]} for t in texts + [long]]
sims = [[a, b, ocr.similarity(a, b), ocr.partial_similarity(a, b)]
        for a, b in [(rnd.choice(phrases), rnd.choice(texts + [long])) for _ in range(300)] + [(long, long[::-1]), (long, noisy(long))]]

choices = []
for _ in range(150):
    opts = [menu.AtcOption(i + 1, noisy(rnd.choice(phrases))) for i in range(rnd.randint(1, 6))]
    g = rnd.choice(list(policy.AtcGoal))
    any_ = policy.choose_any(opts)
    ack = menu.pick_ack_option(opts, ocr.normalize)
    choices.append({"options": [[o.index, o.text] for o in opts], "goal": g.value,
                    "choose": policy.choose_option(opts, g), "strict": policy.choose_option(opts, g, fallback=False),
                    "any": None if any_ is None else [any_[0].value, any_[1]], "ack": None if ack is None else ack.index})

clear = ["Taxi to runway 26L via A, B, hold short of runway 26L",
         "runway two six left, taxi via alpha 1, bravo and hold short of charlie",
         "Rollen Sie zur Piste 08 rechts \u00fcber N, A3. Halten Sie vor Bahn 08R",
         "Climb and maintain 5,000 feet, squawk four five two one, contact departure 124.35",
         "Descend and maintain flight level 120, fly heading 270", "steigen auf 6000 Fu\u00df, Kurs 360",
         "Cleared for takeoff runway 27", "Cleared to land", "Line up and wait", "Startfreigabe erteilt",
         "Zur Landung freigegeben, Frequenz 118,75", "maintain 10000", "FL 80", "squawk 7777 ft", "",
         "altitude to 3.500 ft, transponder code is 1200", "via x-ray, whiskey 12 then D", "hold short, runway 4",
         "Taxi via B hold short B2", "warten vor, A", "heading 999 then 3000ft"]
words = list(policy.NATO) + list(policy.DIGIT_WORDS) + list(policy.SIDE_WORDS) + [
    "runway", "via", "hold", "short", "of", "squawk", "fl", "heading", "maintain", "feet", "124.5", "26", "A", "B2", ",", ".",
    "and", "cleared", "to", "land", "Piste", "\u00fcber"]
clear += [" ".join(rnd.choice(words) for _ in range(rnd.randint(2, 14))) for _ in range(400)]
clearances = [{**dataclasses.asdict(policy.parse_clearance(t)), "target": policy.parse_clearance(t).target_altitude_ft} for t in clear]

menus = []
for _ in range(120):
    items, x, y = [], rnd.randint(0, 400), rnd.randint(0, 400)
    for n in range(1, rnd.randint(2, 8)):
        yy = y + n * 30 + rnd.randint(-3, 3)
        word = noisy(rnd.choice(phrases))
        sep = rnd.choice([". ", ") ", ": ", " - ", " "])
        if rnd.random() < 0.3:
            items.append((f"{n}.", (x, yy, x + 20, yy + 20), 0.9))
            items.append((word, (x + 30, yy + rnd.randint(-4, 4), x + 200, yy + 20), 0.9))
        else:
            items.append((f"{n}{sep}{word}", (x + rnd.randint(-5, 5), yy, x + 220, yy + 20), 0.8))
    if rnd.random() < 0.3:
        items.append(("Altitude 3000", (rnd.randint(0, 900), rnd.randint(0, 900), 950, 930), 0.5))
    if rnd.random() < 0.1:
        items.append(("1. Exit\n2. Request taxi", (600, 600, 700, 660), 0.5))
    rnd.shuffle(items)
    it = [ocr.OcrItem(*i) for i in items]
    menus.append({"items": items, "rows": ocr.group_rows(it), "options": [[o.index, o.text] for o in menu.parse_options(it)],
                  "region": menu.detect_region(it)})

base = {"schema": commbus.SCHEMA, "v": 1, "seq": 3, "session": "s", "kind": "atc",
        "options": [{"text": "Request taxi", "active": True, "menu_number": 1}, {"text": "x", "active": False, "menu_number": 2},
                    {"text": "y", "active": True}]}
variants = [base, {**base, "v": 2}, {**base, "v": True}, {**base, "seq": -1}, {**base, "seq": 1.5}, {**base, "session": 4},
            {**base, "kind": "nope"}, {**base, "kind": "choose_ack"}, {**base, "options": {}}, {**base, "options": [{}]},
            {**base, "options": [{"text": "a", "active": True, "menu_number": 11}]}, {**base, "options": base["options"] * 11}, [1]]
payloads = [json.dumps(v) for v in variants] + ["{", "NaN", json.dumps(base) + "\0\0"]
results = []
for p in payloads:
    try:
        commbus.parse_payload(p.encode())
        results.append([p, None])
    except commbus.PayloadError as e:
        results.append([p, str(e)])

Path(__file__).with_name("atc_traces.json").write_text(json.dumps(
    {"scores": scores, "sims": sims, "choices": choices, "clearances": clearances, "menus": menus, "payloads": results},
    ensure_ascii=True, separators=(",", ":")), encoding="utf-8")
