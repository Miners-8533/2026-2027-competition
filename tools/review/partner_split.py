"""Split an alliance's hive tips between our robot and its partner, from the human salvo review.

The review (analyze_scores.py) says how many pollen WE scored in the up cell, clip by clip. The fused match records say
when our alliance's hive tipped. A cell empties when it tips, so between two tips the pollen we scored are a ledger for
that one tip; whatever the tip still needed came from the partner.

Model (rules/field-elements.md in the BIOBUZZ notes, the official hive calibration): a cell tips at 8 pollen; the cell
that is up at the start holds 3 nectar and tips at 3 pollen. Checked against this event in the report (section "Does 8 hold").

Per tip
  ours         pollen we scored in that cell since it came up (salvo start before the tip starts moving)
  partner_min  max(0, needed - ours): the least the partner must have added. It is a minimum: the partner's last salvo can
               overshoot, and pollen of theirs in a cell we filled anyway is not visible here.
  kind         8533 alone (ours >= needed) / shared, 8533 shot last (our scoring salvo started <= LAST_S before the tip) /
               shared, partner shot last / partner alone (ours = 0)
Per match
  tip-equivalents  sum of min(ours, needed) / needed (ours) and partner_min / needed (partner)
  solo             tips our scored pollen would have made with nobody else shooting (same salvos, same order; pollen over
                   the threshold in the tipping salvo are lost with the tip)
  points           FiM points per robot: tips by tip-equivalents, pollen left in the cell, LEAVE and park per station;
                   garden, penalties and tips FiM counts beyond our tip list stay unassigned

  python tools/review/partner_split.py --event "Novi Qualifier 2026"
Reads  robot-logs/events/<event>/review/{clips,salvos}.csv, video/<label>_fused.json, video/fim_scores.json
Writes robot-logs/events/<event>/review/partner_split.md, tip_ledger.csv, match_split.csv, partner_split.png,
       and review/dash/{tip_ledger,match_split}.csv, the two tables as the dashboard reads them
"""
import argparse, csv, json
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = Path(__file__).resolve().parent.parent.parent
T_FULL, T_FIRST = 8, 3      # pollen to tip a cell; the first cell of the match already holds 3 nectar
LAST_S = 3.5                # a tip that starts moving within this of our scoring salvo's start: we shot last
SB_LEAD = 1.3               # a tip known only from the scoreboard: taken to start this long before the counter rose
KINDS = ["8533 alone", "shared, 8533 shot last", "shared, partner shot last", "partner alone"]


def load_shots(rdir, match):
    """Our scored pollen as (clip_s, scored, clip id, time of the clip's last salvo when the notes give no split) per salvo, from the review; plus down-cell salvos, launched."""
    clips = {c["clip"]: c for c in csv.DictReader(open(rdir / "clips.csv", encoding="utf-8")) if c["match"] == match}
    by = defaultdict(list)
    for s in csv.DictReader(open(rdir / "salvos.csv", encoding="utf-8")):
        if s["match"] == match:
            by[s["clip"]].append(s)
    shots, down, launched = [], [], 0
    for cid, ss in by.items():
        c = clips[cid]
        if c["excluded"] == "1":
            continue
        S, L = int(c["scored"]), int(c["launched"])
        launched += L
        for s in ss:
            if s["into_down_cell"] == "1":
                down.append((float(s["clip_s"]), cid))
        live = [s for s in ss if s["empty"] != "1" and s["into_down_cell"] != "1"]
        if not live:
            continue
        if all(s["ps_scored"] != "" for s in live):
            per = [(s, int(float(s["ps_scored"]))) for s in live]
        elif S == L and all(s["ps_launched"] != "" for s in live):
            per = [(s, int(float(s["ps_launched"]))) for s in live]     # every ball scored: the launched split is the scored split
        else:
            per = None
        if per and sum(n for _, n in per) == S:
            shots += [(float(s["clip_s"]), n, cid, None) for s, n in per]
        else:
            shots.append((float(live[0]["clip_s"]), S, cid, float(live[-1]["clip_s"])))   # no split in the notes: all at the first salvo
    return sorted(shots), sorted(down), launched


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--event", default="Novi Qualifier 2026")
    a = ap.parse_args()
    edir = REPO / "robot-logs" / "events" / a.event
    vdir, rdir = edir / "video", edir / "review"
    fim = json.loads((vdir / "fim_scores.json").read_text(encoding="utf-8"))["matches"]
    labels = list(dict.fromkeys(c["match"] for c in csv.DictReader(open(rdir / "clips.csv", encoding="utf-8"))))

    ledger, matches, checks = [], [], []
    for lab in labels:
        f = json.loads((vdir / f"{lab}_fused.json").read_text(encoding="utf-8"))
        al, partner = f["alliance"], f["partners"][0]
        a0 = f["auto_start_clip"]
        tips = sorted((t for t in f["tips"] if t["alliance"] == al), key=lambda t: t["t"])
        shots, down, launched = load_shots(rdir, lab)
        # FiM record of this match (teams, total and tips as in the fused record)
        fm = next(m for m in fim if {8533, partner} <= {t["teamNumber"] for t in m["teams"]}
                  and m["scores"][al]["totalPoints"] == f["fim"][al]["total"]
                  and m["scores"][al]["autoHiveTips"] == f["fim"][al]["auto_tips"]
                  and m["scores"][al]["dcHiveTips"] == f["fim"][al]["teleop_tips"])
        sc = fm["scores"][al]
        stn = {t["teamNumber"]: ("1" if t["station"] == "One" else "2") for t in fm["teams"] if t["alliance"].lower() == al}
        fim_tips = sc["autoHiveTips"] + sc["dcHiveTips"]

        edges = [(t["start"] if t["start"] is not None else t["t"] - SB_LEAD) for t in tips]
        prev, rows = -1e9, []
        for k, t in enumerate(tips):
            e = edges[k]
            mine = [s for s in shots if prev <= s[0] < e]
            ours = sum(s[1] for s in mine)
            need = T_FIRST if k == 0 else T_FULL
            scoring = [s for s in mine if s[1] > 0]
            gap = (e - scoring[-1][0]) if scoring else None
            before_last = ours - (scoring[-1][1] if scoring else 0)
            pl = sum(o["flights"] for o in f.get("other_landings", []) if prev <= o["start"] < e)
            if ours >= need:
                kind = KINDS[0]
            elif ours == 0:
                kind = KINDS[3]
            elif gap is not None and gap <= LAST_S:
                kind = KINDS[1]
            else:
                kind = KINDS[2]
            for s in mine:
                if s[3] is not None and s[3] >= e:
                    checks.append(f"{lab} {s[2]}: {s[1]} scored over salvos on both sides of tip {k + 1} with no split in the notes; all counted before the tip")
            rows.append(dict(match=lab, alliance=al, partner=partner, tip=k + 1, period=t["period"], tip_start_s=round(e - a0, 1),
                             tip_source=t["source"], needed=need, ours=ours, ours_before_last_salvo=before_last,
                             partner_min=max(0, need - ours), surplus=max(0, ours - need),
                             since_our_last_scoring_salvo_s=None if gap is None else round(gap, 1), kind=kind,
                             our_salvo_clips=" ".join(dict.fromkeys(s[2] for s in mine)), partner_flights_seen=pl))
            prev = e
        end = [s for s in shots if s[0] >= prev]
        ours_end = sum(s[1] for s in end)
        fim_end = sc["dcHivePollenNectar"]
        ledger += rows
        if ours_end > fim_end:
            checks.append(f"{lab}: we scored {ours_end} after the last tip but FiM counts {fim_end} left in the hive")
        if fim_tips != len(tips):
            checks.append(f"{lab}: FiM credits {fim_tips} tips, our tip list has {len(tips)}; {fim_tips - len(tips)} tip(s) not assigned to a robot")
        for td, cid in down:
            if td - a0 < 38:
                continue        # AUTO: the routine's fixed order, the aimed cell is not logged
            nxt = next((e for e in edges if e > td), None)
            last = max([e for e in edges if e <= td], default=-1e9)
            if nxt is not None and nxt - td > 2.5 and td - last > 15:
                checks.append(f"{lab} {cid}: the note says this salvo ({td - a0:.1f} s) went into a cell that was already down, "
                              f"but the frames have our hive's next tip {nxt - td:.1f} s later and the previous one {td - last:.1f} s before; "
                              "counted as 0 scored either way")

        # nobody else shooting: the same scored pollen, in order
        acc, solo, need = 0, 0, T_FIRST
        for s in shots:
            acc += s[1]
            if acc >= need:
                solo, acc, need = solo + 1, 0, T_FULL
        eq_us = sum(min(r["ours"], r["needed"]) / r["needed"] for r in rows)
        eq_p = sum(r["partner_min"] / r["needed"] for r in rows)
        me, pa = stn[8533], stn[partner]
        fixed_us = sc[f"autoLeave{me}"] + sc[f"autoParkPoints{me}"] + sc[f"dcParkPoints{me}"]
        fixed_p = sc[f"autoLeave{pa}"] + sc[f"autoParkPoints{pa}"] + sc[f"dcParkPoints{pa}"]
        end_us = min(ours_end, fim_end)
        pts_us = 20 * eq_us + 2 * end_us + fixed_us
        pts_p = 20 * eq_p + 2 * (fim_end - end_us) + fixed_p
        matches.append(dict(match=lab, alliance=al, partner=partner, fim_tips=fim_tips, tips_listed=len(tips),
                            alone=sum(r["kind"] == KINDS[0] for r in rows),
                            shared_we_last=sum(r["kind"] == KINDS[1] for r in rows),
                            shared_partner_last=sum(r["kind"] == KINDS[2] for r in rows),
                            partner_alone=sum(r["kind"] == KINDS[3] for r in rows),
                            our_launched=launched, our_scored=sum(s[1] for s in shots), our_into_tips=sum(r["ours"] for r in rows),
                            our_surplus=sum(r["surplus"] for r in rows), our_left_in_cell=ours_end, fim_left_in_cell=fim_end,
                            partner_min_pollen=sum(r["partner_min"] for r in rows) + max(0, fim_end - ours_end),
                            partner_flights_seen=sum(o["flights"] for o in f.get("other_landings", [])),
                            tip_eq_8533=round(eq_us, 2), tip_eq_partner=round(eq_p, 2), solo_tips=solo,
                            leave_park_8533=fixed_us, leave_park_partner=fixed_p,
                            points_8533=round(pts_us, 1), points_partner=round(pts_p, 1),
                            points_unassigned=round(sc["totalPoints"] - pts_us - pts_p, 1), fim_total=sc["totalPoints"],
                            garden=sc["dcGardenPollenNectar"], penalties=sc["penaltyPointsByOpp"]))

    def dump(name, rows):
        with open(rdir / name, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    dump("tip_ledger.csv", ledger)
    dump("match_split.csv", matches)

    # the same two tables for the dashboard: match = the event's short name and the label ("Novi Q9"), as in tools/video/combine_dash.py
    cfg = json.loads((vdir / "video_config.json").read_text(encoding="utf-8"))
    short = cfg.get("dash_name") or a.event.split()[0]
    (rdir / "dash").mkdir(exist_ok=True)

    def dash_rows(rows):
        out = []
        for r in rows:
            out.append(dict(r, match=f"{short} {r['match']}", event=short, label=r["match"]))
        return out
    dump("dash/tip_ledger.csv", dash_rows(ledger))
    dump("dash/match_split.csv", dash_rows(matches))

    # ------------------------------------------------------------ report
    def tot(k, rows=matches):
        return sum(r[k] for r in rows)
    n, nm = len(ledger), len(matches)
    L = [f"# 8533 and its partner, {a.event}", "",
         "What each robot put into our alliance's hive tips. Built from the human salvo review (pollen 8533 scored, clip by clip) "
         "and the tip times of the video analysis; a tip's missing pollen is the partner's. Script: `tools/review/partner_split.py`.", "",
         "## Summary", "",
         f"- **{n} tips in our list over {nm} matches** (FiM credits {tot('fim_tips')}): "
         + ", ".join(f"{sum(r['kind'] == k for r in ledger)} {k}" for k in KINDS) + ".",
         f"- In tip-equivalents (share of each tip's pollen): **8533 {tot('tip_eq_8533'):.1f}, partners at least {tot('tip_eq_partner'):.1f}**.",
         f"- With nobody else shooting, our scored pollen alone would have tipped the hive **{tot('solo_tips')} times** "
         f"({tot('solo_tips') / nm:.1f} a match; the alliances made {tot('fim_tips') / nm:.1f}).",
         f"- Of {tot('our_scored')} pollen we scored: {tot('our_into_tips') - tot('our_surplus')} were needed for a tip, "
         f"{tot('our_surplus')} were over the threshold in the salvo that tipped, {tot('our_left_in_cell')} were in the cell at the end (2 points each).", "",
         "## Per match", "",
         "| match | partner | tips (FiM) | 8533 alone | shared, we shot last | shared, partner last | partner alone | tip-eq 8533 | tip-eq partner | solo tips | our scored | partner pollen, at least | partner flights seen (video) |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in matches:
        L.append(f"| {r['match']} | {r['partner']} | {r['fim_tips']} | {r['alone']} | {r['shared_we_last']} | {r['shared_partner_last']} | {r['partner_alone']} | "
                 f"{r['tip_eq_8533']:.1f} | {r['tip_eq_partner']:.1f} | {r['solo_tips']} | {r['our_scored']} | {r['partner_min_pollen']} | {r['partner_flights_seen']} |")
    L += ["", "Tip-equivalents: each tip split by whose pollen filled it (ours capped at what the tip needed). "
          "'Partner pollen, at least' adds what FiM counted in the cell at the end beyond ours. "
          "Flights seen is the video detector's count of balls arriving with no salvo of ours; it is shown only as a cross-check.", "",
          "## Per partner", "",
          "| partner | matches | alliance tips | tip-eq 8533 | tip-eq partner | partner pollen per match, at least | our scored per match | our solo tips per match |",
          "|---|---|---|---|---|---|---|---|"]
    bp = defaultdict(list)
    for r in matches:
        bp[r["partner"]].append(r)
    for p, rs in bp.items():
        k = len(rs)
        L.append(f"| {p} | {' '.join(r['match'] for r in rs)} | {tot('fim_tips', rs)} | {tot('tip_eq_8533', rs):.1f} | {tot('tip_eq_partner', rs):.1f} | "
                 f"{tot('partner_min_pollen', rs) / k:.1f} | {tot('our_scored', rs) / k:.1f} | {tot('solo_tips', rs) / k:.1f} |")
    L += ["", "## Points", "",
          "FiM points per robot: tips (20) by tip-equivalents, pollen left in the cell (2 each: ours first, the rest the partner's), "
          "LEAVE and park by station. Garden pollen, penalties and tips FiM counts beyond our list are not assigned.", "",
          "| match | FiM total | 8533 | partner | not assigned | of which garden | penalties | LEAVE + park 8533 | LEAVE + park partner |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in matches:
        L.append(f"| {r['match']} | {r['fim_total']} | {r['points_8533']:.0f} | {r['points_partner']:.0f} | {r['points_unassigned']:.0f} | {r['garden']} | {r['penalties']} | {r['leave_park_8533']} | {r['leave_park_partner']} |")
    L.append(f"| all | {tot('fim_total')} | {tot('points_8533'):.0f} | {tot('points_partner'):.0f} | {tot('points_unassigned'):.0f} | {tot('garden')} | {tot('penalties')} | {tot('leave_park_8533')} | {tot('leave_park_partner')} |")

    fin = [r for r in ledger if r["needed"] == T_FULL and r["ours"] >= T_FULL]
    worst = max((r["ours_before_last_salvo"] for r in fin), default=0)
    short = [r for r in ledger if r["needed"] == T_FULL and r["kind"] == KINDS[1]]
    L += ["", "## Does 8 hold", "",
          f"- {len(fin)} tips came with 8 or more of our pollen in the cell. In every one the cell held {worst} or fewer of ours before the salvo that tipped it "
          f"(counts before that salvo: {', '.join(str(x) for x in sorted(r['ours_before_last_salvo'] for r in fin))}), so a cell never sat with 8 of ours and stayed up.",
          "- Counts of ours at those tips: " + ", ".join(f"{v} ({sum(r['ours'] == v for r in fin)} tips)" for v in sorted({r['ours'] for r in fin})) + ".",
          f"- The first tip of a match came at {', '.join(str(r['ours']) for r in ledger if r['needed'] == T_FIRST)} of our pollen on top of the 3 nectar (model: 3).",
          f"- {len(short)} tips started right after our salvo with fewer than 8 of ours in the cell (" + ", ".join(f"{r['match']} #{r['tip']}: {r['ours']}" for r in short) + "). "
          "The model reads the difference as the partner's pollen. A cell that tips below 8 (pollen arriving with speed, a cell calibrated light) would look the same; this data cannot tell the two apart.", "",
          "## Every tip", "",
          "| match | tip | period | starts (s) | needed | ours | partner, at least | since our last scoring salvo (s) | kind | partner flights seen | source |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in ledger:
        g = "" if r["since_our_last_scoring_salvo_s"] is None else r["since_our_last_scoring_salvo_s"]
        L.append(f"| {r['match']} | {r['tip']} | {r['period']} | {r['tip_start_s']} | {r['needed']} | {r['ours']} | {r['partner_min']} | {g} | {r['kind']} | {r['partner_flights_seen']} | {r['tip_source']} |")
    L += ["", "## Things to check", ""] + ([f"- {c}" for c in dict.fromkeys(checks)] or ["- none"])
    L += ["", "## Limits", "",
          "- The partner's numbers are minimums from subtraction. Nothing here measures the partner's launches, misses or accuracy.",
          "- Tip times come from the video analysis (frames, a few from the scoreboard); our counts come from one reviewer.",
          "- 'Solo tips' keeps our salvos as they were. Alone we would have aimed and waited differently.", ""]
    (rdir / "partner_split.md").write_text("\n".join(L), encoding="utf-8")

    # ------------------------------------------------------------ figure
    C_US, C_P, C_X = "#2a6fb0", "#e08a2c", "#b8bcc2"
    fig, ax = plt.subplots(2, 1, figsize=(11, 8.2), gridspec_kw=dict(height_ratios=[1, 1.15]))
    x = list(range(nm))
    us = [r["tip_eq_8533"] for r in matches]
    pp = [r["tip_eq_partner"] for r in matches]
    un = [max(0, r["fim_tips"] - u - p) for r, u, p in zip(matches, us, pp)]
    ax[0].bar(x, us, color=C_US, label="8533's pollen")
    ax[0].bar(x, pp, bottom=us, color=C_P, label="partner's pollen (at least)")
    ax[0].bar(x, un, bottom=[u + p for u, p in zip(us, pp)], color=C_X, label="not assigned")
    ax[0].scatter(x, [r["solo_tips"] for r in matches], marker="_", s=900, color="black", linewidths=2, label="8533 alone would have tipped", zorder=3)
    for i, r in enumerate(matches):
        ax[0].text(i, r["fim_tips"] + 0.15, str(r["fim_tips"]), ha="center", fontsize=10)
        ax[0].text(i, us[i] / 2, f"{us[i]:.1f}", ha="center", va="center", color="white", fontsize=9)
        if pp[i] >= 0.6:
            ax[0].text(i, us[i] + pp[i] / 2, f"{pp[i]:.1f}", ha="center", va="center", color="white", fontsize=9)
    ax[0].set_xticks(x, [f"{r['match']}\nwith {r['partner']}" for r in matches], fontsize=9)
    ax[0].set_ylabel("hive tips")
    ax[0].set_ylim(0, max(r["fim_tips"] for r in matches) + 2.2)
    ax[0].set_title(f"Whose pollen made our alliance's tips, {a.event}", loc="left", fontsize=12)
    ax[0].legend(frameon=False, fontsize=9, ncol=4, loc="upper left")
    ticks, i = [], 0
    for r in matches:
        rs = [q for q in ledger if q["match"] == r["match"]]
        for q in rs:
            o = min(q["ours"], q["needed"])
            ax[1].bar(i, o, color=C_US, width=0.8)
            ax[1].bar(i, q["partner_min"], bottom=o, color=C_P, width=0.8)
            if q["surplus"]:
                ax[1].bar(i, q["surplus"], bottom=q["needed"], color=C_US, alpha=0.35, width=0.8)
            i += 1
        ticks.append((i - len(rs) / 2 - 0.5, r["match"]))
        i += 1.2
    ax[1].axhline(T_FULL, color="black", lw=0.8, ls="--")
    ax[1].set_xticks([t for t, _ in ticks], [m for _, m in ticks], fontsize=9)
    ax[1].set_ylabel("pollen in the cell at the tip")
    ax[1].set_ylim(0, 11.5)
    ax[1].set_title("Every tip in order: ours (blue; pale = over the 8 that tip a cell), the least the partner added (orange). "
                    "A match's first tip needs 3.", loc="left", fontsize=10)
    for s in ax:
        s.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(rdir / "partner_split.png", dpi=130)
    print(f"{n} tips, {nm} matches -> {rdir / 'partner_split.md'}")
    for c in dict.fromkeys(checks):
        print("check:", c)


if __name__ == "__main__":
    main()
