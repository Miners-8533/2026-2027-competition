"""Structured version of the free-text notes written while reviewing the Novi clips (2026-11-26).

One entry per clip that needs more than the two entered numbers (launched, scored):
  empty  salvo numbers (1-based, in clip order) that fired no pollen
  down   'all' or salvo numbers launched into a cell that was already down / tipping / tipped (not an aim miss, a different statistic)
  ps     per-salvo (launched, scored) from the note, None where the note did not say; only used to check the entered totals
  units  for a clip whose salvos belong to more than one log cycle: (launched, scored, launched_down) per cycle, in order
  tags   miss causes from the note (kept for later analysis, not graphed): high, low, left, close, bounce, defended,
         opp_cell (a ball scored in the opponent's cell), aim_angle, lock_angle, wall, moved (driver moved the robot while
         launching), partial_intake (double salvo because the pollen were only part-way in)
  exclude  nothing launched (the match ended), left out of every rate
The note text is kept next to each entry so the encoding can be checked by eye.
"""
N = None
LABELS = {
    # ---- Q9
    "Q9_b04": dict(down="all", tags=["tipped_cell"]),                       # hive cell was already tipped
    "Q9_b05": dict(ps=[(3, N), (1, N)]),                                   # first was 3, second was 1
    "Q9_b06": dict(empty=[2]),                                             # second salvo fired nothing
    "Q9_b07": dict(empty=[3], ps=[(2, 1), (1, 1), (0, 0)]),                # first 2 with 1 score, second 1 for 1, third empty
    "Q9_b08": dict(empty=[2]),
    "Q9_b09": dict(empty=[2]),
    "Q9_b10": dict(empty=[2]),
    "Q9_b11": dict(tags=["defended"]),                                     # defended, "but that is not why we missed"
    "Q9_b12": dict(tags=["moved"]),                                        # robot appears to be moving by driver while 3rd ball launching
    # ---- Q17
    "Q17_b03": dict(tags=["opp_cell"]),                                    # 4th pollen scored in the opponent's hive cell (bad bounce)
    "Q17_b05": dict(empty=[3], ps=[(2, N), (1, N), (0, 0), (1, N)]),
    "Q17_b06": dict(ps=[(3, N), (1, N)]),
    "Q17_b07": dict(empty=[2], tags=["bounce"]),
    "Q17_b08": dict(empty=[3, 5], ps=[(3, N), (1, N), (0, 0), (1, N), (0, 0)], units=[(4, 4, 0), (1, 1, 0)]),   # 4 was a different short cycle
    "Q17_b09": dict(empty=[3], ps=[(3, 2), (1, 0), (0, 0)], units=[(4, 2, 0), (0, 0, 0)], tags=["high"],
                    override=(4, 2)),                                      # entered launched 3, the note adds to 4: notes trusted (user, 2026-11-27)
    "Q17_b10": dict(empty=[3], ps=[(3, 2), (1, 1), (0, 0)]),
    "Q17_b11": dict(empty=[2], ps=[(4, 3), (0, 0)], units=[(4, 3, 0), (0, 0, 0)], tags=["high"]),
    "Q17_b12": dict(empty=[4], ps=[(2, 2), (1, 1), (1, 1), (0, 0)]),
    # ---- Q23
    "Q23_b05": dict(empty=[2]),
    "Q23_b06": dict(empty=[2], tags=["bounce", "high"]),
    "Q23_b07": dict(empty=[2]),
    "Q23_b08": dict(empty=[2]),
    "Q23_b10": dict(empty=[2], tags=["high"]),
    "Q23_b11": dict(empty=[2], tags=["bounce"]),
    "Q23_b12": dict(empty=[3], ps=[(3, N), (1, N), (0, 0)]),
    "Q23_b13": dict(tags=["aim_angle"]),                                   # bad auto aim angle
    # ---- Q28
    "Q28_b01": dict(tags=["high"]),                                        # last 3 all too high
    "Q28_b02": dict(down="all", tags=["down_cell"]),
    "Q28_b03": dict(down="all", tags=["down_cell"]),
    "Q28_b04": dict(down="all", tags=["down_cell"]),
    "Q28_b05": dict(empty=[2]),
    "Q28_b06": dict(empty=[3], ps=[(3, 2), (1, 1), (0, 0)], tags=["high"]),
    "Q28_b07": dict(empty=[2], tags=["high"]),
    "Q28_b08": dict(empty=[2]),
    "Q28_b09": dict(empty=[2]),
    "Q28_b10": dict(empty=[3], ps=[(3, 3), (1, 1), (0, 0)]),
    "Q28_b11": dict(empty=[3], ps=[(3, 2), (1, 1), (0, 0)], tags=["high"]),
    "Q28_b12": dict(empty=[2], tags=["high"]),
    "Q28_b13": dict(empty=[2]),
    "Q28_b14": dict(ps=[(2, 2), (1, 1)]),
    "Q28_b15": dict(empty=[2], tags=["lock_angle", "wall"]),               # bad auto lock angle, maybe on the wall preventing turning
    "Q28_b17": dict(tags=["high"]),
    # ---- Q40
    "Q40_b02": dict(tags=["lock_angle"]),
    "Q40_b04": dict(tags=["aim_angle"]),
    "Q40_b05": dict(ps=[(4, 3), (1, 1)], tags=["high", "bounce"]),
    "Q40_b06": dict(empty=[2], tags=["high"]),
    "Q40_b07": dict(tags=["defended"]),                                    # defended and it bumped our shot off
    "Q40_b08": dict(empty=[2], tags=["aim_angle", "left"]),
    "Q40_b09": dict(tags=["aim_angle", "left", "defended"]),
    "Q40_b10": dict(empty=[3], ps=[(3, 3), (1, 1), (0, 0)]),
    "Q40_b11": dict(tags=["bounce", "defended"]),                          # defended, did not bump our aim
    "Q40_b12": dict(empty=[2], tags=["aim_angle", "wall"]),
    # ---- M3
    "M3_b04": dict(down="all", tags=["down_cell"]),
    "M3_b05": dict(ps=[(3, 2), (1, 0)], tags=["high"]),
    "M3_b06": dict(empty=[3], ps=[(3, 2), (1, 0), (0, 0)], tags=["aim_angle", "left"],
                   override=(4, 2)),                                       # entered scored 1, the note adds to 2: notes trusted (user, 2026-11-27)
    "M3_b07": dict(empty=[2]),
    "M3_b08": dict(tags=["aim_angle"]),
    "M3_b09": dict(empty=[2], tags=["high"]),
    "M3_b10": dict(empty=[2], tags=["high", "bounce"]),
    "M3_b11": dict(empty=[2]),
    "M3_b12": dict(down="all", tags=["tipping_cell"]),
    "M3_b13": dict(empty=[3], ps=[(3, 2), (1, 1), (0, 0)], tags=["bounce"]),                # note says "1 for 2": read as 1 for 1 (the entered totals agree)
    "M3_b14": dict(exclude=True),                                           # nothing launched, match ended
    # ---- M7
    "M7_b04": dict(down="all", tags=["down_cell"]),
    "M7_b06": dict(empty=[2], tags=["high"]),
    "M7_b07": dict(ps=[(4, 3), (1, 0)], tags=["high"]),
    "M7_b08": dict(empty=[2]),
    "M7_b09": dict(down=[2], ps=[(3, 3), (1, 0)], units=[(3, 3, 0), (1, 0, 1)], tags=["down_cell"]),
    "M7_b10": dict(tags=["high"]),
    "M7_b11": dict(down=[2], ps=[(2, 2), (1, 0)], tags=["tipping_cell"]),
    "M7_b12": dict(empty=[2]),
    "M7_b14": dict(empty=[3], ps=[(3, 3), (2, 2), (0, 0)], units=[(3, 3, 0), (2, 2, 0), (0, 0, 0)]),
    "M7_b16": dict(exclude=True),
    # ---- M9
    "M9_b04": dict(tags=["close"]),
    "M9_b05": dict(tags=["high"]),
    "M9_b06": dict(tags=["close"]),
    "M9_b07": dict(ps=[(3, 3), (1, 1)]),
    "M9_b08": dict(down="all", tags=["tipping_cell"]),
    "M9_b09": dict(ps=[(3, 2), (1, 1)]),
    "M9_b10": dict(empty=[3]),
    "M9_b11": dict(tags=["high"]),
    "M9_b12": dict(tags=["high"]),
    "M9_b13": dict(tags=["low"]),
    "M9_b14": dict(tags=["high"]),
    # ---- M10
    "M10_b02": dict(tags=["high"]),
    "M10_b03": dict(tags=["high"]),
    "M10_b04": dict(tags=["low"]),
    "M10_b05": dict(ps=[(4, 3), (1, 0)], tags=["high"]),
    "M10_b06": dict(empty=[3]),
    "M10_b07": dict(empty=[3], ps=[(3, 0), (1, 0), (0, 0)], tags=["aim_angle"]),   # "something is really wrong with the aim here"
    "M10_b08": dict(down="all", tags=["tipped_cell"]),
    "M10_b09": dict(empty=[2]),
    "M10_b10": dict(tags=["high"]),
    "M10_b11": dict(empty=[2]),
    "M10_b12": dict(empty=[2]),
    "M10_b13": dict(ps=[(2, 2), (2, 2)], units=[(2, 2, 0), (2, 2, 0)]),
    "M10_b14": dict(empty=[3, 5], ps=[(2, 2), (1, 1), (0, 0), (2, 2), (0, 0)], units=[(3, 3, 0), (2, 2, 0)]),
    # ---- M10TB
    "M10TB_b03": dict(down="all", tags=["tipped_cell"]),
    "M10TB_b04": dict(tags=["high"]),
    "M10TB_b05": dict(tags=["high"]),
    "M10TB_b06": dict(tags=["high"]),
    "M10TB_b07": dict(empty=[2]),
    "M10TB_b08": dict(tags=["high", "partial_intake"]),                    # a double salvo: pollen only partly in the bot
    "M10TB_b09": dict(empty=[2], tags=["high"]),
    "M10TB_b11": dict(empty=[2], tags=["high"]),
    "M10TB_b13": dict(tags=["high"]),
    "M10TB_b14": dict(empty=[2]),
    "M10TB_b15": dict(empty=[2, 4], ps=[(3, 3), (0, 0), (1, 1), (0, 0)], units=[(3, 3, 0), (1, 1, 0)]),
    # ---- M11
    "M11_b05": dict(empty=[2]),
    "M11_b08": dict(empty=[2]),
    "M11_b09": dict(tags=["bounce", "defended"]),
    "M11_b10": dict(empty=[2], tags=["high"]),
    "M11_b11": dict(tags=["aim_angle"]),
    "M11_b12": dict(empty=[2]),
    "M11_b14": dict(empty=[2]),
    "M11_b15": dict(down="all", tags=["tipped_cell"]),
}
