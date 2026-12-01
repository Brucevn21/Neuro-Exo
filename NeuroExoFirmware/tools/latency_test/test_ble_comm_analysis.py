#!/usr/bin/env python3
"""Self-check for ble_comm_test.analyse_telemetry on synthetic streams. Usage: python3 test_ble_comm_analysis.py"""
import ble_comm_test as b

F, W = b.FRAMES, b.WARMUP
start = 1000
seqs = list(range(start, start + W + 3 * F + 60))           # 3 full trials (+ a short tail that must be ignored)
lost = set(range(start + W + 10, start + W + 40))           # trial 1: 30 lost at the BBB (2 %)
bbb_order = [s for s in seqs if s not in lost]
i = bbb_order.index(start + W + F + 100)                     # trial 2: one swap = 1 out of order, plus one duplicate (not out of order)
bbb_order[i], bbb_order[i + 1] = bbb_order[i + 1], bbb_order[i]
bbb_order.insert(i + 5, bbb_order[i + 5])
bbb = [(k / 50, s) for k, s in enumerate(bbb_order)]
not_forwarded = set(range(start + W + 2 * F, start + W + 2 * F + 75))   # trial 3: 75 never reach the laptop (5 %)
laptop = [(t + 0.05, s) for t, s in bbb if s not in not_forwarded] + [(99, start + W + 2 * F + 75)]  # one dup at laptop

tr = b.analyse_telemetry(bbb, laptop, 5)
assert len(tr) == 3, len(tr)
assert tr[0]["bbb_received"] == F - 30 and tr[0]["bbb_loss_pct"] == 2.0 and tr[0]["laptop_loss_pct"] == 0.0, tr[0]
assert tr[1]["bbb_loss_pct"] == 0.0 and tr[1]["bbb_duplicates"] == 1 and tr[1]["bbb_out_of_order"] == 1, tr[1]
assert tr[2]["laptop_received"] == F - 75 and tr[2]["laptop_loss_pct"] == 5.0 and tr[2]["laptop_extra"] == 0, tr[2]
assert 49 < tr[0]["rate_hz"] < 51, tr[0]["rate_hz"]
# a segment cut short by a link drop: the interrupted trial is reported with its missing frames as lost
tr_d = b.analyse_telemetry(bbb, laptop, 5, dropped=True)
assert len(tr_d) == 4 and tr_d[3]["interrupted"] and tr_d[3]["bbb_received"] == 60, tr_d[3]
assert tr_d[3]["bbb_loss_pct"] == round(100 * (1 - 60 / F), 3) and not tr_d[2]["interrupted"]
print("ok", [(t["bbb_loss_pct"], t["laptop_loss_pct"]) for t in tr])
