"""Temporal memory for tube transfers (T006).

Port of the earlier supervisor's `benchmark/evidence_fusion_temporal_memory/temporal_memory.py` (AttemptMemory):
an append-only, hash-chained record of every checkpoint, plus the rack map the guard and the
controller share (what the cell believes about each slot) and per-tube attempt budgets
(V0.1: one recheck and one retry per attempt; retries are used from T007 on).
"""
import hashlib
import json

BUDGET = {"recheck": 1, "retry": 1}


class Memory:
    def __init__(self):
        self.records = []
        self.head = "0" * 64
        self.slots = {}            # "rack i j" -> full | empty | blocked | skipped | placed | not_seated
        self.used = {}             # tube -> {"recheck": n, "retry": n}

    def append(self, record):
        body = json.dumps(record, sort_keys=True, default=float)
        self.head = hashlib.sha256((self.head + body).encode()).hexdigest()
        self.records.append({**record, "hash": self.head})
        return self.head

    def set_slot(self, rack, slot, state):
        self.slots[f"{rack} {slot[0]} {slot[1]}"] = state

    def slot(self, rack, slot):
        return self.slots.get(f"{rack} {slot[0]} {slot[1]}")

    def take(self, tube, kind):
        used = self.used.setdefault(tube, {k: 0 for k in BUDGET})
        if used[kind] >= BUDGET[kind]:
            return False
        used[kind] += 1
        return True

    def verify(self):
        head = "0" * 64
        for r in self.records:
            body = json.dumps({k: v for k, v in r.items() if k != "hash"}, sort_keys=True, default=float)
            head = hashlib.sha256((head + body).encode()).hexdigest()
            if head != r["hash"]:
                return False
        return True
