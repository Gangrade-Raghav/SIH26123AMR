"""Fail-closed per-task admission authority; no timeout-based ownership transfer.

Fixed roster; a task's authority is distributed by stable hashing. A grant is
exclusive until the exact owner/request relinquishes it. This intentionally
sacrifices availability when the authority or owner is unreachable. In-memory
prototype: process restarts require an externally fenced new fleet run.
"""
from hashlib import sha256

class TaskAuthority:
    def __init__(self, rid, members):
        self.rid = rid
        self.members = tuple(sorted(set(members)))
        if rid not in self.members:
            raise ValueError("robot must be in the fixed fleet roster")
        self.grants = {}
        self.retired = set()
        self.completed = set()

    def authority(self, task):
        return self.members[int.from_bytes(sha256(task.encode()).digest()[:8], 'big') % len(self.members)]

    def request(self, task, owner, nonce):
        if self.authority(task) != self.rid or owner not in self.members:
            return False
        key = (task, owner, nonce)
        if key in self.retired or task in self.completed:
            return False
        current = self.grants.setdefault(task, (owner, nonce))
        return current == (owner, nonce)

    def release(self, task, owner, nonce, terminal=False):
        if self.authority(task) != self.rid or owner not in self.members:
            return False
        key = (task, owner, nonce)
        current = self.grants.get(task)
        # A release can overtake its request. Retire the nonce even when it
        # has not been granted, so a delayed request cannot lock the task.
        self.retired.add(key)
        if current != (owner, nonce):
            return not terminal
        if terminal:
            self.completed.add(task)
        del self.grants[task]
        return True
