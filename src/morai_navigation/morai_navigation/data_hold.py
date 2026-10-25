"""Bounded stop-and-revalidate window for an already active auto mission."""


class DataHold:
    def __init__(self):
        self.cancel()

    def cancel(self):
        self.deadline=0.;self.since=None;self.scan=None;self.scans=0

    def waiting(self,now):
        if self.deadline and now>self.deadline:self.cancel()
        return bool(self.deadline)

    def interrupted(self,now,was_active):
        if was_active and not self.deadline:self.deadline=now+1.5
        self.since=None;self.scan=None;self.scans=0
        return self.waiting(now)

    def ready(self,now,scan):
        if not self.waiting(now):return False
        if self.since is None:self.since=now
        if self.scan is None or scan>self.scan:self.scan=scan;self.scans+=1
        if now-self.since>=.3 and self.scans>=2:
            self.cancel();return True
        return False
