"""Area / elapsed time for one coverage region, including transit and pauses."""


class CleaningStatistics:
    def __init__(self, started_at, width_m, plan_id=""):
        self.started_at = float(started_at)
        self.width_m = float(width_m)
        self.plan_id = plan_id
        self.finished = None

    def snapshot(self, area_m2, now):
        if self.finished is not None:
            return dict(self.finished)
        elapsed = max(0.0, float(now) - self.started_at)
        area = max(0.0, float(area_m2))
        return {
            "plan_id": self.plan_id,
            "effective_width_m": self.width_m,
            "area_m2": area,
            "elapsed_sec": elapsed,
            "efficiency_m2_per_hour": area * 3600.0 / elapsed if elapsed > 0.0 else 0.0,
            "finished": False,
        }

    def finish(self, area_m2, now):
        if self.finished is None:
            self.finished = self.snapshot(area_m2, now)
            self.finished["finished"] = True

    @staticmethod
    def describe(values):
        return (
            "覆盖面积 {area_m2:.2f} m² · 耗时 {elapsed_sec:.1f} s · "
            "清扫效率 {efficiency_m2_per_hour:.1f} m²/h"
        ).format(**values)
