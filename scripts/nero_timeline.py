"""ROS-independent chronology. All durations use a single monotonic clock."""

import csv, json, time, threading
from datetime import datetime, timezone
from contextlib import contextmanager
from pathlib import Path
import numpy as np


def iso(ts):
    return datetime.fromtimestamp(ts, timezone.utc).isoformat(timespec="microseconds")


def moving(samples, jaw):
    """Feedback time bounds, not the controller goal's lifetime."""
    if len(samples) < 2:
        return None
    dt = np.diff([x[0] for x in samples])
    if np.min(dt) <= 0 or np.max(dt) > 0.20:
        return None
    v = np.asarray([x[1] for x in samples])
    change = np.abs(np.diff(v, axis=0))
    active = np.flatnonzero(
        change[:, -1] > 0.00050 if jaw else change[:, :7].max(axis=1) > 0.00035
    )
    if not len(active):
        return None
    return samples[active[0]][0], samples[active[-1] + 1][0]


class Timeline:
    def __init__(self, root, target):
        self.origin = time.monotonic()
        self.epoch = time.time()
        self.step = 1
        self.events = []
        self.lock = threading.Lock()
        self.path = Path(root) / (
            datetime.fromtimestamp(self.epoch, timezone.utc).strftime(
                "%Y%m%dT%H%M%S.%fZ"
            )
            + "-"
            + target
        )
        self.path.mkdir(parents=True, exist_ok=False)
        print("timeline", self.path, flush=True)

    def add(self, kind, name, t0, t1, **data):
        start = t0 - self.origin
        end = t1 - self.origin
        row = dict(
            step=self.step,
            kind=kind,
            name=name,
            utc_start=iso(self.epoch + start),
            utc_end=iso(self.epoch + end),
            start_s=round(start, 6),
            end_s=round(end, 6),
            duration_s=round(t1 - t0, 6),
            details=json.dumps(data, ensure_ascii=False),
        )
        with self.lock:
            self.events.append(row)
            with (self.path / "events.jsonl").open("a") as f:
                print(json.dumps(row, ensure_ascii=False), file=f)

    @contextmanager
    def span(self, kind, name, **data):
        start = time.monotonic()
        try:
            yield data
        except BaseException as e:
            data["error"] = type(e).__name__
            raise
        finally:
            self.add(kind, name, start, time.monotonic(), **data)

    def export(self):
        rows = sorted(self.events, key=lambda x: x["start_s"])
        if not rows:
            return
        with (self.path / "timeline.csv").open(
            "w", newline="", encoding="utf-8-sig"
        ) as f:
            out = csv.writer(f)
            out.writerow(
                [
                    "步骤",
                    "类别",
                    "动作",
                    "开始UTC",
                    "结束UTC",
                    "开始秒",
                    "结束秒",
                    "用时秒",
                    "详情",
                ]
            )
            out.writerows(x.values() for x in rows)
        write_view(self.path, rows)


def with_gaps(rows):
    last = None
    for row in rows:
        if last and row["start_s"] - last["end_s"] > 0.25:
            yield dict(
                step=row["step"],
                kind="未细分",
                name="无单独事件记录",
                utc_start=last["utc_end"],
                utc_end=row["utc_start"],
                start_s=last["end_s"],
                end_s=row["start_s"],
                duration_s=round(row["start_s"] - last["end_s"], 6),
                details="{}",
            )
        yield row
        if last is None or last["end_s"] < row["end_s"]:
            last = row


def write_view(path, rows):
    import html

    events = list(with_gaps(rows))
    colors = {
        "控制器": "#68788e",
        "机械臂运动": "#1565b3",
        "夹爪运动": "#008477",
        "程序": "#674ba1",
        "模型复核": "#c25900",
        "等待": "#916619",
        "相机": "#197648",
        "异常处理": "#be3042",
    }
    parts = [
        """<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>NERO 训练时间轴</title><style>
body{font:15px system-ui;color:#1b3047;background:#f6f8fb;margin:3vw}h1{font-size:25px}p{line-height:1.7}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;background:white}
td,th{padding:8px;border-bottom:1px solid #dae2ec;text-align:left;white-space:nowrap}th{position:sticky;top:0;background:#203854;color:white}
tr:hover{background:#e9f3ff}td:last-child{white-space:normal;min-width:210px;font-size:12px}
section{overflow:auto;max-height:72vh}select{margin:0 14px 14px 0;padding:6px}b{font-weight:600}
</style><h1>NERO · 方块翻转时间轴</h1><p>时间按 UTC 显示，点击任一行可突出与它同时发生的事件。控制指令包含等待，不能与运动时间直接相加。模型复核从画面就绪计至收到回复，含工具和通信时间。运动区间按反馈变化估计。大于 0.25 秒且没有事件覆盖的间隔单列为未细分。</p>"""
    ]
    parts.append("<p>" + html.escape(path.name) + "</p>")
    for field, title in [("step", "步骤"), ("kind", "类别")]:
        parts.append(f'<select id="{field}"><option value="">全部{title}</option>')
        for value in dict.fromkeys(x[field] for x in events):
            parts.append("<option>" + html.escape(str(value)) + "</option>")
        parts.append("</select>")
    parts.append(
        "<section><table><thead><tr><th>步骤<th>类别<th>事件<th>开始 UTC<th>结束 UTC<th>秒<th>重叠事件序号<th>详情</tr></thead><tbody>"
    )
    for i, x in enumerate(events, 1):
        overlap = [
            j
            for j, y in enumerate(events, 1)
            if i != j and min(y["end_s"], x["end_s"]) > max(y["start_s"], x["start_s"])
        ]
        kind = x["kind"]
        parts.append(
            f"""<tr data-step="{x['step']}" data-kind="{html.escape(kind)}" data-other="{','.join(map(str,overlap))}"><td>{x['step']}<td style="color:{colors.get(kind,'#556070')}">{html.escape(kind)}<td>#{i}　{html.escape(x['name'])}<td>{x['utc_start'][11:26]}<td>{x['utc_end'][11:26]}<td>{x['duration_s']:.6f}<td>{' · '.join(map(str,overlap))}<td>{html.escape(x['details'] if x['details']!='{}' else '')}</tr>"""
        )
    parts.append("""</tbody></table></section><script>
const rows=[...document.querySelectorAll("tbody tr")],filters=[...document.querySelectorAll("select")];
for(const f of filters)f.onchange=()=>rows.forEach(r=>{r.hidden=filters.some(s=>s.value&&s.value!==r.dataset[s.id])});
rows.forEach(r=>r.onclick=()=>{const set=r.dataset.other.split(",");rows.forEach((t,i)=>t.style.background=t===r?"#b8dcff":set.includes(String(i+1))?"#fff1bf":"")});
</script></html>""")
    (path / "timeline.html").write_text("".join(parts), encoding="utf-8")


if __name__ == "__main__":
    import sys

    for directory in sys.argv[1:]:
        obj = Timeline.__new__(Timeline)
        obj.path = Path(directory)
        obj.events = [
            json.loads(line)
            for line in (obj.path / "events.jsonl").read_text().splitlines()
        ]
        obj.export()
