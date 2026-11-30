import numpy as np

from p4slam_analysis import session, synthetic
from p4slam_analysis.cli import gt_diag


def test_diagnose_runs_on_a_synthetic_session(tmp_path):
    root = synthetic.generate_session(tmp_path, duration_s=6.0)
    paths = session.SessionPaths(root)
    p4 = session.load_p4_imu(paths.p4_imu())
    stamps = p4["ts_ns"][::10]
    gt = paths.gt_csv
    with gt.open("w") as handle:
        handle.write("ts_ns,qw,qx,qy,qz,px,py,pz\n")
        for stamp in stamps:
            handle.write(f"{int(stamp)},1,0,0,0,0,0,0\n")

    report = gt_diag.diagnose(root, bin_s=2.0)
    assert report["session"] == root.name
    assert report["span_s"] > 0
    assert report["vqf_overall"]["median_deg"] < 1.0
    assert report["bins"]
    assert report["rates"]["gt"]["samples"] > 0
    assert report["floor_overall"]["median_deg"] < 0.5


def test_event_timeline_ranks_and_deduplicates():
    t = np.arange(0, 10_000_000_000, 10_000_000, dtype=np.int64)
    q = np.tile([1.0, 0.0, 0.0, 0.0], (t.size, 1))
    q[50:] = [0.0, 0.0, 0.0, 1.0]
    p = np.zeros((t.size, 3))
    p[80:, 0] = 1.0
    events = gt_diag.event_timeline(t, q, p, lost_events_s=[0.5, 0.8])
    assert len(events) >= 2
    assert max(event["attitude_deg"] for event in events) >= 170
    assert max(event["position_m"] for event in events) >= 0.9
    times = [event["t_s"] for event in events]
    assert times == sorted(times)
