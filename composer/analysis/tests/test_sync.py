from p4slam_analysis import sync

START = 1_700_000_000_000_000_000


def exchange(
    offset_ns, path_ns, start_phone_ns=START, start_p4_ns=None, end_phone_ns=None
):
    if start_p4_ns is None:
        start_p4_ns = start_phone_ns - offset_ns
    if end_phone_ns is None:
        end_phone_ns = start_phone_ns + 20_000_000_000
    s_emit = start_phone_ns
    s_onset = s_emit - offset_ns + path_ns
    s_ack = s_onset + 2_000_000_000
    e_emit = end_phone_ns
    e_onset = e_emit - offset_ns + path_ns
    e_ack = e_onset + 2_000_000_000
    phone = {
        "s_emit_utc_ns": int(s_emit),
        "s_ack_recv_utc_ns": int(s_ack + offset_ns + path_ns),
        "e_emit_utc_ns": int(e_emit),
        "e_ack_recv_utc_ns": int(e_ack + offset_ns + path_ns),
    }
    p4 = {
        "s_onset_ns": int(s_onset),
        "s_ack_emit_ns": int(s_ack),
        "e_onset_ns": int(e_onset),
        "e_ack_emit_ns": int(e_ack),
    }
    return phone, p4


def test_two_way_tie_cancels_path_delay():
    offset, path = 50_000_000, 1_500_000
    phone, p4 = exchange(offset, path)
    ties = sync.acoustic_ties(phone, p4)
    assert {tie.name for tie in ties} == {"S", "A_start", "E", "A_end"}
    s_tie = next(tie for tie in ties if tie.name == "S")
    assert abs(s_tie.offset_ns - (offset - path)) < 1000
    result = sync.estimate_offset(ties)
    assert abs(result.offset_start_ns - offset) < 1000
    assert abs(result.offset_end_ns - offset) < 1000


def test_drift_from_two_ends():
    offset = 50_000_000
    drift_ppm = 30.0
    phone_end = START + 200_000_000_000
    end_offset = offset + drift_ppm * 1e-6 * 200_000_000_000
    phone_start, p4 = exchange(offset, 0)
    phone_end_meta, p4_end = exchange(end_offset, 0, end_phone_ns=phone_end)
    phone = dict(
        phone_start, **{k: v for k, v in phone_end_meta.items() if k.startswith("e_")}
    )
    p4 = dict(p4, **{k: v for k, v in p4_end.items() if k.startswith("e_")})
    result = sync.estimate_offset(sync.acoustic_ties(phone, p4))
    assert abs(result.drift_ppm - drift_ppm) < 1.0


def test_single_direction_fallback():
    phone = {"s_emit_utc_ns": START + 0, "s_ack_recv_utc_ns": 0}
    p4 = {"s_onset_ns": START - 50_000_000, "s_ack_emit_ns": 0}
    result = sync.estimate_offset(sync.acoustic_ties(phone, p4))
    assert abs(result.offset_ns - 50_000_000) < 1000
    assert result.drift_ppm == 0.0


def test_coarse_seed_prefers_start_boundary():
    phone = {"start_boundary_utc_ns": START + 4_000_000_000}
    p4 = {"start_boundary_ns": START - 12_500_000_000}
    seed, source = sync.coarse_offset_ns(phone, p4)
    assert source == "start_boundary"
    assert seed == 16_500_000_000


def test_coarse_seed_falls_back_to_acoustic_tie():
    offset = 50_000_000
    phone, p4 = exchange(offset, 0)
    seed, source = sync.coarse_offset_ns(phone, p4)
    assert source == "acoustic"
    assert abs(seed - offset) < 1000


def test_coarse_seed_is_zero_without_a_link():
    assert sync.coarse_offset_ns({}, {}) == (0.0, "none")
