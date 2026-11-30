"""Acoustic-link clock ties recorded in the two devices' metadata.

Both devices stamp Morse start/stop emissions and receptions in their own
time base. A complete request/acknowledgement pair gives a path-delay-free
offset:

    theta = ((t1 - t2) + (t4 - t3)) / 2

with t1/t2 the request emission/reception and t3/t4 the acknowledgement
emission/reception. The start and stop ends provide two offsets; their slope
over the session is a coarse drift estimate. This is the seed for the precise
gyro cross-correlation in :mod:`p4slam_analysis.clocks`.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from . import session


@dataclass
class AcousticTie:
    name: str
    t_phone_utc_ns: int
    t_p4_utc_ns: int
    direction: str

    @property
    def offset_ns(self) -> float:
        return float(self.t_phone_utc_ns - self.t_p4_utc_ns)


@dataclass
class AcousticSync:
    offset_start_ns: float
    offset_end_ns: float
    drift_ppm: float
    ties: list[AcousticTie]

    @property
    def offset_ns(self) -> float:
        return 0.5 * (self.offset_start_ns + self.offset_end_ns)


def _meta(source) -> dict:
    if isinstance(source, dict):
        return source
    return session.load_meta(Path(source))


def acoustic_ties(phone_meta, p4_meta) -> list[AcousticTie]:
    """Build tie points from the sync fields of both metadata documents.

    Phone fields: ``s_emit_utc_ns``, ``s_ack_recv_utc_ns``, ``e_emit_utc_ns``,
    ``e_ack_recv_utc_ns``. P4 fields: ``s_onset_ns``, ``s_ack_emit_ns``,
    ``e_onset_ns``, ``e_ack_emit_ns``. A value of zero means the event did
    not happen.
    """
    phone = _meta(phone_meta)
    p4 = _meta(p4_meta)
    ties: list[AcousticTie] = []

    def add(name: str, t_phone, t_p4, direction: str) -> None:
        if t_phone and t_p4:
            ties.append(AcousticTie(name, int(t_phone), int(t_p4), direction))

    add("S", phone.get("s_emit_utc_ns", 0), p4.get("s_onset_ns", 0), "phone->p4")
    add(
        "A_start",
        phone.get("s_ack_recv_utc_ns", 0),
        p4.get("s_ack_emit_ns", 0),
        "p4->phone",
    )
    add("E", phone.get("e_emit_utc_ns", 0), p4.get("e_onset_ns", 0), "phone->p4")
    add(
        "A_end",
        phone.get("e_ack_recv_utc_ns", 0),
        p4.get("e_ack_emit_ns", 0),
        "p4->phone",
    )
    return ties


def _two_way_offset_ns(t1: float, t2: float, t3: float, t4: float) -> float:
    return ((t1 - t2) + (t4 - t3)) / 2.0


def estimate_offset(ties: list[AcousticTie]) -> AcousticSync:
    """Estimate the phone-minus-P4 offset from a tie set.

    A two-way exchange at one end cancels the air path delay. With only one
    direction available the raw one-way tie is used and the path delay (on the
    order of a millisecond) remains.
    """
    by_name = {tie.name: tie for tie in ties}
    starts = (by_name.get("S"), by_name.get("A_start"))
    ends = (by_name.get("E"), by_name.get("A_end"))

    def end_offset(pair):
        request, ack = pair
        if request and ack:
            return _two_way_offset_ns(
                request.t_phone_utc_ns,
                request.t_p4_utc_ns,
                ack.t_p4_utc_ns,
                ack.t_phone_utc_ns,
            ), request
        if request:
            return request.offset_ns, request
        if ack:
            return ack.offset_ns, ack
        return None, None

    offset_start, tie_start = end_offset(starts)
    offset_end, tie_end = end_offset(ends)
    if offset_start is None and offset_end is None:
        raise ValueError("no usable acoustic ties")
    if offset_start is None:
        offset_start = offset_end
    if offset_end is None:
        offset_end = offset_start

    drift_ppm = 0.0
    if tie_start is not None and tie_end is not None:
        elapsed_s = (tie_end.t_p4_utc_ns - tie_start.t_p4_utc_ns) * 1e-9
        if elapsed_s > 0:
            drift_ppm = (offset_end - offset_start) / elapsed_s * 1e-3
    return AcousticSync(offset_start, offset_end, float(drift_ppm), ties)


def coarse_offset_ns(phone_meta, p4_meta) -> tuple[float, str]:
    """Coarse phone-minus-P4 seed for the gyro correlation.

    A P4 without a UTC fix stamps in its boot/monotonic base while the phone
    is UTC, so the streams share no numeric range. Sources, best first:

    1. ``start_boundary``: both devices apply the same 500 ms boundary rule,
       so the difference is bounded by the pre-UTC grid ambiguity.
    2. ``acoustic``: the two-way tie estimate, or one direction when only one
       was heard.
    3. ``none``: 0.0, correct only when the bases already agree.
    """
    phone = _meta(phone_meta)
    p4 = _meta(p4_meta)
    boundary_phone = phone.get("start_boundary_utc_ns", 0)
    boundary_p4 = p4.get("start_boundary_ns", 0)
    if boundary_phone and boundary_p4:
        # Keep the integer difference exact: converting the epoch-sized values
        # to float first would quantize the seed by hundreds of nanoseconds.
        return boundary_phone - boundary_p4, "start_boundary"
    try:
        ties = acoustic_ties(phone, p4)
        if ties:
            return float(estimate_offset(ties).offset_ns), "acoustic"
    except ValueError:
        pass
    return 0.0, "none"
