import os
import zlib

import pytest

from gripguard_bridge import protocol as P

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def test_sizes_match_srs():
    assert P.INPUT_SIZE == 204
    assert P.OUTPUT_SIZE == 100


def test_crc_is_crc32_ieee():
    assert zlib.crc32(b"123456789") == 0xCBF43926


def test_input_roundtrip():
    p = P.InputPacket(seq=5, sim_time_ns=123, speed_mps=10.5, req_steer_rad=-0.02, validity=P.V_PREVIEW,
                      preview_count=2, preview_ds_m=3.0, preview_curvature=[0.01, 0.02] + [0.0] * 14)
    q = P.decode_input(P.encode_input(p))
    assert q.seq == 5 and q.sim_time_ns == 123 and q.validity == P.V_PREVIEW
    assert q.speed_mps == pytest.approx(10.5) and q.preview_curvature[1] == pytest.approx(0.02)


def test_output_roundtrip_and_names():
    o = P.OutputPacket(seq=1, source_seq=9, decision=1, state=2, evidence=2,
                       reasons=P.REASON_BIT["SLIP_EVIDENCE"] | P.REASON_BIT["PREVIEW_SPEED_EXCEEDED"])
    q = P.decode_output(P.encode_output(o))
    assert q.decision_name == "CONSTRAIN" and q.state_name == "LIMITED" and q.evidence_name == "SLIP_LIMITED"
    assert set(q.reason_names) == {"SLIP_EVIDENCE", "PREVIEW_SPEED_EXCEEDED"}


def test_corruption_rejected():
    b = bytearray(P.encode_input(P.InputPacket(seq=1)))
    b[40] ^= 1
    with pytest.raises(P.ProtocolError):
        P.decode_input(bytes(b))
    with pytest.raises(P.ProtocolError):
        P.decode_input(bytes(b[:-1]))


def test_vectors_file_matches_encoder():
    """The shared vectors (also checked by the C++ tests) still decode and re-encode identically."""
    path = os.path.join(ROOT, "test_vectors", "protocol_vectors.txt")
    if not os.path.exists(path):
        pytest.skip("run scripts/gen_test_vectors.py")
    for line in open(path):
        if line.startswith("#") or not line.strip():
            continue
        kind, hexs, _ = line.rstrip("\n").split("|")
        data = bytes.fromhex(hexs)
        if kind == "input":
            assert P.encode_input(P.decode_input(data)) == data
        elif kind == "output":
            assert P.encode_output(P.decode_output(data)) == data
        else:
            with pytest.raises(P.ProtocolError):
                P.decode_input(data)
