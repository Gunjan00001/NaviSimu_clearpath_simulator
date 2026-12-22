import numpy as np
import pytest

from navsimu_explorer.map_io import read_occupancy_yaml, read_pgm, save_occupancy_map
from navsimu_explorer.mapper_core import FREE, OCCUPIED, UNKNOWN


def test_roundtrip_flips_rows_and_preserves_values(tmp_path):
    occ = np.array([[FREE, OCCUPIED], [UNKNOWN, FREE]], dtype=np.int8)  # row 0 = min y
    map_yaml, pgm = save_occupancy_map(occ, 0.05, (-1.0, -2.0), str(tmp_path))
    raw = read_pgm(pgm)
    # top PGM row is max y (input row 1 = [UNKNOWN, FREE]); bottom row is input row 0 = [FREE, OCCUPIED]
    assert raw.shape == (2, 2)
    assert raw[0, 0] == 205 and raw[0, 1] == 254 and raw[1, 0] == 254 and raw[1, 1] == 0
    back, res, origin = read_occupancy_yaml(map_yaml)
    assert res == 0.05 and origin == (-1.0, -2.0)
    np.testing.assert_array_equal(back, occ)
    text = (tmp_path / "map.yaml").read_text()
    for line in (
        "image: map.pgm",
        "resolution: 0.05",
        "origin: [-1.0, -2.0, 0.0]",
        "negate: 0",
        "occupied_thresh: 0.65",
        "free_thresh: 0.25",
        "mode: trinary",
    ):
        assert line in text


def test_read_pgm_handles_comments_and_whitespace(tmp_path):
    p = tmp_path / "tiny.pgm"
    p.write_bytes(b"P5\n# a comment\n2 1\n# another\n255\n\x00\xff")
    arr = read_pgm(str(p))
    np.testing.assert_array_equal(arr, np.array([[0, 255]], dtype=np.uint8))


def test_read_pgm_rejects_truncated_or_non_p5(tmp_path):
    bad = tmp_path / "bad.pgm"
    bad.write_bytes(b"P5\n2 2\n255\n\x00")
    with pytest.raises(ValueError):
        read_pgm(str(bad))
    bad.write_bytes(b"P2\n1 1\n255\n0\n")
    with pytest.raises(ValueError):
        read_pgm(str(bad))


def test_save_rejects_unknown_values(tmp_path):
    with pytest.raises(ValueError):
        save_occupancy_map(np.array([[42]], dtype=np.int8), 0.05, (0.0, 0.0), str(tmp_path))
