import numpy as np
import pytest

from p4slam_analysis import export


def test_shard_boundaries(tmp_path):
    paths = export.export_shards(
        tmp_path, "dataset", shard_size=4, ts_ns=np.arange(10), values=np.arange(10) * 2
    )
    assert len(paths) == 3
    first = np.load(paths[0])
    assert np.array_equal(first["ts_ns"], np.arange(4))
    assert np.array_equal(first["values"], np.arange(4) * 2)
    last = np.load(paths[-1])
    assert np.array_equal(last["ts_ns"], [8, 9])


def test_rejects_length_mismatch_and_scalars(tmp_path):
    with pytest.raises(ValueError, match="length mismatch"):
        export.export_shards(tmp_path, "dataset", a=np.arange(3), b=np.arange(4))
    with pytest.raises(ValueError, match="scalar"):
        export.export_shards(tmp_path, "dataset", a=np.array(3))
    with pytest.raises(ValueError, match="no arrays"):
        export.export_shards(tmp_path, "dataset")


def test_removes_stale_shards(tmp_path):
    old = export.export_shards(tmp_path, "dataset", shard_size=2, ts_ns=np.arange(6))
    assert len(old) == 3
    new = export.export_shards(tmp_path, "dataset", shard_size=6, ts_ns=np.arange(6))
    assert len(new) == 1
    assert sorted(path.name for path in tmp_path.glob("dataset-*")) == [
        "dataset-0000.npz"
    ]


def test_hdf5_roundtrip_when_available(tmp_path):
    h5py = pytest.importorskip("h5py")
    paths = export.export_shards(
        tmp_path, "dataset", fmt="h5", ts_ns=np.arange(5), values=np.arange(5)
    )
    with h5py.File(paths[0], "r") as handle:
        assert np.array_equal(handle["ts_ns"][:], np.arange(5))
