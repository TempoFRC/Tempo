"""Native drivetrain codes are independent of enum ordering."""

from tempo import Control


def test_kind_code_matches_native_mapping() -> None:
    expected = {Control.Base.TRAJECTORY: 0, Control.Base.DIFFERENTIAL: 2}
    assert set(Control.Base) == set(expected)
    for base, code in expected.items():
        instance = Control._of_base(base, track_m=0.6)
        assert instance.base is base
        assert instance._kind_code == code
