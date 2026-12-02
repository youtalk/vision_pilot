"""SPAWN_XODR parsing. Run: python3 -m pytest test_spawn_xodr.py -q"""
import sys
from unittest.mock import MagicMock

sys.modules.setdefault("carla", MagicMock())
import pytest
from config_carla import parse_spawn_xodr


def test_parse_spawn_xodr():
    assert parse_spawn_xodr("2,-3,6850") == (2, -3, 6850.0)
    assert parse_spawn_xodr(" 2, -3, 10.5 ") == (2, -3, 10.5)


@pytest.mark.parametrize("bad", ["", "2,-3", "2,-3,x", "2,-3,1,4", "a,b,c"])
def test_parse_spawn_xodr_rejects(bad):
    with pytest.raises(ValueError):
        parse_spawn_xodr(bad)
