"""Exception classes, message spellings and refusal order across core queries."""

import copy
import json
from pathlib import Path

import pytest

from tempo._authoring import query
from tempo.composer import Composer
from tempo.game_pack import GamePack
from tempo.tempo_facade import Tempo
from .conftest import _make_test_config, _setup_facade

FIXTURE = json.loads((Path(__file__).resolve().parents[2]
                     / 'tests/fixtures/api/authoringRefusals.json').read_text())


@pytest.mark.parametrize('case', FIXTURE['cases'], ids=lambda c: c['name'])
def test_shared_refusal_types_and_messages(case):
    pack = GamePack.from_toml('\n'.join(FIXTURE['pack']))
    try:
        with pytest.raises(Exception) as refusal:
            query(copy.deepcopy(case['request']), pack)
        assert type(refusal.value).__name__ == FIXTURE['types'][case['codes'][0]]['python']
        assert str(refusal.value) == case['messages']['python']
    finally:
        pack.close()


@pytest.mark.parametrize('start,target,part', [((25., 1., 0.), (26., 2.), 'start pose x'),
                                             ((1., 1., 0.), (25., 2.), 'target x')])
def test_freeze_checks_coordinates_authored_before_a_pack(start, target, part):
    Tempo.reset_for_testing()
    Tempo._active_config = _make_test_config()
    route = Composer.start_at(*start).to(*target)
    pack = GamePack.from_toml('\n'.join(FIXTURE['pack']))
    try:
        _setup_facade(_make_test_config(), pack)
        with pytest.raises(ValueError, match=part):
            route._new_runtime_for_testing()
        assert not route.is_frozen()
    finally:
        Tempo.reset_for_testing()
        pack.close()
