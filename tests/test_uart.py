from unittest.mock import Mock
import pytest
from br_bringup.uart import Session
from br_bringup.uart_test import reply
from br_bringup.wire import frame


def session(drive=True):
    port = Mock()
    port.write.return_value = 17
    link = Session(port, drive)
    link.pending.extend(reply(1, 1))
    link.cycle()
    return link


def test_vectors():
    assert frame(1).hex() == 'a55a0b21010000000000000000960022eb'
    assert frame(2, .25, -.1, .2, enabled=True).hex() == 'a55a0b210200fa009cffc800019600daf4'
    assert reply(1, 1).hex() == 'a55a1b22010001' + '00'*24 + 'cb29'


@pytest.mark.parametrize('state,bad', [(0,0), (6,1), (1,4), (7,0), (8,0), (10,0)])
def test_fault_latched(state, bad):
    link = session()
    link.update((.4, 0., 0.))
    link.pending.extend(reply(2, state, bad))
    link.cycle()
    assert link.error
    link.update((.4, 0., 0.))
    link.pending.extend(reply(3, 1))
    link.cycle()
    link.port.write.assert_called_with(frame(3))
    assert not link.ready


@pytest.mark.parametrize('age,x', [(.101,1.), (-.01,1.), (0.,float('nan'))])
def test_invalid_source(age, x):
    link = session()
    link.update((x, 0., 0.), age)
    link.pending.extend(reply(2, 1))
    link.cycle()
    link.port.write.assert_called_with(frame(2))
    assert link.error


def test_zero_only_and_short_write():
    link = session(False)
    link.update((1., 0., 0.))
    link.port.write.return_value = 2
    with pytest.raises(IOError):
        link.cycle()
    link.port.write.assert_called_with(frame(2))
    assert link.error
