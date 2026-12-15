"""Per-frame host receipts. No SDK, CAN sockets or real hardware required."""
import errno
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier
from types import SimpleNamespace

import pytest

from uni_robot_agent.integrations.piper_x.hardware.transport import _install_checked_can_send


class Bus:
    def __init__(self, fail_id=None, error_code=errno.ENOBUFS):
        self.fail_id, self.error_code = fail_id, error_code
        self.attempts, self.accepted = [], []

    def send(self, msg, timeout=None):
        self.attempts.append((msg.arbitration_id, timeout))
        if msg.arbitration_id == self.fail_id:
            raise OSError(self.error_code, "injected host error")
        self.accepted.append(msg.arbitration_id)


class SdkComm:
    def __init__(self, bus, after_send=lambda: None):
        self.send_bus, self.after_send = bus, after_send

    def send(self, msg, timeout=None):
        try:
            self.send_bus.send(msg, timeout)
        except OSError as exc:
            if exc.errno not in (errno.ENOBUFS, errno.ENETDOWN):
                raise
            self.last_error = exc
        # A concurrent successful receive can clear last_error before returning.
        self.last_error = None
        self.after_send()


IDS = (0x155, 0x156, 0x157)


@pytest.mark.parametrize("code", [errno.ENOBUFS, errno.ENETDOWN])
@pytest.mark.parametrize("index", range(3))
def test_stop_batch_on_each_unconfirmed_frame(index, code):
    bus = Bus(IDS[index], code)
    comm = SdkComm(bus)
    _install_checked_can_send(comm)
    with pytest.raises(RuntimeError, match=f"0x{IDS[index]:03X}") as err:
        for frame_id in IDS:
            comm.send(SimpleNamespace(arbitration_id=frame_id))
    assert err.value.__cause__.errno == code
    assert bus.attempts == [(x, .05) for x in IDS[:index+1]]
    assert bus.accepted == list(IDS[:index])
    assert comm.last_error is None
    # Independent later dispatch (e.g. a measured-position hold) gets a new receipt.
    bus.fail_id = None
    comm.send(SimpleNamespace(arbitration_id=0x155))
    assert bus.accepted[-1] == 0x155


def test_concurrent_receipts_do_not_cross_threads():
    comm = SdkComm(Bus(0x156), Barrier(2, timeout=2).wait)
    _install_checked_can_send(comm)
    with ThreadPoolExecutor(max_workers=2) as pool:
        ok, failed = [pool.submit(comm.send, SimpleNamespace(arbitration_id=i)) for i in (0x155, 0x156)]
        assert ok.result(timeout=3) is None
        with pytest.raises(RuntimeError, match="0x156"):
            failed.result(timeout=3)


def test_return_without_touching_bus_is_unknown():
    bus = Bus()
    comm = SimpleNamespace(send_bus=bus, send=lambda msg, timeout=None: None)
    _install_checked_can_send(comm)
    with pytest.raises(RuntimeError, match="host write unconfirmed"):
        comm.send(SimpleNamespace(arbitration_id=0x156))
    assert not bus.attempts


def test_replacement_channel_is_rejected_before_write():
    comm = SdkComm(Bus())
    _install_checked_can_send(comm)
    comm.send_bus = Bus()
    with pytest.raises(RuntimeError, match="channel changed"):
        comm.send(SimpleNamespace(arbitration_id=0x156))
    assert not comm.send_bus.attempts


def test_hard_sdk_error_is_preserved_and_not_retried():
    bus = Bus(0x156, errno.ENODEV)
    comm = SdkComm(bus)
    _install_checked_can_send(comm)
    with pytest.raises(OSError) as err:
        comm.send(SimpleNamespace(arbitration_id=0x156))
    assert err.value.errno == errno.ENODEV
    assert bus.attempts == [(0x156, .05)]


def test_delegating_diagnostic_hook_preserves_receipts():
    bus = Bus()
    comm = SdkComm(bus)
    _install_checked_can_send(comm)
    observed_send = bus.send
    log = []

    def logged_send(frame, timeout=None):
        log.append(frame.arbitration_id)
        return observed_send(frame, timeout=timeout)

    bus.send = logged_send
    comm.send(SimpleNamespace(arbitration_id=0x156))
    assert log == bus.accepted == [0x156]


def test_keyword_send_preserves_sdk_result_and_bounds_timeout():
    bus = Bus()
    comm = SimpleNamespace(send_bus=bus)

    def send(msg, timeout=None):
        bus.send(msg=msg, timeout=timeout)
        return "sent"

    comm.send = send
    _install_checked_can_send(comm)
    assert comm.send(msg=SimpleNamespace(arbitration_id=0x155)) == "sent"
    assert bus.attempts == [(0x155, .05)]
