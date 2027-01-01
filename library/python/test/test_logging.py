# pylint: disable=import-outside-toplevel
import logging
import signal
import sys

import pytest


class CallbackHandler(logging.Handler):
    """Log handler that calls the given function for each message."""

    def __init__(self, callback):
        super().__init__()
        self.callback = callback

    def emit(self, record):
        self.callback()


@pytest.fixture(name="logger")
def fixture_logger():
    logger = logging.getLogger("pywavemap")
    handlers = list(logger.handlers)
    yield logger
    logger.handlers = handlers
    logger.setLevel(logging.NOTSET)


def log_warning(path="missing.wvmp"):
    """Make the C++ library log a warning, by loading a file that is missing."""
    import pywavemap as wave

    assert wave.Map.load(path) is None


def log_error():
    """Make the C++ library log an error, by passing an unsupported type."""
    import pywavemap as wave

    wave.param.Value(object())


def test_forwards_messages_with_their_level_and_location(caplog, capfd):
    log_warning()
    log_error()

    warning, error = caplog.records
    assert warning.name == error.name == "pywavemap"
    assert warning.levelno == logging.WARNING
    assert warning.filename == "file_conversions.cc"
    assert warning.lineno > 0
    assert "missing.wvmp" in warning.getMessage()
    assert error.levelno == logging.ERROR
    assert error.filename == "param.cc"
    assert "unsupported type" in error.getMessage()

    # Check that messages aren't also printed by the C++ library
    assert capfd.readouterr().err == ""


def test_does_not_format_messages(caplog):
    log_warning("100%_{x}_%s_%d.wvmp")
    assert "100%_{x}_%s_%d.wvmp" in caplog.messages[0]


def test_respects_logger_level(caplog, logger):
    logger.setLevel(logging.ERROR)
    log_warning()
    log_error()
    assert [record.levelno for record in caplog.records] == [logging.ERROR]


def test_survives_exceptions_in_handlers(monkeypatch, logger):

    def raise_error():
        raise RuntimeError("Broken handler")

    reported = []
    monkeypatch.setattr(sys, "unraisablehook",
                        lambda args: reported.append(args.exc_type))
    logger.addHandler(CallbackHandler(raise_error))
    log_warning()
    assert reported == [RuntimeError]


def test_passes_on_keyboard_interrupts(logger):
    logger.addHandler(
        CallbackHandler(lambda: signal.raise_signal(signal.SIGINT)))
    with pytest.raises(KeyboardInterrupt):
        log_warning()
