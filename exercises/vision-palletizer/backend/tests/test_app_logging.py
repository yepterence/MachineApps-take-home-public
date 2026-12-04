"""Tests for app_logging. Run with: pytest tests/test_app_logging.py -v"""

import logging
import re
from logging.handlers import RotatingFileHandler

import pytest

from app_logging import MAX_LOG_BYTES, setup_logging


@pytest.fixture
def clean_root_logger():
    root = logging.getLogger()
    saved_handlers, saved_level = list(root.handlers), root.level
    yield root
    for handler in list(root.handlers):
        if handler not in saved_handlers:
            root.removeHandler(handler)
            handler.close()
    root.setLevel(saved_level)


def test_writes_formatted_line_to_default_app_log(tmp_path, clean_root_logger):
    log_path = setup_logging(log_dir=tmp_path / "logs")

    logging.getLogger("robot.motion").info("hello")
    logging.getLogger("robot.motion").error("boom")
    for handler in clean_root_logger.handlers:
        handler.flush()

    assert log_path == tmp_path / "logs" / "app.log"
    lines = log_path.read_text().splitlines()
    pattern = r"^\[\d{4}-\d{2}-\d{2} [\d:,]+\] \[robot\.motion\] \[(INFO|ERROR)\] \[(hello|boom)\]$"
    assert len(lines) == 2
    assert all(re.match(pattern, line) for line in lines)


def test_rotates_at_10mb_and_logs_to_console(tmp_path, clean_root_logger):
    setup_logging(log_dir=tmp_path)

    file_handlers = [
        h for h in clean_root_logger.handlers if isinstance(h, RotatingFileHandler)
    ]
    console = [
        h
        for h in clean_root_logger.handlers
        if type(h) is logging.StreamHandler
    ]
    assert len(file_handlers) == 1
    assert file_handlers[0].maxBytes == MAX_LOG_BYTES == 10 * 1024 * 1024
    assert file_handlers[0].backupCount > 0
    assert len(console) >= 1


def test_setup_is_idempotent(tmp_path, clean_root_logger):
    setup_logging(log_dir=tmp_path)
    setup_logging(log_dir=tmp_path)

    ours = [
        h
        for h in clean_root_logger.handlers
        if getattr(h, "_palletizer_handler", False)
    ]
    assert len(ours) == 2
