"""Lint tests for mmbot_moveit_config."""

from ament_flake8.main import main_with_errors
from ament_pep257.main import main as pep257_main
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    """Verify code conforms to flake8 style rules."""
    rc, errors = main_with_errors(argv=[])
    assert rc == 0, f'Found {len(errors)} flake8 errors:\n' + '\n'.join(errors)


@pytest.mark.pep257
@pytest.mark.linter
def test_pep257():
    """Verify code conforms to pep257 docstring rules."""
    rc = pep257_main(argv=[])
    assert rc == 0, 'Found pep257 errors'
