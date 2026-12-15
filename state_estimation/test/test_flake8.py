#!/usr/bin/env python3
"""
Created on Sat Dec 05 03:18:15 2026

Run ament_flake8 on the package with the [flake8] configuration in setup.cfg.

@author: Andrew Schwebel
"""

from __future__ import annotations

import os

import pytest
from ament_flake8.main import main_with_errors


#: Package root directory checked by flake8.
PACKAGE_ROOT = os.path.join( os.path.dirname( __file__ ), ".." )


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8() -> None:
    """
    The package has no flake8 errors outside the layout rules that setup.cfg ignores.
    """


    # pseudo-code:
    # errors = ament_flake8( package root, config = setup.cfg )
    # pass when there are none


    rc, errors = main_with_errors( argv = [ "--config", os.path.join( PACKAGE_ROOT, "setup.cfg" ), PACKAGE_ROOT ] )


    assert rc == 0, f"Found {len( errors )} code style errors / warnings:\n" + "\n".join( errors )
