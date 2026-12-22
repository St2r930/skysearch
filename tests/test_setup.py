"""Checks that the project is installed correctly."""

from importlib.metadata import version

import skysearch


def test_package_is_installed_with_matching_version():
    assert version("skysearch") == skysearch.__version__
