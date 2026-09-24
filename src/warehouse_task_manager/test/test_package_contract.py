"""Package contract self-check: importable module and no version drift."""

# 版本漂移是发布与排障时最难查的一类问题（"装的是哪个版本"全靠猜），
# 所以在每个 Python 包里钉一条断言，代价几乎为零。
# 注意：docstring 摘要行必须以 ASCII 句点结尾，中文句号会被 pep257 判为 D400/D415。

import importlib
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

PKG_NAME = 'warehouse_task_manager'


def test_module_is_importable():
    module = importlib.import_module(PKG_NAME)
    assert hasattr(module, '__version__'), 'package must expose __version__'


def test_version_matches_package_xml():
    module = importlib.import_module(PKG_NAME)
    package_xml = os.path.join(get_package_share_directory(PKG_NAME), 'package.xml')
    declared = ET.parse(package_xml).getroot().find('version').text.strip()
    assert module.__version__ == declared, (
        'version drift: __init__.py=%s package.xml=%s' % (module.__version__, declared)
    )


def test_setup_py_declares_same_version():
    """The version declared in setup.py is release metadata too, so it must not drift."""
    module = importlib.import_module(PKG_NAME)
    setup_py = os.path.join(os.path.dirname(__file__), '..', 'setup.py')
    with open(setup_py, encoding='utf-8') as handle:
        content = handle.read()
    assert "'%s'" % module.__version__ in content
