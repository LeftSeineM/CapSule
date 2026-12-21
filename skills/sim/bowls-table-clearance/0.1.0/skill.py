"""Version-pinned access to a public source implementation."""
import importlib
import importlib.util
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[4]
SOURCE = ROOT / 'archive/source/table1000-sim/integrations/robodojo/worker_skills/bowls/table_lift_evidence.py'
PACKAGE_ROOT = ROOT / 'archive/source/table1000-sim'
MODULE = 'table_1000.integrations.robodojo.worker_skills.bowls.table_lift_evidence'
ENTRY = 'signed_clearance'

def load_entrypoint():
    if MODULE.startswith('table_1000.'):
        if 'table_1000' not in sys.modules:
            spec = importlib.util.spec_from_file_location('table_1000', PACKAGE_ROOT / '__init__.py', submodule_search_locations=[str(PACKAGE_ROOT)])
            package = importlib.util.module_from_spec(spec)
            sys.modules['table_1000'] = package
            spec.loader.exec_module(package)
        if Path(sys.modules['table_1000'].__file__).resolve().parent != PACKAGE_ROOT:
            raise ImportError('Use a fresh process without another table_1000 installation')
    elif str(PACKAGE_ROOT) not in sys.path:
        sys.path.insert(0, str(PACKAGE_ROOT))
    module = importlib.import_module(MODULE)
    if Path(module.__file__).resolve() != SOURCE:
        raise ImportError('Resolved module differs from the declared source snapshot')
    return getattr(module, ENTRY)

def call(*args, **kwargs):
    return load_entrypoint()(*args, **kwargs)
