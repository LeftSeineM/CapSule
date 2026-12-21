import sys
from pathlib import Path


def call(runtime_dir, *, source_root, expected_serial):
    """Bind the locally configured client to its existing session."""
    if not expected_serial or expected_serial.startswith('CONFIGURE_'):
        raise ValueError('Set the local expected device identity')
    source_root = Path(source_root).resolve(strict=True)
    sys.path.insert(0, str(source_root))
    try:
        import sdk65_sol_client as client
        if Path(client.__file__).resolve().parent != source_root or client.SERIAL != expected_serial:
            raise RuntimeError('Owner client path or configured identity mismatch')
        return client.SolClient(Path(runtime_dir))
    finally:
        sys.path.remove(str(source_root))
