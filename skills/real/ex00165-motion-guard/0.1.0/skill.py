def call(owner, *args, **kwargs):
    """Use the existing guarded owner client and preserve its checks."""
    return owner.prepare(*args, **kwargs)
