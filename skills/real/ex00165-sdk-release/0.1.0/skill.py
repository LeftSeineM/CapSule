def call(owner, *args, **kwargs):
    """Use the existing guarded owner client and preserve its checks."""
    return owner.release_unarmed(*args, **kwargs)
