def contact_veto(measurements):
    """Keep both sides' findings. An unsupported side never becomes an automatic pass."""
    details = {s: m.get('contact', dict(status='unknown')) for s, m in measurements.items()}
    flagged = [s for s, record in details.items() if record['status'] == 'adjust']
    return dict(adjust=flagged, arms=details)

call = contact_veto
