"""Refuse to relabel cached predictions after numerical inputs or source change."""


def assert_compatible(previous,current):
    for key in ['config_sha256','selection','proposed_revision','calibration_seconds','source_sha256']:
        if previous.get(key)!=current.get(key):
            raise ValueError('Cannot resume: '+key+' changed; choose a new --output to keep prediction provenance correct')
