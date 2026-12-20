# Driver register helpers (no klippy and no numpy imports: also used by
# the status at every start)
#
# This file may be distributed under the terms of the GNU GPLv3 license.


def has_field(tmc, name):
    """True if the driver has this register field."""
    fields = getattr(tmc, "fields", None)
    return fields is not None and \
        fields.lookup_register(name, None) is not None
