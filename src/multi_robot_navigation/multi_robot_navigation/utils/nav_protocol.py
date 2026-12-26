"""Single scheduler per /nav_path. Each dispatch carries a unique send stamp."""


def segment_id(path):
    stamp = path.header.stamp
    if not stamp.sec and not stamp.nanosec:
        return ""  # Legacy manual path without a scheduler.
    return f"{stamp.sec}.{stamp.nanosec:09d}"
