"""Release all command-owned resources even when a callback raises."""


def cleanup(*operations):
    first = None
    for operation in operations:
        try:
            operation()
        except BaseException as error:
            if first is None:
                first = error
    if first is not None:
        raise first
