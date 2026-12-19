"""Text output with LF line endings on every OS, so outputs are byte-identical on Windows and Linux.

Python's text mode turns "\\n" into "\\r\\n" on Windows; ORB-SLAM2 then reads "<stamp>\\r" as a
file name (LOG.md M2.7).
"""
import numpy as np


def savetxt_lf(path, arr, **kwargs):
    """np.savetxt to `path`, always with "\\n" line endings."""
    with open(path, "w", newline="\n") as f:
        np.savetxt(f, arr, **kwargs)
