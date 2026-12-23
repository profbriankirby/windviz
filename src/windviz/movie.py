"""
windviz.movie -- writing MP4 movies and still images from matplotlib figures.

Movies go through matplotlib's FFMpegWriter (H.264).  The ffmpeg program comes from the
imageio-ffmpeg package (installed with windviz), so nothing else needs installing; an ffmpeg on
the PATH is used if imageio-ffmpeg is missing.  A movie is written to a temporary name first and
renamed when complete, so a stopped run never leaves a broken file under the real name.
Packages: matplotlib, imageio-ffmpeg (optional).
"""

import os
from contextlib import contextmanager
from pathlib import Path

import matplotlib


def ffmpeg_path():
    """The ffmpeg executable: imageio-ffmpeg's, else the PATH's ("ffmpeg")."""
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:                              # not installed, or its download failed
        return "ffmpeg"


@contextmanager
def writing(fig, path, fps=24, dpi=100, bitrate=2400):
    """with writing(fig, "out.mp4") as grab: ... grab() after drawing each frame."""
    from matplotlib.animation import FFMpegWriter
    matplotlib.rcParams["animation.ffmpeg_path"] = ffmpeg_path()
    path = Path(path)
    tmp = path.with_name(path.stem + ".partial" + path.suffix)
    w = FFMpegWriter(fps=fps, bitrate=bitrate, codec="h264", extra_args=["-pix_fmt", "yuv420p"])
    with w.saving(fig, str(tmp), dpi):
        yield w.grab_frame
    os.replace(tmp, path)


def still(fig, path, dpi=150):
    """Save a still image (PNG) and return its path."""
    fig.savefig(path, dpi=dpi, bbox_inches="tight")
    return Path(path)
