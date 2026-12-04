"""Recording helpers: one video of a whole run, timed by simulation time.

GNOME on Wayland does not let other programs capture windows, so the videos are drawn by the programs
themselves: the Qt window grabs its own pixels (gui.py `record` parameter) and record_mujoco renders the
MuJoCo scene offscreen (recorder.py). Both follow /…/state: start when the run leaves `idle`, stop a few
seconds after `done` / `failed`. Frames are written per simulation second, so playback is at real robot
speed even when the simulator runs slower than real time.
"""
import subprocess


class FfmpegWriter:
    def __init__(self, path, width, height, fps):
        self.size = (width, height)
        self.proc = subprocess.Popen(
            ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{width}x{height}', '-r', str(fps), '-i', '-',
             '-c:v', 'libx264', '-preset', 'medium', '-crf', '20', '-pix_fmt', 'yuv420p',
             '-movflags', '+faststart', str(path)],
            stdin=subprocess.PIPE)

    def write(self, rgb, times=1):
        data = rgb.tobytes()
        for _ in range(times):
            self.proc.stdin.write(data)

    def close(self):
        self.proc.stdin.close()
        self.proc.wait()


class RunClip:
    """Decides when to record and how many frames are owed at simulation time t."""
    def __init__(self, fps, tail=3.0):
        self.fps, self.tail = fps, tail
        self.t0 = None
        self.end_at = None
        self.written = 0
        self.finished = False

    def frames_due(self, t, phase):
        """Frames to write now (0 when not recording)."""
        if self.finished or phase is None:
            return 0
        if self.t0 is None:
            if phase in ('idle', 'resetting', 'returning'):
                return 0
            self.t0 = t
        if self.end_at is None and phase in ('done', 'failed'):
            self.end_at = t + self.tail
        if self.end_at is not None and t >= self.end_at:
            self.finished = True
        owed = int((t - self.t0) * self.fps) + 1 - self.written
        self.written += max(owed, 0)
        return max(owed, 0)

    @property
    def duration(self):
        return self.written / self.fps
