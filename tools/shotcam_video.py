"""Turns shot camera frames into one video per feed, with the robot's state as subtitles.

    python3 tools/shotcam_video.py [shotcam folder]

Looks for shotcam/<run>/feed-NN/ folders (from tools/robot-wifi.sh) and writes feed-NN.mp4 next to
each, skipping ones already made. The subtitles are a soft track: in QuickTime, View > Subtitles.
They are not burned in because Homebrew's ffmpeg has no text-drawing filter.
"""
import json
import subprocess
import sys
from pathlib import Path


def caption(state):
    sightings = ", ".join(
        f"{s['cell']} {'up' if s['raised'] else 'down'} fwd {s['fwd']} left {s['left']} h {s['height']}"
        for s in state.get("sightings", []))
    return (
        f"t {state['seconds']:.1f}s  {state['alliance']} -> {state['cell']}  "
        f"{state['distance_in']} in  aim {state['aim_error_deg']:+.1f} deg\n"
        f"flywheel {state['flywheel']:.0f}/{state['target']:.0f}  battery {state['battery_v']:.2f} V  "
        f"pose ({state['x']}, {state['y']}, {state['heading_deg']:.0f})"
        f"{'' if state['trusted'] else ' NOT TRUSTED'}  fix {state['since_fix_s']:.1f}s ago\n"
        f"{state['snap']}\n{sightings or 'no tags in view'}")


def timestamp(seconds):
    ms = round(seconds * 1000)
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def make_video(feed, fps):
    out = feed.with_suffix(".mp4")
    if out.exists():
        return None
    frames = sorted(feed.glob("frame-*.jpg"))
    if not frames:
        return None
    lines = {}
    info = feed / "info.jsonl"
    if info.exists():
        for line in info.read_text().splitlines():
            if line.strip():
                entry = json.loads(line)
                lines[entry["file"]] = entry["state"]

    # Number the frames 1..n in order, so a dropped frame leaves no gap ffmpeg trips over.
    listing = feed / "frames.txt"
    listing.write_text("".join(f"file '{f.name}'\nduration {1 / fps}\n" for f in frames)
                       + f"file '{frames[-1].name}'\n")
    subs = feed / "state.srt"
    with subs.open("w") as srt:
        for i, frame in enumerate(frames):
            state = lines.get(frame.name)
            text = caption(state) if state else frame.name
            srt.write(f"{i + 1}\n{timestamp(i / fps)} --> {timestamp((i + 1) / fps)}\n{text}\n\n")

    subprocess.run(
        ["ffmpeg", "-loglevel", "error", "-y",
         "-f", "concat", "-safe", "0", "-i", str(listing),
         "-i", str(subs),
         "-map", "0:v", "-map", "1:s",
         "-c:v", "libx264", "-pix_fmt", "yuv420p", "-r", str(fps),
         "-c:s", "mov_text", "-metadata:s:s:0", "language=eng",
         str(out)],
        check=True)
    listing.unlink()
    return out


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / "shotcam"
    made = 0
    for feed in sorted(root.glob("*/feed-*")):
        if feed.is_dir():
            out = make_video(feed, fps=4)
            if out:
                made += 1
                print(out)
    print(f"{made} new video(s) in {root}")


if __name__ == "__main__":
    main()
