"""Encode a PNG frame sequence to an H.264 MP4 with Blender's bundled FFmpeg (no extra install).

Run by Blender, not by the project venv:
  /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup --python tools/encode_video.py -- \
      <frames dir> <output.mp4> <fps> [quality: HIGH|MEDIUM|LOW] [bitrate kb/s]
A bitrate (T014) replaces the quality preset by a constant bitrate, so a clip's size is known in advance.
Frames must be named f00000.jpg (or .png), f00001.jpg, ... and all the same size.
"""
import sys
from pathlib import Path

import bpy

args = sys.argv[sys.argv.index("--") + 1:]
frames, out, fps = Path(args[0]).resolve(), Path(args[1]).resolve(), int(args[2])
quality = args[3] if len(args) > 3 else "MEDIUM"
bitrate = int(args[4]) if len(args) > 4 else None
files = sorted(frames.glob("f*.jpg")) or sorted(frames.glob("f*.png"))
if not files:
    sys.exit(f"no frames in {frames}")

first = bpy.data.images.load(str(files[0]))
w, h = first.size
scene = bpy.context.scene
se = scene.sequence_editor_create()
strip = se.strips.new_image("frames", str(files[0]), channel=1, frame_start=1)
for f in files[1:]:
    strip.elements.append(f.name)

scene.frame_start, scene.frame_end = 1, len(files)
scene.render.fps, scene.render.fps_base = fps, 1.0
scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = w, h, 100
scene.render.use_sequencer = True
if hasattr(scene.render.image_settings, "media_type"):   # Blender 5: choose video output first
    scene.render.image_settings.media_type = "VIDEO"
scene.render.image_settings.file_format = "FFMPEG"
ff = scene.render.ffmpeg
ff.format, ff.codec, ff.constant_rate_factor = "MPEG4", "H264", quality
ff.ffmpeg_preset = "GOOD"
if bitrate:
    ff.constant_rate_factor = "NONE"
    ff.video_bitrate, ff.minrate, ff.maxrate, ff.buffersize = bitrate, 0, bitrate, 2 * bitrate
ff.gopsize = fps * 2
ff.audio_codec = "NONE"
scene.view_settings.view_transform = "Standard"     # keep the frames' colours unchanged
scene.render.filepath = str(out)
bpy.ops.render.render(animation=True)
print(f"encoded {len(files)} frames at {fps} fps, {w}x{h}, " + (f"{bitrate} kb/s" if bitrate else quality)
      + f" -> {out}")
