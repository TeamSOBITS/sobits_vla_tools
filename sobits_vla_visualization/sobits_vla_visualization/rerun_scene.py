# Copyright (c) 2026, Team SOBITS
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
#
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
#
# * Neither the name of the copyright holder nor the names of its
#   contributors may be used to endorse or promote products derived from this
#   software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

"""Rerun side of the inference visualizer: recordings, layout and what gets logged where."""

import os
import re
import tempfile
from typing import Dict, Iterable, List, Optional, Sequence, Tuple
import uuid

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from sobits_vla_visualization.chunk_track import grip_color, grip_fraction

APP_ID = 'sobits_vla_inference'
COLORS = {'chunk': (255, 170, 0), 'chunk_start': (255, 215, 60), 'chunk_end': (215, 50, 20),
          'done': (150, 150, 150), 'due': (255, 120, 0),
          'error': (230, 0, 40), 'sent': (60, 140, 255), 'meas': (190, 30, 190),
          'belief': (0, 200, 200), 'ghost': (0, 170, 255, 80)}
BACKGROUND = (240, 240, 240)  # trails fade into this (lines ignore alpha)
UI = rr.components.Radius.ui_points  # screen-space width: stays readable at any zoom
AXIS_COLORS = [(230, 60, 60), (60, 200, 60), (60, 110, 230)]
# Plots: one shade per side so left and right read apart (unknown sides fall back to COLORS).
SIDE_SHADES = {'left': {'due': (255, 200, 90), 'sent': (130, 200, 255), 'clamp': (150, 150, 150),
                        'jump': (255, 200, 90), 'state': (0, 220, 220)},
               'right': {'due': (230, 110, 0), 'sent': (20, 90, 220), 'clamp': (60, 60, 60),
                         'jump': (230, 110, 0), 'state': (0, 130, 130)}}


def shade(side: str, kind: str):
    return SIDE_SHADES.get(side, {}).get(kind, (120, 120, 120))


def resolve_package_uris(urdf: str) -> str:
    """package://pkg/... -> file://<share>/pkg/...; Rerun reads plain files only."""
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

    def sub(m):
        try:
            return 'file://' + os.path.join(get_package_share_directory(m.group(1)), m.group(2))
        except PackageNotFoundError:
            return m.group(0)
    return re.sub(r'package://([^/]+)/([^"\']+)', sub, urdf)


def write_urdf(urdf: str) -> str:
    fd, path = tempfile.mkstemp(prefix='sobits_vla_viz_', suffix='.urdf')
    with os.fdopen(fd, 'w') as f:
        f.write(resolve_package_uris(urdf))
    return path


def joint_limits(urdf_path: str) -> Dict[str, Tuple[float, float]]:
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path)
    return {j.name: (j.limit_lower, j.limit_upper) for j in tree.joints()
            if j.limit_lower is not None and j.limit_upper is not None}


def _plots(name: str, origin: str) -> rrb.TimeSeriesView:
    return rrb.TimeSeriesView(name=name, origin=origin)


def blueprint(fixed_frame: str, cameras: Sequence[str], sides: Sequence[str],
              has_joints: bool = False, has_base: bool = False,
              look_at: Optional[np.ndarray] = None, view_distance: float = 0.7) -> rrb.Blueprint:
    """3D scene + camera column on top; tabs of plots below. `look_at` aims the 3D eye."""
    eye = None
    if look_at is not None:
        # Front-left of and above the hands, `view_distance` out.
        d = np.array([0.45, 0.4, 0.35]) * view_distance / np.linalg.norm([0.45, 0.4, 0.35])
        eye = rrb.EyeControls3D(position=np.asarray(look_at) + d,
                                look_target=np.asarray(look_at))
    scene = rrb.Spatial3DView(
        name='scene', origin='/',
        contents=['/robot/**', '/ghost/**', '/tf/**', '/tf_static/**', '/ee/**'],
        spatial_information=rrb.SpatialInformation(target_frame=fixed_frame),
        eye_controls=eye)
    cams = [rrb.Spatial2DView(name=c, origin=f'/cams/{c}') for c in cameras]
    top = rrb.Horizontal(scene, rrb.Vertical(*cams), column_shares=[3, 1]) if cams else scene
    tabs = [
        rrb.Horizontal(_plots('EE tracking [m]', '/plots/track'),
                       _plots('gripper: predicted / sent / measured', '/plots/grip'),
                       name='tracking'),
        rrb.Horizontal(_plots('inference latency [ms] / rows skipped / chunk period [ms]',
                              '/plots/timing'),
                       _plots('chunk switch jump [m]', '/plots/jump'),
                       _plots('model state vs measured TCP [m]', '/plots/state'),
                       name='chunks'),
        rrb.Horizontal(*[_plots(f'{s} TCP xyz: predicted (thin) vs measured', f'/plots/pos/{s}')
                         for s in sides] or [_plots('TCP xyz', '/plots/pos')], name='TCP xyz'),
    ]
    if has_joints:
        tabs.append(rrb.Horizontal(_plots('joints: predicted / sent / measured', '/plots/joint'),
                                   name='joints'))
    if has_base:
        tabs.append(rrb.Horizontal(_plots('base velocity: predicted / sent', '/plots/base'),
                                   name='base'))
    return rrb.Blueprint(rrb.Vertical(top, rrb.Tabs(*tabs), row_shares=[3, 1]),
                         rrb.TimePanel(state='expanded', timeline='sim_time'),
                         collapse_panels=True)


class Recorder:
    """One Rerun recording per episode: live to the relay, optionally also to an .rrd."""

    def __init__(self, url: str, save_dir: str = '') -> None:
        self.url = url
        self.save_dir = save_dir
        self.rec: Optional[rr.RecordingStream] = None
        self.path = ''

    def start(self, name: str, bp: rrb.Blueprint, save: bool = True) -> rr.RecordingStream:
        """Open a recording; `save=False` keeps it live only (between episodes)."""
        if self.rec is not None:
            self.rec.flush()  # the old stream (and its file) closes once dropped
        self.rec = rr.RecordingStream(APP_ID, recording_id=uuid.uuid4())
        sinks = [rr.GrpcSink(self.url)]
        self.path = ''
        if self.save_dir and save:
            os.makedirs(self.save_dir, exist_ok=True)
            safe = re.sub(r'[^A-Za-z0-9_.-]+', '_', name).strip('_')
            self.path = os.path.join(self.save_dir, f'{safe}.rrd')
            sinks.append(rr.FileSink(self.path))
        rr.set_sinks(*sinks, default_blueprint=bp, recording=self.rec)
        rr.send_recording_name(name, recording=self.rec)
        return self.rec

    def set_time(self, t_ns: int) -> None:
        rr.set_time('sim_time', duration=t_ns * 1e-9, recording=self.rec)

    def log(self, path: str, *archetypes, static: bool = False) -> None:
        rr.log(path, *archetypes, static=static, recording=self.rec)

    def blueprint(self, bp: rrb.Blueprint) -> None:
        rr.send_blueprint(bp, recording=self.rec)

    def flush(self) -> None:
        if self.rec is not None:
            self.rec.flush()


def log_urdf(recorder: Recorder, urdf_path: str) -> None:
    """Visual geometry bound to the URDF link frames; poses come from TF."""
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix='/robot')
    # Collision meshes have no material: drawn white over the visuals, they hide the colours.
    rr.send_chunks([c for c in tree.stream(include_joint_transforms=False)
                    if '/collision_geometries' not in str(c.entity_path)], recording=recorder.rec)


def log_ghost_meshes(recorder: Recorder, meshes: Dict[str, Tuple[np.ndarray, np.ndarray]],
                     frame_prefix: str = 'pred/') -> None:
    """Tinted see-through copy of the robot, one mesh per link bound to `<prefix><link>`."""
    for link, (v, n) in meshes.items():
        path = f'/ghost/mesh/{link}'
        recorder.log(path, rr.Mesh3D(vertex_positions=v, vertex_normals=n,
                                     albedo_factor=COLORS['ghost']),
                     rr.CoordinateFrame(f'{frame_prefix}{link}'), static=True)


def log_ghost_pose(recorder: Recorder, root: str, poses: Dict[str, np.ndarray],
                   frame_prefix: str = 'pred/') -> None:
    """Place every ghost link (pose in the URDF root frame)."""
    for link, m in poses.items():
        recorder.log(f'/ghost/tf/{link}', rr.Transform3D(
            translation=m[:3, 3], mat3x3=m[:3, :3], parent_frame=root,
            child_frame=f'{frame_prefix}{link}'))


def log_transform(recorder: Recorder, path: str, parent: str, child: str, xyz, quat_xyzw,
                  static: bool = False) -> None:
    recorder.log(path, rr.Transform3D(translation=xyz, quaternion=quat_xyzw,
                                      parent_frame=parent, child_frame=child), static=static)


def bind_frames(recorder: Recorder, frames: Dict[str, str]) -> None:
    """Pin each entity to a TF frame (static CoordinateFrame) so its points read in it."""
    for path, frame in frames.items():
        recorder.log(path, rr.CoordinateFrame(frame), static=True)


def _segments(pos: np.ndarray) -> List[np.ndarray]:
    return [pos[i:i + 2] for i in range(len(pos) - 1)]


def _blend(a, b, t: np.ndarray) -> np.ndarray:
    t = np.asarray(t, float)[:, None]
    return (np.asarray(a[:3], float) * (1 - t) + np.asarray(b[:3], float) * t).astype(np.uint8)


def log_chunk(recorder: Recorder, side: str, pos: np.ndarray, rots: Optional[np.ndarray],
              grip: Optional[np.ndarray], limits: Optional[Tuple[float, float]],
              previous: Iterable[np.ndarray]) -> None:
    """
    Predicted TCP path, light (first row) to dark (last row); dots = gripper per row.

    Gripper open/close switches get a labelled marker; TCP axes at the first and last rows.
    """
    base = f'/ee/{side}/chunk'
    segs = _segments(pos)
    recorder.log(f'{base}/path', rr.LineStrips3D(
        segs, colors=_blend(COLORS['chunk_start'], COLORS['chunk_end'],
                            np.linspace(0, 1, max(len(segs), 1))[:len(segs)]), radii=UI(3.5)))
    frac = [grip_fraction(v, limits) for v in grip] if grip is not None else None
    colors = [grip_color(f) for f in frac] if frac else [COLORS['chunk']] * len(pos)
    recorder.log(f'{base}/rows', rr.Points3D(pos, colors=colors, radii=UI(3.0)))
    flips = [i for i in range(1, len(frac or [])) if (frac[i] >= 0.5) != (frac[i - 1] >= 0.5)]
    recorder.log(f'{base}/switch', rr.Points3D(
        pos[flips] if flips else np.zeros((0, 3)), radii=UI(9.0),
        colors=[grip_color(frac[i]) for i in flips],
        labels=['open' if frac[i] >= 0.5 else 'close' for i in flips]))
    prev = [p for p in previous if len(p)]  # oldest first; older = paler
    recorder.log(f'{base}/previous', rr.LineStrips3D(
        prev, colors=_blend(COLORS['chunk'], BACKGROUND, np.linspace(0.85, 0.6, len(prev))),
        radii=UI(1.0)))
    if rots is None or not len(rots):
        return
    origins, vectors, cols = [], [], []
    for i in sorted({0, len(rots) - 1}):
        for a in range(3):
            origins.append(pos[i])
            vectors.append(rots[i][:, a] * 0.04)
            cols.append(AXIS_COLORS[a])
    recorder.log(f'{base}/axes', rr.Arrows3D(vectors=vectors, origins=origins, colors=cols,
                                             radii=UI(1.5)))


def log_progress(recorder: Recorder, side: str, pos: np.ndarray, i: int,
                 measured: Optional[np.ndarray]) -> None:
    """Rows already due greyed out, the row due now, and a line from it to the measured TCP."""
    base = f'/ee/{side}/chunk'
    done = pos[:i + 1]
    recorder.log(f'{base}/done', rr.LineStrips3D([done] if len(done) >= 2 else [],
                                                 colors=[COLORS['done']], radii=UI(4.5)))
    recorder.log(f'{base}/due', rr.Points3D([pos[i]], colors=[COLORS['due']], radii=UI(7.0)))
    recorder.log(f'{base}/error', rr.LineStrips3D(
        [[measured, pos[i]]] if measured is not None else [], colors=[COLORS['error']],
        radii=UI(2.0)))


def log_trail(recorder: Recorder, path: str, pts: List[np.ndarray], color) -> None:
    """Trail fading with age into the background; a dot at the newest point."""
    if len(pts) >= 2:
        segs = _segments(np.asarray(pts))
        fade = 0.85 * (1 - np.linspace(0, 1, len(segs))) ** 1.5
        recorder.log(f'{path}/trail', rr.LineStrips3D(
            segs, colors=_blend(color, BACKGROUND, fade), radii=UI(2.5)))
    if pts:
        recorder.log(f'{path}/now', rr.Points3D([pts[-1]], colors=[color], radii=UI(5.0)))


def log_point(recorder: Recorder, path: str, p: np.ndarray, color, radius: float = 0.012,
              label: Optional[str] = None) -> None:
    recorder.log(path, rr.Points3D([p], colors=[color], radii=radius,
                                   labels=[label] if label else None))


def log_scalar(recorder: Recorder, path: str, value: float) -> None:
    recorder.log(path, rr.Scalars([float(value)]))


def style_series(recorder: Recorder, path: str, color, name: str, width: float = 2.0) -> None:
    recorder.log(path, rr.SeriesLines(colors=[color], names=[name], widths=[width]), static=True)


def log_image(recorder: Recorder, name: str, data: bytes = b'', fmt: str = 'jpeg',
              array: Optional[np.ndarray] = None, depth: Optional[np.ndarray] = None) -> None:
    path = f'/cams/{name}'
    if depth is not None:
        recorder.log(path, rr.DepthImage(depth, meter=1000.0 if depth.dtype == np.uint16 else 1.0))
    elif array is not None:
        recorder.log(path, rr.Image(array, color_model='RGB' if array.ndim == 3 else 'L'))
    else:
        media = 'image/png' if 'png' in fmt else 'image/jpeg'
        recorder.log(path, rr.EncodedImage(contents=data, media_type=media))


def clear(recorder: Recorder, path: str) -> None:
    recorder.log(path, rr.Clear(recursive=True))


def log_text(recorder: Recorder, text: str, level: str = 'INFO') -> None:
    recorder.log('/events', rr.TextLog(text, level=level))
