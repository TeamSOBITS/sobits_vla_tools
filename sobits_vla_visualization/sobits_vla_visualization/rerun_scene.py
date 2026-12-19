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
COLORS = {'chunk': (255, 170, 0), 'prev': (255, 170, 0, 70), 'sent': (80, 160, 255),
          'meas': (200, 40, 200), 'belief': (0, 200, 200), 'ghost': (0, 190, 255)}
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
              look_at: Optional[np.ndarray] = None) -> rrb.Blueprint:
    """3D scene + camera column on top; tabs of plots below. `look_at` aims the 3D eye."""
    eye = None
    if look_at is not None:
        # Front-left of and above the hands: arm, gripper and target stay in view.
        eye = rrb.EyeControls3D(position=np.asarray(look_at) + [1.1, 1.0, 0.9],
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

    def start(self, name: str, bp: rrb.Blueprint) -> rr.RecordingStream:
        self.rec = rr.RecordingStream(APP_ID, recording_id=uuid.uuid4())
        sinks = [rr.GrpcSink(self.url)]
        self.path = ''
        if self.save_dir:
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
    """Geometry bound to the URDF link frames; poses come from TF."""
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix='/robot')
    rr.send_chunks(tree.stream(include_joint_transforms=False), recording=recorder.rec)


def log_ghost(recorder: Recorder, segments: List[Tuple[np.ndarray, np.ndarray]],
              joints: np.ndarray) -> None:
    """Predicted robot as a skeleton (link-to-link lines, joint dots) in the URDF root frame."""
    recorder.log('/ghost/links', rr.LineStrips3D([np.array(s) for s in segments],
                                                 colors=[COLORS['ghost']], radii=0.006))
    recorder.log('/ghost/joints', rr.Points3D(joints, colors=[COLORS['ghost']], radii=0.012))


def log_transform(recorder: Recorder, path: str, parent: str, child: str, xyz, quat_xyzw,
                  static: bool = False) -> None:
    recorder.log(path, rr.Transform3D(translation=xyz, quaternion=quat_xyzw,
                                      parent_frame=parent, child_frame=child), static=static)


def bind_frames(recorder: Recorder, frames: Dict[str, str]) -> None:
    """Pin each entity to a TF frame (static CoordinateFrame) so its points read in it."""
    for path, frame in frames.items():
        recorder.log(path, rr.CoordinateFrame(frame), static=True)


def log_chunk(recorder: Recorder, side: str, pos: np.ndarray, rots: Optional[np.ndarray],
              grip: Optional[np.ndarray], limits: Optional[Tuple[float, float]],
              previous: Iterable[np.ndarray]) -> None:
    """Predicted TCP path: line, one dot per row (gripper colour), axes at first/mid/last row."""
    colors = ([grip_color(grip_fraction(v, limits)) for v in grip] if grip is not None
              else [COLORS['chunk']] * len(pos))
    base = f'/ee/{side}/chunk'
    recorder.log(f'{base}/path', rr.LineStrips3D([pos], colors=[COLORS['chunk']], radii=0.003))
    recorder.log(f'{base}/rows', rr.Points3D(pos, colors=colors, radii=0.006))
    prev = [p for p in previous if len(p)]
    recorder.log(f'{base}/previous', rr.LineStrips3D(prev, colors=[COLORS['prev']] * len(prev),
                                                     radii=0.0015))
    if rots is None or not len(rots):
        return
    origins, vectors, cols = [], [], []
    for i in sorted({0, len(rots) // 2, len(rots) - 1}):
        for a in range(3):
            origins.append(pos[i])
            vectors.append(rots[i][:, a] * 0.04)
            cols.append(AXIS_COLORS[a])
    recorder.log(f'{base}/axes', rr.Arrows3D(vectors=vectors, origins=origins, colors=cols,
                                             radii=0.0015))


def log_trail(recorder: Recorder, path: str, pts: List[np.ndarray], color) -> None:
    if len(pts) >= 2:
        recorder.log(f'{path}/trail',
                     rr.LineStrips3D([np.asarray(pts)], colors=[color], radii=0.003))
    if pts:
        recorder.log(f'{path}/now', rr.Points3D([pts[-1]], colors=[color], radii=0.01))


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
