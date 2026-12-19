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
from sobits_vla_visualization.chunk_track import Chunk, grip_color, grip_fraction, rotvec_to_matrix

APP_ID = 'sobits_vla_inference'
# Per-side colours of the predicted chunk, the commanded target and the measured TCP.
COLORS = {'chunk': (255, 170, 0), 'prev': (255, 170, 0, 70), 'cmd': (80, 160, 255),
          'meas': (200, 40, 200)}
AXIS_COLORS = [(230, 60, 60), (60, 200, 60), (60, 110, 230)]
# Error plots: one shade per side so left and right read apart.
SIDE_ERR_COLORS = {'chunk': {'left': (255, 200, 90), 'right': (230, 110, 0)},
                   'cmd': {'left': (130, 200, 255), 'right': (20, 90, 220)}}


def resolve_package_uris(urdf: str) -> str:
    """package://pkg/... -> file://<share>/pkg/...; Rerun reads plain files only."""
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

    def sub(m):
        try:
            return 'file://' + os.path.join(get_package_share_directory(m.group(1)), m.group(2))
        except PackageNotFoundError:
            return m.group(0)
    return re.sub(r'package://([^/]+)/([^"\']+)', sub, urdf)


def joint_limits(urdf_path: str) -> Dict[str, Tuple[float, float]]:
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path)
    return {j.name: (j.limit_lower, j.limit_upper) for j in tree.joints()
            if j.limit_lower is not None and j.limit_upper is not None}


def write_urdf(urdf: str) -> str:
    fd, path = tempfile.mkstemp(prefix='sobits_vla_viz_', suffix='.urdf')
    with os.fdopen(fd, 'w') as f:
        f.write(resolve_package_uris(urdf))
    return path


def blueprint(fixed_frame: str, cameras: Sequence[str], sides: Sequence[str]) -> rrb.Blueprint:
    """3D scene left, camera column right, error / gripper / position plots below."""
    scene = rrb.Spatial3DView(
        name='scene', origin='/', contents=['/robot/**', '/tf/**', '/tf_static/**', '/ee/**'],
        spatial_information=rrb.SpatialInformation(target_frame=fixed_frame, show_axes=True))
    cams = [rrb.Spatial2DView(name=c, origin=f'/cams/{c}') for c in cameras]
    top = rrb.Horizontal(scene, rrb.Vertical(*cams), column_shares=[3, 1]) if cams else scene
    plots = [rrb.TimeSeriesView(name='tracking error [m]', origin='/plots/err'),
             rrb.TimeSeriesView(name='gripper: predicted vs measured', origin='/plots/grip')]
    plots += [rrb.TimeSeriesView(name=f'{s} TCP xyz: predicted vs measured',
                                 origin=f'/plots/pos/{s}') for s in sides]
    return rrb.Blueprint(rrb.Vertical(top, rrb.Horizontal(*plots), row_shares=[3, 1]),
                         rrb.TimePanel(state='expanded', timeline='sim_time'),
                         collapse_panels=True)


class Recorder:
    """One Rerun recording per episode: live to the gRPC server, optionally also to an .rrd."""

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

    def flush(self) -> None:
        if self.rec is not None:
            self.rec.flush()


def log_urdf(recorder: Recorder, urdf_path: str) -> None:
    """Geometry bound to the URDF link frames; joint poses come from TF."""
    tree = rr.urdf.UrdfTree.from_file_path(urdf_path, entity_path_prefix='/robot')
    rr.send_chunks(tree.stream(include_joint_transforms=False), recording=recorder.rec)


def log_transform(recorder: Recorder, parent: str, child: str, xyz, quat_xyzw,
                  static: bool = False) -> None:
    root = '/tf_static' if static else '/tf'
    recorder.log(f'{root}/{child}', rr.Transform3D(
        translation=xyz, quaternion=quat_xyzw, parent_frame=parent, child_frame=child),
        static=static)


def bind_frames(recorder: Recorder, frames: Dict[str, str]) -> None:
    """Pin each entity to a TF frame (static CoordinateFrame) so its points read in it."""
    for path, frame in frames.items():
        recorder.log(path, rr.CoordinateFrame(frame), static=True)


def log_chunk(recorder: Recorder, side: str, chunk: Chunk, previous: Iterable[np.ndarray],
              limits: Optional[Tuple[float, float]]) -> None:
    pos = chunk.positions(side)
    key = chunk.grip_key(side)
    grip = chunk.column(key) if key else None
    colors = ([grip_color(grip_fraction(v, limits)) for v in grip] if grip is not None
              else [COLORS['chunk']] * len(pos))
    base = f'/ee/{side}/chunk'
    recorder.log(f'{base}/path', rr.LineStrips3D([pos], colors=[COLORS['chunk']], radii=0.003))
    recorder.log(f'{base}/rows', rr.Points3D(pos, colors=colors, radii=0.006))
    prev = [p for p in previous if len(p)]
    recorder.log(f'{base}/previous', rr.LineStrips3D(prev, colors=[COLORS['prev']] * len(prev),
                                                     radii=0.0015))
    rv = chunk.rotvecs(side)
    if rv is not None and len(rv):
        idx = sorted({0, len(rv) // 2, len(rv) - 1})
        origins, vectors, cols = [], [], []
        for i in idx:
            m = rotvec_to_matrix(rv[i])
            for a in range(3):
                origins.append(pos[i])
                vectors.append(m[:, a] * 0.04)
                cols.append(AXIS_COLORS[a])
        recorder.log(f'{base}/axes', rr.Arrows3D(vectors=vectors, origins=origins, colors=cols,
                                                 radii=0.0015))


def log_trail(recorder: Recorder, path: str, pts: List[np.ndarray], color) -> None:
    if len(pts) >= 2:
        recorder.log(f'{path}/trail',
                     rr.LineStrips3D([np.asarray(pts)], colors=[color], radii=0.003))
    if pts:
        recorder.log(f'{path}/now', rr.Points3D([pts[-1]], colors=[color], radii=0.01))


def log_scalar(recorder: Recorder, path: str, value: float) -> None:
    recorder.log(path, rr.Scalars([float(value)]))


def style_series(recorder: Recorder, path: str, color, name: str, dashed: bool = False) -> None:
    width = 1.0 if dashed else 2.0
    recorder.log(path, rr.SeriesLines(colors=[color], names=[name], widths=[width]), static=True)


def log_image(recorder: Recorder, name: str, data: bytes, fmt: str = 'jpeg',
              array: Optional[np.ndarray] = None) -> None:
    if array is not None:
        recorder.log(f'/cams/{name}', rr.Image(array, color_model='RGB'))
    else:
        media = 'image/png' if 'png' in fmt else 'image/jpeg'
        recorder.log(f'/cams/{name}', rr.EncodedImage(contents=data, media_type=media))


def clear_ee(recorder: Recorder) -> None:
    recorder.log('/ee', rr.Clear(recursive=True))


def log_text(recorder: Recorder, text: str, level: str = 'INFO') -> None:
    recorder.log('/events', rr.TextLog(text, level=level))
