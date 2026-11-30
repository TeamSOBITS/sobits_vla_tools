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

"""Dataset writer module for creating, populating and finalising LeRobot datasets."""

import json
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np
import pandas as pd

try:  # HF datasets draws a bar per save_episode map(); under launch it is a blank line.
    import datasets
    datasets.disable_progress_bars()
except (ImportError, AttributeError):
    pass

try:
    # lerobot's encoder ends every call with restore_default_callback(), handing
    # logging back to ffmpeg's INFO-level stderr writer (muxer chatter per episode).
    import av.logging
    av.logging.set_level(av.logging.ERROR)
    av.logging.restore_default_callback = lambda: None
except ImportError:
    pass
from sobits_vla_common.lerobot_adapter import (
    depth_encoder_defaults,
    HF_LEROBOT_HOME,
    LEROBOT_VERSION,
    LeRobotDataset,
    load_stats,
    RGBEncoderConfig,
)
from sobits_vla_common.quantile_stats import recompute_dataset_quantiles
import yaml

# lerobot 0.6.0's meta/info.json is a typed DatasetInfo dataclass (no robot_info/
# user_info); unknown keys via __setitem__ raise or drop on reload, so we sidecar them.
_CUSTOM_INFO_FILENAME = 'sobits_vla_info.json'


def write_custom_info(
    dataset_root: Path, robot_info: dict, user_info: dict,
    action_convention: dict | None = None,
) -> None:
    """Persist robot_info/user_info (+ action_convention) to a sidecar JSON file under meta/."""
    meta_dir = Path(dataset_root) / 'meta'
    meta_dir.mkdir(parents=True, exist_ok=True)
    payload = {'robot_info': robot_info, 'user_info': user_info}
    if action_convention is not None:
        payload['action_convention'] = action_convention
    with open(meta_dir / _CUSTOM_INFO_FILENAME, 'w') as f:
        json.dump(payload, f, indent=2, sort_keys=True)


def read_custom_info(dataset_root: Path) -> dict:
    """Read back the sidecar written by write_custom_info."""
    path = Path(dataset_root) / 'meta' / _CUSTOM_INFO_FILENAME
    if not path.exists():
        return {}
    with open(path) as f:
        return json.load(f)


def _sobits_vla_tools_rev() -> str:
    """
    Return the sobits_vla_tools revision for provenance, or 'unknown'.

    Tries SOBITS_VLA_TOOLS_REV (for installed/CI environments), then
    `git describe --always --dirty` from this file's directory — the latter
    only works when running from the source space, since the colcon install
    space is not a git checkout.
    """
    env_rev = os.environ.get('SOBITS_VLA_TOOLS_REV', '').strip()
    if env_rev:
        return env_rev
    try:
        result = subprocess.run(
            ['git', 'describe', '--always', '--dirty'],
            cwd=Path(__file__).resolve().parent,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if result.returncode == 0:
            return result.stdout.strip() or 'unknown'
    except Exception:
        pass
    return 'unknown'


def _make_create_kwargs(
    dataset_name: str,
    fps: int,
    features: dict,
    output_directory: Path | None,
    robot_type: str | None,
    vcodec: str,
) -> dict:
    """
    Build the kwargs dict for `LeRobotDataset.create(...)`.

    Factored out so the seam test suite exercises the exact same
    creation path as production conversion (see test_dataset_roundtrip).
    """
    rgb_encoder = RGBEncoderConfig(vcodec=vcodec)
    # 'auto' probes hardware encoders and may pick h264_nvenc, but its default B-frames
    # violate lerobot's default GOP g=2 constraint and avcodec_open2 fails; pin bf=0.
    rgb_encoder.resolve_vcodec()
    if rgb_encoder.vcodec.endswith('_nvenc') and 'bf' not in rgb_encoder.extra_options:
        rgb_encoder.extra_options = {**rgb_encoder.extra_options, 'bf': 0}
    # Gemini 330's 0.1-20m range fits lerobot's default 0.01-10m depth window.
    return {
        'repo_id': dataset_name,
        'fps': fps,
        'features': features,
        'root': output_directory,
        'robot_type': robot_type,
        'video_backend': 'auto',
        'rgb_encoder': rgb_encoder,
        'depth_encoder': depth_encoder_defaults(),
        'streaming_encoding': True,
        # Offline conversion feeds frames faster than the encoder takes them; lerobot drops
        # frames when its queue (default 30) is full. Sized above any episode length.
        'encoder_queue_maxsize': 5000,
    }


class DatasetWriter:
    """Writer for LeRobot datasets, handling creation, framing, and finalization."""

    def __init__(
        self,
        dataset_name: str,
        fps: int,
        features: dict,
        output_directory: Path | None,
        robot_type: str,
        vcodec: str,
        overwrite: bool,
        robot_info: dict,
        user_info: list | str | None,
        has_subtasks: bool,
        all_subtasks_list: list,
        push_to_hub: bool,
        hub_private: bool,
        action_convention: dict | None = None,
        logger=None,
    ):
        """Initialize DatasetWriter and create or clean target dataset directory."""
        self.dataset_name = dataset_name
        self.fps = fps
        self.features = features
        self.output_directory = output_directory
        self.robot_type = robot_type
        self.vcodec = vcodec
        self.overwrite = overwrite
        self.robot_info = robot_info
        self.user_info = user_info
        self.has_subtasks = has_subtasks
        self.all_subtasks_list = all_subtasks_list
        self.push_to_hub = push_to_hub
        self.hub_private = hub_private
        self.action_convention = action_convention
        self.logger = logger
        self.dataset = None

        self._init_dataset()

    def log_info(self, msg: str):
        """Log info messages using target logger or print."""
        if self.logger:
            self.logger.info(msg)
        else:
            print(f'[INFO] {msg}')

    def log_warn(self, msg: str):
        """Log warning messages using target logger or print."""
        if self.logger:
            self.logger.warning(msg)
        else:
            print(f'[WARN] {msg}')

    def log_error(self, msg: str):
        """Log error messages using target logger or print."""
        if self.logger:
            self.logger.error(msg)
        else:
            print(f'[ERROR] {msg}')

    def _init_dataset(self):
        """Initialize LeRobotDataset instance and handle metadata details."""
        if self.output_directory:
            dataset_root = self.output_directory
        else:
            dataset_root = HF_LEROBOT_HOME / self.dataset_name

        if self.overwrite and dataset_root.exists():
            # Refuse to delete a non-empty directory that doesn't look like a LeRobot
            # dataset — a mispointed output_directory must not wipe arbitrary data.
            is_dataset = (dataset_root / 'meta' / 'info.json').exists()
            is_empty = not any(dataset_root.iterdir())
            if not is_dataset and not is_empty:
                raise RuntimeError(
                    f'overwrite=true but {dataset_root} is not a LeRobot '
                    'dataset (no meta/info.json) and is not empty — refusing '
                    'to delete it. Remove it manually or point '
                    'output_directory elsewhere.'
                )
            self.log_warn(
                f'overwrite=true: deleting existing dataset at {dataset_root}'
            )
            shutil.rmtree(dataset_root)

        create_kwargs = _make_create_kwargs(
            dataset_name=self.dataset_name,
            fps=self.fps,
            features=self.features,
            output_directory=self.output_directory,
            robot_type=self.robot_type,
            vcodec=self.vcodec,
        )
        self.dataset = LeRobotDataset.create(**create_kwargs)

        # Version provenance: which lerobot + sobits_vla_tools revision produced this
        # dataset, to help triage a bad conversion after a lerobot bump.
        provenance = {
            'lerobot_version': '.'.join(str(p) for p in LEROBOT_VERSION),
            'sobits_vla_tools_rev': _sobits_vla_tools_rev(),
        }
        self.provenance = provenance  # reused by finalize() for the card description
        if self.user_info:
            if len(self.user_info) > 1 or not isinstance(self.user_info, list):
                user_info = self.user_info
            else:
                user_info = self.user_info[0]
            if isinstance(user_info, dict):
                user_info = {**user_info, **provenance}
            else:
                user_info = {'user_info': user_info, **provenance}
        else:
            user_info = provenance

        # meta/info.json is a typed dataclass with no robot_info/user_info fields (see
        # write_custom_info); written eagerly under meta/ so push_to_hub uploads it too.
        write_custom_info(
            self.dataset.root,
            robot_info=self.robot_info,
            user_info=user_info,
            action_convention=self.action_convention,
        )

    def add_frame(self, frame):
        """Add a single frame to the dataset."""
        self.dataset.add_frame(frame)

    def save_episode(self):
        """Save the current episode's buffered frames."""
        self.dataset.save_episode()

    def _persist_subtasks_metadata(self) -> None:
        """
        Persist subtask mapping to a meta/subtasks.parquet sidecar.

        lerobot 0.6.0 no longer loads this file (native subtasks support was
        replaced by language columns, #3467) — it is kept as our own sidecar
        so the subtask names survive for a future language-columns migration.
        """
        if not self.has_subtasks:
            return

        subtasks_df = pd.DataFrame(
            {'subtask_index': np.arange(len(self.all_subtasks_list), dtype=np.int64)},
            index=pd.Index(self.all_subtasks_list, name='subtask'),
        )

        subtasks_path = Path(self.dataset.root) / 'meta' / 'subtasks.parquet'
        subtasks_path.parent.mkdir(parents=True, exist_ok=True)
        subtasks_df.to_parquet(subtasks_path)
        self.log_info(f'Subtasks metadata saved to: {subtasks_path}')

    def _verify_subtasks_metadata(self) -> None:
        """Reload dataset and verify that subtasks are persisted and loadable."""
        if not self.has_subtasks:
            return

        # lerobot 0.6.0 removed native subtasks support (superseded by language columns),
        # so meta/subtasks.parquet is purely our sidecar: verify it on disk directly.
        reloaded = LeRobotDataset(self.dataset_name, root=Path(self.dataset.root))
        subtasks_path = Path(self.dataset.root) / 'meta' / 'subtasks.parquet'
        if not subtasks_path.exists():
            raise RuntimeError(
                'Subtasks metadata was not persisted (meta/subtasks.parquet missing).'
            )
        persisted = pd.read_parquet(subtasks_path)
        if len(persisted) != len(self.all_subtasks_list):
            raise RuntimeError(
                f'Subtasks metadata size mismatch after reload: '
                f'expected {len(self.all_subtasks_list)}, '
                f'got {len(persisted)}'
            )
        if 'subtask_index' not in reloaded.features:
            raise RuntimeError("Feature 'subtask_index' is missing after reload.")

    def _build_dataset_description(
        self, total_episodes: int, total_frames: int, episode_stats: list
    ) -> str:
        """Build a short markdown description for the Hub dataset card."""
        tasks = sorted({s['task'] for s in episode_stats if s.get('task')})
        rev = self.provenance.get('sobits_vla_tools_rev', 'unknown')
        lines = [
            f'Robot: {self.robot_type or "unknown"}',
            f'Episodes: {total_episodes}, Frames: {total_frames}',
            f'Tasks: {", ".join(tasks) if tasks else "N/A"}',
            f'Converted with sobits_vla_tools@{rev}',
        ]
        return '\n'.join(lines)

    def _recompute_quantiles(self) -> dict:
        """Swap lerobot's averaged q01..q99 for whole-dataset ones before any push."""
        root = Path(self.dataset.root)
        report = recompute_dataset_quantiles(root)
        self.dataset.meta.stats = load_stats(root)
        for key, rep in report.items():
            self.log_info(
                f'{key} quantiles: {rep["outside"]:.2%} of values outside [-1, 1], '
                f'envelope dims {rep["envelope_dims"]}')
            for w in rep['warnings']:
                self.log_warn(f'{key} normalization: {w}')
        return report

    def finalize(
        self,
        skipped_bags: list,
        fps_warnings: list,
        episode_stats: list,
        conversion_params: dict,
    ):
        """Finalize the LeRobot dataset and write conversion stats YAML."""
        if not episode_stats:
            self.log_error(
                'No episodes were successfully converted. Dataset is empty.'
            )
            return

        self.dataset.finalize()
        quantile_report = self._recompute_quantiles()
        self._persist_subtasks_metadata()
        self._verify_subtasks_metadata()
        self.log_info(f'Dataset saved to: {self.dataset.root}')
        self.log_info('Dataset creation completed!')

        total_episodes = len(episode_stats)
        total_frames = sum(s['frames'] for s in episode_stats)

        if self.push_to_hub:
            self.log_info(
                f"Pushing dataset to HuggingFace Hub as '{self.dataset_name}'..."
            )
            description = self._build_dataset_description(
                total_episodes, total_frames, episode_stats
            )
            self.dataset.push_to_hub(private=self.hub_private, dataset_description=description)
            self.log_info('Push to Hub completed!')

        stats_report = {
            'dataset_name': self.dataset_name,
            **conversion_params,
            'total_episodes': total_episodes,
            'total_frames': total_frames,
            'skipped_bags': skipped_bags if skipped_bags else [],
            'fps_warnings': fps_warnings if fps_warnings else [],
            'quantile_stats': quantile_report,
            'episodes': episode_stats,
        }

        stats_path = Path(self.dataset.root) / 'conversion_stats.yaml'
        with open(stats_path, 'w') as f:
            yaml.dump(stats_report, f, default_flow_style=False, sort_keys=False)
        self.log_info(f'Conversion stats saved to: {stats_path}')

        self.log_info(
            f'Summary: {len(episode_stats)} episodes, '
            f'{stats_report["total_frames"]} frames, '
            f'{len(skipped_bags)} skipped bags, '
            f'{len(fps_warnings)} fps warnings'
        )
