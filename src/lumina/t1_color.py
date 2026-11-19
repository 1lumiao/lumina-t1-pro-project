"""Explicit migration for confirmed legacy T1 RGB recordings; never infer from colours."""
import json
import re
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[2] / 'configs/t1_agent_rgbd.json'
COLOR_TERMS = {'蓝色': '红色', '红色': '蓝色', '蓝白': '红白', '红白': '蓝白',
               '蓝底': '红底', '红底': '蓝底'}
LEGACY_COLOR_NOTE = ('本任务原记录存在红蓝颠倒；当前输入的示教参考图及任务颜色词已按已确认来源纠正。'
                     '请按当前图与修正后的文字识别，不再次互换红蓝；原始记录另行保留。')


def color_metadata(profile):
    return {'color_revision': profile.get('color_revision', 1),
            'decoded_color_space': 'RGB', 'source_8UC3_channel_order': profile['channel_order']}


def needs_legacy_swap(source_session, metadata=None):
    if metadata and metadata.get('color_revision', 0) >= 2:
        return False
    profile = json.loads(PROFILE.read_bytes())
    return source_session in profile.get('legacy_red_blue_swapped_recordings', [])


def normalize_recorded_image(image, source_session, metadata=None):
    image = image.convert('RGB')
    if needs_legacy_swap(source_session, metadata):
        r, g, b = image.split()
        from PIL import Image
        return Image.merge('RGB', (b, g, r))
    return image


def recording_metadata(recording):
    path = recording / 'recording-color.json'
    return json.loads(path.read_bytes()) if path.is_file() else None


def normalize_recorded_task(task, source_session, metadata=None):
    """Correct only observed colour phrases in a copy of confirmed legacy task text."""
    if not needs_legacy_swap(source_session, metadata):
        return task
    def visit(value):
        if isinstance(value, str):
            return re.sub('|'.join(COLOR_TERMS), lambda match: COLOR_TERMS[match[0]], value)
        if isinstance(value, list):
            return [visit(item) for item in value]
        if isinstance(value, dict):
            return {key: visit(item) for key, item in value.items()}
        return value
    return visit(task)
