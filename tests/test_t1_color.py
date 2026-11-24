import json
from pathlib import Path
import unittest
import tempfile
import io
from zipfile import ZipFile
import numpy as np
from PIL import Image

from lumina.t1_color import color_metadata, needs_legacy_swap, normalize_recorded_image, normalize_recorded_task
from lumina.t1_rgbd import decode_image

ROOT=Path(__file__).resolve().parents[1]
LEGACY='20261110_174447_teaching_7786b1a6'


class ColorTests(unittest.TestCase):
    def test_source_8uc3_red_reaches_png_as_red(self):
        profile=json.loads((ROOT/'configs/t1_agent_rgbd.json').read_bytes())
        pixels=np.full((32,32,3),(230,40,15),dtype=np.uint8)
        metadata={'height':32,'width':32,'step':96,'encoding':'8UC3'}
        decoded=decode_image(pixels.tobytes(),metadata,profile['channel_order'])
        self.assertEqual(Image.fromarray(decoded).getpixel((10,10)),(230,40,15))

    def test_explicit_ros_encodings_still_respected(self):
        raw=np.full((32,32,3),(15,40,230),dtype=np.uint8).tobytes()
        meta={'height':32,'width':32,'step':96,'encoding':'bgr8'}
        self.assertEqual(tuple(decode_image(raw,meta,'rgb')[0,0]),(230,40,15))

    def test_only_confirmed_legacy_is_corrected_once(self):
        old=Image.new('RGB',(32,32),(15,40,230))
        self.assertEqual(normalize_recorded_image(old,LEGACY).getpixel((0,0)),(230,40,15))
        self.assertFalse(needs_legacy_swap('unknown-session'))
        self.assertEqual(normalize_recorded_image(old,'unknown-session').getpixel((0,0)),(15,40,230))
        metadata=color_metadata({'color_revision':2,'channel_order':'rgb'})
        self.assertFalse(needs_legacy_swap(LEGACY,metadata))
        self.assertEqual(normalize_recorded_image(old,LEGACY,metadata).getpixel((0,0)),(15,40,230))

    def test_stage_reference_uses_same_corrected_colors(self):
        from lumina.t1_stage_execution import StageExecution
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); image=io.BytesIO(); Image.new('RGB',(32,32),(15,40,230)).save(image,format='PNG')
            task={'source_session_id':LEGACY,'task':{'steps':[{'kind':'navigation','action':'approach','evidence':['F01']}]},
                  'frames':[{'id':'F01'}]}
            with ZipFile(root/'task.zip','w') as z:
                z.writestr('task.json',json.dumps(task)); z.writestr('frames/F01.png',image.getvalue())
            runtime=StageExecution(root/'task.zip',root)
            self.assertFalse((root/'stage-references').exists())
            self.assertTrue(runtime.legacy_color)
            self.assertEqual(Image.open(runtime.references['F01']).getpixel((0,0)),(230,40,15))

    def test_legacy_task_colors_corrected_without_changing_original_or_actions(self):
        original={'goal':'蓝色门帘和红色门牌', 'steps':[{'kind':'navigation', 'action':'蓝白墙旁右转',
                  'evidence':['F01'], 'route':[{'direction':'右', 'landmark':'蓝色灭火器箱'}]}]}
        fixed=normalize_recorded_task(original,LEGACY)
        self.assertEqual(fixed['goal'],'红色门帘和蓝色门牌')
        self.assertEqual(fixed['steps'][0]['route'][0],{'direction':'右','landmark':'红色灭火器箱'})
        self.assertEqual(original['goal'],'蓝色门帘和红色门牌')
        self.assertEqual(fixed['steps'][0]['evidence'],['F01'])
        self.assertEqual(normalize_recorded_task(original,'unknown'),original)
        self.assertEqual(normalize_recorded_task(fixed,LEGACY,{'color_revision':2}),fixed)
