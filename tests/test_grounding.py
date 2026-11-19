import json
from pathlib import Path
import tempfile
import unittest
import sys
from http.client import RemoteDisconnected
from PIL import Image
from lumina.grounding import GroundingAssistant, confirmed_objects, merge_boxes, learned_grounding_keywords


class GroundingTests(unittest.TestCase):
    def test_keywords_come_from_learned_landmarks_and_operation_targets(self):
        task={'steps':[{'target':'destination','route':[{'landmark':'左侧门、右侧白色柜子'},{'landmark':'左侧门'}]},
                       {'target':'门板下部'}]}
        result=learned_grounding_keywords(task)
        self.assertEqual(result['steps'][0]['keywords'],['左侧门','右侧白色柜子'])
        self.assertEqual(result['all_keywords'],['左侧门','右侧白色柜子','门板下部'])
        self.assertEqual(result['steps'][1]['source_phrases'],['门板下部'])

    def test_direct_ace_never_calls_primary_visibility_even_on_failure(self):
        def primary(*args): self.fail('No replacement primary visibility call is allowed')
        for reply in ('[{"label":"door","bbox_2d":[10,20,30,40]}]', '[]', 'invalid'):
            with tempfile.TemporaryDirectory() as folder:
                p=Path(folder); image=p/'current-rgb.png'; Image.new('RGB',(640,480)).save(image)
                calls=[]
                def ace(stage, prompt, images, output, record):
                    calls.append(stage)
                    return reply
                result=GroundingAssistant(primary,ace)({'step':{'target':'door'}},image,p,direct=True)
                self.assertEqual(calls,['grounding-boxes'])
                self.assertNotIn('visibility',result['model_calls'])
                self.assertEqual(result['status'],'unavailable' if reply=='invalid' else 'ok')
                if result['objects']:
                    self.assertEqual(result['objects'][0]['source'],'ace')
                    self.assertEqual(result['visibility_source'],'ace_direct_current_image')

    def test_unconfirmed_objects_cannot_be_added_by_ace(self):
        confirmed=[{'label':'button','found':True,'bbox_2d':[10,20,30,40]},
                   {'label':'sofa','found':False,'bbox_2d':None}]
        merged=merge_boxes(confirmed,json.dumps([{'label':'button','bbox_2d':[11,21,31,41]},
            {'label':'sofa','bbox_2d':[1,1,999,999]},{'label':'invented','bbox_2d':[1,1,2,2]}]))
        self.assertEqual(len(merged),2)
        self.assertEqual(merged[0]['source'],'ace')
        self.assertFalse(merged[1]['found']); self.assertIsNone(merged[1]['bbox_2d'])

    def test_invalid_box_does_not_override_baseline(self):
        c=[{'label':'button','found':True,'bbox_2d':[10,20,30,40]}]
        for bad in [[0,0,1001,1000],[30,40,10,20],[False,20,30,40],[float('nan'),20,30,40]]:
            self.assertEqual(merge_boxes(c,json.dumps([{'label':'button','bbox_2d':bad}]))[0]['source'],'deepseek')

    def test_visibility_needs_boolean_and_box(self):
        for item in [{'label':'a','found':'true','bbox_2d':[1,1,2,2]}, {'label':'a','found':True}]:
            with self.assertRaises(ValueError): confirmed_objects(json.dumps({'objects':[item]}))

    def test_absent_target_skips_ace_and_keeps_image_provenance(self):
        def ds(stage,prompt,images,out,record):
            return '{"objects":[{"label":"button","found":false,"bbox_2d":null}]}'
        def ace(*args): self.fail('Absent targets must not reach ACE')
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder); image=p/'current-rgb.png'; Image.new('RGB',(640,480)).save(image)
            result=GroundingAssistant(ds,ace)({},image,p,targets=['button'])
            self.assertEqual(result['status'],'ok'); self.assertEqual(result['image_wh'],[640,480])

    def test_failure_is_explicit_and_cannot_turn_into_motion(self):
        def ds(*args): return '{"objects":[{"label":"button","found":true,"bbox_2d":[10,20,30,40]}]}'
        def ace(*args): raise OSError('test timeout')
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder); image=p/'current-rgb.png'; Image.new('RGB',(640,480)).save(image)
            result=GroundingAssistant(ds,ace)({},image,p,targets=['button'])
            self.assertEqual(result['status'],'degraded'); self.assertEqual(result['fallback'],'deepseek_confirmed_boxes')
            self.assertEqual(result['objects'][0]['bbox_xyxy_px'],[6.4,9.6,19.2,19.2])

    def test_disconnected_auxiliary_keeps_primary_evidence(self):
        def ds(*args): return '{"objects":[{"label":"button","found":true,"bbox_2d":[10,20,30,40]}]}'
        def ace(*args): raise RemoteDisconnected('test disconnect')
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder); image=p/'current-rgb.png'; Image.new('RGB',(640,480)).save(image)
            result=GroundingAssistant(ds,ace)({},image,p,targets=['button'])
            self.assertEqual(result['status'],'degraded')
            self.assertEqual(result['objects'][0]['source'],'deepseek')

    def test_credential_envelope_keeps_providers_separate(self):
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
        from t1_agent import model_credentials
        self.assertEqual(model_credentials('{"deepseek":"ds-test","ace":"ace-test"}'),
                         {'deepseek':'ds-test','ace':'ace-test'})
        self.assertEqual(model_credentials('legacy-test')['deepseek'],'legacy-test')
        with self.assertRaises(ValueError): model_credentials('{"deepseek":"bad\\nkey"}')
