"""Create a corrected derivative of a confirmed legacy T1 replay, preserving the source."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import shutil

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from lumina.t1_color import needs_legacy_swap


def sha(path):
    with path.open('rb') as f:
        digest=hashlib.file_digest(f,'sha256')
    return digest.hexdigest()


def probe(path):
    return json.loads(subprocess.check_output(['ffprobe','-v','error','-show_streams','-show_format','-of','json',str(path)]))


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('source',type=Path); p.add_argument('--session',required=True)
    p.add_argument('--ffmpeg', default=shutil.which('ffmpeg'))
    args=p.parse_args()
    if not needs_legacy_swap(args.session): raise ValueError('This recording is not a confirmed legacy colour mismatch')
    source=args.source.resolve(strict=True); out=source.with_name('teaching-replay-color-corrected.mp4')
    if out.exists(): raise FileExistsError(out)
    original_sha=sha(source)
    subprocess.run([args.ffmpeg,'-nostdin','-n','-hide_banner','-loglevel','error','-i',str(source),
        '-map','0:v:0','-map','0:a?','-vf','format=rgb24,colorchannelmixer=rr=0:rb=1:br=1:bb=0',
        '-fps_mode','passthrough','-c:v','libx264','-crf','18','-preset','fast','-pix_fmt','yuv420p',
        '-c:a','copy','-movflags','+faststart',str(out)],check=True)
    original,corrected=probe(source),probe(out)
    a=next(s for s in original['streams'] if s['codec_type']=='video'); b=next(s for s in corrected['streams'] if s['codec_type']=='video')
    if (a['width'],a['height'],a.get('nb_frames')) != (b['width'],b['height'],b.get('nb_frames')):
        raise ValueError('Corrected video changed dimensions/frame count')
    if abs(float(original['format']['duration'])-float(corrected['format']['duration']))>.05:
        raise ValueError('Corrected video changed duration')
    if sha(source)!=original_sha: raise ValueError('Original changed during conversion')
    result={'source_session_id':args.session,'color_revision':2,'source_sha256':original_sha,'output_sha256':sha(out),
        'source':str(source),'output':str(out),'conversion':'R/B exchange on decoded RGB; H264 derivative',
        'width':b['width'],'height':b['height'],'frames':b.get('nb_frames'),'duration_s':float(corrected['format']['duration']),
        'source_preserved':True}
    out.with_suffix('.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__': main()
