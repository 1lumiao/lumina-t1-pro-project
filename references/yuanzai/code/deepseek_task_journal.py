"""Persist application task receipts without image payloads or API credentials."""
import json
import re
import threading
import time
from pathlib import Path


def failure_reason(error):
    text=str(error)
    text=re.sub(r'(?i)(?:sk-[A-Za-z0-9_-]+|Bearer\s+\S+|secret[-_][A-Za-z0-9_-]+)','[redacted]',text)
    if not re.search('[\u4e00-\u9fff]',text):
        if re.search(r'\b(?:TF|tf2|map|odom|frame|transform|lookup|service|server|timeout)\b',text,re.I):
            text='工具异常（'+type(error).__name__+'）：'+text
        else:text='工具返回异常，请查看本地日志（'+type(error).__name__+'）'
    return text[:300] or '执行结果未确认'


def sanitize(value):
    if isinstance(value,dict):
        return {k:sanitize(v) for k,v in value.items() if 'base64' not in k.lower()
                and k.lower() not in ('api_key','authorization','password','token')}
    if isinstance(value,list):return [sanitize(v) for v in value]
    return value


class TaskJournal:
    def __init__(self,folder):
        self.folder=Path(folder);self.folder.mkdir(parents=True,exist_ok=True)
        self.lock=threading.Lock();self.saved={}

    def save(self,state):
        task_id=state.get('task_id','')
        if not re.fullmatch('[a-f0-9]{32}',task_id):return
        now=time.time();terminal=state.get('phase') in ('finished','failed','cancelled','stopped','preview','timed_out')
        with self.lock:
            if not terminal and now-self.saved.get(task_id,0)<.5:return
            record={**sanitize(state),'updated_at':now}
            temporary=self.folder/(task_id+'.tmp')
            temporary.write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
            temporary.replace(self.folder/(task_id+'.json'));self.saved[task_id]=now

    def read(self,task_id):
        if not re.fullmatch('[a-f0-9]{32}',task_id):raise ValueError('任务ID无效')
        return json.loads((self.folder/(task_id+'.json')).read_text(encoding='utf-8'))

    def recent(self,limit=20):
        entries=sorted(self.folder.glob('*.json'),key=lambda p:p.stat().st_mtime,reverse=True)[:limit]
        result=[]
        for entry in entries:
            try:
                value=self.read(entry.stem)
                result.append({k:value.get(k) for k in ('task_id','text','phase','outcome','message','failure','updated_at')})
            except (ValueError,OSError):continue
        return result
