from pathlib import Path
import json,subprocess,shutil,time,hashlib
base=Path(__file__).resolve().parent
image=base/'servo_survey.jpg'
schema={'type':'object','properties':{'bottom':{'type':'string','enum':['L','R']},'upper':{'type':'string','enum':['L','R']},'reason':{'type':'string'}},'required':['bottom','upper','reason'],'additionalProperties':False}
(base/'servo_schema.json').write_text(json.dumps(schema))
prompt="看EX001双臂搭塔观察位相机图，左大图为头部。底层左右各取靠机器人最近的一柱，双臂架长板，上层取另两柱，架短板，顶块，屋顶。你只决定两层各先拿哪侧，L图左，R图右。说明简短理由。只看图，禁止工具。"
start=time.monotonic()
with (base/'servo_sol.log').open('wb') as log:
    subprocess.run([shutil.which('codex.cmd'),'exec','--skip-git-repo-check','--ephemeral','-s','read-only','-m','gpt-6.2-sol','-c','model_reasoning_effort="medium"','--output-schema','servo_schema.json','-o','servo_choice.json','-i',image.name,'-'],cwd=base,input=prompt.encode(),stdout=log,stderr=subprocess.STDOUT,check=True)
choice=json.loads((base/'servo_choice.json').read_bytes())
choice.update(seconds=time.monotonic()-start,prompt=prompt,sha=hashlib.sha256(image.read_bytes()).hexdigest())
(base/'servo_intent.json').write_text(json.dumps(choice,ensure_ascii=False),encoding='utf8')
print(choice['bottom'],choice['upper'],choice['seconds'])
