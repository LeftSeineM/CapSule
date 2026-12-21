"""Local multimodal branch choice. No caller can pass scene or simulation handles."""
import base64
import io
import json
import http.client
import os
import socket
import time
import numpy as np
from PIL import Image


class Qwen(http.client.HTTPConnection):
    def connect(self):
        self.sock=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM)
        self.sock.settimeout(60)
        self.sock.connect(os.environ["MODEL_SOCKET"])


def select(image,left,right,layer):
    start=time.monotonic()
    task="底层" if layer==0 else "上层"
    def describe(o):
        return [round(i*1000) for i in o["xy"]]
    prompt=(f"双臂搭塔。图像依次为头部、左腕、右腕。下一步放{task}的两根木柱，分别由同侧手臂完成。"
            f"左柱 L 和右柱 R 的视觉中心（毫米）为 {describe(left)}、{describe(right)}。"
            "比较周边空隙和遮挡，先取容易到达的一根。只回答 L 或 R。")
    content=[dict(type="text",text=prompt)]
    for key in ("head","left","right"):
        view=Image.fromarray(image[key])
        view.thumbnail((320,240))
        buf=io.BytesIO()
        view.save(buf,format="PNG")
        uri="data:image/png;base64,"+base64.b64encode(buf.getvalue()).decode()
        content.append(dict(type="image_url",image_url=dict(url=uri)))
    body=dict(messages=[dict(role="user",content=content)],max_tokens=4,temperature=0,
              cache_prompt=False,grammar="root ::= [LR]",chat_template_kwargs={"enable_thinking":False})
    client=Qwen("localhost")
    try:
        sent=time.monotonic()
        client.request("POST","/v1/chat/completions",json.dumps(body).encode(),{"Content-Type":"application/json"})
        res=client.getresponse()
        if res.status!=200:
            raise RuntimeError("Q4 service unavailable")
        data=json.loads(res.read())
    finally:
        client.close()
    choice=data["choices"][0]["message"]["content"].strip()
    if choice not in ("L","R"):
        raise ValueError("invalid Q4 response")
    return dict(order=[1,-1] if choice=="L" else [-1,1],choice=choice,prompt=prompt,
                frame=int(image["seq"]),stamp=float(image["stamp"]),start=start,sent=sent,
                finished=time.monotonic(),usage=data.get("usage"))
