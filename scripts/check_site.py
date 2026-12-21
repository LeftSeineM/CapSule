from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from pathlib import Path
from threading import Thread
from urllib.parse import urlsplit
import json
from playwright.sync_api import sync_playwright
ROOT=Path(__file__).resolve().parents[1]
class Handler(SimpleHTTPRequestHandler):
 def __init__(self,*args,**kwargs):super().__init__(*args,directory=str(ROOT/'docs/site'),**kwargs)
 def log_message(self,*args):pass
server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
thread=Thread(target=server.serve_forever,daemon=True);thread.start()
results=[]
try:
 with sync_playwright() as p:
  browser=p.chromium.launch(headless=True)
  for width,height in [(1440,960),(768,1024),(390,844)]:
   page=browser.new_page(viewport={'width':width,'height':height},device_scale_factor=1)
   errors=[];page.on('pageerror',lambda error:errors.append(str(error)))
   for locale,theme in [('zh','light'),('en','light'),('zh','dark'),('en','dark')]:
    page.goto(f'http://127.0.0.1:{server.server_port}/',wait_until='networkidle')
    page.evaluate('''(settings)=>{document.documentElement.dataset.theme=settings.theme;window.setLang(settings.locale)}''',{'locale':locale,'theme':theme})
    page.wait_for_function("document.querySelectorAll('#libGrid .lib-card').length===92")
    count=page.locator('#libGrid .lib-card').count()
    cards=page.locator('#libGrid .lib-card').all()
    links=cards[0].locator('.lib-links a').count()
    overflow=page.evaluate('document.documentElement.scrollWidth > window.innerWidth')
    page.screenshot(path=str(ROOT/f'docs/site/check-{width}-{locale}-{theme}.png'),full_page=True)
    results.append({'width':width,'locale':locale,'theme':theme,'cards':count,'links_per_card':links,'horizontal_overflow':overflow,'page_errors':errors[:]})
  browser.close()
finally:server.shutdown();server.server_close()
print(json.dumps(results,ensure_ascii=False,indent=2))
