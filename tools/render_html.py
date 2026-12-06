from pathlib import Path
import json, html, re
import mistune
ROOT=Path(__file__).resolve().parents[1]
CSS=Path(__file__).with_name('style.css').read_text(encoding='utf-8')
md=mistune.create_markdown(escape=False,plugins=['table','strikethrough','task_lists','url'])
lessons=json.loads((ROOT/'tools/lessons.json').read_text(encoding='utf-8'))
def render(title, content, nav):
    return '<!doctype html><html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>'+html.escape(title)+'</title><style>'+CSS+'</style></head><body><main>'+nav+md(content)+'<footer>БУБА · учебные материалы · Markdown — основной исходник.</footer></main></body></html>\n'
for i,it in enumerate(lessons):
    src=ROOT/it['source']; nav='<nav><a href="../../index.html">Оглавление</a><a href="'+html.escape(src.name)+'">Markdown</a>'
    if i:nav+='<a href="../'+lessons[i-1]['id']+'/index.html">← '+lessons[i-1]['id']+'</a>'
    if i+1<len(lessons):nav+='<a href="../'+lessons[i+1]['id']+'/index.html">'+lessons[i+1]['id']+' →</a>'
    nav+='</nav>'
    (src.parent/'index.html').write_text(render(it['id']+' — '+it['title'],src.read_text(encoding='utf-8'),nav),encoding='utf-8')
content=(ROOT/'BUBA-LESSONS.md').read_text(encoding='utf-8')
# In HTML, a click on the topic opens the rendered lesson. The adjacent HTML link is retained.
content=re.sub(r'\]\(lessons/([^/]+)/[^)]+\.md\)',r'](lessons/\1/index.html)',content)
(ROOT/'index.html').write_text(render('БУБА — оглавление',content,'<nav><a href="BUBA-LESSONS.md">Markdown-оглавление</a></nav>'),encoding='utf-8')
