"""Build the offline report with Pandoc and verify archive integrity."""
from pathlib import Path
from urllib.parse import unquote
from html.parser import HTMLParser
import csv, hashlib, re, subprocess
from xml.etree import ElementTree as ET
root=Path(__file__).resolve().parents[1]
def get(p):return p.read_text(encoding='utf-8')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
with (root/'Evidence/source-index.csv').open(encoding='utf-8-sig') as f:
    records=list(csv.DictReader(f))
assert len(records)==467
for item in records:
    p=root/item['archive_path']
    assert p.stat().st_size==int(item['bytes']) and sha(p)==item['sha256'],p
routes=root/'Routes'
names={p.name for p in routes.glob('*.svg')}
assert len(names)==9 and names=={p.name for p in (routes/'EN').glob('*.svg')}
for name in names:
    zh,en=[ET.parse(folder/name).getroot() for folder in (routes,routes/'EN')]
    for svg in (zh,en):
        layer,table=svg.findall('{*}g')
        assert layer.get('clip-path')=='url(#'+svg.find('.//{*}clipPath').get('id')+')'
        assert table.get('id')=='results' and table[0].get('fill')=='#112a40'
    assert ET.tostring(zh.find('{*}g')).split(b'>',1)[1]==ET.tostring(en.find('{*}g')).split(b'>',1)[1]
    assert not re.search('[一-鿿]',''.join(en.itertext()))
    def values(svg):
        return [t.text for t in svg.findall('.//{*}text') if re.fullmatch(r'R?\d+|\d+:\d+\.\d',t.text)]
    assert values(zh)==values(en),name
sections=[('intro','概览',root/'README.md')]+[(f'part{i}',name,next(root.glob(f'{i:02}_*.md'))) for i,name in enumerate(['任务规划','方法与执行','结果与录像','迭代记录','课程对照'],2)]
nav=''.join(f'<a href="#{ident}">{label}</a>' for ident,label,_ in sections)
html=['<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Task 01 · 目标搜索 | COMP0182</title><style>',get(root/'Tools/report.css'),'</style><body><header id="top"><small>COMP0182　 /　 LAB 7　 /　 GROUP 36　 /　 2026-12-12</small><h1>Task 01　目标搜索</h1></header>',f'<nav>{nav}</nav><main>']
for ident,title,path in sections:
    raw=get(path)
    if ident=='intro':
        raw='\n'.join(raw.splitlines()[4:]).replace('[离线合订版](Task01_TargetSearch.html) · ','')
        for key,_,doc in sections[1:]:raw=raw.replace('('+doc.name+')','(#'+key+')')
    section=subprocess.run(['pandoc','-f','gfm','-t','html5','--wrap=none'],input=raw.encode(),capture_output=True,check=True).stdout.decode()
    for key,_,doc in sections[1:]:
        section=section.replace('href="'+doc.name+'"','href="#'+key+'"')
    section=section.replace('<table>','<div class="table-wrap"><table>').replace('</table>','</table></div>')
    html.append(f'<section id="{ident}">{section}</section>')
html.append('</main></body></html>')
result='\n'.join(html)
report=root/'Task01_TargetSearch.html'
report.write_text(result,encoding='utf-8')
class Links(HTMLParser):
    def __init__(self):
        super().__init__();self.targets=[];self.ids=[];self.images=0
    def handle_starttag(self,tag,attrs):
        attrs=dict(attrs)
        if tag=='img':self.images+=1
        if 'id' in attrs:self.ids.append(attrs['id'])
        for key in ('href','src'):
            if key in attrs:self.targets.append(unquote(attrs[key]))
links=Links();links.feed(result)
assert len(links.ids)==len(set(links.ids))
assert links.images==10 and result.count('<table>')>=9
for _,_,doc in sections:links.targets.extend(re.findall(r'\]\(([^)]+)\)',get(doc)))
for target in set(links.targets):
    if target.startswith('https://'):continue
    if target.startswith('#'):
        assert target[1:] in links.ids,target
    else:
        assert (root/target).exists(),target
print('Verified',len(records),'sources,',len(set(links.targets)),'unique references,',links.images,'figures,',result.count('<table>'),'tables')
with (root/'Metrics/checksums.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['file','bytes','sha256'])
    for p in sorted(root.rglob('*')):
        if p.is_file() and p!=Path(f.name) and '__pycache__' not in p.parts:w.writerow([p.relative_to(root).as_posix(),p.stat().st_size,sha(p)])

