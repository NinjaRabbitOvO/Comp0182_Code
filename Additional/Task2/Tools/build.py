"""Compile the local Chinese reading copy, check links, index hashes."""
from pathlib import Path
import re,html,csv,hashlib,json
from urllib.parse import quote
D=Path(__file__).resolve().parents[1]
files=[D/'01_PreTest/README.md']+sorted(D.glob('0*.md'))
assert len(files)==7
ids={f.relative_to(D).as_posix():f'#part{i}' for i,f in enumerate(files,1)}
page='Task02_CBS.html'
links=set()
def safe(s):return html.escape(s,quote=True)
def target(p):
    if p.startswith('https://'):return p
    if p=='Task02_CBS.html':return '#top'
    links.add(p)
    return ids.get(p,quote(p,safe='/.-_'))
def inline(s):
    s=safe(s)
    s=re.sub(r'\[([^]]+)\]\(([^)]+)\)',lambda m:f'<a href="{target(m[2])}">{m[1]}</a>',s)
    s=re.sub(r'\*\*([^*]+)\*\*',r'<strong>\1</strong>',s)
    return re.sub(r'\x60([^\x60]+)\x60',r'<code>\1</code>',s)
def parse(f):
    text=f.read_text(encoding='utf-8-sig')
    if f==files[0]:text=text.replace('](../','](./').replace('](Lab','](01_PreTest/Lab')
    out=[];tab=0
    for ln in text.splitlines():
        if ln.startswith('|'):
            if re.match(r'^\|[-|: ]+$',ln):continue
            if not tab:out.append('<div class="wide"><table>')
            el='td' if tab else 'th'
            out.append('<tr>'+''.join(f'<{el}>{inline(c.strip())}</{el}>' for c in ln[1:-1].split('|'))+'</tr>')
            tab+=1;continue
        if tab:out.append('</table></div>');tab=0
        if not ln.strip():continue
        if ln.startswith('# '):out.append('<h2>'+inline(ln[2:])+'</h2>')
        elif ln.startswith('## '):out.append('<h3>'+inline(ln[3:])+'</h3>')
        elif ln.startswith('!['):
            label,path=re.match(r'!\[(.*?)\]\((.*)\)',ln).groups()
            out.append(f'<a href="{target(path)}"><img alt="{safe(label)}" src="{target(path)}"></a>')
        elif ln.startswith('- '):out.append('<p class="li">'+inline(ln[2:])+'</p>')
        else:out.append('<p>'+inline(ln)+'</p>')
    if tab:out.append('</table></div>')
    return '\n'.join(out)
css="""
*{box-sizing:border-box}html{scroll-padding-top:74px}body{margin:0;background:#f1f4f3;color:#192f3a;font:16px/1.8 'Microsoft YaHei','Segoe UI',sans-serif}main,nav>div,header>div{width:min(1130px,94%);margin:auto}
header{background:#123344;color:white;padding:50px 0 40px}header b{color:#87e1d2;letter-spacing:.08em;font-size:14px}
h1{font-size:clamp(27px,4.3vw,48px);line-height:1.4;margin:13px 0}header p{max-width:840px;color:#e3eeee}header a{display:inline-block;margin:8px 20px 0 0;color:#a1efe2}
.stats{display:flex;gap:4%;margin:24px 0 14px;flex-wrap:wrap}.stats span{display:grid;color:#b9d6dd;font-size:14px}.stats strong{color:white;font-size:29px}
nav{background:#fff;border-bottom:1px solid #dde3e4;position:sticky;top:0;z-index:2}nav>div{display:flex;align-items:center;overflow:auto;gap:27px;padding:13px 0;white-space:nowrap}nav a{font-weight:600;text-decoration:none}
a{color:#006b68;text-underline-offset:3px;text-decoration-color:#87bab4}a:hover{color:#b45123}section{padding:clamp(16px,3vw,40px);margin:24px 0;background:white;border:1px solid #dce5e4;border-radius:10px}h2{font-size:26px;line-height:1.45;margin:0 0 22px}h3{font-size:20px;margin:30px 0 8px;border-left:4px solid #008178;padding-left:12px}
.wide{overflow:auto;margin:17px 0 22px}table{border-collapse:collapse;width:100%;font-size:14px;line-height:1.65;font-variant-numeric:tabular-nums}td,th{text-align:left;vertical-align:top;border-bottom:1px solid #d8e3e2;padding:10px 11px}tr:nth-child(odd){background:#f4f8f7}th{color:#eaf6f3;background:#254553;white-space:nowrap}
td:first-child{font-weight:bold;min-width:60px}td a{white-space:nowrap}p{overflow-wrap:anywhere}code{background:#edf3f5;font-size:14px}img{width:100%;display:block;margin:20px auto;border:1px solid #e1e8e7}.li{padding-left:18px;border-left:2px solid #c1d6d4}.hint{color:#54686f;font-size:14px}
@media(max-width:700px){body{font-size:15px}table{min-width:695px}.stats span{min-width:44%}header{padding:28px 0}h2{font-size:22px}nav>div{gap:18px}}
@media print{nav{display:none}section{break-before:page;box-shadow:none;padding:0;border:0}tr,img{break-inside:avoid}header,th{print-color-adjust:exact}body{font-size:11pt}.wide{overflow:visible}table{font-size:9pt}td,th{padding:4px;white-space:normal}td a{white-space:normal}}
"""
head="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Task 02 · CBS 双车交换 | Group 36</title><style>"""+css+"""</style><body id="top"><header><div><b>COMP0182　 /　 GROUP 36　 /　 TASK 02　 /　 2026.12.12</b>
<h1>双车交换与多机器人路径规划</h1>
<p>111 从 R1 走向 R8，116 沿反方向交换。双星二号通过五组配对仿真。早期实机交换中两次人工扶正，二号仍待实测。</p>
<div class="stats"><span><strong>10 / 10</strong>二号复测自主完成</span><span><strong>28.1%</strong>并行节省仿真时间</span><span><strong>478.1 mm</strong>批次最小车心距</span><span><strong>7.8 mm</strong>最差终点误差</span></div>
<a href="Evidence/SIM/Star2/comparison.mp4">串并行试跑对照 ↗</a><a href="Playback/retry-1324-physical-swap.mp4">实机交换回放 ↗</a><a href="Evidence/M7/replays/m7-08-robots-zh.gif">八车规划 ↗</a><a href="Metrics/versions.csv">跨版本 CSV ↗</a>
</div></header>"""
nav='<nav><div>'+''.join(f'<a href="#part{i}">0{i}　{v}</a>' for i,v in enumerate(['代码','任务','执行','结果','迭代','规模','课程对照'],1))+'</div></nav>'
pages=''.join(f'<section id="part{i}">{parse(f)}</section>' for i,f in enumerate(files,1))
doc=head+nav+'<main>'+pages+'<p class="hint"><a href="#top">返回页首</a>　｜　<a href="Evidence/source-index.csv">文件来源</a>　｜　<a href="Metrics/checksums.csv">校验清单</a>　｜　请连同 整个 Task02_CBS 目录保存。</p></main></body></html>'
(D/page).write_text(doc,encoding='utf8')
parse(D/'README.md')
links.update(p for p in re.findall('href="([^"]+)"',head))
for p in links:
    if p!='Metrics/checksums.csv' and not (D/p).exists():raise FileNotFoundError(p)
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
file=D/'Metrics/checksums.csv'
index={p.relative_to(D).as_posix():(p.stat().st_size,sha(p)) for p in sorted(D.rglob('*')) if p.is_file() and p!=file and '__pycache__' not in p.parts}
with (D/'Evidence/source-index.csv').open(encoding='utf-8-sig') as h:
    originals=list(csv.DictReader(h))
for a in originals:assert index[a['copy']]==(int(a['bytes']),a['sha256']),a['copy']
with file.open('w',newline='',encoding='utf-8-sig') as h:
    w=csv.writer(h);w.writerow(['file','bytes','sha256'])
    for p,values in index.items():w.writerow([p,*values])
print(len(originals),'source copies;',len(index),'checksums;',len(links),'links checked')

